/**
 * cartesian_commander.cpp
 * =======================
 * Résout l'IK (KDL/LMA) pour la chaîne fr3_link0 → sonde_tcp.
 *
 * Service : /cartesian_commander/ik_solve  (fr3_rail_control/srv/IKSolve)
 *   Request  : target_pose (Pose, frame world), rail_position (m), seed (7 vals ou vide)
 *   Response : success, message, joint_positions (7 angles)
 *
 * La pose cible est transformée en frame fr3_link0 en soustrayant l'offset rail :
 *   fr3_link0 dans world = (0, -0.85 + rail_pos, 1.04)
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chain.hpp>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>

#include "fr3_rail_control/srv/ik_solve.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

// Offset fr3_link0 dans world (hors composante Y du rail)
static constexpr double LINK0_X  =  0.0;
static constexpr double LINK0_Y0 = -0.85;   // + rail_position
static constexpr double LINK0_Z  =  1.04;


class CartesianCommander : public rclcpp::Node
{
public:
  CartesianCommander() : Node("cartesian_commander")
  {
    // /robot_description publié par robot_state_publisher (transient_local = latched)
    auto qos = rclcpp::QoS(1).transient_local().reliable();
    desc_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", qos,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        init_chain(msg->data);
      });

    service_ = create_service<fr3_rail_control::srv::IKSolve>(
      "~/ik_solve",
      std::bind(&CartesianCommander::handle_ik, this, _1, _2));

    RCLCPP_INFO(get_logger(),
      "cartesian_commander démarré — attente de /robot_description...");
  }

private:
  // ── Initialisation de la chaîne KDL ────────────────────────────────────────
  void init_chain(const std::string & urdf_xml)
  {
    KDL::Tree tree;
    if (!kdl_parser::treeFromString(urdf_xml, tree)) {
      RCLCPP_ERROR(get_logger(), "Impossible de parser le URDF en arbre KDL");
      return;
    }
    if (!tree.getChain("fr3_link0", "sonde_tcp", chain_)) {
      RCLCPP_ERROR(get_logger(),
        "Impossible d'extraire la chaine fr3_link0 -> sonde_tcp");
      return;
    }
    n_joints_ = static_cast<int>(chain_.getNrOfJoints());
    chain_ok_ = true;
    RCLCPP_INFO(get_logger(),
      "Chaine KDL prete : %d joints (fr3_link0 -> sonde_tcp)", n_joints_);
  }

  // ── Handler service IK ─────────────────────────────────────────────────────
  void handle_ik(
    const std::shared_ptr<fr3_rail_control::srv::IKSolve::Request>  req,
          std::shared_ptr<fr3_rail_control::srv::IKSolve::Response> res)
  {
    if (!chain_ok_) {
      res->success = false;
      res->message = "Chaine KDL non initialisee - robot_description recu ?";
      return;
    }

    // ── Transform : world → fr3_link0 ──────────────────────────────────────
    KDL::Frame T_w_l0(
      KDL::Rotation::Identity(),
      KDL::Vector(LINK0_X, LINK0_Y0 + req->rail_position, LINK0_Z));

    const auto & p = req->target_pose;
    KDL::Frame T_w_tcp(
      KDL::Rotation::Quaternion(
        p.orientation.x, p.orientation.y,
        p.orientation.z, p.orientation.w),
      KDL::Vector(p.position.x, p.position.y, p.position.z));

    KDL::Frame T_target = T_w_l0.Inverse() * T_w_tcp;

    // ── Amorce (seed) ───────────────────────────────────────────────────────
    KDL::JntArray q_init(n_joints_);
    if (static_cast<int>(req->seed_positions.size()) == n_joints_) {
      for (int i = 0; i < n_joints_; ++i)
        q_init(i) = req->seed_positions[i];
    } else {
      // Posture home FR3
      q_init(1) = -0.785;
      q_init(3) = -2.356;
      q_init(5) =  1.571;
      q_init(6) =  0.785;
    }

    // ── Résolution IK (Levenberg-Marquardt) ─────────────────────────────────
    KDL::ChainIkSolverPos_LMA solver(chain_);
    KDL::JntArray q_out(n_joints_);
    int ret = solver.CartToJnt(q_init, T_target, q_out);

    if (ret < 0) {
      res->success = false;
      res->message = "IK echoue (code " + std::to_string(ret) + ")";
      return;
    }

    // ── Vérification FK ─────────────────────────────────────────────────────
    KDL::ChainFkSolverPos_recursive fk(chain_);
    KDL::Frame T_check;
    fk.JntToCart(q_out, T_check);
    double pos_err = (T_check.p - T_target.p).Norm();
    if (pos_err > 1e-3) {
      res->success = false;
      res->message = "IK resolu mais erreur FK trop grande ("
                   + std::to_string(pos_err * 1000.0) + " mm)";
      return;
    }

    res->success = true;
    res->message = "OK (errFK = " + std::to_string(pos_err * 1000.0) + " mm)";
    res->joint_positions.resize(n_joints_);
    for (int i = 0; i < n_joints_; ++i)
      res->joint_positions[i] = q_out(i);

    RCLCPP_INFO(get_logger(), "IK succes - rail=%.3f m, errFK=%.2f mm",
      req->rail_position, pos_err * 1000.0);
  }

  // ── Membres ────────────────────────────────────────────────────────────────
  bool       chain_ok_{false};
  int        n_joints_{0};
  KDL::Chain chain_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr        desc_sub_;
  rclcpp::Service<fr3_rail_control::srv::IKSolve>::SharedPtr    service_;
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CartesianCommander>());
  rclcpp::shutdown();
  return 0;
}
