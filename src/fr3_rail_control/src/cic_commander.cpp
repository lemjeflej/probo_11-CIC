/**
 * cic_commander.cpp
 * =================
 * Loi de commande CIC (Cartesian Impedance Control) :
 *
 *   τ_m = J^T [Kp·ep - Dp·ṗ ; Kr·er - Dr·ṙ] + τ_grav(q)
 *
 * Deux modes :
 *   JIC hold  — tant qu'aucune pose cible reçue
 *               τ = Kj·(q_home - q) - Dj·q̇ + τ_grav
 *   CIC track — dès la première pose cible reçue
 *               τ = J^T·f_imp + τ_grav
 *
 * Topics :
 *   /robot_description           → initialisation KDL (latched)
 *   /joint_states                → q, q̇
 *   /fr3_rail/target_pose        → pose cible (PoseStamped, frame world)
 *   /cic_arm_controller/commands → couples (Float64MultiArray, 7 valeurs)
 *
 * Paramètres :
 *   kp  [N/m]     raideur position       défaut : 200
 *   kr  [Nm/rad]  raideur orientation    défaut :  60
 *   dp  [Ns/m]    amortissement position défaut :  35
 *   dr  [Nms/rad] amortissement orient.  défaut :  10
 *   kj  [Nm/rad]  raideur JIC hold       défaut : 100
 *   dj  [Nms/rad] amortissement JIC hold défaut :  10
 *   rail_position [m]                    défaut :   0
 */

#include <array>
#include <string>
#include <algorithm>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chain.hpp>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>

#include <Eigen/Dense>

using std::placeholders::_1;

static const std::array<std::string, 7> ARM_JOINTS = {
    "fr3_joint1", "fr3_joint2", "fr3_joint3",
    "fr3_joint4", "fr3_joint5", "fr3_joint6", "fr3_joint7"
};

// Posture home — correspond aux initial_value URDF
static const std::array<double, 7> Q_HOME = {
    0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785
};

// Origine de fr3_link0 en frame world (rail_pos = 0)
static constexpr double LINK0_Y0 = -0.85;
static constexpr double LINK0_Z  =  1.04;

static constexpr double TAU_MAX  = 87.0;   // Nm — limite FR3

static const std::string RAIL_JOINT = "rail_joint";


class CicCommander : public rclcpp::Node
{
public:
  CicCommander() : Node("cic_commander")
  {
    declare_parameter("kp", 200.0);
    declare_parameter("kr",  60.0);
    declare_parameter("dp",  35.0);
    declare_parameter("dr",  10.0);
    declare_parameter("kj",  100.0);
    declare_parameter("dj",   10.0);
    declare_parameter("kns",  10.0);   // raideur espace nul (maintien posture home)
    declare_parameter("dns",   2.0);   // amortissement espace nul
    declare_parameter("rail_position", 0.0);

    auto qos_latched = rclcpp::QoS(1).transient_local().reliable();
    desc_sub_ = create_subscription<std_msgs::msg::String>(
        "/robot_description", qos_latched,
        [this](const std_msgs::msg::String::SharedPtr msg) { init_kdl(msg->data); });

    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        std::bind(&CicCommander::on_joint_state, this, _1));

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/fr3_rail/target_pose", 1,
        std::bind(&CicCommander::on_target_pose, this, _1));

    tau_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
        "/cic_arm_controller/commands", 10);

    timer_ = create_wall_timer(
        std::chrono::milliseconds(5),   // 200 Hz
        std::bind(&CicCommander::control_loop, this));

    RCLCPP_INFO(get_logger(), "cic_commander demarre — attente robot_description...");
  }

private:

  // ── Initialisation KDL ─────────────────────────────────────────────────────
  void init_kdl(const std::string & urdf)
  {
    KDL::Tree tree;
    if (!kdl_parser::treeFromString(urdf, tree)) {
      RCLCPP_ERROR(get_logger(), "Echec parsing URDF"); return;
    }
    if (!tree.getChain("fr3_link0", "sonde_tcp", chain_)) {
      RCLCPP_ERROR(get_logger(), "Echec extraction chaine fr3_link0->sonde_tcp"); return;
    }
    n_ = static_cast<int>(chain_.getNrOfJoints());

    fk_  = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    jac_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
    dyn_ = std::make_unique<KDL::ChainIdSolver_RNE>(chain_, KDL::Vector(0, 0, -9.81));

    q_   = KDL::JntArray(n_);
    qd_  = KDL::JntArray(n_);
    q0_  = KDL::JntArray(n_);   // zéros pour RNE
    qdd_ = KDL::JntArray(n_);

    // Initialiser q_ à home pour que le JIC hold soit immédiatement actif
    for (int i = 0; i < n_; ++i) q_(i) = Q_HOME[i];

    // Pose désirée = FK(home) pour que le CIC tienne home si une pose arrive tôt
    fk_->JntToCart(q_, T_des_);

    chain_ok_ = true;
    RCLCPP_INFO(get_logger(), "KDL initialise : %d joints.", n_);
  }

  // ── Joint states ───────────────────────────────────────────────────────────
  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    // Position réelle du rail — toujours à jour, pas de race condition
    auto rail_it = std::find(msg->name.begin(), msg->name.end(), RAIL_JOINT);
    if (rail_it != msg->name.end()) {
      size_t idx = std::distance(msg->name.begin(), rail_it);
      if (idx < msg->position.size()) rail_pos_ = msg->position[idx];
    }

    if (!chain_ok_) return;
    for (int i = 0; i < n_; ++i) {
      auto it = std::find(msg->name.begin(), msg->name.end(), ARM_JOINTS[i]);
      if (it == msg->name.end()) continue;
      size_t idx = std::distance(msg->name.begin(), it);
      if (idx < msg->position.size()) q_(i)  = msg->position[idx];
      if (idx < msg->velocity.size()) qd_(i) = msg->velocity[idx];
    }
  }

  // ── Pose cible ─────────────────────────────────────────────────────────────
  void on_target_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    // Utiliser la position rail lue depuis joint_states (toujours à jour)
    // Transformation world → fr3_link0 (translation seule, pas de rotation)
    KDL::Frame T_w_l0(KDL::Rotation::Identity(),
                      KDL::Vector(0.0, LINK0_Y0 + rail_pos_, LINK0_Z));

    const auto & p = msg->pose;
    KDL::Frame T_w_tcp(
        KDL::Rotation::Quaternion(
            p.orientation.x, p.orientation.y,
            p.orientation.z, p.orientation.w),
        KDL::Vector(p.position.x, p.position.y, p.position.z));

    T_des_ = T_w_l0.Inverse() * T_w_tcp;
    target_received_ = true;
    RCLCPP_INFO(get_logger(), "Pose cible recue (frame fr3_link0).");
  }

  // ── Boucle de contrôle 200 Hz ──────────────────────────────────────────────
  void control_loop()
  {
    if (!chain_ok_) return;

    // Compensation gravité (commune aux deux modes)
    KDL::Wrenches f_ext(chain_.getNrOfSegments(), KDL::Wrench::Zero());
    KDL::JntArray tau_grav(n_);
    dyn_->CartToJnt(q_, q0_, qdd_, f_ext, tau_grav);

    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.resize(n_);

    if (!target_received_) {
      // ── JIC hold : maintient la posture home ──────────────────────────────
      const double kj = get_parameter("kj").as_double();
      const double dj = get_parameter("dj").as_double();
      for (int i = 0; i < n_; ++i) {
        double tau = kj * (Q_HOME[i] - q_(i)) - dj * qd_(i) + tau_grav(i);
        cmd.data[i] = std::clamp(tau, -TAU_MAX, TAU_MAX);
      }
    } else {
      // ── CIC track : impédance cartésienne ─────────────────────────────────
      const double kp = get_parameter("kp").as_double();
      const double kr = get_parameter("kr").as_double();
      const double dp = get_parameter("dp").as_double();
      const double dr = get_parameter("dr").as_double();

      KDL::Frame T_cur;
      fk_->JntToCart(q_, T_cur);

      KDL::Jacobian J(n_);
      jac_->JntToJac(q_, J);

      // Erreur position
      KDL::Vector ep = T_des_.p - T_cur.p;

      // Erreur orientation (vecteur rotation, valide pour erreurs < π)
      KDL::Vector er = (T_des_.M * T_cur.M.Inverse()).GetRot();

      // Vitesse cartésienne Ẋ = J·q̇
      Eigen::Matrix<double, 6, 1> xdot = Eigen::Matrix<double, 6, 1>::Zero();
      for (int i = 0; i < n_; ++i)
        for (int r = 0; r < 6; ++r)
          xdot(r) += J(r, i) * qd_(i);

      // Wrench d'impédance
      Eigen::Matrix<double, 6, 1> f;
      f << kp * ep.x() - dp * xdot(0),
           kp * ep.y() - dp * xdot(1),
           kp * ep.z() - dp * xdot(2),
           kr * er.x() - dr * xdot(3),
           kr * er.y() - dr * xdot(4),
           kr * er.z() - dr * xdot(5);

      Eigen::VectorXd tau_d = J.data.transpose() * f;

      // ── Terme espace nul : N·τ_ns  maintient la posture home ─────────────
      // N = I - J†·J   avec  J† = J^T·(J·J^T + λI)^{-1}  (pseudo-inverse amortie)
      const double kns = get_parameter("kns").as_double();
      const double dns = get_parameter("dns").as_double();
      const double lambda = 0.01;

      Eigen::MatrixXd JJT = J.data * J.data.transpose();
      Eigen::MatrixXd J_pinv = J.data.transpose() *
          (JJT + lambda * Eigen::MatrixXd::Identity(6, 6)).inverse();
      Eigen::MatrixXd N = Eigen::MatrixXd::Identity(n_, n_) - J_pinv * J.data;

      Eigen::VectorXd tau_ns_raw(n_);
      for (int i = 0; i < n_; ++i)
        tau_ns_raw(i) = kns * (Q_HOME[i] - q_(i)) - dns * qd_(i);

      Eigen::VectorXd tau_ns = N * tau_ns_raw;

      for (int i = 0; i < n_; ++i) {
        double tau = tau_d(i) + tau_ns(i) + tau_grav(i);
        cmd.data[i] = std::clamp(tau, -TAU_MAX, TAU_MAX);
      }
    }

    tau_pub_->publish(cmd);
  }

  // ── Membres ────────────────────────────────────────────────────────────────
  bool   chain_ok_{false};
  bool   target_received_{false};
  int    n_{0};
  double rail_pos_{0.0};   // position rail lue depuis /joint_states

  KDL::Chain   chain_;
  KDL::Frame   T_des_;
  KDL::JntArray q_, qd_, q0_, qdd_;

  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainJntToJacSolver>        jac_;
  std::unique_ptr<KDL::ChainIdSolver_RNE>          dyn_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr           desc_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr    js_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr   tau_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CicCommander>());
  rclcpp::shutdown();
  return 0;
}
