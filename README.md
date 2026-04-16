# projet-fr3-porte-sonde
### Robot porte-sonde 8-DDL — Franka FR3 sur rail · ROS 2 Humble · Gazebo Fortress

---

## Ce que fait ce repo

Simulation et commande d'un système robotique médical à **8 DDL** :
- **1 rail prismatique** (1,7 m de course) qui positionne le robot face au patient
- **7 joints rotatifs** Franka FR3 qui porte la sonde échographique

Objectif : placer automatiquement la sonde sur une cible (surface corporelle) en maximisant la manipulabilité du bras, via une stratégie de placement optimal du rail.

---

## Architecture de commande

```
GUI (pose_gui)
    │  /fr3_rail/mission_request  (PoseStamped)
    ▼
cic_mission_coordinator
    ├── Charge la carte de capacité (fr3_rail_carte)
    ├── Calcule la position rail optimale (max manipulabilité)
    ├── Commande le rail  →  /rail_controller/follow_joint_trajectory
    └── Publie la pose cible  →  /fr3_rail/target_pose
                                        │
                                        ▼
                               cic_commander  (200 Hz)
                                   ├── JIC hold  (pas de cible)
                                   └── CIC track (cible reçue)
                                       τ = J^T [Kp·ep + Kr·er] + τ_grav + N·τ_ns
```

**CIC** = Cartesian Impedance Control : le bras se comporte comme un ressort 6D dans l'espace cartésien, avec compensation de gravité (RNE KDL) et contrôle de l'espace nul pour maintenir la posture home.

---

## Packages

| Package | Rôle |
|---|---|
| `fr3_rail_description` | URDF xacro — rail → FR3 → sonde (8 DDL dans un seul arbre) |
| `fr3_rail_bringup` | Launch, controllers YAML, monde Gazebo (patient + sphères) |
| `fr3_rail_control` | `cic_commander` (C++), `cic_mission_coordinator` (Python), `pose_gui` (Qt5) |
| `fr3_rail_carte` | Carte de manipulabilité/accessibilité par voxels, `optimal_rail_finder` |

---

## Lancement

```bash
# Build
colcon build --packages-select fr3_rail_description fr3_rail_bringup fr3_rail_control fr3_rail_carte
source install/setup.bash

# Simulation complète
ros2 launch fr3_rail_bringup cic_simulation.launch.py

# Avec position rail initiale non nulle
ros2 launch fr3_rail_bringup cic_simulation.launch.py rail_y:=0.85
```

---

## GUI

La fenêtre `pose_gui` permet :
- **Visualiser** la pose TCP courante (TF2 world→sonde_tcp, 10 Hz)
- **Envoyer** une pose cible XYZ + RPY → déclenche rail optimal + CIC
- **Sphère 1 / 2 / 3** → envoie directement le TCP vers l'une des 3 cibles sur le patient

Toute commande passe par le `cic_mission_coordinator` : le rail se déplace en premier, puis le bras.

---

## Dépendances

```
ROS 2 Humble · Gazebo Fortress · gz_ros2_control
franka_ros2 (franka.repos) · orocos_kdl · kdl_parser · Eigen3 · PyQt5
```

```bash
vcs import src < franka.repos
```
