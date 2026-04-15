# projet-fr3-porte-sonde
## Intégration Franka FR3 sur rail mobile — ROS 2 Humble + Gazebo Sim

---

## Contexte

Ce workspace fait suite au projet **PercuCob** : plateforme d'assistance robotique aux gestes de ponction percutanée guidés par ultrasons.

Le robot porte-sonde est un **système à 8 DDL** :
- **1 axe prismatique** — rail linéaire motorisé (~1,7 m de course)
- **7 axes rotatifs** — bras collaboratif Franka FR3

Un workspace précédent (`probo-11`) a accompli les étapes 1 et 2 du projet (carte de manipulabilité, stratégie de placement optimal). Ce workspace résout le verrou technique qui bloquait l'étape 3 : **la commande coordonnée des 8 DDL sous `ros2_control` dans Gazebo**.

---

## Le verrou technique

### Cause racine identifiée dans probo-11

Le plugin Gazebo fourni par Franka — `franka_ign_ros2_control/IgnitionSystem` — **code en dur exactement 7 joints** dans sa chaîne KDL pour le calcul de la gravité. Dès qu'un joint prismatique (le rail) est ajouté à la chaîne cinématique URDF, le plugin lance une exception et tous les controllers restent inactifs.

```
[ERROR] [controller_manager]: ...JntToGravity failed — chain has 8 joints, expected 7
```

Ce n'est pas un bug de configuration : c'est une limitation architecturale du plugin Franka pour Ignition Fortress.

### Ce qui a été tenté (et pourquoi ça ne marche pas)

| Tentative | Résultat |
|-----------|----------|
| Joint prismatique dans la chaîne URDF | Plugin Franka crash (7 joints hardcodés) |
| Robot mobile via `set_pose` Ignition (100 Hz, C++) | Vibrations ±2 cm : conflit entre `ros2_control` (1000 Hz position) et téléportation de base |
| Lien racine `robot_base` (modèle non-statique) | Robot tombe sous la gravité entre les appels `set_pose` |
| Tags `<kinematic>` / `<gravity>` dans URDF | Non honorés par le convertisseur URDF→SDF d'Ignition Fortress |
| Plugin Gazebo natif dédié | Hors scope (implémentation d'un System plugin complet) |

La solution adoptée dans `probo-11` — curseur visuel + IK recalculée pour la bonne position rail — est **algorithmiquement correcte** mais ne constitue pas une vraie commande `ros2_control` du rail.

---

## La solution

Remplacer le plugin Franka par le plugin générique `gz_ros2_control/GazeboSimSystem`, qui n'impose aucune contrainte sur le nombre de joints, et restructurer le URDF pour que le rail soit le **parent cinématique** du bras.

```
                     [URDF — arbre cinématique]

  world (fixe)
    └── rail_base (fixe)
          └── rail_carriage ──[joint prismatique : rail_joint]
                └── fr3_link0
                      └── fr3_joint1 … fr3_joint7
                            └── sonde_base → sonde_tcp
```

Le bloc `<ros2_control>` déclare les **8 joints** dans un seul système hardware `gz_ros2_control/GazeboSimSystem`. Deux controllers indépendants (Stratégie 1) gèrent chacun leur sous-ensemble :

- `arm_controller` — `JointTrajectoryController` sur `fr3_joint1…7`
- `rail_controller` — `JointTrajectoryController` sur `rail_joint`

Plus aucun appel Ignition Transport, plus aucune téléportation, plus aucune vibration.

---

## Architecture du workspace

```
projet-fr3-porte-sonde/
├── franka.repos                      # dépendances (franka_ros2, humble)
└── src/
    ├── fr3_rail_description/         # URDF + meshes
    │   ├── urdf/fr3_rail.urdf.xacro  # ★ arbre complet rail → FR3 → sonde
    │   └── meshes/                   # sonde.dae / sonde.stl
    │
    ├── fr3_rail_bringup/             # launch + configuration
    │   ├── launch/simulation.launch.py
    │   ├── config/ros2_controllers.yaml   # 8 DDL via gz_ros2_control
    │   └── worlds/medical.sdf
    │
    ├── fr3_rail_control/             # nœuds de commande
    │   ├── src/cartesian_commander.cpp    # IK KDL → arm_controller
    │   └── scripts/
    │       ├── mission_coordinator.py     # carte → rail → bras
    │       └── pose_gui.py
    │
    └── fr3_rail_carte/               # cartes de capacité (portées de probo-11)
        ├── scripts/
        │   ├── capacity_map_creator.py
        │   └── optimal_rail_finder.py
        └── results/voxels_Z_*.pkl         # 7 strates pré-calculées
```

---

## Dépendances

- ROS 2 Humble
- Gazebo Sim (Ignition Fortress)
- `gz_ros2_control` (ros-controls)
- `franka_ros2` (via `franka.repos`)
- `orocos_kdl`, `kdl_parser`

```bash
# Cloner les dépendances
vcs import src < franka.repos

# Build
colcon build --symlink-install

# Lancement simulation
source install/setup.bash
ros2 launch fr3_rail_bringup simulation.launch.py
```

---

## Différences clés avec probo-11

| | probo-11 | projet-fr3-porte-sonde |
|---|---|---|
| Plugin Gazebo | `franka_ign_ros2_control/IgnitionSystem` | `gz_ros2_control/GazeboSimSystem` |
| Rail dans ros2_control | Non (Ignition Transport hack) | Oui (JointTrajectoryController) |
| Structure URDF | Bras fixé au monde, rail visuel séparé | Rail → FR3 dans un seul arbre |
| Vibrations en simulation | Oui (conflit set_pose / ros2_control) | Non |
| Commande coordonnée 8 DDL | Workaround séquentiel | Propre, extensible |
