"""
simulation.launch.py
====================
Séquence de démarrage :
  1. robot_state_publisher  (URDF → /robot_description)
  2. Ignition Gazebo         (monde medical.sdf)
  3. spawn_robot             (crée le modèle depuis /robot_description)
  4. joint_state_broadcaster (activé après le spawn)
  5. arm_controller          (activé après joint_state_broadcaster)
  6. rail_controller         (activé après joint_state_broadcaster)

Le plugin ign_ros2_control instancie le controller_manager à l'intérieur
de Gazebo → les 8 joints (rail + FR3) sont exposés via ros2_control.
"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ── Packages ────────────────────────────────────────────────────────────
    desc_pkg    = get_package_share_directory('fr3_rail_description')
    bringup_pkg = get_package_share_directory('fr3_rail_bringup')

    # ── Chemins des meshes pour Ignition Gazebo ──────────────────────────────
    # Gazebo convertit package://pkg/... → model://pkg/... lors du spawn.
    # Il faut que IGN_GAZEBO_RESOURCE_PATH contienne le répertoire parent
    # de chaque package, i.e. install/<pkg>/share/ (qui contient <pkg>/).
    _resource_dirs = [
        os.path.dirname(get_package_share_directory('franka_description')),
        os.path.dirname(get_package_share_directory('fr3_rail_description')),
    ]
    _existing = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    os.environ['IGN_GAZEBO_RESOURCE_PATH'] = ':'.join(
        _resource_dirs + ([_existing] if _existing else [])
    )

    # ── Arguments ───────────────────────────────────────────────────────────
    robot_type_arg = DeclareLaunchArgument(
        'robot_type', default_value='fr3',
        description='Type de robot Franka : fr3, fp3, fer'
    )

    # ── URDF (xacro → XML) ──────────────────────────────────────────────────
    xacro_file = os.path.join(desc_pkg, 'urdf', 'fr3_rail.urdf.xacro')
    robot_description_xml = xacro.process_file(
        xacro_file,
        mappings={'robot_type': 'fr3'}
    ).toxml()

    robot_description = {'robot_description': robot_description_xml}

    # ── 1. robot_state_publisher ─────────────────────────────────────────────
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    # ── 2. Gazebo ────────────────────────────────────────────────────────────
    world_file = os.path.join(bringup_pkg, 'worlds', 'medical.sdf')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch', 'gz_sim.launch.py'
            )
        ]),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    # ── 3. Spawn robot ───────────────────────────────────────────────────────
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description',
            '-name',  'fr3_rail',
            '-z',     '0.0',
        ],
        output='screen',
    )

    # ── 4. joint_state_broadcaster (après spawn) ─────────────────────────────
    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    # ── 5 & 6. Controllers (après joint_state_broadcaster) ───────────────────
    arm_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    rail_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['rail_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    # ── Séquençage par événements ────────────────────────────────────────────
    # spawn dépend implicitement de Gazebo (le model server doit être prêt).
    # On attend le spawn avant de démarrer les controllers.
    after_spawn_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn,
            on_exit=[jsb_spawner],
        )
    )

    after_jsb_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=jsb_spawner,
            on_exit=[arm_spawner, rail_spawner],
        )
    )

    return LaunchDescription([
        robot_type_arg,
        rsp,
        gazebo,
        # Petit délai pour laisser Gazebo démarrer avant le spawn
        TimerAction(period=3.0, actions=[spawn]),
        after_spawn_jsb,
        after_jsb_controllers,
    ])
