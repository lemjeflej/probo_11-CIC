"""
cic_simulation.launch.py
========================
Stack Gazebo pour la variante CIC (Cartesian Impedance Control).

Argument :
  rail_y  — position initiale du rail en m (défaut 0.0, sortie de optimal_rail_finder)

Exemple :
  ros2 launch fr3_rail_bringup cic_simulation.launch.py rail_y:=0.85

Séquence :
  1. robot_state_publisher  (URDF avec rail_y injecté)
  2. Gazebo + world
  3. spawn robot             (après 3 s)
  4. joint_state_broadcaster
  5. cic_arm_controller + rail_controller + cic_commander + pose_gui
"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup_resource_path():
    dirs = [
        os.path.dirname(get_package_share_directory('franka_description')),
        os.path.dirname(get_package_share_directory('fr3_rail_description')),
    ]
    existing = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    os.environ['IGN_GAZEBO_RESOURCE_PATH'] = ':'.join(
        dirs + ([existing] if existing else []))


def _make_nodes(context, *args, **kwargs):
    """Résolution OpaqueFunction pour injecter rail_y dans le URDF."""
    _setup_resource_path()

    rail_y = context.perform_substitution(LaunchConfiguration('rail_y'))
    ry_f   = float(rail_y)

    desc_pkg    = get_package_share_directory('fr3_rail_description')
    bringup_pkg = get_package_share_directory('fr3_rail_bringup')

    xacro_file = os.path.join(
        desc_pkg, 'urdf', 'cic_urdf', 'fr3_rail_cic.urdf.xacro')
    robot_desc = {
        'robot_description': xacro.process_file(
            xacro_file, mappings={'robot_type': 'fr3', 'rail_y': rail_y}
        ).toxml()
    }

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_desc],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'),
            'launch', 'gz_sim.launch.py')]),
        launch_arguments={
            'gz_args': f'-r {os.path.join(bringup_pkg, "worlds", "medical.sdf")}'
        }.items(),
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', '/robot_description', '-name', 'fr3_rail', '-z', '0.0'],
        output='screen',
    )

    jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    cic_arm = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['cic_arm_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    rail_ctrl = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['rail_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    cic_commander = Node(
        package='fr3_rail_control',
        executable='cic_commander',
        name='cic_commander',
        output='screen',
        parameters=[{'rail_position': ry_f}],
    )

    pose_gui = Node(
        package='fr3_rail_control',
        executable='pose_gui',
        name='pose_gui',
        output='screen',
    )

    cic_mission = Node(
        package='fr3_rail_control',
        executable='cic_mission_coordinator',
        name='cic_mission_coordinator',
        output='screen',
    )

    after_spawn_jsb = RegisterEventHandler(OnProcessExit(
        target_action=spawn, on_exit=[jsb]))

    after_jsb_all = RegisterEventHandler(OnProcessExit(
        target_action=jsb,
        on_exit=[cic_arm, rail_ctrl, cic_commander, cic_mission, pose_gui]))

    return [
        rsp,
        gazebo,
        TimerAction(period=3.0, actions=[spawn]),
        after_spawn_jsb,
        after_jsb_all,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'rail_y', default_value='0.0',
            description='Position initiale du rail en m (0.0 – 1.7)'),
        OpaqueFunction(function=_make_nodes),
    ])
