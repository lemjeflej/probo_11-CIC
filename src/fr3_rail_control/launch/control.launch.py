"""
control.launch.py
=================
Lance le stack de contrôle cartésien PercuCob :
  1. cartesian_commander  — service IK (KDL/LMA), /cartesian_commander/ik_solve
  2. mission_coordinator  — orchestrateur rail + bras
  3. pose_gui             — interface Qt5 pour poses manuelles

Prérequis : simulation.launch.py doit tourner (robot_state_publisher + controllers).
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    cartesian_commander = Node(
        package='fr3_rail_control',
        executable='cartesian_commander',
        name='cartesian_commander',
        output='screen',
    )

    mission_coordinator = Node(
        package='fr3_rail_control',
        executable='mission_coordinator',
        name='mission_coordinator',
        output='screen',
    )

    pose_gui = Node(
        package='fr3_rail_control',
        executable='pose_gui',
        name='pose_gui',
        output='screen',
    )

    return LaunchDescription([
        cartesian_commander,
        mission_coordinator,
        pose_gui,
    ])
