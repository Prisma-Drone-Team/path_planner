#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get package directory
    pkg_path = FindPackageShare(package='path_planner').find('path_planner')
    
    # Declare launch arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('path_planner'),
            'config',
            'path_planner_params.yaml'
        ]),
        description='Path to the config file'
    )
    
    verbose_arg = DeclareLaunchArgument(
        'verbose',
        default_value='false',
        description='Enable verbose planning output'
    )
    
    planning_timeout_arg = DeclareLaunchArgument(
        'planning_timeout',
        default_value='5.0',
        description='Maximum planning time in seconds'
    )
    
    robot_radius_arg = DeclareLaunchArgument(
        'robot_radius',
        default_value='0.3',
        description='Robot radius for collision checking'
    )

    # Path planner node
    path_planner_node = Node(
        package='path_planner',
        executable='path_planner_node',
        name='path_planner_node',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'verbose_planning': LaunchConfiguration('verbose'),
                'planning_timeout': LaunchConfiguration('planning_timeout'),
                'robot_radius': LaunchConfiguration('robot_radius'),
                'use_sim_time': True,
            }
        ],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        config_file_arg,
        verbose_arg,
        planning_timeout_arg,
        robot_radius_arg,
        path_planner_node
    ])
