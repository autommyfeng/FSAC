#!/usr/bin/env python3
"""Unified launch file: Gazebo Harmonic (GUI) + ros_gz_bridge + map_node + FSD autonomy + RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_share = get_package_share_directory('autofuture_sim')
    autonomy_share = get_package_share_directory('fsd_autonomy')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    v_max = LaunchConfiguration('v_max')
    sim_time_param = ParameterValue(use_sim_time, value_type=bool)

    rviz_config = os.path.join(autonomy_share, 'rviz', 'fsd_sim.rviz')

    # Include Gazebo Harmonic + ros_gz_bridge + map_node from autofuture_sim
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'sim_gazebo.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # Localization & global cone mapping
    localization_node = Node(
        package='fsd_autonomy',
        executable='localization_node',
        name='localization_node',
        output='screen',
        parameters=[{
            'use_sim_time': sim_time_param,
            'origin_lat': 23.1291,
            'origin_lon': 113.2644,
            'origin_alt': 0.0,
            'initial_yaw_rad': 0.0,
            'mag_calib_samples': 5,
            'cone_assoc_radius': 1.0,
        }],
    )

    # Delaunay + periodic cubic spline + curvature velocity profile planner
    planner_node = Node(
        package='fsd_autonomy',
        executable='planner_node',
        name='planner_node',
        output='screen',
        parameters=[{
            'use_sim_time': sim_time_param,
            'v_max': ParameterValue(v_max, value_type=float),
            'v_min': 2.2,
            'a_lat_max': 4.2,
            'a_acc_max': 2.2,
            'a_dec_max': 3.5,
            'local_horizon_m': 18.0,
        }],
    )

    # Adaptive Pure Pursuit + Stanley blend controller (delayed slightly so sensors settle)
    controller_node = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='fsd_autonomy',
                executable='controller_node',
                name='controller_node',
                output='screen',
                parameters=[{
                    'use_sim_time': sim_time_param,
                    'wheel_base': 1.60,
                    'max_steer_rad': 0.50,
                    'ld_base': 2.1,
                    'ld_gain': 0.35,
                    'ld_min': 2.1,
                    'ld_max': 5.0,
                    'stanley_gain': 0.25,
                }],
            )
        ],
    )

    # RViz2 marker visualizer
    visualizer_node = Node(
        package='fsd_autonomy',
        executable='visualizer_node',
        name='visualizer_node',
        output='screen',
        parameters=[{'use_sim_time': sim_time_param}],
    )

    # RViz2 GUI
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': sim_time_param}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('v_max', default_value='7.0'),
        sim_launch,
        localization_node,
        planner_node,
        controller_node,
        visualizer_node,
        rviz_node,
    ])
