#!/usr/bin/env python3
"""Unified launch file: Gazebo Harmonic (AT128P BetterLiDAR) + Pillar-CenterPoint Perception + FSD Autonomy + RViz2.

Supports two perception modes via `perception_mode`:
  - `lidar` (default, Nightmare Mode): Disables simulated `map_node`; runs GPU Pillar-CenterPoint
    directly on `/lidar/points` to detect & classify blue/yellow cones, drive SLAM, and visualize
    live 3D detections + AT128P point cloud in RViz2.
  - `sim`   (classic baseline): Uses `autofuture_sim/map_node` simulated perception.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_share = get_package_share_directory('autofuture_sim')
    autonomy_share = get_package_share_directory('fsd_autonomy')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    v_max = LaunchConfiguration('v_max')
    perception_mode = LaunchConfiguration('perception_mode')

    sim_time_param = ParameterValue(use_sim_time, value_type=bool)
    is_lidar_mode = PythonExpression(["'", perception_mode, "' == 'lidar'"])
    is_sim_mode = PythonExpression(["'", perception_mode, "' != 'lidar'"])

    rviz_config = os.path.join(autonomy_share, 'rviz', 'fsd_sim.rviz')

    # 1. Gazebo Harmonic + ros_gz_bridge (+ optional map_node when perception_mode:=sim)
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'sim_gazebo.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_sim_map': is_sim_mode,
        }.items(),
    )

    # 2. Static TF: base_link -> lidar_link (AT128P mounted at x=+0.65m, z=+0.55m above ground)
    # Note: map->base_link TF sits at z=0 (ground), so lidar_link is at z=+0.55m in base_link frame
    lidar_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_lidar_tf',
        arguments=[
            '--x', '0.65', '--y', '0.0', '--z', '0.55',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'lidar_link',
        ],
        parameters=[{'use_sim_time': sim_time_param}],
    )

    # 3. Deep-learning LiDAR 3D Cone Perception Node (Pillar-CenterPoint on GPU, replaces map_node)
    lidar_perception_node = Node(
        package='fsd_autonomy',
        executable='lidar_perception_node',
        name='lidar_perception_node',
        output='screen',
        condition=IfCondition(is_lidar_mode),
        parameters=[{
            'use_sim_time': sim_time_param,
            'lidar_topic': '/lidar/points',
            'score_thresh': 0.38,
            'slam_score_thresh': 0.45,
            'slam_max_range': 22.0,
            'viz_max_range': 36.0,
            'lidar_offset_x': 0.65,
            'lidar_offset_y': 0.0,
            'ground_z_cut': 0.025,
            'publish_to_map_cones': True,
        }],
    )

    # 4. Localization & Global Cone SLAM (motion-compensated projection + color voting)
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
            'min_cone_obs': ParameterValue(
                PythonExpression(["2 if '", perception_mode, "' == 'lidar' else 1"]),
                value_type=int,
            ),
        }],
    )

    # 5. Delaunay + Lap-1 Online Exploration -> Lap-2+ Closed-Loop Periodic Spline Planner
    planner_node = Node(
        package='fsd_autonomy',
        executable='planner_node',
        name='planner_node',
        output='screen',
        parameters=[{
            'use_sim_time': sim_time_param,
            'v_max': ParameterValue(v_max, value_type=float),
            'v_explore': 4.3,
            'v_min': 2.2,
            'a_lat_max': 4.2,
            'a_acc_max': 2.2,
            'a_dec_max': 3.5,
            'local_horizon_m': 18.0,
        }],
    )

    # 6. Adaptive Pure Pursuit + Stanley Controller
    controller_node = TimerAction(
        period=2.5,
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

    # 7. RViz2 Marker Visualizer + GUI
    visualizer_node = Node(
        package='fsd_autonomy',
        executable='visualizer_node',
        name='visualizer_node',
        output='screen',
        parameters=[{'use_sim_time': sim_time_param}],
    )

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
        DeclareLaunchArgument('perception_mode', default_value='lidar'),
        sim_launch,
        lidar_tf_node,
        lidar_perception_node,
        localization_node,
        planner_node,
        controller_node,
        visualizer_node,
        rviz_node,
    ])
