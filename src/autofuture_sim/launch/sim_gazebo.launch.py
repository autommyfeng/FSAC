#!/usr/bin/env python3
import os

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_share = get_package_share_directory('autofuture_sim')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # small_track：赛道
    world_file = os.path.join(sim_share, 'worlds', 'small_track_world.sdf')
    models_dir = os.path.join(sim_share, 'models')

    # 锥桶地图/锥桶/车辆模型。
    os.environ['GZ_SIM_RESOURCE_PATH'] = models_dir

    # 让 Gazebo 加载 autofuture_sim 安装的 ConeMapSystem 世界插件
    plugin_dir = os.path.join(get_package_prefix('autofuture_sim'), 'lib', 'autofuture_sim')
    plugin_paths = [
        path for path in os.environ.get(
            'GZ_SIM_SYSTEM_PLUGIN_PATH', '').split(':') if path
    ]
    if plugin_dir not in plugin_paths:
        plugin_paths.insert(0, plugin_dir)
    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = ':'.join(plugin_paths)

    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time_param = ParameterValue(use_sim_time, value_type=bool)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r ', world_file],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ros_gz_bridge：桥接 Gazebo 传感器、控制指令与仿真时钟。
    #   /navsat          GPS 经纬度（位置）
    #   /magnetometer    磁力计（航向）
    #   /controller/cmd  控制指令（速度 + 横摆角速度）
    #   /clock           仿真时钟
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/navsat@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
            '/magnetometer@sensor_msgs/msg/MagneticField[gz.msgs.Magnetometer',
            '/controller/cmd@geometry_msgs/msg/Twist]gz.msgs.Twist',
        ],
    )

    # 感知层
    map_node = Node(
        package='autofuture_sim',
        executable='map_node',
        name='map_node',
        output='screen',
        parameters=[{
            'entity_map_topic': '/world/small_track_world/cone_map',
            'use_sim_time': sim_time_param,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        gz_sim,
        bridge,
        map_node,
    ])
