#!/usr/bin/env python3
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_demo    = get_package_share_directory('drone_demo_pkg')
    pkg_bringup = get_package_share_directory('sjtu_drone_bringup')
    models_dir  = os.path.join(pkg_demo, 'models')

    # 讀 namespace
    yaml_file_path = os.path.join(pkg_bringup, 'config', 'drone.yaml')
    model_ns = "simple_drone"
    with open(yaml_file_path, 'r') as f:
        yaml_dict = yaml.load(f, Loader=yaml.FullLoader)
        model_ns = yaml_dict.get("namespace", "simple_drone")

    # GAZEBO_MODEL_PATH：讓 Gazebo 找得到 apriltag_pad
    existing = os.environ.get('GAZEBO_MODEL_PATH', '')
    gazebo_model_path = models_dir + ':' + existing if existing else models_dir

    rviz_path = os.path.join(pkg_demo, 'config', 'drone_debug.rviz')

    return LaunchDescription([
        # 設定 GAZEBO_MODEL_PATH
        SetEnvironmentVariable(name='GAZEBO_MODEL_PATH', value=gazebo_model_path),

        # 使用自訂 URDF 的 Gazebo launch
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_demo, 'launch', 'demo_gazebo.launch.py')
            ),
        ),

        # RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_path],
            output='screen',
        ),

        # teleop（鍵盤控制）
        Node(
            package="sjtu_drone_control",
            executable="teleop",
            namespace=model_ns,
            output="screen",
            prefix="xterm -e",
        ),
        
    ])
