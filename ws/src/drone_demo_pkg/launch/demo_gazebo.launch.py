#!/usr/bin/env python3
import os
import yaml
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    pkg_demo    = get_package_share_directory('drone_demo_pkg')
    pkg_bringup = get_package_share_directory('sjtu_drone_bringup')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # ── 使用 drone_demo_pkg 裡修改過的 URDF ──────────────────
    xacro_file = os.path.join(pkg_demo, 'urdf', 'sjtu_drone.urdf.xacro')

    # yaml 參數從原始 bringup 讀（namespace 等設定不動）
    yaml_file_path = os.path.join(pkg_bringup, 'config', 'drone.yaml')

    robot_description_config = xacro.process_file(
        xacro_file, mappings={"params_path": yaml_file_path}
    )
    robot_desc = robot_description_config.toxml()

    # sjtu_drone_description 只在 Docker 內，本地 Gazebo 無法解析 package:// URI
    # 把路徑替換成本地 mesh 絕對路徑
    mesh_dir = os.path.join(pkg_demo, 'meshes')
    robot_desc = robot_desc.replace(
        'package://sjtu_drone_description/models/sjtu_drone/',
        'file://' + mesh_dir + '/'
    )

    # 讀 namespace
    model_ns = "simple_drone"
    with open(yaml_file_path, 'r') as f:
        yaml_dict = yaml.load(f, Loader=yaml.FullLoader)
        model_ns = yaml_dict.get("namespace", "simple_drone")

    # ── World 檔 ─────────────────────────────────────────────
    world_file = os.path.join(pkg_demo, 'worlds', 'corridor.world')

    world = DeclareLaunchArgument(
        name='world',
        default_value=world_file,
        description='Full path to world file to load'
    )

    def launch_gzclient(context, *args, **kwargs):
        if context.launch_configurations.get('use_gui', 'true') == 'true':
            return [IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
                ),
                launch_arguments={'verbose': 'true'}.items()
            )]
        return []

    return LaunchDescription([
        world,
        DeclareLaunchArgument("use_gui", default_value="true",
                              choices=["true", "false"]),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            namespace=model_ns,
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "robot_description": robot_desc,
                "frame_prefix": model_ns + "/"
            }],
            arguments=[robot_desc]
        ),

        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            namespace=model_ns,
            output='screen',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
            ),
            launch_arguments={
                'world': world_file,
                'verbose': 'true',
                'extra_gazebo_args': 'verbose'
            }.items()
        ),

        OpaqueFunction(function=launch_gzclient),

        Node(
            package="sjtu_drone_bringup",
            executable="spawn_drone",
            arguments=[robot_desc, model_ns],
            output="screen"
        ),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["0", "0", "0", "0", "0", "0",
                       "world", f"{model_ns}/odom"],
            output="screen"
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='depth_optical_tf',
            arguments=[
                '0', '0', '0',
                '-1.5708', '0', '-1.5708',
                f'{model_ns}/depth_cam_link',
                f'{model_ns}/depth_cam_link_optical'
            ],
            output='screen',
        ),
    ])
