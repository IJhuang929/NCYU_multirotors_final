"""
demo_full.launch.py — 全自動 Drone Demo 一鍵啟動

啟動順序：
  1. Gazebo + URDF（透過 demo_gazebo.launch.py）
  2. AprilTag 偵測節點（透過 apriltag.launch.py）        t=5s
  3. rrt_planner_node + cbf_safety_monitor               t=6s
  4. mission_control + apriltag_landing                  t=8s
  5. /mission/start true（auto_start）                   t=10s

使用方式：
  ros2 launch drone_demo_pkg demo_full.launch.py

  # 手動觸發
  ros2 launch drone_demo_pkg demo_full.launch.py auto_start:=false
  ros2 topic pub /mission/start std_msgs/Bool "data: true" --once
"""

import os
import launch
import launch_ros.actions
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():

    pkg = FindPackageShare('drone_demo_pkg')

    # ── Launch 參數 ─────────────────────────────────────────────────────────
    auto_start_arg = DeclareLaunchArgument(
        'auto_start',
        default_value='true',
        description='起飛後自動開始任務（true/false）'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='啟動 RViz debug 視窗（true/false）'
    )

    auto_start = LaunchConfiguration('auto_start')
    use_rviz   = LaunchConfiguration('rviz')

    # ── 1. Gazebo + URDF ────────────────────────────────────────────────────
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([pkg, 'launch', 'demo_gazebo.launch.py'])
        ])
    )

    # ── 2. AprilTag 偵測（t=12s，等 Gazebo 完整載入）───────────────────────
    apriltag_launch = TimerAction(
        period=12.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([pkg, 'launch', 'apriltag.launch.py'])
                ])
            )
        ]
    )

    # ── 3. RRT Planner（t=14s）────────────────────────────────────────────
    rrt_planner_node = TimerAction(
        period=14.0,
        actions=[
            Node(
                package='drone_demo_pkg',
                executable='rrt_planner_node',
                name='rrt_planner',
                output='screen',
                emulate_tty=True,
            )
        ]
    )

    # ── 4. CBF Safety Monitor（t=14s）─────────────────────────────────────
    cbf_monitor_node = TimerAction(
        period=14.0,
        actions=[
            Node(
                package='drone_demo_pkg',
                executable='cbf_safety_monitor',
                name='cbf_safety_monitor',
                output='screen',
                emulate_tty=True,
            )
        ]
    )

    # ── 5. Mission Control（t=16s）────────────────────────────────────────
    mission_control_node = TimerAction(
        period=16.0,
        actions=[
            Node(
                package='drone_demo_pkg',
                executable='mission_control',
                name='mission_control',
                output='screen',
                emulate_tty=True,
            )
        ]
    )

    # ── 6. AprilTag Landing（t=16s）───────────────────────────────────────
    landing_node = TimerAction(
        period=16.0,
        actions=[
            Node(
                package='drone_demo_pkg',
                executable='apriltag_landing',
                name='apriltag_landing',
                output='screen',
                emulate_tty=True,
            )
        ]
    )

    # ── 7. 自動發布 /mission/start（t=25s，僅 auto_start:=true）─────────────
    def _maybe_auto_start(context, *args, **kwargs):
        if LaunchConfiguration('auto_start').perform(context).lower() != 'true':
            return []
        return [TimerAction(
            period=25.0,
            actions=[ExecuteProcess(
                cmd=['bash', '-c',
                     'ros2 topic pub /mission/start std_msgs/Bool "data: true" --once'],
                output='screen',
            )]
        )]

    auto_start_action = OpaqueFunction(function=_maybe_auto_start)

    # ── 8. RViz（可選）────────────────────────────────────────────────────
    rviz_node = TimerAction(
        period=6.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', PathJoinSubstitution([pkg, 'config', 'drone_debug.rviz'])],
                condition=IfCondition(use_rviz),
            )
        ]
    )

    return LaunchDescription([
        auto_start_arg,
        rviz_arg,
        gazebo_launch,
        apriltag_launch,
        rrt_planner_node,
        cbf_monitor_node,
        mission_control_node,
        landing_node,
        auto_start_action,
        rviz_node,
    ])
