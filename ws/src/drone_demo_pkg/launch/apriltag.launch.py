#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='apriltag_ros',
            executable='apriltag_node',
            name='apriltag_node',
            namespace='apriltag',
            remappings=[
                ('image_rect', '/simple_drone/bottom/image_raw'),
                ('camera_info', '/simple_drone/bottom/camera_info'),
            ],
            parameters=[{
                'image_transport': 'raw',
                'family': '36h11',
                'size': 0.8,
                'max_hamming': 0,
                'detector.threads': 1,
                'detector.decimate': 1.0,
                'detector.blur': 0.0,
                'detector.refine': True,
                'detector.sharpening': 0.8,
                'detector.debug': False,
                'pose_estimation_method': 'pnp',
                'tag.ids': [0, 1],
                'tag.frames': ['tag_0', 'tag_1'],
                'tag.sizes': [0.8, 0.15],
            }],
        ),
    ])
