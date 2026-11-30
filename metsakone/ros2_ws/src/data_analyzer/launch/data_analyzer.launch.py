"""
Starts the data_analyzer nodes together.

  tree_counter_node  forest density from LiDAR: RViz markers on /forest_density/markers
                     and the numbers on /forest_density/*
  g1_hud_node        nearest corridor on the left and right, and the tree counter's stems/ha
                     and basal area, on the Even Realities G1 glasses

Examples
  ros2 launch data_analyzer data_analyzer.launch.py
  ros2 launch data_analyzer data_analyzer.launch.py apply_beam_correction:=true   # real Ouster
  ros2 launch data_analyzer data_analyzer.launch.py hud_dry_run:=true  # HUD values in the log
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_topic', default_value='/ouster/points',
            description='PointCloud2 the tree counter reads (Ouster driver, and the simulator)'),
        DeclareLaunchArgument(
            'apply_beam_correction', default_value='false',
            description='Ouster beam width correction of stem diameters: '
                        'true on the real sensor, false in CARLA'),
        DeclareLaunchArgument(
            'hud_dry_run', default_value='false',
            description='true: log the HUD values instead of connecting to the glasses'),

        Node(
            package='data_analyzer',
            executable='tree_counter_node',
            name='tree_counter_node',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'lidar_topic': LaunchConfiguration('lidar_topic'),
                'apply_beam_correction': LaunchConfiguration('apply_beam_correction'),
            }],
        ),

        Node(
            package='data_analyzer',
            executable='g1_hud_node',
            name='g1_hud_node',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'dry_run': LaunchConfiguration('hud_dry_run'),
            }],
        ),
    ])
