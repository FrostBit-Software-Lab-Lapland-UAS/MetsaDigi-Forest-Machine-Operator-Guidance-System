import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
import xacro

def generate_launch_description():
    # Use sim time true if using a simulator (Gazebo)
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # Process the URDF file robot.urdf.xacro 
    xacro_file = os.path.join('ros2_ws/src/robot', 'urdf','metsakone.urdf.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    
    # Create a robot_state_publisher node
    params = {'robot_description': robot_description_config.toxml(), 'use_sim_time': use_sim_time}

    return LaunchDescription([
        # Node(
        #     package='robot',
        #     executable='robot_debug.py',
        #     name='robot_debug',
        #     output='screen'
        # ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use sim time true if using a simulator (Gazebo)'
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[params]
        ),
        # Node(
        #     package='robot_localization',
        #     executable='navsat_transform_node',
        #     name='navsat_transform_node',
        #     output='screen',
        #     parameters=['ros2_ws/src/robot/config/gnss_robot_localization.yaml'],
        #     remappings=[
        #         ('/imu/data', '/imu'),
        #         ('/imu/nav_sat_fix', '/gps/fix'),
        #         ('/imu/odometry', '/odometry/filtered'),
        #     ]
        # ),

        Node(
            package='robot',
            executable='gps_map_odom_tf_node',
            name='gps_map_odom_tf_node',
            output='screen',
            parameters=[{
                'datum_lat': 66.480397,
                'datum_lon': 25.720337,
                'datum_alt': 0.0,
                'map_frame': 'map',
                'odom_frame': 'odom',
                'base_link_frame': 'base_footprint',
                'fix_topic': '/imu/nav_sat_fix',
            }]
        ),

        # GNSS fix re-framed to aerial_map_link for RViz's AerialMap display,
        # so the map lies just below the ground instead of at the IMU's 3.9 m.
        Node(
            package='robot',
            executable='aerial_map_fix_relay.py',
            name='aerial_map_fix_relay',
            output='screen',
        ),

        Node(
            package='ntrip_client',
            executable='ntrip_ros.py',
            name='ntrip_client',
            output='screen',
            parameters=[{
                'host':'opencaster.nls.fi',
                'port':2101,
                'mountpoint':'VRS-FKP',
                'authenticate': True,
                'username':'',
                'password':'',
                'rtcm_message_package':'rtcm_msgs',
                'ssl': False,
            }],
            remappings=[
                ('/rtcm', '/ntrip_client/rtcm'),
                ('/nmea', '/ntrip_client/nmea'),
                ('/fix', '/imu/nav_sat_fix'),
            ]
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=['ros2_ws/src/robot/config/robot_localization.yaml'],
        ),
        # Node(
        #     package='robot',
        #     executable='wheel_odom_publisher.py',
        #     name='wheel_odom_publisher',
        #     output='screen'
        # ),
        # Node(
        #     package='robot',
        #     executable='imu_bias_correction_node',
        #     name='imu_bias_correction_node',
        #     output='screen'
        # ),
    ])
