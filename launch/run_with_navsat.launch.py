import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('lio_sam')

    parameter_file = LaunchConfiguration('params_file')
    navsat_params_file = LaunchConfiguration('navsat_params_file')
    imu_topic = LaunchConfiguration('imu_topic')
    gps_fix_topic = LaunchConfiguration('gps_fix_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    gps_odom_topic = LaunchConfiguration('gps_odom_topic')

    xacro_path = os.path.join(share_dir, 'config', 'robot.urdf.xacro')
    rviz_config_file = os.path.join(share_dir, 'config', 'rviz2.rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(share_dir, 'config', 'params.yaml'),
            description='ROS 2 parameters file for LIO-SAM.'),
        DeclareLaunchArgument(
            'navsat_params_file',
            default_value=os.path.join(share_dir, 'config', 'navsat_lio_sam.yaml'),
            description='ROS 2 parameters file for robot_localization navsat_transform_node.'),
        DeclareLaunchArgument(
            'imu_topic',
            default_value='/imu_correct',
            description='IMU topic used by navsat_transform_node. Match params.yaml imuTopic.'),
        DeclareLaunchArgument(
            'gps_fix_topic',
            default_value='/gps/fix',
            description='Input sensor_msgs/NavSatFix topic.'),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='odometry/imu',
            description='LIO-SAM fused IMU odometry topic used by navsat_transform_node.'),
        DeclareLaunchArgument(
            'gps_odom_topic',
            default_value='odometry/gpsz',
            description='Output nav_msgs/Odometry topic consumed by LIO-SAM GPS factor.'),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments='0.0 0.0 0.0 0.0 0.0 0.0 map odom'.split(' '),
            parameters=[parameter_file],
            output='screen'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': Command(['xacro', ' ', xacro_path])
            }]),
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform_node',
            output='screen',
            parameters=[navsat_params_file],
            remappings=[
                ('imu', imu_topic),
                ('gps/fix', gps_fix_topic),
                ('odometry/filtered', odom_topic),
                ('odometry/gps', gps_odom_topic),
            ]),
        Node(
            package='lio_sam',
            executable='lio_sam_imuPreintegration',
            name='lio_sam_imuPreintegration',
            parameters=[parameter_file],
            output='screen'),
        Node(
            package='lio_sam',
            executable='lio_sam_imageProjection',
            name='lio_sam_imageProjection',
            parameters=[parameter_file],
            output='screen'),
        Node(
            package='lio_sam',
            executable='lio_sam_featureExtraction',
            name='lio_sam_featureExtraction',
            parameters=[parameter_file],
            output='screen'),
        Node(
            package='lio_sam',
            executable='lio_sam_mapOptimization',
            name='lio_sam_mapOptimization',
            parameters=[parameter_file],
            output='screen'),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file],
            output='screen'),
    ])
