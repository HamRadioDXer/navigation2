#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 声明启动参数
    trajectory_name_arg = DeclareLaunchArgument(
        'trajectory_name',
        default_value='my_trajectory',
        description='Name of the trajectory to record'
    )
    
    output_directory_arg = DeclareLaunchArgument(
        'output_directory',
        default_value='trajectories',
        description='Directory to save trajectory files'
    )
    
    recording_frequency_arg = DeclareLaunchArgument(
        'recording_frequency',
        default_value='10.0',
        description='GPS recording frequency in Hz'
    )
    
    wheel_base_arg = DeclareLaunchArgument(
        'wheel_base',
        default_value='2.7',
        description='Vehicle wheel base in meters'
    )
    
    max_steering_angle_arg = DeclareLaunchArgument(
        'max_steering_angle',
        default_value='0.6',
        description='Maximum steering angle in radians'
    )
    
    max_velocity_arg = DeclareLaunchArgument(
        'max_velocity',
        default_value='15.0',
        description='Maximum velocity in m/s'
    )
    
    min_gps_quality_arg = DeclareLaunchArgument(
        'min_gps_quality',
        default_value='1',
        description='Minimum GPS quality required for recording'
    )
    
    auto_start_recording_arg = DeclareLaunchArgument(
        'auto_start_recording',
        default_value='false',
        description='Auto start recording on node startup'
    )

    # GPS轨迹录制节点
    gps_recorder_node = Node(
        package='gps_trajectory_recorder',
        executable='gps_trajectory_recorder_node',
        name='gps_trajectory_recorder',
        output='screen',
        parameters=[{
            'trajectory_name': LaunchConfiguration('trajectory_name'),
            'output_directory': LaunchConfiguration('output_directory'),
            'recording_frequency': LaunchConfiguration('recording_frequency'),
            'wheel_base': LaunchConfiguration('wheel_base'),
            'max_steering_angle': LaunchConfiguration('max_steering_angle'),
            'max_velocity': LaunchConfiguration('max_velocity'),
            'min_gps_quality': LaunchConfiguration('min_gps_quality'),
            'auto_start_recording': LaunchConfiguration('auto_start_recording'),
        }],
        remappings=[
            ('/gps/fix', '/gps/fix'),
            ('/cmd_vel', '/cmd_vel'),
            ('/odom', '/odom'),
            ('/steering_angle', '/steering_angle'),
        ]
    )

    return LaunchDescription([
        trajectory_name_arg,
        output_directory_arg,
        recording_frequency_arg,
        wheel_base_arg,
        max_steering_angle_arg,
        max_velocity_arg,
        min_gps_quality_arg,
        auto_start_recording_arg,
        
        LogInfo(msg=['Starting GPS Trajectory Recorder with trajectory name: ', 
                    LaunchConfiguration('trajectory_name')]),
        
        gps_recorder_node,
    ])