#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 声明启动参数
    trajectory_file_arg = DeclareLaunchArgument(
        'trajectory_file',
        default_value='',
        description='Specific trajectory file to load (empty for auto-load latest)'
    )
    
    trajectory_directory_arg = DeclareLaunchArgument(
        'trajectory_directory',
        default_value='trajectories',
        description='Directory containing trajectory files'
    )
    
    publish_frequency_arg = DeclareLaunchArgument(
        'publish_frequency',
        default_value='10.0',
        description='Target publishing frequency in Hz'
    )
    
    lookahead_distance_arg = DeclareLaunchArgument(
        'lookahead_distance',
        default_value='2.0',
        description='Lookahead distance for trajectory following in meters'
    )
    
    goal_tolerance_arg = DeclareLaunchArgument(
        'goal_tolerance',
        default_value='0.5',
        description='Goal tolerance in meters'
    )
    
    auto_load_latest_arg = DeclareLaunchArgument(
        'auto_load_latest',
        default_value='true',
        description='Auto load the latest trajectory file on startup'
    )
    
    loop_trajectory_arg = DeclareLaunchArgument(
        'loop_trajectory',
        default_value='false',
        description='Loop the trajectory when reaching the end'
    )
    
    reverse_trajectory_arg = DeclareLaunchArgument(
        'reverse_trajectory',
        default_value='false',
        description='Reverse the trajectory direction'
    )

    # GPS轨迹读取节点
    gps_reader_node = Node(
        package='gps_trajectory_recorder',
        executable='gps_trajectory_reader_node',
        name='gps_trajectory_reader',
        output='screen',
        parameters=[{
            'trajectory_file': LaunchConfiguration('trajectory_file'),
            'trajectory_directory': LaunchConfiguration('trajectory_directory'),
            'publish_frequency': LaunchConfiguration('publish_frequency'),
            'lookahead_distance': LaunchConfiguration('lookahead_distance'),
            'goal_tolerance': LaunchConfiguration('goal_tolerance'),
            'auto_load_latest': LaunchConfiguration('auto_load_latest'),
            'loop_trajectory': LaunchConfiguration('loop_trajectory'),
            'reverse_trajectory': LaunchConfiguration('reverse_trajectory'),
        }],
        remappings=[
            ('/current_pose', '/current_pose'),
            ('/target_pose', '/target_pose'),
            ('/target_velocity', '/target_velocity'),
        ]
    )

    return LaunchDescription([
        trajectory_file_arg,
        trajectory_directory_arg,
        publish_frequency_arg,
        lookahead_distance_arg,
        goal_tolerance_arg,
        auto_load_latest_arg,
        loop_trajectory_arg,
        reverse_trajectory_arg,
        
        LogInfo(msg=['Starting GPS Trajectory Reader']),
        
        gps_reader_node,
    ])