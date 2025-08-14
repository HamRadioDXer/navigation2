#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition

def generate_launch_description():
    # 声明启动参数
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='record',
        description='Operation mode: record, replay, or both'
    )
    
    trajectory_name_arg = DeclareLaunchArgument(
        'trajectory_name',
        default_value='ackermann_trajectory',
        description='Name of the trajectory'
    )
    
    wheel_base_arg = DeclareLaunchArgument(
        'wheel_base',
        default_value='2.7',
        description='Vehicle wheel base in meters'
    )
    
    # 录制模式参数
    recording_frequency_arg = DeclareLaunchArgument(
        'recording_frequency',
        default_value='10.0',
        description='GPS recording frequency in Hz'
    )
    
    auto_start_recording_arg = DeclareLaunchArgument(
        'auto_start_recording',
        default_value='false',
        description='Auto start recording on node startup'
    )
    
    # 回放模式参数
    lookahead_distance_arg = DeclareLaunchArgument(
        'lookahead_distance',
        default_value='2.0',
        description='Lookahead distance for trajectory following in meters'
    )
    
    auto_start_following_arg = DeclareLaunchArgument(
        'auto_start_following',
        default_value='false',
        description='Auto start trajectory following'
    )

    # 录制节点组
    record_group = GroupAction([
        Node(
            package='gps_trajectory_recorder',
            executable='gps_trajectory_recorder_node',
            name='gps_trajectory_recorder',
            output='screen',
            parameters=[{
                'trajectory_name': LaunchConfiguration('trajectory_name'),
                'output_directory': 'trajectories',
                'recording_frequency': LaunchConfiguration('recording_frequency'),
                'wheel_base': LaunchConfiguration('wheel_base'),
                'max_steering_angle': 0.6,
                'max_velocity': 15.0,
                'min_gps_quality': 1,
                'auto_start_recording': LaunchConfiguration('auto_start_recording'),
            }],
            remappings=[
                ('/gps/fix', '/gps/fix'),
                ('/cmd_vel', '/cmd_vel'),
                ('/odom', '/odom'),
                ('/steering_angle', '/steering_angle'),
            ]
        )
    ], condition=IfCondition(LaunchConfiguration('mode').matches('record|both')))

    # 回放节点组
    replay_group = GroupAction([
        Node(
            package='gps_trajectory_recorder',
            executable='gps_trajectory_reader_node',
            name='gps_trajectory_reader',
            output='screen',
            parameters=[{
                'trajectory_file': '',
                'trajectory_directory': 'trajectories',
                'publish_frequency': 10.0,
                'lookahead_distance': LaunchConfiguration('lookahead_distance'),
                'goal_tolerance': 0.5,
                'auto_load_latest': True,
                'loop_trajectory': False,
                'reverse_trajectory': False,
            }],
            remappings=[
                ('/current_pose', '/current_pose'),
                ('/target_pose', '/target_pose'),
                ('/target_velocity', '/target_velocity'),
            ]
        )
    ], condition=IfCondition(LaunchConfiguration('mode').matches('replay|both')))

    return LaunchDescription([
        mode_arg,
        trajectory_name_arg,
        wheel_base_arg,
        recording_frequency_arg,
        auto_start_recording_arg,
        lookahead_distance_arg,
        auto_start_following_arg,
        
        LogInfo(msg=['Starting GPS Trajectory System in mode: ', 
                    LaunchConfiguration('mode')]),
        
        record_group,
        replay_group,
    ])