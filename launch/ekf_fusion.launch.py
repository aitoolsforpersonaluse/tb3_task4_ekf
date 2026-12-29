import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('tb3_task4_ekf')
    default_config = os.path.join(pkg_share, 'config', 'ekf.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_file = LaunchConfiguration('config_file')
    raw_odom_topic = LaunchConfiguration('raw_odom_topic')
    fused_odom_topic = LaunchConfiguration('fused_odom_topic')
    output_prefix = LaunchConfiguration('output_prefix')

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[config_file, {'use_sim_time': use_sim_time}],
    )

    comparator_node = Node(
        package='tb3_task4_ekf',
        executable='ekf_comparator',
        name='ekf_comparator',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'raw_odom_topic': raw_odom_topic,
            'fused_odom_topic': fused_odom_topic,
            'output_prefix': output_prefix,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('config_file', default_value=default_config),
        DeclareLaunchArgument('raw_odom_topic', default_value='/odom'),
        DeclareLaunchArgument('fused_odom_topic', default_value='/odometry/filtered'),
        DeclareLaunchArgument('output_prefix', default_value='runs/task4_ekf_compare'),
        ekf_node,
        comparator_node,
    ])
