from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    udp_receiver_node = Node(
        package='gelidonya_comm',
        executable='udp_color_receiver_node',
        name='udp_color_receiver_node',
        output='screen',
        parameters=[
            {
                'listen_ip': '0.0.0.0',
                'listen_port': 5005,
            }
        ],
    )

    zed_distance_node = Node(
        package='gelidonya_sensors',
        executable='zed_distance_node',
        name='zed_distance_node',
        output='screen',
        parameters=[
            {
                'depth_topic':
                    '/zed/zed_node/depth/depth_registered',
                'roi_size': 51,
                'min_depth_m': 0.30,
                'max_depth_m': 20.0,
                'min_valid_ratio': 0.30,
                'filter_window': 5,
                'depth_timeout_sec': 1.0,
            }
        ],
    )

    mission_manager_node = Node(
        package='gelidonya_mission',
        executable='mission_manager_node',
        name='mission_manager_node',
        output='screen',
        parameters=[
            {
                'obstacle_avoid_distance': 1.50,
                'emergency_stop_distance': 0.70,
                'obstacle_timeout_sec': 1.50,
            }
        ],
    )

    control_node = Node(
        package='gelidonya_control',
        executable='control_node',
        name='control_node',
        output='screen',
    )

    return LaunchDescription([
        udp_receiver_node,
        zed_distance_node,
        mission_manager_node,
        control_node,
    ])
