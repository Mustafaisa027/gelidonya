import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


class MissionManagerNode(Node):

    def __init__(self):
        super().__init__('mission_manager_node')

        self.declare_parameter(
            'obstacle_avoid_distance',
            1.50
        )
        self.declare_parameter(
            'emergency_stop_distance',
            0.70
        )
        self.declare_parameter(
            'obstacle_timeout_sec',
            1.50
        )

        self.obstacle_avoid_distance = float(
            self.get_parameter(
                'obstacle_avoid_distance'
            ).value
        )

        self.emergency_stop_distance = float(
            self.get_parameter(
                'emergency_stop_distance'
            ).value
        )

        self.obstacle_timeout_sec = float(
            self.get_parameter(
                'obstacle_timeout_sec'
            ).value
        )

        if (
            self.emergency_stop_distance >=
            self.obstacle_avoid_distance
        ):
            raise ValueError(
                'emergency_stop_distance must be smaller '
                'than obstacle_avoid_distance'
            )

        self.current_color_code = None
        self.obstacle_distance = float('nan')
        self.last_obstacle_time = None
        self.manual_emergency_stop = False

        self.mission_state = 'WAITING_COLOR_CODE'
        self.mission_cmd = 'STOP'

        self.color_sub = self.create_subscription(
            String,
            '/uav_color_code',
            self.color_code_callback,
            10
        )

        self.obstacle_distance_sub = self.create_subscription(
            Float32,
            '/obstacle_distance',
            self.obstacle_distance_callback,
            10
        )

        self.state_pub = self.create_publisher(
            String,
            '/mission_state',
            10
        )

        self.cmd_pub = self.create_publisher(
            String,
            '/mission_cmd',
            10
        )

        self.timer = self.create_timer(
            0.5,
            self.mission_loop
        )

        self.get_logger().info(
            'Mission Manager Node started.'
        )
        self.get_logger().info(
            'Listening: /uav_color_code'
        )
        self.get_logger().info(
            'Listening: /obstacle_distance'
        )
        self.get_logger().info(
            f'Obstacle avoid distance: '
            f'{self.obstacle_avoid_distance:.2f} m'
        )
        self.get_logger().info(
            f'Emergency stop distance: '
            f'{self.emergency_stop_distance:.2f} m'
        )

    def color_code_callback(self, msg):
        color = msg.data.strip().lower()

        self.get_logger().info(
            f'Received color code: {color}'
        )

        if color in [
            'red',
            'green',
            'blue',
            'yellow'
        ]:
            self.current_color_code = color
            self.manual_emergency_stop = False

        elif color in [
            'stop',
            'emergency',
            'emergency_stop'
        ]:
            self.current_color_code = None
            self.manual_emergency_stop = True

        elif color in [
            'resume',
            'continue',
            'clear_stop'
        ]:
            self.manual_emergency_stop = False

        else:
            self.get_logger().warning(
                f'Unknown color code: {color}'
            )

    def obstacle_distance_callback(self, msg):
        distance = float(msg.data)

        if not self.is_valid_distance(distance):
            return

        self.obstacle_distance = distance
        self.last_obstacle_time = self.get_clock().now()

    def mission_loop(self):
        if self.manual_emergency_stop:
            self.set_mission(
                'MANUAL_EMERGENCY_STOP',
                'STOP'
            )
            return

        obstacle_fresh = self.is_obstacle_data_fresh()

        if obstacle_fresh:
            if (
                self.obstacle_distance <=
                self.emergency_stop_distance
            ):
                self.set_mission(
                    'EMERGENCY_STOP',
                    'STOP'
                )
                return

            if (
                self.obstacle_distance <=
                self.obstacle_avoid_distance
            ):
                self.set_mission(
                    'OBSTACLE_DETECTED',
                    'AVOID_OBSTACLE'
                )
                return

        if self.current_color_code is None:
            self.set_mission(
                'WAITING_COLOR_CODE',
                'STOP'
            )
            return

        self.set_mission(
            'COLOR_CODE_RECEIVED',
            (
                f'SEARCH_'
                f'{self.current_color_code.upper()}'
                f'_TARGET'
            )
        )

    def set_mission(self, state, command):
        self.mission_state = state
        self.mission_cmd = command
        self.publish_mission_status()

    def publish_mission_status(self):
        state_msg = String()
        state_msg.data = self.mission_state

        command_msg = String()
        command_msg.data = self.mission_cmd

        self.state_pub.publish(state_msg)
        self.cmd_pub.publish(command_msg)

        if self.is_valid_distance(
            self.obstacle_distance
        ):
            distance_text = (
                f'{self.obstacle_distance:.2f} m'
            )
        else:
            distance_text = 'nan'

        self.get_logger().info(
            f'State: {self.mission_state} | '
            f'Cmd: {self.mission_cmd} | '
            f'Obstacle: {distance_text}'
        )

    def is_obstacle_data_fresh(self):
        if self.last_obstacle_time is None:
            return False

        elapsed = (
            self.get_clock().now() -
            self.last_obstacle_time
        ).nanoseconds / 1e9

        return elapsed <= self.obstacle_timeout_sec

    @staticmethod
    def is_valid_distance(distance):
        return (
            math.isfinite(distance) and
            distance > 0.0
        )


def main(args=None):
    rclpy.init(args=args)

    node = MissionManagerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
