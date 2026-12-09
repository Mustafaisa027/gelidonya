import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from geometry_msgs.msg import Twist


class ControlNode(Node):

    def __init__(self):
        super().__init__('control_node')

        # Başlangıçta araç güvenli şekilde durur.
        self.current_mission_cmd = 'STOP'

        # Mission Manager tarafından yayınlanan komutu dinler.
        self.cmd_sub = self.create_subscription(
            String,
            '/mission_cmd',
            self.mission_cmd_callback,
            10
        )

        # Hesaplanan hız komutunu yayınlar.
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Kontrol döngüsü 10 Hz çalışır.
        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

        self.get_logger().info('Control Node started.')
        self.get_logger().info('Listening: /mission_cmd')
        self.get_logger().info('Publishing: /cmd_vel')

    def mission_cmd_callback(self, msg):
        self.current_mission_cmd = msg.data.strip().upper()

        self.get_logger().info(
            f'Received mission command: {self.current_mission_cmd}'
        )

    def control_loop(self):
        twist = Twist()

        if self.current_mission_cmd in [
            'STOP',
            'EMERGENCY_STOP'
        ]:
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        elif self.current_mission_cmd.startswith('SEARCH_'):
            # Hedef aranırken araç bulunduğu yerde yavaşça döner.
            twist.linear.x = 0.0
            twist.angular.z = 0.25

        elif self.current_mission_cmd == 'GO_FORWARD':
            twist.linear.x = 0.30
            twist.angular.z = 0.0

        elif self.current_mission_cmd == 'TURN_LEFT':
            twist.linear.x = 0.0
            twist.angular.z = 0.30

        elif self.current_mission_cmd == 'TURN_RIGHT':
            twist.linear.x = 0.0
            twist.angular.z = -0.30

        elif self.current_mission_cmd == 'FOLLOW_TARGET':
            twist.linear.x = 0.25
            twist.angular.z = 0.0

        elif self.current_mission_cmd == 'AVOID_OBSTACLE':
            twist.linear.x = 0.0
            twist.angular.z = -0.35

        else:
            # Bilinmeyen komutta güvenlik için durur.
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)

    node = ControlNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Node kapanırken son kez sıfır hız gönder.
        stop_msg = Twist()
        node.cmd_vel_pub.publish(stop_msg)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
