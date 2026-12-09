import socket

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class UdpColorReceiverNode(Node):

    def __init__(self):
        super().__init__('udp_color_receiver_node')

        self.declare_parameter('listen_ip', '0.0.0.0')
        self.declare_parameter('listen_port', 5005)

        self.listen_ip = self.get_parameter('listen_ip').value
        self.listen_port = int(
            self.get_parameter('listen_port').value
        )

        self.valid_codes = {
            'red',
            'green',
            'blue',
            'yellow',
            'stop',
            'emergency',
            'emergency_stop'
        }

        self.color_pub = self.create_publisher(
            String,
            '/uav_color_code',
            10
        )

        self.sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        try:
            self.sock.bind(
                (self.listen_ip, self.listen_port)
            )
        except OSError as error:
            self.get_logger().fatal(
                f'UDP socket bind failed: {error}'
            )
            raise

        self.sock.setblocking(False)

        self.timer = self.create_timer(
            0.05,
            self.receive_udp
        )

        self.get_logger().info(
            'UDP Color Receiver Node started.'
        )
        self.get_logger().info(
            f'Listening UDP: '
            f'{self.listen_ip}:{self.listen_port}'
        )
        self.get_logger().info(
            'Publishing: /uav_color_code'
        )

    def receive_udp(self):
        try:
            data, addr = self.sock.recvfrom(1024)

        except BlockingIOError:
            return

        except Exception as error:
            self.get_logger().error(
                f'UDP receive error: {error}'
            )
            return

        try:
            color_code = (
                data.decode('utf-8')
                .strip()
                .lower()
            )

        except UnicodeDecodeError:
            self.get_logger().warning(
                'Received non UTF-8 UDP data.'
            )
            return

        self.get_logger().info(
            f'Received UDP from {addr}: {color_code}'
        )

        if color_code not in self.valid_codes:
            self.get_logger().warning(
                f'Invalid color code ignored: '
                f'{color_code}'
            )
            return

        msg = String()
        msg.data = color_code

        self.color_pub.publish(msg)

        self.get_logger().info(
            f'Published /uav_color_code: '
            f'{color_code}'
        )

    def destroy_node(self):
        try:
            self.sock.close()
        except Exception:
            pass

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = UdpColorReceiverNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
