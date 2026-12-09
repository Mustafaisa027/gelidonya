import math
from collections import deque

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String


class ZedDistanceNode(Node):

    def __init__(self):
        super().__init__('zed_distance_node')

        self.declare_parameter(
            'depth_topic',
            '/zed/zed_node/depth/depth_registered'
        )
        self.declare_parameter('roi_size', 51)
        self.declare_parameter('min_depth_m', 0.30)
        self.declare_parameter('max_depth_m', 20.0)
        self.declare_parameter('min_valid_ratio', 0.30)
        self.declare_parameter('filter_window', 5)
        self.declare_parameter('depth_timeout_sec', 1.0)

        self.depth_topic = str(
            self.get_parameter('depth_topic').value
        )
        self.roi_size = int(
            self.get_parameter('roi_size').value
        )
        self.min_depth_m = float(
            self.get_parameter('min_depth_m').value
        )
        self.max_depth_m = float(
            self.get_parameter('max_depth_m').value
        )
        self.min_valid_ratio = float(
            self.get_parameter('min_valid_ratio').value
        )
        self.filter_window = int(
            self.get_parameter('filter_window').value
        )
        self.depth_timeout_sec = float(
            self.get_parameter('depth_timeout_sec').value
        )

        if self.roi_size < 3:
            self.roi_size = 3

        if self.roi_size % 2 == 0:
            self.roi_size += 1

        if self.filter_window < 1:
            self.filter_window = 1

        self.bridge = CvBridge()

        self.distance_history = deque(
            maxlen=self.filter_window
        )

        self.last_raw_distance = float('nan')
        self.last_filtered_distance = float('nan')
        self.last_valid_ratio = 0.0
        self.last_status = 'WAITING_DEPTH'
        self.last_depth_time = None

        self.depth_sub = self.create_subscription(
            Image,
            self.depth_topic,
            self.depth_callback,
            10
        )

        self.obstacle_distance_pub = self.create_publisher(
            Float32,
            '/obstacle_distance',
            10
        )

        # Geçici olarak merkez mesafesini yayımlar.
        # Daha sonra YOLO hedefinin bounding box merkezi kullanılmalıdır.
        self.target_distance_pub = self.create_publisher(
            Float32,
            '/target_distance',
            10
        )

        self.status_pub = self.create_publisher(
            String,
            '/zed_distance_status',
            10
        )

        self.status_timer = self.create_timer(
            1.0,
            self.status_loop
        )

        self.get_logger().info(
            'ZED Distance Node started.'
        )
        self.get_logger().info(
            f'Subscribed depth topic: {self.depth_topic}'
        )
        self.get_logger().info(
            'Publishing: /obstacle_distance'
        )
        self.get_logger().info(
            'Publishing: /target_distance'
        )
        self.get_logger().info(
            'Publishing: /zed_distance_status'
        )
        self.get_logger().info(
            f'ROI={self.roi_size} | '
            f'min={self.min_depth_m:.2f} m | '
            f'max={self.max_depth_m:.2f} m | '
            f'min_valid_ratio={self.min_valid_ratio:.2f} | '
            f'filter_window={self.filter_window}'
        )

    def depth_callback(self, msg):
        self.last_depth_time = self.get_clock().now()

        try:
            depth_image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='passthrough'
            )
        except Exception as error:
            self.last_status = 'CV_BRIDGE_ERROR'
            self.get_logger().error(
                f'CV Bridge error: {error}'
            )
            self.publish_status()
            return

        if depth_image is None:
            self.last_status = 'NO_DEPTH_IMAGE'
            self.publish_status()
            return

        if depth_image.ndim < 2:
            self.last_status = 'INVALID_DEPTH_SHAPE'
            self.publish_status()
            return

        height, width = depth_image.shape[:2]

        if height == 0 or width == 0:
            self.last_status = 'EMPTY_DEPTH_IMAGE'
            self.publish_status()
            return

        center_x = width // 2
        center_y = height // 2
        half = self.roi_size // 2

        x1 = max(center_x - half, 0)
        x2 = min(center_x + half + 1, width)
        y1 = max(center_y - half, 0)
        y2 = min(center_y + half + 1, height)

        roi = depth_image[y1:y2, x1:x2].astype(
            np.float32,
            copy=False
        )

        encoding = msg.encoding.upper()

        if encoding in ('16UC1', 'MONO16'):
            roi = roi / 1000.0

        finite_mask = np.isfinite(roi)

        range_mask = (
            (roi > self.min_depth_m) &
            (roi < self.max_depth_m)
        )

        valid_mask = finite_mask & range_mask

        total_pixels = int(roi.size)

        if total_pixels == 0:
            self.last_status = 'EMPTY_ROI'
            self.publish_status()
            return

        valid_pixels = int(
            np.count_nonzero(valid_mask)
        )

        self.last_valid_ratio = (
            valid_pixels / float(total_pixels)
        )

        if self.last_valid_ratio < self.min_valid_ratio:
            self.last_status = 'LOW_VALID_RATIO'
            self.last_raw_distance = float('nan')
            self.publish_status()
            return

        valid_depths = roi[valid_mask]

        if valid_depths.size == 0:
            self.last_status = 'NO_VALID_DEPTH'
            self.last_raw_distance = float('nan')
            self.publish_status()
            return

        raw_distance = float(
            np.median(valid_depths)
        )

        self.last_raw_distance = raw_distance
        self.distance_history.append(raw_distance)

        filtered_distance = float(
            np.median(
                np.asarray(
                    self.distance_history,
                    dtype=np.float32
                )
            )
        )

        self.last_filtered_distance = filtered_distance
        self.last_status = 'OK'

        obstacle_msg = Float32()
        obstacle_msg.data = filtered_distance
        self.obstacle_distance_pub.publish(obstacle_msg)

        target_msg = Float32()
        target_msg.data = filtered_distance
        self.target_distance_pub.publish(target_msg)

    def status_loop(self):
        if self.last_depth_time is None:
            self.last_status = 'WAITING_DEPTH'

        else:
            elapsed = (
                self.get_clock().now() -
                self.last_depth_time
            ).nanoseconds / 1e9

            if elapsed > self.depth_timeout_sec:
                self.last_status = 'DEPTH_TIMEOUT'

        self.publish_status()

        if self.last_status == 'OK':
            self.get_logger().info(
                f'Center distance '
                f'raw={self.last_raw_distance:.2f} m | '
                f'filtered={self.last_filtered_distance:.2f} m | '
                f'valid_ratio={self.last_valid_ratio:.2f}'
            )
        else:
            self.get_logger().warning(
                f'Status={self.last_status} | '
                f'valid_ratio={self.last_valid_ratio:.2f}'
            )

    def publish_status(self):
        status_msg = String()

        raw_text = self.format_distance(
            self.last_raw_distance
        )
        filtered_text = self.format_distance(
            self.last_filtered_distance
        )

        status_msg.data = (
            f'status={self.last_status};'
            f'raw={raw_text};'
            f'filtered={filtered_text};'
            f'valid_ratio={self.last_valid_ratio:.2f}'
        )

        self.status_pub.publish(status_msg)

    @staticmethod
    def format_distance(distance):
        if not math.isfinite(distance):
            return 'nan'

        return f'{distance:.2f}'


def main(args=None):
    rclpy.init(args=args)

    node = ZedDistanceNode()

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
