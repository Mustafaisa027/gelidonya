from pathlib import Path
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, String
from ultralytics import YOLO


class YoloPerceptionNode(Node):

    def __init__(self):
        super().__init__('yolo_perception_node')

        default_model_path = str(
            Path.home() / 'Downloads' / 'best.pt'
        )

        self.declare_parameter(
            'image_topic',
            '/zed/zed_node/rgb/color/rect/image'
        )
        self.declare_parameter(
            'model_path',
            default_model_path
        )
        self.declare_parameter('confidence', 0.45)
        self.declare_parameter('image_size', 640)
        self.declare_parameter('inference_fps', 10.0)
        self.declare_parameter('device', '0')
        self.declare_parameter('use_half', True)
        self.declare_parameter(
            'publish_annotated',
            True
        )

        self.image_topic = str(
            self.get_parameter('image_topic').value
        )
        self.model_path = str(
            self.get_parameter('model_path').value
        )
        self.confidence = float(
            self.get_parameter('confidence').value
        )
        self.image_size = int(
            self.get_parameter('image_size').value
        )
        self.inference_fps = float(
            self.get_parameter('inference_fps').value
        )
        self.device = str(
            self.get_parameter('device').value
        )
        self.use_half = bool(
            self.get_parameter('use_half').value
        )
        self.publish_annotated = bool(
            self.get_parameter(
                'publish_annotated'
            ).value
        )

        if self.inference_fps <= 0.0:
            self.inference_fps = 1.0

        model_file = Path(
            self.model_path
        ).expanduser()

        if not model_file.is_file():
            raise FileNotFoundError(
                f'YOLO model bulunamadı: {model_file}'
            )

        self.model_path = str(model_file)

        self.get_logger().info(
            f'Loading YOLO model: {self.model_path}'
        )

        self.model = YOLO(self.model_path)

        self.get_logger().info(
            f'Model classes: {self.model.names}'
        )

        self.log_cardinal_class_check()

        self.bridge = CvBridge()

        self.latest_frame = None
        self.latest_header = None
        self.processing = False

        self.last_inference_ms = 0.0
        self.last_detection_count = 0
        self.last_cardinal_count = 0
        self.last_selected_target = 'none'
        self.last_selected_offset = 0.0

        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            1
        )

        self.detections_pub = self.create_publisher(
            String,
            '/detections',
            10
        )

        self.target_found_pub = self.create_publisher(
            Bool,
            '/target_found',
            10
        )

        self.target_offset_pub = self.create_publisher(
            Float32,
            '/target_offset_x',
            10
        )

        self.target_class_pub = self.create_publisher(
            String,
            '/target_class',
            10
        )

        self.annotated_image_pub = (
            self.create_publisher(
                Image,
                '/perception/annotated_image',
                1
            )
        )

        timer_period = 1.0 / self.inference_fps

        self.inference_timer = self.create_timer(
            timer_period,
            self.inference_loop
        )

        self.status_timer = self.create_timer(
            2.0,
            self.log_status
        )

        self.get_logger().info(
            'YOLO Cardinal Perception Node started.'
        )
        self.get_logger().info(
            f'Listening: {self.image_topic}'
        )
        self.get_logger().info(
            'Publishing: /detections'
        )
        self.get_logger().info(
            'Publishing: /target_found'
        )
        self.get_logger().info(
            'Publishing: /target_offset_x'
        )
        self.get_logger().info(
            'Publishing: /target_class'
        )
        self.get_logger().info(
            'Publishing: '
            '/perception/annotated_image'
        )
        self.get_logger().info(
            f'Inference FPS limit: '
            f'{self.inference_fps:.1f}'
        )

    def log_cardinal_class_check(self):
        model_classes = {
            self.normalize_class_name(name)
            for name in self.model.names.values()
        }

        expected_cardinals = {
            'north',
            'east',
            'south',
            'west'
        }

        found_cardinals = set()

        for class_name in model_classes:
            for cardinal in expected_cardinals:
                if self.get_cardinal_direction(
                    class_name
                ) == cardinal:
                    found_cardinals.add(cardinal)

        missing_cardinals = (
            expected_cardinals - found_cardinals
        )

        if found_cardinals:
            self.get_logger().info(
                'Detected cardinal classes in model: '
                f'{sorted(found_cardinals)}'
            )

        if missing_cardinals:
            self.get_logger().warning(
                'Modelde bulunamayan cardinal sınıflar: '
                f'{sorted(missing_cardinals)}'
            )

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

        except Exception as error:
            self.get_logger().error(
                f'CV Bridge image error: {error}'
            )
            return

        if frame is None or frame.size == 0:
            return

        self.latest_frame = frame
        self.latest_header = msg.header

    def inference_loop(self):
        if self.processing:
            return

        if self.latest_frame is None:
            return

        self.processing = True

        try:
            frame = self.latest_frame.copy()
            frame_height, frame_width = frame.shape[:2]

            start_time = time.perf_counter()

            results = self.model.predict(
                source=frame,
                conf=self.confidence,
                imgsz=self.image_size,
                device=self.device,
                half=self.use_half,
                verbose=False
            )

            self.last_inference_ms = (
                time.perf_counter() - start_time
            ) * 1000.0

            if not results:
                self.publish_empty_results()
                return

            result = results[0]

            detections = []
            cardinal_detections = []

            best_target = None
            best_target_area = -1.0
            best_target_confidence = -1.0

            if result.boxes is not None:
                boxes_xyxy = (
                    result.boxes.xyxy
                    .detach()
                    .cpu()
                    .numpy()
                )

                confidences = (
                    result.boxes.conf
                    .detach()
                    .cpu()
                    .numpy()
                )

                class_ids = (
                    result.boxes.cls
                    .detach()
                    .cpu()
                    .numpy()
                    .astype(int)
                )

                for box, confidence, class_id in zip(
                    boxes_xyxy,
                    confidences,
                    class_ids
                ):
                    x1, y1, x2, y2 = box.tolist()

                    class_name = str(
                        self.model.names[class_id]
                    ).strip().lower()

                    cardinal_direction = (
                        self.get_cardinal_direction(
                            class_name
                        )
                    )

                    center_x = (
                        x1 + x2
                    ) / 2.0

                    center_y = (
                        y1 + y2
                    ) / 2.0

                    box_width = max(
                        0.0,
                        x2 - x1
                    )

                    box_height = max(
                        0.0,
                        y2 - y1
                    )

                    area = box_width * box_height

                    normalized_offset_x = (
                        center_x -
                        (frame_width / 2.0)
                    ) / (frame_width / 2.0)

                    normalized_offset_x = float(
                        np.clip(
                            normalized_offset_x,
                            -1.0,
                            1.0
                        )
                    )

                    normalized_offset_y = (
                        center_y -
                        (frame_height / 2.0)
                    ) / (frame_height / 2.0)

                    normalized_offset_y = float(
                        np.clip(
                            normalized_offset_y,
                            -1.0,
                            1.0
                        )
                    )

                    detection = {
                        'class': class_name,
                        'cardinal_direction':
                            cardinal_direction
                            if cardinal_direction
                            else 'none',
                        'confidence':
                            float(confidence),
                        'x1': int(x1),
                        'y1': int(y1),
                        'x2': int(x2),
                        'y2': int(y2),
                        'center_x': int(center_x),
                        'center_y': int(center_y),
                        'width': int(box_width),
                        'height': int(box_height),
                        'area': float(area),
                        'offset_x':
                            normalized_offset_x,
                        'offset_y':
                            normalized_offset_y
                    }

                    detections.append(detection)

                    if cardinal_direction is None:
                        continue

                    cardinal_detections.append(
                        detection
                    )

                    target_is_better = (
                        area > best_target_area or
                        (
                            area == best_target_area and
                            float(confidence) >
                            best_target_confidence
                        )
                    )

                    if target_is_better:
                        best_target = detection
                        best_target_area = area
                        best_target_confidence = float(
                            confidence
                        )

            self.last_detection_count = len(
                detections
            )
            self.last_cardinal_count = len(
                cardinal_detections
            )

            self.publish_detections(
                detections
            )
            self.publish_target_info(
                best_target
            )

            if self.publish_annotated:
                annotated_frame = result.plot()

                annotated_msg = (
                    self.bridge.cv2_to_imgmsg(
                        annotated_frame,
                        encoding='bgr8'
                    )
                )

                if self.latest_header is not None:
                    annotated_msg.header = (
                        self.latest_header
                    )

                self.annotated_image_pub.publish(
                    annotated_msg
                )

        except Exception as error:
            self.get_logger().error(
                f'YOLO inference error: {error}'
            )

            self.publish_empty_results()

        finally:
            self.processing = False

    def publish_detections(self, detections):
        detections_msg = String()

        if detections:
            detection_parts = []

            for detection in detections:
                detection_parts.append(
                    'class={};'
                    'cardinal={};'
                    'conf={:.3f};'
                    'bbox=({},{},{},{});'
                    'center=({},{});'
                    'area={:.1f};'
                    'offset_x={:.3f};'
                    'offset_y={:.3f}'.format(
                        detection['class'],
                        detection[
                            'cardinal_direction'
                        ],
                        detection['confidence'],
                        detection['x1'],
                        detection['y1'],
                        detection['x2'],
                        detection['y2'],
                        detection['center_x'],
                        detection['center_y'],
                        detection['area'],
                        detection['offset_x'],
                        detection['offset_y']
                    )
                )

            detections_msg.data = ' | '.join(
                detection_parts
            )

        else:
            detections_msg.data = 'none'

        self.detections_pub.publish(
            detections_msg
        )

    def publish_target_info(self, target):
        target_found_msg = Bool()
        target_offset_msg = Float32()
        target_class_msg = String()

        if target is None:
            target_found_msg.data = False
            target_offset_msg.data = 0.0
            target_class_msg.data = 'none'

            self.last_selected_target = 'none'
            self.last_selected_offset = 0.0

        else:
            target_found_msg.data = True

            target_offset_msg.data = float(
                target['offset_x']
            )

            target_class_msg.data = str(
                target['cardinal_direction']
            )

            self.last_selected_target = (
                target_class_msg.data
            )

            self.last_selected_offset = (
                target_offset_msg.data
            )

        self.target_found_pub.publish(
            target_found_msg
        )

        self.target_offset_pub.publish(
            target_offset_msg
        )

        self.target_class_pub.publish(
            target_class_msg
        )

    def publish_empty_results(self):
        self.last_detection_count = 0
        self.last_cardinal_count = 0

        detections_msg = String()
        detections_msg.data = 'none'
        self.detections_pub.publish(
            detections_msg
        )

        self.publish_target_info(None)

    def get_cardinal_direction(
        self,
        class_name
    ):
        normalized_class = (
            self.normalize_class_name(
                class_name
            )
        )

        aliases = {
            'north': {
                'north',
                'north_cardinal',
                'cardinal_north',
                'north_mark',
                'north_buoy'
            },
            'east': {
                'east',
                'east_cardinal',
                'cardinal_east',
                'east_mark',
                'east_buoy'
            },
            'south': {
                'south',
                'south_cardinal',
                'cardinal_south',
                'south_mark',
                'south_buoy'
            },
            'west': {
                'west',
                'west_cardinal',
                'cardinal_west',
                'west_mark',
                'west_buoy'
            }
        }

        for direction, valid_names in aliases.items():
            if normalized_class in valid_names:
                return direction

        return None

    @staticmethod
    def normalize_class_name(class_name):
        return (
            str(class_name)
            .strip()
            .lower()
            .replace('-', '_')
            .replace(' ', '_')
        )

    def log_status(self):
        self.get_logger().info(
            f'Detections='
            f'{self.last_detection_count} | '
            f'Cardinals='
            f'{self.last_cardinal_count} | '
            f'Inference='
            f'{self.last_inference_ms:.1f} ms | '
            f'Selected='
            f'{self.last_selected_target} | '
            f'Offset='
            f'{self.last_selected_offset:.3f}'
        )


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = YoloPerceptionNode()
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
