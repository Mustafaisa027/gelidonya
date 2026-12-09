import json
import math
import re
from dataclasses import dataclass

import cv2
import numpy as np
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, String


VALID_TARGETS = {
    'north',
    'east',
    'south',
    'west',
    'red',
    'green',
}


CLASS_ALIASES = {
    'north': 'north',
    'north_cardinal': 'north',
    'cardinal_north': 'north',

    'east': 'east',
    'east_cardinal': 'east',
    'cardinal_east': 'east',

    'south': 'south',
    'south_cardinal': 'south',
    'cardinal_south': 'south',

    'west': 'west',
    'west_cardinal': 'west',
    'cardinal_west': 'west',

    'red': 'red',
    'red_buoy': 'red',
    'buoy_red': 'red',

    'green': 'green',
    'green_buoy': 'green',
    'buoy_green': 'green',
}


CLASS_PATTERN = re.compile(
    r'class\s*=\s*([^;|,\s]+)',
    re.IGNORECASE
)

CONF_PATTERN = re.compile(
    r'conf(?:idence)?\s*=\s*'
    r'([0-9]*\.?[0-9]+)',
    re.IGNORECASE
)

BBOX_PATTERN = re.compile(
    r'bbox\s*=\s*\(\s*'
    r'(-?[0-9]*\.?[0-9]+)\s*,\s*'
    r'(-?[0-9]*\.?[0-9]+)\s*,\s*'
    r'(-?[0-9]*\.?[0-9]+)\s*,\s*'
    r'(-?[0-9]*\.?[0-9]+)\s*\)',
    re.IGNORECASE
)

OFFSET_PATTERN = re.compile(
    r'offset_x\s*=\s*'
    r'(-?[0-9]*\.?[0-9]+)',
    re.IGNORECASE
)


@dataclass
class Detection:
    class_name: str
    confidence: float

    x1: float
    y1: float
    x2: float
    y2: float

    center_x: float
    center_y: float
    area: float

    offset_x: float = math.nan


@dataclass
class Candidate:
    detection: Detection

    distance_m: float
    valid_ratio: float

    depth_x1: int
    depth_y1: int
    depth_x2: int
    depth_y2: int

    @property
    def score(self):
        # Büyük kutu ve yüksek güven önceliklidir.
        return (
            self.detection.area
            * self.detection.confidence
        )


class TargetSelectorNode(Node):

    def __init__(self):
        super().__init__('target_selector_node')

        # -----------------------------------------------------
        # Parametreler
        # -----------------------------------------------------
        self.declare_parameter(
            'detections_topic',
            '/detections'
        )

        self.declare_parameter(
            'rgb_topic',
            '/zed/zed_node/rgb/color/rect/image'
        )

        self.declare_parameter(
            'depth_topic',
            '/zed/zed_node/depth/depth_registered'
        )

        self.declare_parameter(
            'allowed_classes',
            [
                'north',
                'east',
                'south',
                'west',
                'red',
                'green',
            ]
        )

        self.declare_parameter(
            'min_confidence',
            0.25
        )

        self.declare_parameter(
            'min_depth_m',
            0.50
        )

        self.declare_parameter(
            'max_depth_m',
            6.0
        )

        # Bounding box'ın merkezindeki kullanılacak oran.
        self.declare_parameter(
            'inner_roi_ratio',
            0.45
        )

        self.declare_parameter(
            'min_valid_ratio',
            0.20
        )

        self.declare_parameter(
            'detection_timeout_sec',
            0.75
        )

        self.declare_parameter(
            'depth_timeout_sec',
            0.50
        )

        self.declare_parameter(
            'rgb_timeout_sec',
            1.00
        )

        self.declare_parameter(
            'lock_match_px',
            300.0
        )

        self.declare_parameter(
            'lost_timeout_sec',
            1.50
        )

        # Yeni hedef mevcut hedeften bu oran kadar
        # daha yakınsa hedef değiştirmeye adaydır.
        self.declare_parameter(
            'switch_ratio',
            0.80
        )

        self.declare_parameter(
            'switch_confirm_frames',
            1
        )

        self.declare_parameter(
            'publish_hz',
            10.0
        )

        self.detections_topic = str(
            self.get_parameter(
                'detections_topic'
            ).value
        )

        self.rgb_topic = str(
            self.get_parameter(
                'rgb_topic'
            ).value
        )

        self.depth_topic = str(
            self.get_parameter(
                'depth_topic'
            ).value
        )

        allowed_classes = self.get_parameter(
            'allowed_classes'
        ).value

        self.allowed_classes = {
            self.normalize_class(item)
            for item in allowed_classes
        }

        self.allowed_classes.discard('none')

        self.min_confidence = float(
            self.get_parameter(
                'min_confidence'
            ).value
        )

        self.min_depth_m = float(
            self.get_parameter(
                'min_depth_m'
            ).value
        )

        self.max_depth_m = float(
            self.get_parameter(
                'max_depth_m'
            ).value
        )

        self.inner_roi_ratio = float(
            self.get_parameter(
                'inner_roi_ratio'
            ).value
        )

        self.inner_roi_ratio = max(
            0.05,
            min(1.0, self.inner_roi_ratio)
        )

        self.min_valid_ratio = float(
            self.get_parameter(
                'min_valid_ratio'
            ).value
        )

        self.detection_timeout_sec = float(
            self.get_parameter(
                'detection_timeout_sec'
            ).value
        )

        self.depth_timeout_sec = float(
            self.get_parameter(
                'depth_timeout_sec'
            ).value
        )

        self.rgb_timeout_sec = float(
            self.get_parameter(
                'rgb_timeout_sec'
            ).value
        )

        self.lock_match_px = float(
            self.get_parameter(
                'lock_match_px'
            ).value
        )

        self.lost_timeout_sec = float(
            self.get_parameter(
                'lost_timeout_sec'
            ).value
        )

        self.switch_ratio = float(
            self.get_parameter(
                'switch_ratio'
            ).value
        )

        self.switch_confirm_frames = max(
            1,
            int(
                self.get_parameter(
                    'switch_confirm_frames'
                ).value
            )
        )

        self.publish_hz = float(
            self.get_parameter(
                'publish_hz'
            ).value
        )

        if self.publish_hz <= 0.0:
            self.publish_hz = 10.0

        # -----------------------------------------------------
        # Gelen veriler
        # -----------------------------------------------------
        self.bridge = CvBridge()

        self.latest_detections = []
        self.detections_stamp = None

        self.rgb_width = 0
        self.rgb_height = 0
        self.rgb_stamp = None

        self.depth_image = None
        self.depth_stamp = None

        # -----------------------------------------------------
        # Hedef kilidi
        # -----------------------------------------------------
        self.locked_class = 'none'
        self.locked_center = None
        self.locked_distance_m = math.nan
        self.locked_last_seen = None

        self.switch_candidate_key = None
        self.switch_candidate_count = 0

        self.previous_log_key = ''

        # -----------------------------------------------------
        # Abonelikler
        # -----------------------------------------------------
        self.detections_sub = self.create_subscription(
            String,
            self.detections_topic,
            self.detections_callback,
            10
        )

        self.rgb_sub = self.create_subscription(
            Image,
            self.rgb_topic,
            self.rgb_callback,
            qos_profile_sensor_data
        )

        self.depth_sub = self.create_subscription(
            Image,
            self.depth_topic,
            self.depth_callback,
            qos_profile_sensor_data
        )

        # -----------------------------------------------------
        # Yayınlar
        # -----------------------------------------------------
        self.found_pub = self.create_publisher(
            Bool,
            '/selected_target_found',
            10
        )

        self.class_pub = self.create_publisher(
            String,
            '/selected_target_class',
            10
        )

        self.offset_pub = self.create_publisher(
            Float32,
            '/selected_target_offset_x',
            10
        )

        self.distance_pub = self.create_publisher(
            Float32,
            '/selected_target_distance',
            10
        )

        self.status_pub = self.create_publisher(
            String,
            '/selected_target_status',
            10
        )

        self.timer = self.create_timer(
            1.0 / self.publish_hz,
            self.selector_loop
        )

        self.get_logger().info(
            'Target Selector Node started.'
        )

        self.get_logger().info(
            f'Detections: {self.detections_topic}'
        )

        self.get_logger().info(
            f'RGB: {self.rgb_topic}'
        )

        self.get_logger().info(
            f'Depth: {self.depth_topic}'
        )

        self.get_logger().info(
            f'Allowed classes: '
            f'{sorted(self.allowed_classes)}'
        )

    # =========================================================
    # Callbacklar
    # =========================================================
    def detections_callback(self, msg):
        self.latest_detections = (
            self.parse_detections(msg.data)
        )

        self.detections_stamp = self.now_seconds()

    def rgb_callback(self, msg):
        self.rgb_width = int(msg.width)
        self.rgb_height = int(msg.height)
        self.rgb_stamp = self.now_seconds()

    def depth_callback(self, msg):
        try:
            depth = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='passthrough'
            )

            depth = np.asarray(depth)

            if depth.ndim == 3:
                depth = depth[:, :, 0]

            # ZED genellikle 32FC1 metre yayınlar.
            # 16 bit gelirse milimetreden metreye çevir.
            if depth.dtype == np.uint16:
                depth = (
                    depth.astype(np.float32)
                    / 1000.0
                )
            else:
                depth = depth.astype(
                    np.float32,
                    copy=False
                )

            self.depth_image = np.array(
                depth,
                dtype=np.float32,
                copy=True
            )

            self.depth_stamp = self.now_seconds()

        except Exception as error:
            self.get_logger().error(
                f'Depth conversion error: {error}'
            )

    # =========================================================
    # Ana döngü
    # =========================================================
    def selector_loop(self):
        now = self.now_seconds()

        inputs_ok, input_reason = (
            self.check_inputs(now)
        )

        if not inputs_ok:
            self.handle_no_selection(
                now=now,
                reason=input_reason,
                candidate_count=0
            )
            return

        candidates = self.build_candidates()

        selected = self.select_candidate(
            candidates,
            now
        )

        if selected is None:
            self.handle_no_selection(
                now=now,
                reason='NO_VALID_TARGET',
                candidate_count=len(candidates)
            )
            return

        self.publish_selection(
            selected=selected,
            candidate_count=len(candidates),
            reason='TARGET_SELECTED'
        )

    def check_inputs(self, now):
        if not self.is_fresh(
            self.detections_stamp,
            self.detection_timeout_sec,
            now
        ):
            return False, 'STALE_DETECTIONS'

        if not self.is_fresh(
            self.rgb_stamp,
            self.rgb_timeout_sec,
            now
        ):
            return False, 'STALE_RGB'

        if not self.is_fresh(
            self.depth_stamp,
            self.depth_timeout_sec,
            now
        ):
            return False, 'STALE_DEPTH'

        if self.rgb_width <= 0 or self.rgb_height <= 0:
            return False, 'INVALID_RGB_SIZE'

        if self.depth_image is None:
            return False, 'NO_DEPTH_IMAGE'

        if self.depth_image.size == 0:
            return False, 'EMPTY_DEPTH_IMAGE'

        return True, 'OK'

    # =========================================================
    # Aday oluşturma
    # =========================================================
    def build_candidates(self):
        candidates = []

        depth_height, depth_width = (
            self.depth_image.shape[:2]
        )

        scale_x = (
            depth_width / float(self.rgb_width)
        )

        scale_y = (
            depth_height / float(self.rgb_height)
        )

        for detection in self.latest_detections:
            if (
                detection.class_name
                not in self.allowed_classes
            ):
                continue

            if (
                detection.confidence
                < self.min_confidence
            ):
                continue

            x1 = int(round(detection.x1 * scale_x))
            y1 = int(round(detection.y1 * scale_y))
            x2 = int(round(detection.x2 * scale_x))
            y2 = int(round(detection.y2 * scale_y))

            x1 = max(0, min(depth_width - 1, x1))
            x2 = max(0, min(depth_width, x2))

            y1 = max(0, min(depth_height - 1, y1))
            y2 = max(0, min(depth_height, y2))

            if x2 <= x1 or y2 <= y1:
                continue

            box_width = x2 - x1
            box_height = y2 - y1

            roi_width = max(
                2,
                int(round(
                    box_width * self.inner_roi_ratio
                ))
            )

            roi_height = max(
                2,
                int(round(
                    box_height * self.inner_roi_ratio
                ))
            )

            center_x = int(round(
                (x1 + x2) * 0.5
            ))

            center_y = int(round(
                (y1 + y2) * 0.5
            ))

            roi_x1 = max(
                0,
                center_x - roi_width // 2
            )

            roi_x2 = min(
                depth_width,
                roi_x1 + roi_width
            )

            roi_y1 = max(
                0,
                center_y - roi_height // 2
            )

            roi_y2 = min(
                depth_height,
                roi_y1 + roi_height
            )

            roi = self.depth_image[
                roi_y1:roi_y2,
                roi_x1:roi_x2
            ]

            if roi.size == 0:
                continue

            valid_mask = (
                np.isfinite(roi)
                & (roi >= self.min_depth_m)
                & (roi <= self.max_depth_m)
            )

            valid_count = int(
                np.count_nonzero(valid_mask)
            )

            valid_ratio = (
                valid_count / float(roi.size)
            )

            if valid_ratio < self.min_valid_ratio:
                continue

            valid_depths = roi[valid_mask]

            if valid_depths.size == 0:
                continue

            distance_m = float(
                np.median(valid_depths)
            )

            if not math.isfinite(distance_m):
                continue

            candidates.append(
                Candidate(
                    detection=detection,
                    distance_m=distance_m,
                    valid_ratio=valid_ratio,
                    depth_x1=roi_x1,
                    depth_y1=roi_y1,
                    depth_x2=roi_x2,
                    depth_y2=roi_y2,
                )
            )

        return candidates

    # =========================================================
    # Hedef seçimi ve kilitleme
    # =========================================================
    def select_candidate(self, candidates, now):
        if not candidates:
            self.update_lost_lock(now)
            return None

        matched_locked = self.find_locked_match(
            candidates
        )

        if matched_locked is not None:
            selected = matched_locked

            challenger = self.find_challenger(
                candidates,
                selected
            )

            if challenger is not None:
                challenger_key = (
                    challenger.detection.class_name,
                    round(
                        challenger.detection.center_x,
                        0
                    ),
                    round(
                        challenger.detection.center_y,
                        0
                    ),
                )

                if (
                    challenger.distance_m
                    <= selected.distance_m
                    * self.switch_ratio
                ):
                    if (
                        challenger_key
                        == self.switch_candidate_key
                    ):
                        self.switch_candidate_count += 1
                    else:
                        self.switch_candidate_key = (
                            challenger_key
                        )
                        self.switch_candidate_count = 1

                    if (
                        self.switch_candidate_count
                        >= self.switch_confirm_frames
                    ):
                        selected = challenger
                        self.reset_switch_candidate()

                else:
                    self.reset_switch_candidate()

            else:
                self.reset_switch_candidate()

            self.update_lock(selected, now)
            return selected

        # Kilit eşleşmedi. Kısa süre boyunca eski hedef
        # kimliğini koruyoruz fakat geçersiz mesafe yayımlamıyoruz.
        if (
            self.locked_last_seen is not None
            and (
                now - self.locked_last_seen
            ) <= self.lost_timeout_sec
        ):
            return None

        self.clear_lock()

        selected = max(
            candidates,
            key=lambda item: item.score
        )

        self.update_lock(selected, now)

        return selected

    def find_locked_match(self, candidates):
        if self.locked_center is None:
            return None

        same_class = [
            candidate
            for candidate in candidates
            if (
                candidate.detection.class_name
                == self.locked_class
            )
        ]

        if not same_class:
            return None

        locked_x, locked_y = self.locked_center

        best = min(
            same_class,
            key=lambda candidate: math.hypot(
                candidate.detection.center_x
                - locked_x,
                candidate.detection.center_y
                - locked_y
            )
        )

        distance_px = math.hypot(
            best.detection.center_x - locked_x,
            best.detection.center_y - locked_y
        )

        if distance_px > self.lock_match_px:
            return None

        return best

    @staticmethod
    def find_challenger(candidates, selected):
        others = [
            candidate
            for candidate in candidates
            if candidate is not selected
        ]

        if not others:
            return None

        return max(
            others,
            key=lambda item: item.score
        )

    def update_lock(self, candidate, now):
        self.locked_class = (
            candidate.detection.class_name
        )

        self.locked_center = (
            candidate.detection.center_x,
            candidate.detection.center_y,
        )

        self.locked_distance_m = (
            candidate.distance_m
        )

        self.locked_last_seen = now

    def update_lost_lock(self, now):
        if self.locked_last_seen is None:
            return

        if (
            now - self.locked_last_seen
        ) > self.lost_timeout_sec:
            self.clear_lock()

    def clear_lock(self):
        self.locked_class = 'none'
        self.locked_center = None
        self.locked_distance_m = math.nan
        self.locked_last_seen = None

        self.reset_switch_candidate()

    def reset_switch_candidate(self):
        self.switch_candidate_key = None
        self.switch_candidate_count = 0

    # =========================================================
    # Yayınlar
    # =========================================================
    def publish_selection(
        self,
        selected,
        candidate_count,
        reason
    ):
        detection = selected.detection

        offset_x = detection.offset_x

        if not math.isfinite(offset_x):
            offset_x = (
                detection.center_x
                - self.rgb_width * 0.5
            ) / max(
                1.0,
                self.rgb_width * 0.5
            )

        offset_x = max(
            -1.0,
            min(1.0, offset_x)
        )

        found_msg = Bool()
        found_msg.data = True
        self.found_pub.publish(found_msg)

        class_msg = String()
        class_msg.data = detection.class_name
        self.class_pub.publish(class_msg)

        offset_msg = Float32()
        offset_msg.data = float(offset_x)
        self.offset_pub.publish(offset_msg)

        distance_msg = Float32()
        distance_msg.data = float(
            selected.distance_m
        )
        self.distance_pub.publish(distance_msg)

        status = {
            'found': True,
            'reason': reason,
            'candidate_count': candidate_count,
            'class': detection.class_name,
            'confidence': round(
                detection.confidence,
                4
            ),
            'offset_x': round(
                offset_x,
                4
            ),
            'distance_m': round(
                selected.distance_m,
                3
            ),
            'valid_depth_ratio': round(
                selected.valid_ratio,
                4
            ),
            'bbox': [
                round(detection.x1, 1),
                round(detection.y1, 1),
                round(detection.x2, 1),
                round(detection.y2, 1),
            ],
            'depth_roi': [
                selected.depth_x1,
                selected.depth_y1,
                selected.depth_x2,
                selected.depth_y2,
            ],
        }

        self.publish_status(status)

        log_key = (
            f"{detection.class_name}:"
            f"{round(selected.distance_m, 2)}:"
            f"{round(offset_x, 2)}"
        )

        if log_key != self.previous_log_key:
            self.previous_log_key = log_key

            self.get_logger().info(
                'Selected target | '
                f'class={detection.class_name} | '
                f'distance={selected.distance_m:.2f} m | '
                f'offset={offset_x:.3f} | '
                f'valid={selected.valid_ratio:.2f}'
            )

    def handle_no_selection(
        self,
        now,
        reason,
        candidate_count
    ):
        self.update_lost_lock(now)

        found_msg = Bool()
        found_msg.data = False
        self.found_pub.publish(found_msg)

        class_msg = String()
        class_msg.data = 'none'
        self.class_pub.publish(class_msg)

        offset_msg = Float32()
        offset_msg.data = 0.0
        self.offset_pub.publish(offset_msg)

        distance_msg = Float32()
        distance_msg.data = float('nan')
        self.distance_pub.publish(distance_msg)

        status = {
            'found': False,
            'reason': reason,
            'candidate_count': candidate_count,
            'class': 'none',
            'confidence': None,
            'offset_x': 0.0,
            'distance_m': None,
            'valid_depth_ratio': None,
            'locked_class': self.locked_class,
        }

        self.publish_status(status)

        log_key = f'none:{reason}'

        if log_key != self.previous_log_key:
            self.previous_log_key = log_key

            self.get_logger().info(
                f'No selected target: {reason}'
            )

    def publish_status(self, status):
        msg = String()
        msg.data = json.dumps(
            status,
            ensure_ascii=False
        )

        self.status_pub.publish(msg)

    # =========================================================
    # Detection mesajı ayrıştırma
    # =========================================================
    def parse_detections(self, text):
        detections = []

        if not text:
            return detections

        for raw_item in text.split('|'):
            class_match = CLASS_PATTERN.search(
                raw_item
            )

            conf_match = CONF_PATTERN.search(
                raw_item
            )

            bbox_match = BBOX_PATTERN.search(
                raw_item
            )

            if (
                class_match is None
                or conf_match is None
                or bbox_match is None
            ):
                continue

            class_name = self.normalize_class(
                class_match.group(1)
            )

            if class_name == 'none':
                continue

            try:
                confidence = float(
                    conf_match.group(1)
                )

                x1 = float(bbox_match.group(1))
                y1 = float(bbox_match.group(2))
                x2 = float(bbox_match.group(3))
                y2 = float(bbox_match.group(4))

            except ValueError:
                continue

            x1, x2 = sorted((x1, x2))
            y1, y2 = sorted((y1, y2))

            if x2 <= x1 or y2 <= y1:
                continue

            center_x = (x1 + x2) * 0.5
            center_y = (y1 + y2) * 0.5

            area = (x2 - x1) * (y2 - y1)

            offset_x = math.nan

            offset_match = OFFSET_PATTERN.search(
                raw_item
            )

            if offset_match is not None:
                try:
                    offset_x = float(
                        offset_match.group(1)
                    )
                except ValueError:
                    offset_x = math.nan

            detections.append(
                Detection(
                    class_name=class_name,
                    confidence=confidence,
                    x1=x1,
                    y1=y1,
                    x2=x2,
                    y2=y2,
                    center_x=center_x,
                    center_y=center_y,
                    area=area,
                    offset_x=offset_x,
                )
            )

        return detections

    @staticmethod
    def normalize_class(class_name):
        normalized = str(
            class_name
        ).strip().lower()

        normalized = normalized.replace(
            '-',
            '_'
        ).replace(
            ' ',
            '_'
        )

        return CLASS_ALIASES.get(
            normalized,
            normalized
            if normalized in VALID_TARGETS
            else 'none'
        )

    # =========================================================
    # Yardımcılar
    # =========================================================
    def now_seconds(self):
        return (
            self.get_clock().now().nanoseconds
            / 1_000_000_000.0
        )

    @staticmethod
    def is_fresh(stamp, timeout_sec, now):
        if stamp is None:
            return False

        return (
            now - stamp
        ) <= timeout_sec


def main(args=None):
    rclpy.init(args=args)

    node = TargetSelectorNode()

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
