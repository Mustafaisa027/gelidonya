import json
import math
from collections import deque

import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool
from std_msgs.msg import Float32
from std_msgs.msg import String


VALID_CARDINALS = {
    'north',
    'east',
    'south',
    'west',
}


CARDINAL_ALIASES = {
    'north': 'north',
    'north_cardinal': 'north',
    'cardinal_north': 'north',
    'kuzey': 'north',

    'east': 'east',
    'east_cardinal': 'east',
    'cardinal_east': 'east',
    'dogu': 'east',
    'doğu': 'east',

    'south': 'south',
    'south_cardinal': 'south',
    'cardinal_south': 'south',
    'guney': 'south',
    'güney': 'south',

    'west': 'west',
    'west_cardinal': 'west',
    'cardinal_west': 'west',
    'bati': 'west',
    'batı': 'west',
}


class CardinalTrackerNode(Node):

    def __init__(self):
        super().__init__('cardinal_tracker_node')

        # Eski launch dosyalarıyla uyumluluk için tutuluyor.
        # Doğrulamada artık süre kullanılmıyor.
        self.declare_parameter(
            'confirm_time_sec',
            0.0
        )

        # Aynı cardinal sınıfının kaç yeni algılama mesajında
        # görülmesi gerektiği.
        self.declare_parameter(
            'confirm_frames',
            2
        )

        # Doğrulanmış cardinal kaybolduktan sonra ne kadar
        # süre korunacağı.
        self.declare_parameter(
            'lost_timeout_sec',
            1.5
        )

        # Gelen ham mesajların geçerli sayılacağı süre.
        self.declare_parameter(
            'raw_timeout_sec',
            1.2
        )

        # Offset hareketli ortalama pencere büyüklüğü.
        self.declare_parameter(
            'offset_window',
            3
        )

        # Cardinal algılaması supervisor'dan bağımsız çalışsın.
        # Gerçek hareket izni guidance node tarafından verilir.
        self.declare_parameter(
            'require_supervisor_running',
            False
        )

        self.confirm_frames = max(
            1,
            int(
                self.get_parameter(
                    'confirm_frames'
                ).value
            )
        )

        self.lost_timeout_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'lost_timeout_sec'
                ).value
            )
        )

        self.raw_timeout_sec = max(
            0.1,
            float(
                self.get_parameter(
                    'raw_timeout_sec'
                ).value
            )
        )

        offset_window = max(
            1,
            int(
                self.get_parameter(
                    'offset_window'
                ).value
            )
        )

        self.require_supervisor_running = bool(
            self.get_parameter(
                'require_supervisor_running'
            ).value
        )

        # =====================================================
        # Ham hedef verileri
        # =====================================================
        self.raw_found = False
        self.raw_class = 'none'
        self.raw_offset_x = 0.0

        self.last_found_time = None
        self.last_class_time = None
        self.last_offset_time = None

        # Her class mesajını yalnız bir kere saymak için.
        self.last_counted_class_stamp_ns = None

        # =====================================================
        # Supervisor
        # =====================================================
        self.supervisor_state = 'UNKNOWN'

        # =====================================================
        # Aday ve doğrulanmış cardinal
        # =====================================================
        self.candidate_class = 'none'
        self.candidate_count = 0

        self.confirmed = False
        self.confirmed_class = 'none'

        self.lost_start_time = None

        self.offset_samples = deque(
            maxlen=offset_window
        )

        self.previous_log_state = ''

        # =====================================================
        # Abonelikler
        # =====================================================
        self.found_sub = self.create_subscription(
            Bool,
            '/target_found',
            self.target_found_callback,
            10
        )

        self.class_sub = self.create_subscription(
            String,
            '/target_class',
            self.target_class_callback,
            10
        )

        self.offset_sub = self.create_subscription(
            Float32,
            '/target_offset_x',
            self.target_offset_callback,
            10
        )

        self.supervisor_sub = self.create_subscription(
            String,
            '/task_supervisor/state',
            self.supervisor_callback,
            10
        )

        # =====================================================
        # Yayınlar
        # =====================================================
        self.confirmed_pub = self.create_publisher(
            Bool,
            '/cardinal/confirmed',
            10
        )

        self.class_pub = self.create_publisher(
            String,
            '/cardinal/class',
            10
        )

        self.offset_pub = self.create_publisher(
            Float32,
            '/cardinal/offset_x',
            10
        )

        self.status_pub = self.create_publisher(
            String,
            '/cardinal/status',
            10
        )

        # 10 Hz kontrol döngüsü.
        self.timer = self.create_timer(
            0.10,
            self.update
        )

        self.get_logger().info(
            'Cardinal Tracker started.'
        )

        self.get_logger().info(
            'Inputs: /target_found, /target_class, '
            '/target_offset_x'
        )

        self.get_logger().info(
            'Outputs: /cardinal/confirmed, /cardinal/class, '
            '/cardinal/offset_x, /cardinal/status'
        )

        self.get_logger().info(
            f'Confirmation frames: {self.confirm_frames}'
        )

        self.get_logger().info(
            f'Lost timeout: {self.lost_timeout_sec:.2f} s'
        )

        self.get_logger().info(
            f'Raw timeout: {self.raw_timeout_sec:.2f} s'
        )

    # =========================================================
    # Callbacklar
    # =========================================================
    def target_found_callback(self, msg):
        self.raw_found = bool(msg.data)
        self.last_found_time = self.get_clock().now()

        # Hedef açıkça kaybolduysa henüz doğrulanmamış
        # aday sayacını sıfırla.
        if not self.raw_found and not self.confirmed:
            self.reset_candidate()

    def target_class_callback(self, msg):
        self.raw_class = self.normalize_class(
            msg.data
        )

        self.last_class_time = self.get_clock().now()

        if (
            self.raw_class not in VALID_CARDINALS
            and not self.confirmed
        ):
            self.reset_candidate()

    def target_offset_callback(self, msg):
        offset = float(msg.data)

        if not math.isfinite(offset):
            return

        self.raw_offset_x = max(
            -1.0,
            min(1.0, offset)
        )

        self.last_offset_time = self.get_clock().now()

        if (
            self.raw_found
            and self.raw_class in VALID_CARDINALS
        ):
            self.offset_samples.append(
                self.raw_offset_x
            )

    def supervisor_callback(self, msg):
        self.supervisor_state = str(
            msg.data
        ).strip().upper()

    # =========================================================
    # Ana döngü
    # =========================================================
    def update(self):
        now = self.get_clock().now()

        supervisor_allowed = (
            not self.require_supervisor_running
            or self.supervisor_state == 'RUNNING'
        )

        messages_fresh = (
            self.is_fresh(
                self.last_found_time,
                now
            )
            and self.is_fresh(
                self.last_class_time,
                now
            )
            and self.is_fresh(
                self.last_offset_time,
                now
            )
        )

        raw_valid = (
            supervisor_allowed
            and messages_fresh
            and self.raw_found
            and self.raw_class in VALID_CARDINALS
        )

        if raw_valid:
            self.process_valid_detection()
        else:
            self.process_missing_detection(now)

        self.publish_outputs(
            raw_valid=raw_valid,
            supervisor_allowed=supervisor_allowed,
            messages_fresh=messages_fresh
        )

    # =========================================================
    # İki algılama ile doğrulama
    # =========================================================
    def process_valid_detection(self):
        self.lost_start_time = None

        if self.last_class_time is None:
            return

        class_stamp_ns = (
            self.last_class_time.nanoseconds
        )

        # Timer aynı class mesajını tekrar tekrar saymasın.
        if (
            class_stamp_ns
            == self.last_counted_class_stamp_ns
        ):
            return

        self.last_counted_class_stamp_ns = (
            class_stamp_ns
        )

        # Yeni veya farklı bir cardinal görüldü.
        if self.raw_class != self.candidate_class:
            self.candidate_class = self.raw_class
            self.candidate_count = 1

            self.offset_samples.clear()
            self.offset_samples.append(
                self.raw_offset_x
            )

            self.get_logger().info(
                f'Cardinal candidate: '
                f'{self.candidate_class} '
                f'({self.candidate_count}/'
                f'{self.confirm_frames})'
            )

        else:
            # Aynı cardinal yeni bir algılama mesajında
            # tekrar görüldü.
            self.candidate_count += 1

            self.get_logger().info(
                f'Cardinal candidate: '
                f'{self.candidate_class} '
                f'({self.candidate_count}/'
                f'{self.confirm_frames})'
            )

        if self.candidate_count >= self.confirm_frames:
            self.confirm_candidate()

    def confirm_candidate(self):
        if self.candidate_class not in VALID_CARDINALS:
            return

        # Zaten aynı sınıf doğrulanmışsa tekrar log basma.
        if (
            self.confirmed
            and self.confirmed_class
            == self.candidate_class
        ):
            return

        self.confirmed = True
        self.confirmed_class = self.candidate_class
        self.lost_start_time = None

        self.get_logger().info(
            f'Cardinal confirmed after '
            f'{self.candidate_count} detections: '
            f'{self.confirmed_class}'
        )

    # =========================================================
    # Cardinal kaybolma yönetimi
    # =========================================================
    def process_missing_detection(self, now):
        # Ardışık iki algılama şartı nedeniyle ham hedef
        # kesildiği anda aday sayacı sıfırlanır.
        self.reset_candidate()

        if not self.confirmed:
            self.lost_start_time = None
            return

        if self.lost_start_time is None:
            self.lost_start_time = now
            return

        lost_duration = (
            now - self.lost_start_time
        ).nanoseconds / 1_000_000_000.0

        if lost_duration < self.lost_timeout_sec:
            return

        old_class = self.confirmed_class

        self.confirmed = False
        self.confirmed_class = 'none'
        self.lost_start_time = None
        self.offset_samples.clear()

        self.get_logger().info(
            f'Cardinal lost: {old_class}'
        )

    def reset_candidate(self):
        self.candidate_class = 'none'
        self.candidate_count = 0

    # =========================================================
    # Çıktılar
    # =========================================================
    def publish_outputs(
        self,
        raw_valid,
        supervisor_allowed,
        messages_fresh
    ):
        confirmed_msg = Bool()
        confirmed_msg.data = self.confirmed
        self.confirmed_pub.publish(
            confirmed_msg
        )

        class_msg = String()

        if self.confirmed:
            class_msg.data = self.confirmed_class
        else:
            class_msg.data = 'none'

        self.class_pub.publish(
            class_msg
        )

        offset_msg = Float32()

        if self.confirmed:
            offset_msg.data = float(
                self.filtered_offset()
            )
        else:
            offset_msg.data = 0.0

        self.offset_pub.publish(
            offset_msg
        )

        status_data = {
            'confirmed': self.confirmed,
            'confirmed_class': self.confirmed_class,

            'candidate_class': self.candidate_class,
            'candidate_count': self.candidate_count,
            'required_frames': self.confirm_frames,

            'filtered_offset_x': round(
                self.filtered_offset(),
                4
            ),

            'raw_found': self.raw_found,
            'raw_class': self.raw_class,
            'raw_offset_x': round(
                self.raw_offset_x,
                4
            ),

            'raw_valid': raw_valid,
            'messages_fresh': messages_fresh,

            'supervisor_state':
                self.supervisor_state,

            'supervisor_allowed':
                supervisor_allowed,
        }

        status_msg = String()
        status_msg.data = json.dumps(
            status_data,
            ensure_ascii=False
        )

        self.status_pub.publish(
            status_msg
        )

        log_state = (
            f'{self.confirmed}:'
            f'{self.confirmed_class}:'
            f'{self.candidate_class}:'
            f'{self.candidate_count}:'
            f'{raw_valid}:'
            f'{self.supervisor_state}'
        )

        if log_state != self.previous_log_state:
            self.previous_log_state = log_state

            self.get_logger().info(
                'Status | '
                f'confirmed={self.confirmed} | '
                f'class={self.confirmed_class} | '
                f'candidate={self.candidate_class} | '
                f'count={self.candidate_count}/'
                f'{self.confirm_frames} | '
                f'offset={self.filtered_offset():.3f} | '
                f'raw_valid={raw_valid} | '
                f'supervisor={self.supervisor_state}'
            )

    # =========================================================
    # Yardımcılar
    # =========================================================
    def filtered_offset(self):
        if not self.offset_samples:
            return 0.0

        return sum(
            self.offset_samples
        ) / len(self.offset_samples)

    def is_fresh(self, message_time, now):
        if message_time is None:
            return False

        age_sec = (
            now - message_time
        ).nanoseconds / 1_000_000_000.0

        return age_sec <= self.raw_timeout_sec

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

        return CARDINAL_ALIASES.get(
            normalized,
            'none'
        )


def main(args=None):
    rclpy.init(args=args)

    node = CardinalTrackerNode()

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
