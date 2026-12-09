import json
import math
import re
import statistics
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float32, Float64, String
from std_srvs.srv import Trigger

from mavros_msgs.msg import GlobalPositionTarget, State
from mavros_msgs.srv import SetMode


EARTH_RADIUS_M = 6378137.0

VALID_BUOYS = {
    'red',
    'green',
}

DETECTION_CLASS_PATTERN = re.compile(
    r'class\s*=\s*([^;|,\s]+)',
    re.IGNORECASE
)


class Task1GuidanceNode(Node):

    def __init__(self):
        super().__init__('task1_guidance_node')

        # =====================================================
        # PARAMETRELER
        # =====================================================
        self.declare_parameter(
            'camera_hfov_deg',
            110.0
        )

        self.declare_parameter(
            'safe_clearance_m',
            3.0
        )

        self.declare_parameter(
            'approach_distance_m',
            3.0
        )

        self.declare_parameter(
            'exit_distance_m',
            5.0
        )

        self.declare_parameter(
            'minimum_target_distance_m',
            1.0
        )

        self.declare_parameter(
            'maximum_target_distance_m',
            25.0
        )

        self.declare_parameter(
            'plan_sample_count',
            5
        )

        self.declare_parameter(
            'input_timeout_sec',
            2.5
        )

        self.declare_parameter(
            'gps_timeout_sec',
            3.0
        )

        self.declare_parameter(
            'reach_radius_m',
            1.5
        )

        self.declare_parameter(
            'publish_hz',
            5.0
        )

        # Launch dosyasında True.
        # Her guidance_loop turunda tekrar okunur.
        # Bu sayede:
        # ros2 param set /task1_guidance_node
        # control_enabled false
        # komutu gerçekten anında çalışır.
        self.declare_parameter(
            'control_enabled',
            True
        )

        self.declare_parameter(
            'resume_auto',
            True
        )

        self.declare_parameter(
            'rearm_after_sec',
            2.5
        )

        # GUIDED sırasında planlanan hedef bu süre boyunca
        # kaybolursa AUTO moduna dön.
        self.declare_parameter(
            'cardinal_loss_return_sec',
            1.0
        )

        # RED/GREEN iki ayrı YOLO detection mesajından sonra
        # doğrulanır.
        self.declare_parameter(
            'buoy_confirm_frames',
            2
        )

        # RED/GREEN kısa görüntü kaybı toleransı.
        self.declare_parameter(
            'buoy_lost_timeout_sec',
            1.5
        )

        self.declare_parameter(
            'require_supervisor_running',
            True
        )

        self.declare_parameter(
            'supervisor_timeout_sec',
            2.0
        )

        self.declare_parameter(
            'safety_mode',
            'HOLD'
        )

        # =====================================================
        # PARAMETRE DEĞERLERİ
        # =====================================================
        self.camera_hfov_deg = float(
            self.get_parameter(
                'camera_hfov_deg'
            ).value
        )

        self.safe_clearance_m = float(
            self.get_parameter(
                'safe_clearance_m'
            ).value
        )

        self.approach_distance_m = float(
            self.get_parameter(
                'approach_distance_m'
            ).value
        )

        self.exit_distance_m = float(
            self.get_parameter(
                'exit_distance_m'
            ).value
        )

        self.minimum_target_distance_m = float(
            self.get_parameter(
                'minimum_target_distance_m'
            ).value
        )

        self.maximum_target_distance_m = float(
            self.get_parameter(
                'maximum_target_distance_m'
            ).value
        )

        self.plan_sample_count = max(
            1,
            int(
                self.get_parameter(
                    'plan_sample_count'
                ).value
            )
        )

        self.input_timeout_sec = float(
            self.get_parameter(
                'input_timeout_sec'
            ).value
        )

        self.gps_timeout_sec = float(
            self.get_parameter(
                'gps_timeout_sec'
            ).value
        )

        self.reach_radius_m = float(
            self.get_parameter(
                'reach_radius_m'
            ).value
        )

        self.publish_hz = float(
            self.get_parameter(
                'publish_hz'
            ).value
        )

        if self.publish_hz <= 0.0:
            self.publish_hz = 5.0

        self.control_enabled = bool(
            self.get_parameter(
                'control_enabled'
            ).value
        )

        self.resume_auto = bool(
            self.get_parameter(
                'resume_auto'
            ).value
        )

        self.rearm_after_sec = float(
            self.get_parameter(
                'rearm_after_sec'
            ).value
        )

        self.cardinal_loss_return_sec = max(
            0.1,
            float(
                self.get_parameter(
                    'cardinal_loss_return_sec'
                ).value
            )
        )

        self.buoy_confirm_frames = max(
            1,
            int(
                self.get_parameter(
                    'buoy_confirm_frames'
                ).value
            )
        )

        self.buoy_lost_timeout_sec = max(
            0.1,
            float(
                self.get_parameter(
                    'buoy_lost_timeout_sec'
                ).value
            )
        )

        self.require_supervisor_running = bool(
            self.get_parameter(
                'require_supervisor_running'
            ).value
        )

        self.supervisor_timeout_sec = float(
            self.get_parameter(
                'supervisor_timeout_sec'
            ).value
        )

        self.safety_mode = str(
            self.get_parameter(
                'safety_mode'
            ).value
        ).strip().upper()

        if not self.safety_mode:
            self.safety_mode = 'HOLD'

        # =====================================================
        # CARDINAL GÜVENLİ YÖNLERİ
        # =====================================================
        self.safe_vectors = {
            'north': (1.0, 0.0),
            'east': (0.0, 1.0),
            'south': (-1.0, 0.0),
            'west': (0.0, -1.0),
        }

        # =====================================================
        # CARDINAL VERİLERİ
        # =====================================================
        self.cardinal_active = False
        self.cardinal_marker = 'none'
        self.cardinal_offset_x = 0.0

        self.active_stamp = None
        self.marker_stamp = None
        self.offset_stamp = None

        # =====================================================
        # TARGET SELECTOR VERİLERİ
        # =====================================================
        self.raw_target_found = False
        self.raw_target_class = 'none'
        self.raw_target_offset_x = 0.0

        self.raw_target_found_stamp = None
        self.raw_target_class_stamp = None
        self.raw_target_offset_stamp = None

        # =====================================================
        # RED/GREEN DOĞRULAMA
        # =====================================================
        self.buoy_candidate_class = 'none'
        self.buoy_candidate_count = 0

        self.buoy_confirmed_class = 'none'

        self.buoy_last_detection_stamp = None
        self.buoy_last_detection_sequence = -1

        self.detection_sequence = 0

        # =====================================================
        # ORTAK HEDEF
        # =====================================================
        self.detected_marker = 'none'
        self.detected_offset_x = 0.0

        self.target_distance_m = math.nan
        self.distance_stamp = None

        self.distance_sequence = 0
        self.last_collected_distance_sequence = -1

        # =====================================================
        # MAVROS / SUPERVISOR
        # =====================================================
        self.gps = None
        self.heading_deg = math.nan
        self.fcu_state = State()

        self.gps_stamp = None
        self.heading_stamp = None
        self.fcu_stamp = None

        self.supervisor_state = 'UNKNOWN'
        self.supervisor_stamp = None

        self.safety_reason = ''

        # =====================================================
        # PLAN
        # =====================================================
        self.samples = deque(
            maxlen=self.plan_sample_count
        )

        self.sample_marker = 'none'

        self.plan_locked = False
        self.planned_marker = 'none'

        self.marker_position = None
        self.approach_target = None
        self.exit_target = None
        self.current_target = None

        self.phase = 'NONE'
        self.state = 'STARTING'

        self.guidance_engaged = False
        self.abort_latched = False

        self.complete_time = None

        self.target_clear_since = None
        self.guided_target_lost_since = None

        self.mode_request_pending = False
        self.requested_mode = ''
        self.last_mode_request_time = -100.0

        # =====================================================
        # SUBSCRIPTIONS - CARDINAL
        # =====================================================
        self.active_sub = self.create_subscription(
            Bool,
            '/cardinal/active',
            self.active_callback,
            qos_profile_sensor_data
        )

        self.marker_sub = self.create_subscription(
            String,
            '/cardinal/marker',
            self.marker_callback,
            qos_profile_sensor_data
        )

        self.offset_sub = self.create_subscription(
            Float32,
            '/cardinal/offset_x',
            self.offset_callback,
            qos_profile_sensor_data
        )

        # =====================================================
        # SUBSCRIPTIONS - TARGET SELECTOR
        # =====================================================
        self.raw_target_found_sub = (
            self.create_subscription(
                Bool,
                '/selected_target_found',
                self.raw_target_found_callback,
                qos_profile_sensor_data
            )
        )

        self.raw_target_class_sub = (
            self.create_subscription(
                String,
                '/selected_target_class',
                self.raw_target_class_callback,
                qos_profile_sensor_data
            )
        )

        self.raw_target_offset_sub = (
            self.create_subscription(
                Float32,
                '/selected_target_offset_x',
                self.raw_target_offset_callback,
                qos_profile_sensor_data
            )
        )

        # =====================================================
        # YOLO DETECTIONS
        # =====================================================
        self.detections_sub = (
            self.create_subscription(
                String,
                '/detections',
                self.detections_callback,
                10
            )
        )

        # Launch remapping:
        #
        # /target_distance
        # ->
        # /selected_target_distance
        #
        self.distance_sub = self.create_subscription(
            Float32,
            '/target_distance',
            self.distance_callback,
            qos_profile_sensor_data
        )

        # =====================================================
        # MAVROS
        # =====================================================
        self.gps_sub = self.create_subscription(
            NavSatFix,
            '/mavros/global_position/global',
            self.gps_callback,
            qos_profile_sensor_data
        )

        self.heading_sub = self.create_subscription(
            Float64,
            '/mavros/global_position/compass_hdg',
            self.heading_callback,
            qos_profile_sensor_data
        )

        self.fcu_state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.fcu_state_callback,
            qos_profile_sensor_data
        )

        # =====================================================
        # SUPERVISOR
        # =====================================================
        self.supervisor_sub = (
            self.create_subscription(
                String,
                '/task_supervisor/state',
                self.supervisor_callback,
                10
            )
        )

        # =====================================================
        # PUBLISHERS
        # =====================================================
        self.state_pub = self.create_publisher(
            String,
            '/task1_guidance/state',
            10
        )

        self.status_pub = self.create_publisher(
            String,
            '/task1_guidance/status',
            10
        )

        self.plan_ready_pub = self.create_publisher(
            Bool,
            '/task1_guidance/plan_ready',
            10
        )

        self.marker_position_pub = (
            self.create_publisher(
                NavSatFix,
                '/task1_guidance/marker_position',
                10
            )
        )

        self.approach_target_pub = (
            self.create_publisher(
                NavSatFix,
                '/task1_guidance/approach_target',
                10
            )
        )

        self.exit_target_pub = (
            self.create_publisher(
                NavSatFix,
                '/task1_guidance/exit_target',
                10
            )
        )

        self.current_target_pub = (
            self.create_publisher(
                NavSatFix,
                '/task1_guidance/current_target',
                10
            )
        )

        self.global_setpoint_pub = (
            self.create_publisher(
                GlobalPositionTarget,
                '/mavros/setpoint_raw/global',
                10
            )
        )

        # =====================================================
        # MAVROS SERVICE
        # =====================================================
        self.set_mode_client = self.create_client(
            SetMode,
            '/mavros/set_mode'
        )

        self.reset_service = self.create_service(
            Trigger,
            '/task1_guidance/reset',
            self.reset_callback
        )

        self.timer = self.create_timer(
            1.0 / self.publish_hz,
            self.guidance_loop
        )

        # =====================================================
        # LOG
        # =====================================================
        self.get_logger().info(
            'Task 1 Guidance Node started.'
        )

        self.get_logger().info(
            f'Control enabled: {self.control_enabled}'
        )

        self.get_logger().info(
            'Safe clearance: '
            f'{self.safe_clearance_m:.2f} m'
        )

        self.get_logger().info(
            f'Plan samples: {self.plan_sample_count}'
        )

        self.get_logger().info(
            'Buoy confirm frames: '
            f'{self.buoy_confirm_frames}'
        )

        self.get_logger().info(
            'Buoy lost timeout: '
            f'{self.buoy_lost_timeout_sec:.2f} s'
        )

        self.get_logger().info(
            'Supervisor gate: '
            f'{self.require_supervisor_running}'
        )

        self.get_logger().info(
            f'Safety mode: {self.safety_mode}'
        )

    # =========================================================
    # CARDINAL CALLBACKS
    # =========================================================
    def active_callback(self, msg):
        self.cardinal_active = bool(
            msg.data
        )

        self.active_stamp = (
            self.now_seconds()
        )

    def marker_callback(self, msg):
        self.cardinal_marker = str(
            msg.data
        ).strip().lower()

        self.marker_stamp = (
            self.now_seconds()
        )

    def offset_callback(self, msg):
        self.cardinal_offset_x = float(
            msg.data
        )

        self.offset_stamp = (
            self.now_seconds()
        )

    # =========================================================
    # TARGET SELECTOR CALLBACKS
    # =========================================================
    def raw_target_found_callback(
        self,
        msg
    ):
        self.raw_target_found = bool(
            msg.data
        )

        self.raw_target_found_stamp = (
            self.now_seconds()
        )

    def raw_target_class_callback(
        self,
        msg
    ):
        self.raw_target_class = str(
            msg.data
        ).strip().lower()

        self.raw_target_class_stamp = (
            self.now_seconds()
        )

    def raw_target_offset_callback(
        self,
        msg
    ):
        self.raw_target_offset_x = float(
            msg.data
        )

        self.raw_target_offset_stamp = (
            self.now_seconds()
        )

    # =========================================================
    # YOLO DETECTION CALLBACK
    # =========================================================
    def detections_callback(self, msg):
        now = self.now_seconds()

        # Her /detections mesajı ayrı YOLO inference olarak
        # sayılır.
        self.detection_sequence += 1

        detected_buoys = []

        for raw_item in str(
            msg.data
        ).split('|'):

            class_match = (
                DETECTION_CLASS_PATTERN.search(
                    raw_item
                )
            )

            if class_match is None:
                continue

            class_name = (
                class_match.group(1)
                .strip()
                .lower()
                .replace('-', '_')
                .replace(' ', '_')
            )

            if class_name in VALID_BUOYS:
                detected_buoys.append(
                    class_name
                )

        # O detection mesajında renkli duba yok.
        if not detected_buoys:
            self.update_buoy_loss(
                now
            )
            return

        detected_class = None

        # Öncelik target_selector'ın seçtiği hedefte.
        if (
            self.raw_target_class
            in detected_buoys
        ):
            detected_class = (
                self.raw_target_class
            )

        # Sadece tek renkli duba varsa selector callback'i
        # bir kare geriden geliyor olsa da başlayabiliriz.
        elif len(
            set(detected_buoys)
        ) == 1:
            detected_class = (
                detected_buoys[0]
            )

        # Aynı karede RED ve GREEN varsa ama selector
        # hangisini seçtiğini henüz bildirmemişse yanlış
        # hedef saymayacağız.
        if detected_class is None:
            return

        # Selector başka bir hedefe kilitliyse red/green
        # confirmation ilerletme.
        if (
            self.raw_target_class
            not in VALID_BUOYS
            and self.raw_target_class
            != 'none'
        ):
            return

        same_candidate = (
            detected_class
            == self.buoy_candidate_class
        )

        within_timeout = (
            self.buoy_last_detection_stamp
            is not None
            and (
                now
                - self.buoy_last_detection_stamp
            )
            <= self.buoy_lost_timeout_sec
        )

        new_detection_message = (
            self.detection_sequence
            != self.buoy_last_detection_sequence
        )

        if (
            same_candidate
            and within_timeout
            and new_detection_message
        ):
            self.buoy_candidate_count += 1

        else:
            self.buoy_candidate_class = (
                detected_class
            )

            self.buoy_candidate_count = 1

        self.buoy_last_detection_stamp = (
            now
        )

        self.buoy_last_detection_sequence = (
            self.detection_sequence
        )

        if (
            self.buoy_candidate_count
            >= self.buoy_confirm_frames
        ):
            first_confirmation = (
                self.buoy_confirmed_class
                != detected_class
            )

            self.buoy_confirmed_class = (
                detected_class
            )

            if first_confirmation:
                self.get_logger().info(
                    'Buoy confirmed after '
                    f'{self.buoy_confirm_frames} '
                    'detections: '
                    f'{detected_class.upper()}'
                )

    # =========================================================
    # RED/GREEN LOSS
    # =========================================================
    def update_buoy_loss(
        self,
        now=None
    ):
        if now is None:
            now = self.now_seconds()

        if (
            self.buoy_last_detection_stamp
            is None
        ):
            return

        age = (
            now
            - self.buoy_last_detection_stamp
        )

        if (
            age
            <= self.buoy_lost_timeout_sec
        ):
            return

        if (
            self.buoy_confirmed_class
            != 'none'
        ):
            self.get_logger().info(
                'Buoy lost: '
                f'{self.buoy_confirmed_class.upper()}'
            )

        self.reset_buoy_confirmation()

    def reset_buoy_confirmation(
        self
    ):
        self.buoy_candidate_class = (
            'none'
        )

        self.buoy_candidate_count = 0

        self.buoy_confirmed_class = (
            'none'
        )

        self.buoy_last_detection_stamp = (
            None
        )

        self.buoy_last_detection_sequence = (
            -1
        )

    # =========================================================
    # HEDEF AKTİF Mİ?
    # =========================================================
    def cardinal_target_is_active(
        self
    ):
        return (
            self.is_fresh(
                self.active_stamp,
                self.input_timeout_sec
            )
            and self.cardinal_active
            and self.is_fresh(
                self.marker_stamp,
                self.input_timeout_sec
            )
            and (
                self.cardinal_marker
                in self.safe_vectors
            )
            and self.is_fresh(
                self.offset_stamp,
                self.input_timeout_sec
            )
        )

    def buoy_target_is_active(
        self
    ):
        self.update_buoy_loss()

        if (
            self.buoy_confirmed_class
            not in VALID_BUOYS
        ):
            return False

        if (
            self.buoy_last_detection_stamp
            is None
        ):
            return False

        if (
            self.now_seconds()
            - self.buoy_last_detection_stamp
        ) > self.buoy_lost_timeout_sec:
            return False

        if not self.is_fresh(
            self.raw_target_found_stamp,
            self.input_timeout_sec
        ):
            return False

        if not self.raw_target_found:
            return False

        if not self.is_fresh(
            self.raw_target_class_stamp,
            self.input_timeout_sec
        ):
            return False

        if (
            self.raw_target_class
            != self.buoy_confirmed_class
        ):
            return False

        if not self.is_fresh(
            self.raw_target_offset_stamp,
            self.input_timeout_sec
        ):
            return False

        return True

    def resolve_visible_target(
        self
    ):
        # Öncelik cardinal.
        if self.cardinal_target_is_active():
            return (
                self.cardinal_marker,
                self.cardinal_offset_x,
            )

        if self.buoy_target_is_active():
            return (
                self.buoy_confirmed_class,
                self.raw_target_offset_x,
            )

        return None

    def planned_target_is_active(
        self
    ):
        if (
            self.planned_marker
            in self.safe_vectors
        ):
            return (
                self.cardinal_target_is_active()
                and (
                    self.cardinal_marker
                    == self.planned_marker
                )
            )

        if (
            self.planned_marker
            in VALID_BUOYS
        ):
            return (
                self.buoy_target_is_active()
                and (
                    self.buoy_confirmed_class
                    == self.planned_marker
                )
            )

        return False

    # =========================================================
    # MESAFE / GPS / HEADING CALLBACKS
    # =========================================================
    def distance_callback(
        self,
        msg
    ):
        self.target_distance_m = float(
            msg.data
        )

        self.distance_stamp = (
            self.now_seconds()
        )

        self.distance_sequence += 1

    def gps_callback(
        self,
        msg
    ):
        self.gps = msg

        self.gps_stamp = (
            self.now_seconds()
        )

    def heading_callback(
        self,
        msg
    ):
        self.heading_deg = (
            float(msg.data)
            % 360.0
        )

        self.heading_stamp = (
            self.now_seconds()
        )

    def fcu_state_callback(
        self,
        msg
    ):
        previous_mode = (
            self.fcu_state.mode
        )

        self.fcu_state = msg
        self.fcu_stamp = (
            self.now_seconds()
        )

        # Operatör GUIDED'dan başka moda geçerse sistemi
        # tekrar GUIDED'a zorlamayacağız.
        if (
            self.guidance_engaged
            and self.phase
            not in (
                'COMPLETE',
                'NONE',
            )
            and previous_mode
            == 'GUIDED'
            and msg.mode
            != 'GUIDED'
        ):
            self.abort_latched = True

            self.get_logger().warning(
                'Manual mode change detected: '
                f'GUIDED -> {msg.mode}. '
                'Guidance aborted.'
            )

    def supervisor_callback(
        self,
        msg
    ):
        self.supervisor_state = str(
            msg.data
        ).strip().upper()

        self.supervisor_stamp = (
            self.now_seconds()
        )

    # =========================================================
    # SUPERVISOR
    # =========================================================
    def supervisor_is_fresh(
        self
    ):
        return self.is_fresh(
            self.supervisor_stamp,
            self.supervisor_timeout_sec
        )

    def supervisor_allows_takeover(
        self
    ):
        if not (
            self.require_supervisor_running
        ):
            return True

        if not (
            self.supervisor_is_fresh()
        ):
            return False

        if not self.guidance_engaged:
            return (
                self.supervisor_state
                == 'RUNNING'
            )

        # Guidance kendi AUTO->GUIDED geçişini yaptıktan
        # sonra supervisor PAUSED olabilir.
        return (
            self.supervisor_state
            in (
                'RUNNING',
                'PAUSED',
            )
        )

    # =========================================================
    # SAFETY
    # =========================================================
    def trigger_safety_stop(
        self,
        reason
    ):
        first_trigger = (
            not self.abort_latched
        )

        self.abort_latched = True
        self.safety_reason = str(
            reason
        )

        self.set_state(
            'SAFETY_STOP_'
            + self.safety_reason
        )

        if first_trigger:
            self.get_logger().error(
                'Guidance safety stop: '
                f'{self.safety_reason}'
            )

        if (
            self.fcu_state.connected
            and self.fcu_state.mode
            == 'GUIDED'
        ):
            self.request_mode(
                self.safety_mode
            )

    # =========================================================
    # ANA LOOP
    # =========================================================
    def guidance_loop(self):
        # Runtime param set gerçekten etkili olsun.
        self.control_enabled = bool(
            self.get_parameter(
                'control_enabled'
            ).value
        )

        self.update_buoy_loss()

        if not self.plan_locked:
            input_state = (
                self.check_planning_inputs()
            )

            if input_state is not None:
                self.set_state(
                    input_state
                )

                self.publish_outputs()
                return

            self.collect_marker_sample()

            self.publish_outputs()
            return

        self.handle_locked_plan()

        self.publish_outputs()

    # =========================================================
    # PLANLAMA GİRİŞLERİ
    # =========================================================
    def check_planning_inputs(
        self
    ):
        if self.gps is None:
            return 'WAIT_GPS'

        if not self.is_fresh(
            self.gps_stamp,
            self.gps_timeout_sec
        ):
            return 'WAIT_GPS'

        if (
            self.gps.status.status
            < 0
        ):
            return 'WAIT_GPS_FIX'

        if not math.isfinite(
            self.gps.latitude
        ):
            return 'WAIT_GPS_FIX'

        if not math.isfinite(
            self.gps.longitude
        ):
            return 'WAIT_GPS_FIX'

        if not self.is_fresh(
            self.heading_stamp,
            self.gps_timeout_sec
        ):
            return 'WAIT_HEADING'

        if not math.isfinite(
            self.heading_deg
        ):
            return 'WAIT_HEADING'

        visible_target = (
            self.resolve_visible_target()
        )

        if visible_target is None:
            self.detected_marker = (
                'none'
            )

            self.detected_offset_x = (
                0.0
            )

            return 'SEARCH_MARKER'

        (
            self.detected_marker,
            self.detected_offset_x,
        ) = visible_target

        if not self.is_fresh(
            self.distance_stamp,
            self.input_timeout_sec
        ):
            return 'WAIT_TARGET_DISTANCE'

        if not math.isfinite(
            self.target_distance_m
        ):
            return (
                'INVALID_TARGET_DISTANCE'
            )

        if (
            self.target_distance_m
            < self.minimum_target_distance_m
        ):
            return 'TARGET_TOO_CLOSE'

        if (
            self.target_distance_m
            > self.maximum_target_distance_m
        ):
            return 'TARGET_TOO_FAR'

        return None

    # =========================================================
    # PLAN SAMPLE
    # =========================================================
    def collect_marker_sample(
        self
    ):
        if (
            self.distance_sequence
            == self.last_collected_distance_sequence
        ):
            self.set_state(
                'COLLECTING_SAMPLES'
            )
            return

        self.last_collected_distance_sequence = (
            self.distance_sequence
        )

        if (
            self.sample_marker
            != self.detected_marker
        ):
            self.clear_samples()

            self.sample_marker = (
                self.detected_marker
            )

        normalized_offset = max(
            -1.0,
            min(
                1.0,
                self.detected_offset_x
            )
        )

        camera_angle_offset_deg = (
            normalized_offset
            * self.camera_hfov_deg
            * 0.5
        )

        marker_bearing_deg = (
            self.heading_deg
            + camera_angle_offset_deg
        ) % 360.0

        marker_bearing_rad = (
            math.radians(
                marker_bearing_deg
            )
        )

        marker_north_m = (
            self.target_distance_m
            * math.cos(
                marker_bearing_rad
            )
        )

        marker_east_m = (
            self.target_distance_m
            * math.sin(
                marker_bearing_rad
            )
        )

        (
            marker_lat,
            marker_lon,
        ) = self.offset_gps(
            self.gps.latitude,
            self.gps.longitude,
            marker_north_m,
            marker_east_m
        )

        self.samples.append({
            'latitude': marker_lat,
            'longitude': marker_lon,
            'bearing_deg': marker_bearing_deg,
            'vehicle_heading_deg':
                self.heading_deg,
            'distance_m':
                self.target_distance_m,
        })

        self.set_state(
            'COLLECTING_SAMPLES'
        )

        self.get_logger().info(
            'Planning sample '
            f'{len(self.samples)}/'
            f'{self.plan_sample_count} | '
            f'Marker: '
            f'{self.detected_marker} | '
            f'Distance: '
            f'{self.target_distance_m:.2f} m | '
            f'Bearing: '
            f'{marker_bearing_deg:.1f} deg'
        )

        if (
            len(self.samples)
            >= self.plan_sample_count
        ):
            self.lock_plan()

    # =========================================================
    # PLAN OLUŞTURMA
    # =========================================================
    def lock_plan(self):
        if not self.samples:
            self.set_state(
                'SEARCH_MARKER'
            )
            return

        marker_lat = statistics.median(
            sample['latitude']
            for sample in self.samples
        )

        marker_lon = statistics.median(
            sample['longitude']
            for sample in self.samples
        )

        course_bearing_deg = (
            self.circular_mean_degrees(
                sample['bearing_deg']
                for sample
                in self.samples
            )
        )

        # =====================================================
        # CARDINAL
        # =====================================================
        if (
            self.detected_marker
            in self.safe_vectors
        ):
            (
                safe_north,
                safe_east,
            ) = self.safe_vectors[
                self.detected_marker
            ]

            course_rad = math.radians(
                course_bearing_deg
            )

            forward_north = math.cos(
                course_rad
            )

            forward_east = math.sin(
                course_rad
            )

            tangent_1_north = (
                -safe_east
            )

            tangent_1_east = (
                safe_north
            )

            tangent_2_north = (
                -tangent_1_north
            )

            tangent_2_east = (
                -tangent_1_east
            )

            alignment_1 = (
                tangent_1_north
                * forward_north
                + tangent_1_east
                * forward_east
            )

            alignment_2 = (
                tangent_2_north
                * forward_north
                + tangent_2_east
                * forward_east
            )

            if (
                alignment_1
                >= alignment_2
            ):
                passage_north = (
                    tangent_1_north
                )

                passage_east = (
                    tangent_1_east
                )

            else:
                passage_north = (
                    tangent_2_north
                )

                passage_east = (
                    tangent_2_east
                )

            plan_type = (
                'CARDINAL'
            )

        # =====================================================
        # RED / GREEN
        #
        # RED:
        #   sancak / sağ
        #
        # GREEN:
        #   iskele / sol
        # =====================================================
        elif (
            self.detected_marker
            in VALID_BUOYS
        ):
            vehicle_course_deg = (
                self.circular_mean_degrees(
                    sample[
                        'vehicle_heading_deg'
                    ]
                    for sample
                    in self.samples
                )
            )

            vehicle_course_rad = (
                math.radians(
                    vehicle_course_deg
                )
            )

            passage_north = math.cos(
                vehicle_course_rad
            )

            passage_east = math.sin(
                vehicle_course_rad
            )

            if (
                self.detected_marker
                == 'red'
            ):
                # İlerleme doğrultusunun SAĞI.
                safe_north = (
                    -passage_east
                )

                safe_east = (
                    passage_north
                )

                plan_type = (
                    'RED_STARBOARD'
                )

            else:
                # İlerleme doğrultusunun SOLU.
                safe_north = (
                    passage_east
                )

                safe_east = (
                    -passage_north
                )

                plan_type = (
                    'GREEN_PORT'
                )

        else:
            self.get_logger().error(
                'Unsupported marker: '
                f'{self.detected_marker}'
            )

            self.clear_samples()

            self.set_state(
                'WAIT_MARKER_CLASS'
            )
            return

        # =====================================================
        # APPROACH / EXIT
        # =====================================================
        approach_north = (
            safe_north
            * self.safe_clearance_m
            - passage_north
            * self.approach_distance_m
        )

        approach_east = (
            safe_east
            * self.safe_clearance_m
            - passage_east
            * self.approach_distance_m
        )

        exit_north = (
            safe_north
            * self.safe_clearance_m
            + passage_north
            * self.exit_distance_m
        )

        exit_east = (
            safe_east
            * self.safe_clearance_m
            + passage_east
            * self.exit_distance_m
        )

        (
            approach_lat,
            approach_lon,
        ) = self.offset_gps(
            marker_lat,
            marker_lon,
            approach_north,
            approach_east
        )

        (
            exit_lat,
            exit_lon,
        ) = self.offset_gps(
            marker_lat,
            marker_lon,
            exit_north,
            exit_east
        )

        self.marker_position = (
            marker_lat,
            marker_lon
        )

        self.approach_target = (
            approach_lat,
            approach_lon
        )

        self.exit_target = (
            exit_lat,
            exit_lon
        )

        self.current_target = (
            self.approach_target
        )

        self.planned_marker = (
            self.detected_marker
        )

        self.plan_locked = True
        self.phase = 'APPROACH'

        self.target_clear_since = None
        self.guided_target_lost_since = None

        self.set_state(
            'PLAN_READY'
        )

        self.get_logger().info(
            'Task 1 passage plan locked.'
        )

        self.get_logger().info(
            f'Plan type: {plan_type}'
        )

        self.get_logger().info(
            'Marker: '
            f'{self.planned_marker.upper()}'
        )

        self.get_logger().info(
            'Marker GPS: '
            f'{marker_lat:.8f}, '
            f'{marker_lon:.8f}'
        )

        self.get_logger().info(
            'Approach GPS: '
            f'{approach_lat:.8f}, '
            f'{approach_lon:.8f}'
        )

        self.get_logger().info(
            'Exit GPS: '
            f'{exit_lat:.8f}, '
            f'{exit_lon:.8f}'
        )

    # =========================================================
    # KİLİTLİ PLAN
    # =========================================================
    def handle_locked_plan(self):

        # Runtime'da control_enabled=false yapılırsa
        # araç GUIDED'da bırakılmaz.
        if not self.control_enabled:

            if (
                self.fcu_state.connected
                and self.fcu_state.mode
                == 'GUIDED'
                and self.resume_auto
            ):
                # AUTO geçişinin manual abort sayılmaması için.
                self.phase = 'COMPLETE'

                self.complete_time = (
                    self.now_seconds()
                )

                self.set_state(
                    'RETURNING_AUTO'
                )

                self.request_mode(
                    'AUTO'
                )
                return

            self.current_target = (
                self.approach_target
            )

            self.set_state(
                'PLAN_READY_DRY_RUN'
            )
            return

        if self.abort_latched:
            self.set_state(
                'ABORTED_'
                + (
                    self.safety_reason
                    if self.safety_reason
                    else 'MODE_CHANGE'
                )
            )
            return

        if not (
            self.fcu_state.connected
        ):
            if self.guidance_engaged:
                self.trigger_safety_stop(
                    'FCU_LOST'
                )
            else:
                self.set_state(
                    'WAIT_FCU'
                )

            return

        if not self.is_fresh(
            self.gps_stamp,
            self.gps_timeout_sec
        ):
            if self.guidance_engaged:
                self.trigger_safety_stop(
                    'GPS_LOST'
                )
            else:
                self.set_state(
                    'WAIT_GPS'
                )

            return

        # COMPLETE supervisor kontrolünden önce.
        if self.phase == 'COMPLETE':
            self.handle_complete_phase()
            return

        if not (
            self.fcu_state.armed
        ):
            self.set_state(
                'WAIT_ARMED'
            )
            return

        # AUTO -> GUIDED sonrası supervisor PAUSED olabilir.
        # Önce GUIDED mode'u confirmation olarak kaydet.
        if (
            not self.guidance_engaged
            and self.fcu_state.mode
            == 'GUIDED'
        ):
            self.guidance_engaged = True

            self.guided_target_lost_since = (
                None
            )

            self.get_logger().info(
                'GUIDED mode confirmed.'
            )

        if not (
            self.supervisor_allows_takeover()
        ):
            if self.guidance_engaged:
                self.trigger_safety_stop(
                    'SUPERVISOR_PERMISSION_LOST'
                )
            else:
                self.set_state(
                    'WAIT_SUPERVISOR_RUNNING'
                )

            return

        # Henüz GUIDED devralınmadı.
        if not self.guidance_engaged:

            if (
                self.fcu_state.mode
                == 'AUTO'
            ):
                self.set_state(
                    'REQUESTING_GUIDED'
                )

                self.request_mode(
                    'GUIDED'
                )
                return

            self.set_state(
                'WAIT_AUTO_MODE'
            )
            return

        if (
            self.fcu_state.mode
            != 'GUIDED'
        ):
            self.trigger_safety_stop(
                'MODE_CHANGE'
            )
            return

        # =====================================================
        # GUIDED HEDEF KAYBI
        # =====================================================
        if (
            self.planned_target_is_active()
        ):
            self.guided_target_lost_since = (
                None
            )

        else:
            if (
                self.guided_target_lost_since
                is None
            ):
                self.guided_target_lost_since = (
                    self.now_seconds()
                )

                self.get_logger().info(
                    'Planned target lost during '
                    'GUIDED. '
                    'AUTO return timer started.'
                )

            clear_age = (
                self.now_seconds()
                - self.guided_target_lost_since
            )

            if (
                clear_age
                >= self.cardinal_loss_return_sec
            ):
                self.phase = (
                    'COMPLETE'
                )

                self.complete_time = (
                    self.now_seconds()
                )

                self.get_logger().info(
                    'Planned target lost '
                    'continuously for '
                    f'{clear_age:.2f} s. '
                    'Returning to AUTO.'
                )

                self.set_state(
                    'RETURNING_AUTO'
                )

                self.request_mode(
                    'AUTO'
                )
                return

        # =====================================================
        # SETPOINT
        # =====================================================
        if self.phase == 'APPROACH':

            self.current_target = (
                self.approach_target
            )

            self.set_state(
                'GUIDING_APPROACH'
            )

        elif self.phase == 'EXIT':

            self.current_target = (
                self.exit_target
            )

            self.set_state(
                'GUIDING_EXIT'
            )

        else:
            self.trigger_safety_stop(
                'INVALID_PHASE'
            )
            return

        self.publish_global_setpoint(
            self.current_target
        )

        target_distance = (
            self.distance_between_gps(
                self.gps.latitude,
                self.gps.longitude,
                self.current_target[0],
                self.current_target[1]
            )
        )

        if (
            target_distance
            <= self.reach_radius_m
        ):
            if (
                self.phase
                == 'APPROACH'
            ):
                self.phase = (
                    'EXIT'
                )

                self.current_target = (
                    self.exit_target
                )

                self.get_logger().info(
                    'Approach target reached. '
                    'Switching to exit target.'
                )

            elif (
                self.phase
                == 'EXIT'
            ):
                self.phase = (
                    'COMPLETE'
                )

                self.complete_time = (
                    self.now_seconds()
                )

                self.get_logger().info(
                    'Marker passage completed.'
                )

    # =========================================================
    # COMPLETE / AUTO / REARM
    # =========================================================
    def handle_complete_phase(
        self
    ):
        self.current_target = (
            self.exit_target
        )

        if not self.resume_auto:
            self.set_state(
                'COMPLETE'
            )
            return

        if (
            self.fcu_state.mode
            == 'GUIDED'
        ):
            self.set_state(
                'RETURNING_AUTO'
            )

            self.request_mode(
                'AUTO'
            )
            return

        if (
            self.fcu_state.mode
            not in (
                'AUTO',
                '',
            )
        ):
            self.set_state(
                'COMPLETE_MANUAL_OVERRIDE'
            )

        else:
            self.set_state(
                'WAIT_MARKER_CLEAR'
            )

        if (
            self.planned_target_is_active()
        ):
            self.target_clear_since = (
                None
            )

            self.set_state(
                'WAIT_MARKER_CLEAR'
            )
            return

        if (
            self.target_clear_since
            is None
        ):
            self.target_clear_since = (
                self.now_seconds()
            )

            self.set_state(
                'WAIT_MARKER_CLEAR'
            )
            return

        clear_age = (
            self.now_seconds()
            - self.target_clear_since
        )

        if (
            clear_age
            < self.rearm_after_sec
        ):
            self.set_state(
                'WAIT_MARKER_CLEAR'
            )
            return

        self.get_logger().info(
            'Target continuously clear. '
            'Guidance rearmed '
            'for next marker.'
        )

        self.reset_plan()

    # =========================================================
    # MAVROS SETPOINT
    # =========================================================
    def publish_global_setpoint(
        self,
        target
    ):
        if not self.control_enabled:
            return

        if target is None:
            return

        msg = GlobalPositionTarget()

        msg.header.stamp = (
            self.get_clock()
            .now()
            .to_msg()
        )

        msg.header.frame_id = (
            'wgs84'
        )

        # MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        msg.coordinate_frame = 6

        # Sadece latitude / longitude kullan.
        msg.type_mask = 3580

        msg.latitude = float(
            target[0]
        )

        msg.longitude = float(
            target[1]
        )

        msg.altitude = 0.0

        self.global_setpoint_pub.publish(
            msg
        )

    # =========================================================
    # MODE REQUEST
    # =========================================================
    def request_mode(
        self,
        mode_name
    ):
        now = self.now_seconds()

        if self.mode_request_pending:
            return

        if (
            now
            - self.last_mode_request_time
        ) < 2.0:
            return

        if not (
            self.set_mode_client
            .service_is_ready()
        ):
            self.set_state(
                'WAIT_SET_MODE_SERVICE'
            )
            return

        request = SetMode.Request()

        request.base_mode = 0
        request.custom_mode = (
            mode_name
        )

        self.mode_request_pending = (
            True
        )

        self.requested_mode = (
            mode_name
        )

        self.last_mode_request_time = (
            now
        )

        future = (
            self.set_mode_client
            .call_async(
                request
            )
        )

        future.add_done_callback(
            self.mode_response_callback
        )

    def mode_response_callback(
        self,
        future
    ):
        self.mode_request_pending = (
            False
        )

        try:
            response = (
                future.result()
            )

            if response.mode_sent:

                self.get_logger().info(
                    'Mode request sent: '
                    f'{self.requested_mode}'
                )

            else:
                self.get_logger().warning(
                    'Mode request rejected: '
                    f'{self.requested_mode}'
                )

        except Exception as error:

            self.get_logger().error(
                'SetMode service error: '
                f'{error}'
            )

    # =========================================================
    # OUTPUTS
    # =========================================================
    def publish_outputs(self):

        state_msg = String()
        state_msg.data = self.state

        self.state_pub.publish(
            state_msg
        )

        ready_msg = Bool()
        ready_msg.data = (
            self.plan_locked
        )

        self.plan_ready_pub.publish(
            ready_msg
        )

        if (
            self.marker_position
            is not None
        ):
            self.publish_navsat(
                self.marker_position_pub,
                self.marker_position
            )

        if (
            self.approach_target
            is not None
        ):
            self.publish_navsat(
                self.approach_target_pub,
                self.approach_target
            )

        if (
            self.exit_target
            is not None
        ):
            self.publish_navsat(
                self.exit_target_pub,
                self.exit_target
            )

        if (
            self.current_target
            is not None
        ):
            self.publish_navsat(
                self.current_target_pub,
                self.current_target
            )

        current_distance = None

        if (
            self.current_target
            is not None
            and self.gps
            is not None
            and math.isfinite(
                self.gps.latitude
            )
            and math.isfinite(
                self.gps.longitude
            )
        ):
            current_distance = (
                self.distance_between_gps(
                    self.gps.latitude,
                    self.gps.longitude,
                    self.current_target[0],
                    self.current_target[1]
                )
            )

        status = {
            'state':
                self.state,

            'phase':
                self.phase,

            'control_enabled':
                self.control_enabled,

            'require_supervisor_running':
                self.require_supervisor_running,

            'supervisor_state':
                self.supervisor_state,

            'supervisor_fresh':
                self.supervisor_is_fresh(),

            'safety_mode':
                self.safety_mode,

            'safety_reason':
                (
                    self.safety_reason
                    if self.safety_reason
                    else None
                ),

            'cardinal_loss_return_sec':
                self.cardinal_loss_return_sec,

            'guided_target_lost_age_sec':
                self.guided_target_lost_age(),

            'buoy_confirm_frames':
                self.buoy_confirm_frames,

            'buoy_lost_timeout_sec':
                self.buoy_lost_timeout_sec,

            'buoy_candidate_class':
                self.buoy_candidate_class,

            'buoy_candidate_count':
                self.buoy_candidate_count,

            'buoy_confirmed_class':
                self.buoy_confirmed_class,

            'selected_target_found':
                self.raw_target_found,

            'selected_target_class':
                self.raw_target_class,

            'plan_locked':
                self.plan_locked,

            'samples':
                len(self.samples),

            'required_samples':
                self.plan_sample_count,

            'detected_marker':
                self.detected_marker,

            'planned_marker':
                self.planned_marker,

            'target_distance_m':
                self.finite_or_none(
                    self.target_distance_m
                ),

            'heading_deg':
                self.finite_or_none(
                    self.heading_deg
                ),

            'offset_x':
                self.detected_offset_x,

            'fcu_connected':
                bool(
                    self.fcu_state.connected
                ),

            'armed':
                bool(
                    self.fcu_state.armed
                ),

            'mode':
                self.fcu_state.mode,

            'distance_to_guidance_target_m':
                self.finite_or_none(
                    current_distance
                ),

            'marker_position':
                self.position_to_json(
                    self.marker_position
                ),

            'approach_target':
                self.position_to_json(
                    self.approach_target
                ),

            'exit_target':
                self.position_to_json(
                    self.exit_target
                ),
        }

        status_msg = String()

        status_msg.data = (
            json.dumps(
                status,
                ensure_ascii=False
            )
        )

        self.status_pub.publish(
            status_msg
        )

    def publish_navsat(
        self,
        publisher,
        position
    ):
        msg = NavSatFix()

        msg.header.stamp = (
            self.get_clock()
            .now()
            .to_msg()
        )

        msg.header.frame_id = (
            'wgs84'
        )

        msg.latitude = float(
            position[0]
        )

        msg.longitude = float(
            position[1]
        )

        if (
            self.gps is not None
            and math.isfinite(
                self.gps.altitude
            )
        ):
            msg.altitude = float(
                self.gps.altitude
            )

        else:
            msg.altitude = 0.0

        publisher.publish(
            msg
        )

    # =========================================================
    # RESET
    # =========================================================
    def reset_callback(
        self,
        request,
        response
    ):
        del request

        if (
            self.control_enabled
            and self.fcu_state.connected
            and self.fcu_state.mode
            == 'GUIDED'
            and self.resume_auto
        ):
            self.request_mode(
                'AUTO'
            )

        self.reset_plan()

        response.success = True

        response.message = (
            'Task 1 guidance plan reset.'
        )

        return response

    def reset_plan(self):
        self.clear_samples()

        self.plan_locked = False
        self.planned_marker = 'none'

        self.detected_marker = 'none'
        self.detected_offset_x = 0.0

        self.marker_position = None
        self.approach_target = None
        self.exit_target = None
        self.current_target = None

        self.phase = 'NONE'

        self.guidance_engaged = False
        self.abort_latched = False

        self.safety_reason = ''
        self.complete_time = None

        self.target_clear_since = None
        self.guided_target_lost_since = None

        self.reset_buoy_confirmation()

        self.set_state(
            'SEARCH_MARKER'
        )

    def clear_samples(self):
        self.samples.clear()

        self.sample_marker = (
            'none'
        )

        self.last_collected_distance_sequence = (
            -1
        )

    # =========================================================
    # GPS MATH
    # =========================================================
    def offset_gps(
        self,
        latitude_deg,
        longitude_deg,
        north_m,
        east_m
    ):
        latitude_rad = (
            math.radians(
                latitude_deg
            )
        )

        delta_lat = (
            north_m
            / EARTH_RADIUS_M
        )

        cos_lat = (
            math.cos(
                latitude_rad
            )
        )

        if abs(
            cos_lat
        ) < 1e-9:
            cos_lat = 1e-9

        delta_lon = (
            east_m
            / (
                EARTH_RADIUS_M
                * cos_lat
            )
        )

        new_latitude = (
            latitude_deg
            + math.degrees(
                delta_lat
            )
        )

        new_longitude = (
            longitude_deg
            + math.degrees(
                delta_lon
            )
        )

        return (
            new_latitude,
            new_longitude
        )

    def distance_between_gps(
        self,
        lat1_deg,
        lon1_deg,
        lat2_deg,
        lon2_deg
    ):
        lat1 = math.radians(
            lat1_deg
        )

        lon1 = math.radians(
            lon1_deg
        )

        lat2 = math.radians(
            lat2_deg
        )

        lon2 = math.radians(
            lon2_deg
        )

        delta_lat = (
            lat2 - lat1
        )

        delta_lon = (
            lon2 - lon1
        )

        a = (
            math.sin(
                delta_lat / 2.0
            ) ** 2
            + math.cos(lat1)
            * math.cos(lat2)
            * math.sin(
                delta_lon / 2.0
            ) ** 2
        )

        c = (
            2.0
            * math.atan2(
                math.sqrt(a),
                math.sqrt(
                    max(
                        0.0,
                        1.0 - a
                    )
                )
            )
        )

        return (
            EARTH_RADIUS_M
            * c
        )

    def circular_mean_degrees(
        self,
        values
    ):
        values = list(
            values
        )

        if not values:
            return 0.0

        sin_sum = sum(
            math.sin(
                math.radians(
                    value
                )
            )
            for value in values
        )

        cos_sum = sum(
            math.cos(
                math.radians(
                    value
                )
            )
            for value in values
        )

        mean = math.degrees(
            math.atan2(
                sin_sum,
                cos_sum
            )
        )

        return (
            mean
            % 360.0
        )

    # =========================================================
    # HELPERS
    # =========================================================
    def now_seconds(self):
        return (
            self.get_clock()
            .now()
            .nanoseconds
            / 1_000_000_000.0
        )

    def is_fresh(
        self,
        stamp,
        timeout_sec
    ):
        if stamp is None:
            return False

        return (
            self.now_seconds()
            - stamp
        ) <= timeout_sec

    def guided_target_lost_age(
        self
    ):
        if (
            self.guided_target_lost_since
            is None
        ):
            return None

        age = (
            self.now_seconds()
            - self.guided_target_lost_since
        )

        return round(
            max(
                0.0,
                age
            ),
            3
        )

    def set_state(
        self,
        new_state
    ):
        if (
            new_state
            == self.state
        ):
            return

        old_state = (
            self.state
        )

        self.state = (
            new_state
        )

        self.get_logger().info(
            'State: '
            f'{old_state} '
            '-> '
            f'{new_state}'
        )

    @staticmethod
    def finite_or_none(
        value
    ):
        if value is None:
            return None

        if not math.isfinite(
            value
        ):
            return None

        return round(
            float(value),
            3
        )

    @staticmethod
    def position_to_json(
        position
    ):
        if position is None:
            return None

        return {
            'latitude': round(
                float(
                    position[0]
                ),
                8
            ),
            'longitude': round(
                float(
                    position[1]
                ),
                8
            ),
        }


def main(args=None):
    rclpy.init(
        args=args
    )

    node = Task1GuidanceNode()

    try:
        rclpy.spin(
            node
        )

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
