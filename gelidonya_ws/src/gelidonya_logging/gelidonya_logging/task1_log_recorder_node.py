#!/usr/bin/env python3

import json
import os
from datetime import datetime
from pathlib import Path

import rclpy
from mavros_msgs.msg import State, StatusText
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import qos_profile_rosout_default
from std_msgs.msg import Bool, Float32, String


class Task1LogRecorder(Node):

    LEVEL_NAMES = {
        10: 'DEBUG',
        20: 'INFO',
        30: 'WARN',
        40: 'ERROR',
        50: 'FATAL',
    }

    IMPORTANT_NODE_TOKENS = [
        'task1_guidance',
        'task_supervisor',
        'target_selector',
        'cardinal_tracker',
        'yolo_perception',
        'zed_distance',
        'zed_node',
        'mavros',
    ]

    EXPECTED_NODE_TOKENS = [
        'mavros',
        'zed_node',
        'yolo_perception_node',
        'zed_distance_node',
        'target_selector_node',
        'cardinal_tracker_node',
        'task_supervisor_node',
        'task1_guidance_node',
    ]

    def __init__(self):
        super().__init__('task1_log_recorder_node')

        self.declare_parameter(
            'log_dir',
            '/home/gelidonya_2/gelidonya/task1_logs'
        )
        self.declare_parameter(
            'health_check_period_sec',
            2.0
        )

        log_dir = Path(
            os.path.expanduser(
                str(self.get_parameter('log_dir').value)
            )
        )
        log_dir.mkdir(parents=True, exist_ok=True)

        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')

        self.log_path = log_dir / f'task1_{stamp}.log'
        self.log_file = self.log_path.open(
            mode='a',
            encoding='utf-8',
            buffering=1
        )

        latest_link = log_dir / 'latest.log'

        try:
            if latest_link.exists() or latest_link.is_symlink():
                latest_link.unlink()

            latest_link.symlink_to(self.log_path.name)
        except OSError:
            pass

        self.last_values = {}
        self.node_health = {}

        self.create_subscription(
            Log,
            '/rosout',
            self.rosout_callback,
            qos_profile_rosout_default
        )

        self.create_subscription(
            State,
            '/mavros/state',
            self.mavros_state_callback,
            20
        )

        self.create_subscription(
            StatusText,
            '/mavros/statustext/recv',
            self.statustext_callback,
            50
        )

        self.create_subscription(
            String,
            '/task_supervisor/state',
            lambda msg: self.record_change(
                '/task_supervisor/state',
                msg.data
            ),
            20
        )

        self.create_subscription(
            String,
            '/task1_guidance/state',
            lambda msg: self.record_change(
                '/task1_guidance/state',
                msg.data
            ),
            20
        )

        self.create_subscription(
            String,
            '/task1_guidance/status',
            lambda msg: self.record_change(
                '/task1_guidance/status',
                msg.data
            ),
            20
        )

        self.create_subscription(
            String,
            '/detections',
            lambda msg: self.record_change(
                '/detections',
                msg.data
            ),
            20
        )

        self.create_subscription(
            Bool,
            '/selected_target_found',
            lambda msg: self.record_change(
                '/selected_target_found',
                bool(msg.data)
            ),
            20
        )

        self.create_subscription(
            String,
            '/selected_target_class',
            lambda msg: self.record_change(
                '/selected_target_class',
                msg.data
            ),
            20
        )

        self.create_subscription(
            Float32,
            '/selected_target_distance',
            lambda msg: self.record_change(
                '/selected_target_distance',
                round(float(msg.data), 3)
            ),
            20
        )

        self.create_subscription(
            Bool,
            '/cardinal/confirmed',
            lambda msg: self.record_change(
                '/cardinal/confirmed',
                bool(msg.data)
            ),
            20
        )

        self.create_subscription(
            String,
            '/cardinal/class',
            lambda msg: self.record_change(
                '/cardinal/class',
                msg.data
            ),
            20
        )

        self.create_subscription(
            String,
            '/task1_logger/marker',
            self.marker_callback,
            20
        )

        self.status_publisher = self.create_publisher(
            String,
            '/task1_logger/status',
            10
        )

        health_period = max(
            1.0,
            float(
                self.get_parameter(
                    'health_check_period_sec'
                ).value
            )
        )

        self.create_timer(
            health_period,
            self.health_check_callback
        )

        self.create_timer(
            5.0,
            self.publish_status
        )

        self.write_log(
            level='INFO',
            category='LOGGER',
            source=self.get_name(),
            message='Task1 logger started',
            extra={
                'pid': os.getpid(),
                'log_file': str(self.log_path)
            }
        )

        self.get_logger().info(
            f'Log recording started: {self.log_path}'
        )

    def now_text(self):
        return datetime.now().astimezone().isoformat(
            timespec='milliseconds'
        )

    def write_log(
        self,
        level,
        category,
        source,
        message,
        extra=None
    ):
        if not isinstance(message, str):
            message = json.dumps(
                message,
                ensure_ascii=False,
                default=str
            )

        line = (
            f'{self.now_text()} | '
            f'{level:<5} | '
            f'{category:<18} | '
            f'{source} | '
            f'{message}'
        )

        if extra is not None:
            line += (
                ' | '
                + json.dumps(
                    extra,
                    ensure_ascii=False,
                    default=str
                )
            )

        try:
            self.log_file.write(line + '\n')
            self.log_file.flush()
        except Exception as exc:
            print(f'Logger write error: {exc}')

    def record_change(self, topic, value):
        previous = self.last_values.get(topic)

        if previous == value:
            return

        self.last_values[topic] = value

        self.write_log(
            level='INFO',
            category='TOPIC_CHANGE',
            source=topic,
            message=value,
            extra={'previous': previous}
        )

    def rosout_callback(self, msg):
        node_name = msg.name or 'unknown'

        if self.get_name() in node_name:
            return

        important = any(
            token in node_name
            for token in self.IMPORTANT_NODE_TOKENS
        )

        # Önemli node'ların INFO ve üstü,
        # diğer node'ların yalnız WARN ve üstü kaydedilir.
        if msg.level < 30 and not important:
            return

        self.write_log(
            level=self.LEVEL_NAMES.get(
                int(msg.level),
                str(msg.level)
            ),
            category='ROSOUT',
            source=node_name,
            message=msg.msg,
            extra={
                'file': msg.file,
                'function': msg.function,
                'line': int(msg.line)
            }
        )

    def mavros_state_callback(self, msg):
        state = {
            'connected': bool(msg.connected),
            'armed': bool(msg.armed),
            'guided': bool(msg.guided),
            'manual_input': bool(msg.manual_input),
            'mode': msg.mode,
            'system_status': int(msg.system_status)
        }

        self.record_change(
            '/mavros/state',
            state
        )

    def statustext_callback(self, msg):
        severity_names = {
            0: 'EMERGENCY',
            1: 'ALERT',
            2: 'CRITICAL',
            3: 'ERROR',
            4: 'WARNING',
            5: 'NOTICE',
            6: 'INFO',
            7: 'DEBUG'
        }

        self.write_log(
            level=severity_names.get(
                int(msg.severity),
                str(msg.severity)
            ),
            category='MAVROS_STATUSTEXT',
            source='/mavros/statustext/recv',
            message=msg.text
        )

    def marker_callback(self, msg):
        self.write_log(
            level='INFO',
            category='TEST_MARKER',
            source='/task1_logger/marker',
            message=msg.data
        )

    def health_check_callback(self):
        active_nodes = []

        try:
            node_entries = self.get_node_names_and_namespaces()
        except Exception as exc:
            self.write_log(
                level='ERROR',
                category='NODE_HEALTH',
                source='ros_graph',
                message=str(exc)
            )
            return

        for name, namespace in node_entries:
            namespace = namespace.rstrip('/')

            if namespace:
                full_name = f'{namespace}/{name}'
            else:
                full_name = f'/{name}'

            active_nodes.append(full_name)

        for token in self.EXPECTED_NODE_TOKENS:
            present = any(
                token in node_name
                for node_name in active_nodes
            )

            previous = self.node_health.get(token)

            if previous is None or previous != present:
                self.node_health[token] = present

                self.write_log(
                    level='INFO' if present else 'ERROR',
                    category='NODE_HEALTH',
                    source=token,
                    message='AVAILABLE' if present else 'MISSING'
                )

    def publish_status(self):
        missing_nodes = [
            token
            for token, present in self.node_health.items()
            if not present
        ]

        data = {
            'running': True,
            'log_file': str(self.log_path),
            'missing_nodes': missing_nodes
        }

        msg = String()
        msg.data = json.dumps(
            data,
            ensure_ascii=False
        )

        self.status_publisher.publish(msg)

    def destroy_node(self):
        try:
            self.write_log(
                level='INFO',
                category='LOGGER',
                source=self.get_name(),
                message='Task1 logger stopped'
            )

            self.log_file.flush()
            self.log_file.close()
        except Exception:
            pass

        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = Task1LogRecorder()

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
