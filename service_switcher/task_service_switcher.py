#!/usr/bin/env python3

import subprocess
import time

import rclpy
from rclpy.node import Node

from mavros_msgs.msg import WaypointReached


# ============================================================
# SERVISLER
# ============================================================

TASK3_SERVICE = 'gelidonya-task3.service'
CARDINAL_SERVICE = 'gelidonya-task1.service'

# ============================================================
# WAYPOINT GECISLERI
# ============================================================

# WP1:
# Task3 kapanir, Cardinal baslar.
CARDINAL_START_WP = 1

# WP4:
# Cardinal kapanir, Task3 tekrar baslar.
TASK3_RESTART_WP = 4


class TaskServiceSwitcher(Node):

    def __init__(self):
        super().__init__('task_service_switcher')

        # Baslangicta Task3 calisiyor.
        self.phase = 'TASK3_BEFORE_CARDINAL'

        # Ayni waypoint mesaji tekrar gelirse
        # gecisin tekrar calismasini engeller.
        self.wp1_transition_done = False
        self.wp4_transition_done = False

        self.wp_sub = self.create_subscription(
            WaypointReached,
            '/mavros/mission/reached',
            self.waypoint_callback,
            10
        )

        self.get_logger().info(
            'Gelidonya Task Service Switcher started.'
        )

        self.get_logger().info(
            'Sequence: '
            'TASK3 -> WP1 -> CARDINAL -> WP4 -> TASK3'
        )

    # ========================================================
    # SYSTEMD HELPERS
    # ========================================================

    def run_systemctl(self, action, service):
        self.get_logger().warning(
            f'{action.upper()} -> {service}'
        )

        result = subprocess.run(
            [
                'systemctl',
                action,
                service
            ],
            capture_output=True,
            text=True
        )

        if result.returncode != 0:
            self.get_logger().error(
                f'systemctl {action} {service} FAILED: '
                f'{result.stderr.strip()}'
            )

            return False

        return True

    def service_is_active(self, service):
        result = subprocess.run(
            [
                'systemctl',
                'is-active',
                '--quiet',
                service
            ]
        )

        return result.returncode == 0

    def wait_until_inactive(
        self,
        service,
        timeout_sec=15.0
    ):
        start = time.monotonic()

        while (
            time.monotonic() - start
            < timeout_sec
        ):
            if not self.service_is_active(
                service
            ):
                return True

            time.sleep(0.2)

        return False

    def wait_until_active(
        self,
        service,
        timeout_sec=20.0
    ):
        start = time.monotonic()

        while (
            time.monotonic() - start
            < timeout_sec
        ):
            if self.service_is_active(
                service
            ):
                return True

            time.sleep(0.2)

        return False

    # ========================================================
    # WP1: TASK3 -> CARDINAL
    # ========================================================

    def switch_to_cardinal(self):

        if self.wp1_transition_done:
            return

        # Once phase'i kilitle.
        self.wp1_transition_done = True
        self.phase = 'SWITCHING_TO_CARDINAL'

        self.get_logger().warning(
            'WP1 REACHED: '
            'TASK3 -> CARDINAL transition started.'
        )

        # Task3 tamamen kapansin.
        self.run_systemctl(
            'stop',
            TASK3_SERVICE
        )

        if not self.wait_until_inactive(
            TASK3_SERVICE
        ):
            self.get_logger().error(
                'TASK3 did not stop. '
                'CARDINAL will NOT be started.'
            )

            self.phase = 'ERROR'
            return

        # MAVROS / serial port tamamen serbest kalsin.
        time.sleep(1.0)

        # Cardinal baslat.
        self.run_systemctl(
            'start',
            CARDINAL_SERVICE
        )

        if not self.wait_until_active(
            CARDINAL_SERVICE
        ):
            self.get_logger().error(
                'CARDINAL service failed to start.'
            )

            self.phase = 'ERROR'
            return

        self.phase = 'CARDINAL'

        self.get_logger().warning(
            'CARDINAL ACTIVE. '
            'Waiting for WP4.'
        )

    # ========================================================
    # WP4: CARDINAL -> TASK3
    # ========================================================

    def switch_to_task3(self):

        if self.wp4_transition_done:
            return

        self.wp4_transition_done = True
        self.phase = 'SWITCHING_TO_TASK3'

        self.get_logger().warning(
            'WP4 REACHED: '
            'CARDINAL -> TASK3 transition started.'
        )

        # Cardinal tamamen kapansin.
        self.run_systemctl(
            'stop',
            CARDINAL_SERVICE
        )

        if not self.wait_until_inactive(
            CARDINAL_SERVICE
        ):
            self.get_logger().error(
                'CARDINAL did not stop. '
                'TASK3 will NOT be started.'
            )

            self.phase = 'ERROR'
            return

        # MAVROS / FTDI serial port serbest kalsin.
        time.sleep(1.0)

        # Task3 tekrar baslat.
        self.run_systemctl(
            'start',
            TASK3_SERVICE
        )

        if not self.wait_until_active(
            TASK3_SERVICE
        ):
            self.get_logger().error(
                'TASK3 service failed to start.'
            )

            self.phase = 'ERROR'
            return

        self.phase = 'TASK3_AFTER_CARDINAL'

        self.get_logger().warning(
            'TASK3 ACTIVE AGAIN. '
            'Vehicle can continue toward WP5.'
        )

    # ========================================================
    # WAYPOINT CALLBACK
    # ========================================================

    def waypoint_callback(self, msg):

        wp = int(msg.wp_seq)

        self.get_logger().info(
            f'Waypoint reached: {wp} | '
            f'phase={self.phase}'
        )

        # ----------------------------------------------------
        # WP1
        # ----------------------------------------------------
        if (
            self.phase
            == 'TASK3_BEFORE_CARDINAL'
            and wp == CARDINAL_START_WP
        ):
            self.switch_to_cardinal()
            return

        # ----------------------------------------------------
        # WP4
        # ----------------------------------------------------
        if (
            self.phase == 'CARDINAL'
            and wp == TASK3_RESTART_WP
        ):
            self.switch_to_task3()
            return


def main(args=None):

    rclpy.init(args=args)

    node = TaskServiceSwitcher()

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
