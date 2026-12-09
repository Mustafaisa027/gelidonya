import json

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from mavros_msgs.msg import State
from mavros_msgs.msg import WaypointList
from mavros_msgs.msg import WaypointReached


class TaskSupervisorNode(Node):

    def __init__(self):
        super().__init__('task_supervisor_node')

        self.declare_parameter('task_name', 'TASK1')
        self.declare_parameter('fcu_timeout_sec', 2.0)

        self.task_name = str(
            self.get_parameter('task_name').value
        ).strip().upper()

        self.fcu_timeout_sec = float(
            self.get_parameter('fcu_timeout_sec').value
        )

        # CUAV / MAVROS durumu
        self.fcu_connected = False
        self.armed = False
        self.flight_mode = ''
        self.last_fcu_state_time = None

        # Mission durumu
        self.waypoint_count = 0
        self.current_wp_seq = 0
        self.last_wp_seq = -1
        self.reached_wp_seq = -1

        self.mission_signature = None
        self.mission_started = False
        self.mission_completed = False

        self.supervisor_state = 'BOOTING'
        self.previous_logged_state = ''

        # MAVROS subscriptions
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.fcu_state_callback,
            qos_profile_sensor_data
        )

        self.waypoint_sub = self.create_subscription(
            WaypointList,
            '/mavros/mission/waypoints',
            self.waypoint_list_callback,
            qos_profile_sensor_data
        )

        self.waypoint_reached_sub = self.create_subscription(
            WaypointReached,
            '/mavros/mission/reached',
            self.waypoint_reached_callback,
            qos_profile_sensor_data
        )

        # Supervisor publishers
        self.state_pub = self.create_publisher(
            String,
            '/task_supervisor/state',
            10
        )

        self.status_pub = self.create_publisher(
            String,
            '/task_supervisor/status',
            10
        )

        self.ready_pub = self.create_publisher(
            Bool,
            '/task_supervisor/ready',
            10
        )

        self.completed_pub = self.create_publisher(
            Bool,
            '/task_supervisor/completed',
            10
        )

        # Supervisor reset servisi
        self.reset_service = self.create_service(
            Trigger,
            '/task_supervisor/reset',
            self.reset_callback
        )

        self.timer = self.create_timer(
            0.5,
            self.supervisor_loop
        )

        self.get_logger().info(
            f'Task Supervisor started. Task: {self.task_name}'
        )

        self.get_logger().info(
            'Listening: /mavros/state'
        )

        self.get_logger().info(
            'Listening: /mavros/mission/waypoints'
        )

        self.get_logger().info(
            'Listening: /mavros/mission/reached'
        )

    def fcu_state_callback(self, msg):
        self.last_fcu_state_time = self.get_clock().now()

        self.fcu_connected = bool(msg.connected)
        self.armed = bool(msg.armed)
        self.flight_mode = str(msg.mode).strip().upper()

    def waypoint_list_callback(self, msg):
        new_signature = self.create_mission_signature(msg)

        self.waypoint_count = len(msg.waypoints)
        self.current_wp_seq = int(msg.current_seq)

        if self.waypoint_count > 0:
            self.last_wp_seq = self.waypoint_count - 1
        else:
            self.last_wp_seq = -1

        # Mission içeriği gerçekten değiştiyse ilerlemeyi sıfırla.
        if new_signature != self.mission_signature:
            self.mission_signature = new_signature

            self.reached_wp_seq = -1
            self.mission_started = False
            self.mission_completed = False

            self.get_logger().info(
                f'New mission received: '
                f'{self.waypoint_count} items, '
                f'last sequence: {self.last_wp_seq}'
            )

    def waypoint_reached_callback(self, msg):
        if not self.mission_started:
            return

        self.reached_wp_seq = int(msg.wp_seq)

        self.get_logger().info(
            f'Waypoint reached: {self.reached_wp_seq}'
        )

        if (
            self.last_wp_seq >= 0
            and self.reached_wp_seq >= self.last_wp_seq
        ):
            self.mission_completed = True

            self.get_logger().info(
                f'{self.task_name} mission completed.'
            )

    def supervisor_loop(self):
        self.check_fcu_timeout()
        self.update_supervisor_state()
        self.publish_supervisor_status()

    def check_fcu_timeout(self):
        if self.last_fcu_state_time is None:
            self.fcu_connected = False
            return

        elapsed_sec = (
            self.get_clock().now() - self.last_fcu_state_time
        ).nanoseconds / 1_000_000_000.0

        if elapsed_sec > self.fcu_timeout_sec:
            self.fcu_connected = False
            self.armed = False
            self.flight_mode = ''

    def update_supervisor_state(self):
        if not self.fcu_connected:
            new_state = 'WAIT_FCU'

        elif self.waypoint_count == 0:
            new_state = 'WAIT_MISSION'

        elif self.mission_completed:
            new_state = 'COMPLETED'

        elif self.armed and self.flight_mode == 'AUTO':
            if not self.mission_started:
                self.mission_started = True

                self.get_logger().info(
                    f'{self.task_name} mission started.'
                )

            new_state = 'RUNNING'

        elif self.mission_started:
            new_state = 'PAUSED'

        elif self.armed:
            new_state = 'ARMED_WAIT_AUTO'

        else:
            new_state = 'READY'

        self.supervisor_state = new_state

        if self.supervisor_state != self.previous_logged_state:
            self.previous_logged_state = self.supervisor_state

            self.get_logger().info(
                f'State changed: {self.supervisor_state}'
            )

    def publish_supervisor_status(self):
        state_msg = String()
        state_msg.data = self.supervisor_state
        self.state_pub.publish(state_msg)

        ready_msg = Bool()
        ready_msg.data = self.supervisor_state == 'READY'
        self.ready_pub.publish(ready_msg)

        completed_msg = Bool()
        completed_msg.data = self.mission_completed
        self.completed_pub.publish(completed_msg)

        status_data = {
            'task': self.task_name,
            'state': self.supervisor_state,
            'fcu_connected': self.fcu_connected,
            'armed': self.armed,
            'mode': self.flight_mode,
            'waypoint_count': self.waypoint_count,
            'current_wp_seq': self.current_wp_seq,
            'last_wp_seq': self.last_wp_seq,
            'reached_wp_seq': self.reached_wp_seq,
            'mission_started': self.mission_started,
            'mission_completed': self.mission_completed,
        }

        status_msg = String()
        status_msg.data = json.dumps(status_data)
        self.status_pub.publish(status_msg)

    def reset_callback(self, request, response):
        self.reached_wp_seq = -1
        self.mission_started = False
        self.mission_completed = False

        response.success = True
        response.message = (
            f'{self.task_name} supervisor reset.'
        )

        self.get_logger().info(response.message)

        return response

    def create_mission_signature(self, msg):
        signature = []

        for waypoint in msg.waypoints:
            signature.append(
                (
                    int(waypoint.frame),
                    int(waypoint.command),
                    bool(waypoint.autocontinue),
                    round(float(waypoint.param1), 3),
                    round(float(waypoint.param2), 3),
                    round(float(waypoint.param3), 3),
                    round(float(waypoint.param4), 3),
                    round(float(waypoint.x_lat), 7),
                    round(float(waypoint.y_long), 7),
                    round(float(waypoint.z_alt), 2),
                )
            )

        return tuple(signature)


def main(args=None):
    rclpy.init(args=args)

    node = TaskSupervisorNode()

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
