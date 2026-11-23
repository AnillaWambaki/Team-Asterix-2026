#!/usr/bin/env python3
"""One-load mission: drive to the onload station, take on one waste type,
drive to the matching offload station, empty the hopper.

    ros2 launch navigation single_mission.launch.py waste_type:=metal
    ros2 service call /mission/start std_srvs/srv/Trigger
    ros2 service call /mission/stop  std_srvs/srv/Trigger   # abort, stops wheels

Legs are Nav2 NavigateToPose goals against the poses in config/stations.yaml.
Each leg is retried `nav_retries` times and cancelled after `nav_timeout_s`.
The offload itself is the /arm/offload service on the offloader node.

    /mission/state (std_msgs/String)
        IDLE | GOTO:<station> | LOADING | OFFLOADING | DONE | FAILED:<why> | STOPPED
"""

import math
import sys

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

TYPES = ('metal', 'organic', 'plastic')


class MissionRun(Node):
    def __init__(self):
        super().__init__('mission_run')
        self.cb = ReentrantCallbackGroup()

        self.declare_parameter('stations_measured', False)
        self.declare_parameter('waste_type', 'metal')
        self.declare_parameter('visit_gate', False)
        self.declare_parameter('visit_obstacle', False)
        self.declare_parameter('load_wait_s', 8.0)
        self.declare_parameter('nav_timeout_s', 120.0)
        self.declare_parameter('nav_retries', 3)
        self.declare_parameter('settle_s', 1.0)
        self.declare_parameter('require_offloader', True)
        for t in TYPES:
            self.declare_parameter('onload_%s' % t, [0.0, 0.0, 0.0])
            self.declare_parameter('offload_%s' % t, [0.0, 0.0, 0.0])
        self.declare_parameter('obstacle_point', [0.0, 0.0, 0.0])
        self.declare_parameter('gate_point', [0.0, 0.0, 0.0])

        self.waste = str(self.get_parameter('waste_type').value).strip().lower()
        if self.waste not in TYPES:
            self.get_logger().fatal('waste_type must be one of %s, got %r' % (TYPES, self.waste))
            raise SystemExit(2)

        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.arm_pub = self.create_publisher(String, '/arm/command', 10)
        self.create_subscription(Bool, '/estop', self.on_estop, 10)
        self.create_service(Trigger, '/mission/start', self.srv_start, callback_group=self.cb)
        self.create_service(Trigger, '/mission/stop', self.srv_stop, callback_group=self.cb)

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                callback_group=self.cb)
        self.arm = self.create_client(Trigger, '/arm/offload', callback_group=self.cb)

        self.stopped = False
        self.running = False
        self.goal_handle = None
        self.state = 'IDLE'
        self.create_timer(1.0, lambda: self.publish(self.state))

        if not self.get_parameter('stations_measured').value:
            self.get_logger().warn(
                'stations_measured is false: the yaw of every station is still 0.0, so the '
                'robot will arrive at the right spot facing the wrong way. Measure them with '
                'record_station.py before a scored run.')
        self.get_logger().info('mission_run ready for %s - call /mission/start' % self.waste)

    # -- helpers --------------------------------------------------------
    def publish(self, s):
        self.state = s
        self.state_pub.publish(String(data=s))

    def pose(self, name):
        x, y, yaw = [float(v) for v in self.get_parameter(name).value]
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.orientation.w = math.cos(yaw / 2.0)
        return p

    def sleep(self, seconds):
        """Interruptible sleep: returns False if the mission was stopped."""
        end = self.get_clock().now().nanoseconds / 1e9 + seconds
        while self.get_clock().now().nanoseconds / 1e9 < end:
            if self.stopped:
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        return not self.stopped

    # -- navigation -----------------------------------------------------
    def goto(self, station):
        """Drive to a named station. True on success."""
        retries = int(self.get_parameter('nav_retries').value)
        timeout = float(self.get_parameter('nav_timeout_s').value)
        for attempt in range(1, retries + 1):
            if self.stopped:
                return False
            self.publish('GOTO:%s' % station)
            self.get_logger().info('leg -> %s (attempt %d/%d)' % (station, attempt, retries))
            if not self.nav.wait_for_server(timeout_sec=5.0):
                self.get_logger().error('Nav2 navigate_to_pose not available')
                return False

            goal = NavigateToPose.Goal()
            goal.pose = self.pose(station)
            send = self.nav.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send, timeout_sec=10.0)
            handle = send.result()
            if handle is None or not handle.accepted:
                self.get_logger().warn('Nav2 rejected the goal for %s' % station)
                continue
            self.goal_handle = handle

            result_fut = handle.get_result_async()
            rclpy.spin_until_future_complete(
                self, result_fut, timeout_sec=timeout if timeout > 0 else None)
            if not result_fut.done():
                self.get_logger().error('%s leg timed out after %.0fs, cancelling'
                                        % (station, timeout))
                handle.cancel_goal_async()
                self.goal_handle = None
                continue
            self.goal_handle = None
            if result_fut.result().status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info('arrived at %s' % station)
                return self.sleep(float(self.get_parameter('settle_s').value))
            self.get_logger().warn('%s leg did not succeed' % station)
        return False

    def cancel_active(self):
        handle, self.goal_handle = self.goal_handle, None
        if handle is not None:
            handle.cancel_goal_async()

    # -- the mission ----------------------------------------------------
    def run(self):
        self.stopped = False
        self.running = True
        try:
            if self.get_parameter('visit_gate').value and not self.goto('gate_point'):
                return self.fail('gate_point')
            if self.get_parameter('visit_obstacle').value and not self.goto('obstacle_point'):
                return self.fail('obstacle_point')

            if not self.goto('onload_%s' % self.waste):
                return self.fail('onload')

            self.publish('LOADING')
            self.get_logger().info('waiting %.1fs at the %s onload station'
                                   % (self.get_parameter('load_wait_s').value, self.waste))
            if not self.sleep(float(self.get_parameter('load_wait_s').value)):
                return self.fail('stopped')

            if not self.goto('offload_%s' % self.waste):
                return self.fail('offload')

            self.publish('OFFLOADING')
            if not self.do_offload():
                return self.fail('offloader')

            self.publish('DONE')
            self.get_logger().info('mission complete')
        finally:
            self.running = False

    def do_offload(self):
        if not self.arm.wait_for_service(timeout_sec=5.0):
            if self.get_parameter('require_offloader').value:
                self.get_logger().error(
                    '/arm/offload not available - is offloader.py running? '
                    'Set require_offloader:=false to finish the run without emptying.')
                return False
            self.get_logger().warn('/arm/offload missing, skipping the offload step')
            return True
        fut = self.arm.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=30.0)
        if not fut.done() or fut.result() is None:
            self.get_logger().error('offload service did not answer')
            return False
        self.get_logger().info('offload: %s' % fut.result().message)
        return fut.result().success

    def fail(self, why):
        self.get_logger().error('mission failed at %s' % why)
        self.publish('STOPPED' if self.stopped else 'FAILED:%s' % why)

    # -- control --------------------------------------------------------
    def srv_start(self, request, response):
        if self.running:
            response.success = False
            response.message = 'already running'
            return response
        response.success = True
        response.message = 'started %s mission' % self.waste
        self.create_timer(0.1, self._once_run)
        return response

    def _once_run(self):
        for t in list(self.timers):
            if t.callback is self._once_run:
                self.destroy_timer(t)
        self.run()

    def do_stop(self, why):
        self.stopped = True
        self.cancel_active()
        self.arm_pub.publish(String(data='close'))
        self.get_logger().warn('mission stopped (%s)' % why)
        self.publish('STOPPED')

    def srv_stop(self, request, response):
        self.do_stop('/mission/stop')
        response.success = True
        response.message = 'stopped'
        return response

    def on_estop(self, msg):
        if msg.data and not self.stopped:
            self.do_stop('e-stop')


def main():
    rclpy.init()
    try:
        node = MissionRun()
    except SystemExit as e:
        rclpy.shutdown()
        sys.exit(e.code)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
