#!/usr/bin/env python3
"""Mission manager: turns /vision/waste_type into a Nav2 goal at the matching bin.

  /vision/waste_type  (std_msgs/String)  plastic | metal | organic | uncertain | none
  /vision/gate_status (std_msgs/String)  open | closed | unknown   (reported only:
                      Nav2 already reacts to the gate through the lidar costmaps)
  /estop              (std_msgs/Bool)    true -> cancel the trip and stop taking goals
  -> navigate_to_pose (nav2_msgs/NavigateToPose) goal in the `map` frame
  <- /mission/state   (std_msgs/String)  IDLE | NAVIGATING:<label> | SUCCEEDED:<label>
                                         | FAILED:<label> | STOPPED
  services (std_srvs/Trigger): /mission/stop  abort + stop taking goals
                               /mission/start allow goals again after a stop / e-stop

Bin coordinates come from config/bins.yaml (map frame = where the robot started
the mapping phase). The node will not drive anywhere until `bins_calibrated` is
true and no bin is left at the (0, 0, 0) placeholder, or `allow_uncalibrated:=true`
is passed for simulation. A trip that takes longer than `nav_timeout_s` is
cancelled and reported FAILED.
"""

import math
import os
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mission_logic import Mission  # noqa: E402

WASTE_TYPES = ('plastic', 'metal', 'organic')


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('bins_calibrated', False)
        self.declare_parameter('allow_uncalibrated', False)
        self.declare_parameter('vote_window', 5)
        self.declare_parameter('votes_needed', 4)
        self.declare_parameter('rearm_s', 10.0)
        self.declare_parameter('nav_timeout_s', 120.0)
        self.declare_parameter('action_name', 'navigate_to_pose')
        self.declare_parameter('estop_topic', '/estop')
        for w in WASTE_TYPES:
            self.declare_parameter(w, [0.0, 0.0, 0.0])   # x, y, yaw (map frame)

        bins = {w: list(self.get_parameter(w).value) for w in WASTE_TYPES}
        calibrated = self.get_parameter('bins_calibrated').value
        allow = self.get_parameter('allow_uncalibrated').value
        self.mission = Mission(
            bins, calibrated, allow,
            self.get_parameter('vote_window').value,
            self.get_parameter('votes_needed').value,
            self.get_parameter('rearm_s').value,
            self.get_parameter('nav_timeout_s').value)
        if not self.mission.enabled:
            if calibrated and self.mission.placeholders:
                why = ('bins_calibrated is true but %s still at the (0, 0, 0) placeholder'
                       % ', '.join(self.mission.placeholders))
            else:
                why = 'bins_calibrated=false'
            self.get_logger().warn(
                'Bin coordinates are not calibrated (%s): vision labels will be ignored and '
                'the robot will NOT move. Measure the bins in the map frame, put them in '
                'navigation/config/bins.yaml and set bins_calibrated: true (or pass '
                'allow_uncalibrated:=true in simulation).' % why)

        self.gate_status = 'unknown'
        self.goal_handle = None
        self._seq = 0          # bumped whenever a goal is abandoned; stale callbacks check it
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.create_subscription(String, '/vision/waste_type', self.on_waste, 10)
        self.create_subscription(String, '/vision/gate_status', self.on_gate, 10)
        self.create_subscription(Bool, self.get_parameter('estop_topic').value, self.on_estop, 10)
        self.create_service(Trigger, '/mission/stop', self.srv_stop)
        self.create_service(Trigger, '/mission/start', self.srv_start)
        self.client = ActionClient(self, NavigateToPose, self.get_parameter('action_name').value)
        self.create_timer(1.0, self.tick)
        self.get_logger().info('mission_manager ready, waiting for /vision/waste_type')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # -- inputs ---------------------------------------------------------
    def on_gate(self, msg):
        status = msg.data.strip().lower()
        if status != self.gate_status:
            self.get_logger().info('gate_status: %s' % status)
        self.gate_status = status

    def on_waste(self, msg):
        now = self.now()
        picked = self.mission.on_label(msg.data, now)
        if picked is None:
            return
        label, (x, y, yaw) = picked
        if not self.client.wait_for_server(timeout_sec=1.0):
            self.get_logger().error('Nav2 action server "navigate_to_pose" not available; '
                                    'dropping %s goal' % label)
            self.finish(False, label, now)
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.get_logger().info('%s -> bin at (%.2f, %.2f, yaw %.2f)' % (label, x, y, yaw))
        seq = self._seq
        fut = self.client.send_goal_async(goal)
        fut.add_done_callback(lambda f, s=seq, lb=label: self.on_goal_response(f, s, lb))

    # -- Nav2 callbacks -------------------------------------------------
    def on_goal_response(self, fut, seq, label):
        handle = fut.result()
        if seq != self._seq:                    # trip was timed out / stopped meanwhile
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.get_logger().error('Nav2 rejected the goal')
            self.finish(False, label, self.now())
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f, s=seq, lb=label: self.on_result(f, s, lb))

    def on_result(self, fut, seq, label):
        if seq != self._seq:                    # result of a goal we already abandoned
            return
        ok = fut.result().status == 4          # action_msgs/GoalStatus.STATUS_SUCCEEDED
        self.goal_handle = None
        self.finish(ok, label, self.now())

    def finish(self, ok, label, now):
        """Close the current trip and publish the outcome."""
        if self.mission.on_result(ok, now) is None:
            return
        self.get_logger().info('%s trip %s' % (label, 'SUCCEEDED' if ok else 'FAILED'))
        self.state_pub.publish(String(data='%s:%s' % ('SUCCEEDED' if ok else 'FAILED', label)))

    # -- safety ---------------------------------------------------------
    def cancel_active(self):
        """Abandon the in-flight goal: cancel it and invalidate its callbacks."""
        self._seq += 1
        handle, self.goal_handle = self.goal_handle, None
        if handle is not None:
            handle.cancel_goal_async()

    def do_stop(self, why):
        label = self.mission.current_label
        self.cancel_active()
        self.mission.stop(self.now())
        self.get_logger().warn('mission stopped (%s)%s' % (
            why, ', trip to %s aborted' % label if label else ''))
        self.state_pub.publish(String(data='STOPPED'))

    def on_estop(self, msg):
        if msg.data and not self.mission.stopped:
            self.do_stop('e-stop')

    def srv_stop(self, request, response):
        self.do_stop('/mission/stop')
        response.success = True
        response.message = 'stopped'
        return response

    def srv_start(self, request, response):
        self.mission.resume()
        self.get_logger().info('mission resumed')
        response.success = True
        response.message = 'running' if self.mission.enabled else 'running (bins not calibrated)'
        return response

    def tick(self):
        now = self.now()
        if self.mission.check_timeout(now):
            label = self.mission.current_label
            self.get_logger().error('%s trip timed out after %.0f s, cancelling' % (
                label, self.mission.nav_timeout_s))
            self.cancel_active()
            self.finish(False, label, now)
        self.publish_state()

    def publish_state(self):
        if self.mission.stopped:
            s = 'STOPPED'
        elif self.mission.state == 'NAVIGATING':
            s = 'NAVIGATING:%s' % self.mission.current_label
        else:
            s = self.mission.state
        self.state_pub.publish(String(data=s))


def main():
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
