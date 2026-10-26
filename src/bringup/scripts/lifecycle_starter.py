#!/usr/bin/env python3
"""Bring a lifecycle node (default /slam_toolbox) to ACTIVE, waiting until it is ready.

slam_toolbox's own launch file fires the CONFIGURE transition the instant the process
starts. On a slow or busy machine (the Raspberry Pi) the node's lifecycle services are
not up yet and launch reports "Failed to make transition 'TRANSITION_CONFIGURE'", leaving
slam_toolbox unconfigured and the map empty. This waits for the services, then configures
and activates, retrying on failure.

  ros2 run bringup lifecycle_starter.py --ros-args -p target:=/slam_toolbox -p timeout:=180.0
"""

import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node


class LifecycleStarter(Node):
    def __init__(self):
        super().__init__('lifecycle_starter')
        self.declare_parameter('target', '/slam_toolbox')
        self.declare_parameter('timeout', 180.0)
        target = self.get_parameter('target').value.rstrip('/')
        self.target = target
        self.timeout = self.get_parameter('timeout').value
        self.get_state = self.create_client(GetState, target + '/get_state')
        self.change_state = self.create_client(ChangeState, target + '/change_state')

    def call(self, client, request, wait=5.0):
        future = client.call_async(request)
        end = time.time() + wait
        while rclpy.ok() and not future.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.result() if future.done() else None

    def state_id(self):
        res = self.call(self.get_state, GetState.Request())
        return res.current_state.id if res else None

    def transition(self, transition_id, label):
        req = ChangeState.Request()
        req.transition.id = transition_id
        res = self.call(self.change_state, req, wait=15.0)
        ok = bool(res and res.success)
        self.get_logger().info('%s %s: %s' % (self.target, label, 'ok' if ok else 'FAILED, will retry'))
        return ok

    def run(self):
        deadline = time.time() + self.timeout
        self.get_logger().info('waiting for %s to come up...' % self.target)
        while rclpy.ok() and time.time() < deadline:
            if not self.get_state.wait_for_service(timeout_sec=1.0):
                continue
            state = self.state_id()
            if state == State.PRIMARY_STATE_ACTIVE:
                self.get_logger().info('%s is active' % self.target)
                return True
            if state == State.PRIMARY_STATE_UNCONFIGURED:
                self.transition(Transition.TRANSITION_CONFIGURE, 'configure')
            elif state == State.PRIMARY_STATE_INACTIVE:
                self.transition(Transition.TRANSITION_ACTIVATE, 'activate')
            time.sleep(1.0)
        self.get_logger().error('%s did not reach ACTIVE within %.0f s' % (self.target, self.timeout))
        return False


def main():
    rclpy.init()
    node = LifecycleStarter()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
