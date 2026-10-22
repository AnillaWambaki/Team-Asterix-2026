#!/usr/bin/env python3
"""
Sends one NavigateToPose goal and reports how Nav2 got there: which path it
took past the dynamic gate, whether the behavior tree backed up / rerouted,
time taken and the closest the chassis came to a wall.

Needs Gazebo ground truth (run_gate_test.sh starts the bridge).

  python3 nav_goal_test.py --goal-world -1.15 -2.0 --spawn 0.3 0.3

Path classification (world frame): where the robot crosses y = -1.0 going
south - left corridor x < -0.83 is PATH 2 (through the gate), the middle
ramp -0.8 < x < -0.2 is PATH 1.
"""

import argparse
import math
import os
import subprocess
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import BehaviorTreeLog
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

import gamefield as gf


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal-world', nargs=2, type=float, required=True)
    ap.add_argument('--goal-yaw', type=float, default=-1.5708)
    ap.add_argument('--spawn', nargs=2, type=float, default=[0.3, 0.3],
                    help='world pose the MAP was built from (map frame origin)')
    ap.add_argument('--timeout', type=float, default=240.0)
    ap.add_argument('--close-gate-at-y', type=float,
                    help='dynamic gate: close it once the robot is in the gate corridor '
                         'south of this world y (start the run with the gate open)')
    ap.add_argument('--reopen-after', type=float,
                    help='with --close-gate-at-y: open the gate again this many seconds '
                         '(wall clock) after closing it')
    a = ap.parse_args()

    rclpy.init()
    n = Node('nav_goal_test')
    n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    track, events = [], []

    def on_gt(m):
        t = m.transforms[0].transform.translation
        track.append((t.x, t.y))

    bt_file = open('/tmp/bt_events.log', 'w')   # every transition, for debugging
    # printed live: recoveries starting/ending, and anything that fails
    recovery_nodes = ('BackUpWaitReroute', 'BackUpFromBlockage', 'GateWait', 'Spin', 'ShortWait',
                      'ClearNearby', 'BlockedDebounce', 'RecoveryReplan')
    watched_failures = ('PathBlockedCheck', 'ComputePathToPose', 'FollowPath')
    seen = {'backup': False, 'gate_wait': False, 'blocked': False}

    def on_bt(m):
        for e in m.event_log:
            bt_file.write(f'{time.time():.2f} {e.node_name} {e.previous_status} -> {e.current_status}\n')
            if (e.node_name in recovery_nodes and e.current_status in ('RUNNING', 'SUCCESS', 'FAILURE')) \
                    or (e.current_status == 'FAILURE' and e.node_name in watched_failures):
                events.append((time.time(), e.node_name, e.previous_status, e.current_status))
            if e.current_status == 'SUCCESS' and e.node_name == 'BackUpFromBlockage':
                seen['backup'] = True
            if e.current_status == 'SUCCESS' and e.node_name == 'GateWait':
                seen['gate_wait'] = True
            if e.current_status == 'FAILURE' and e.node_name == 'PathBlockedCheck':
                seen['blocked'] = True
        bt_file.flush()

    n.create_subscription(TFMessage, '/world/gamefield/dynamic_pose/info', on_gt, 10)
    n.create_subscription(BehaviorTreeLog, '/behavior_tree_log', on_bt, 50)
    client = ActionClient(n, NavigateToPose, 'navigate_to_pose')
    if not client.wait_for_server(timeout_sec=60):
        raise SystemExit('navigate_to_pose action server not available')

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = a.goal_world[0] - a.spawn[0]
    goal.pose.pose.position.y = a.goal_world[1] - a.spawn[1]
    goal.pose.pose.orientation.z = math.sin(a.goal_yaw / 2)
    goal.pose.pose.orientation.w = math.cos(a.goal_yaw / 2)
    t0 = time.time()
    handle = None
    for attempt in range(3):               # a lost reply must not hang the test forever
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=20.0)
        if fut.done():
            handle = fut.result()
            break
        print('no answer from Nav2 to the goal request, retrying', flush=True)
    if handle is None:
        raise SystemExit('Nav2 never answered the goal request')
    if not handle.accepted:
        raise SystemExit('goal rejected')
    print(f'goal sent: world ({a.goal_world[0]:.2f}, {a.goal_world[1]:.2f})', flush=True)
    res = handle.get_result_async()
    last_print = 0
    gate_closed_at = None
    gate_closed_time = None
    gate_reopened = False
    while rclpy.ok() and not res.done() and time.time() - t0 < a.timeout:
        rclpy.spin_once(n, timeout_sec=0.2)
        while events and events[0][0] <= time.time():
            tt, name, prev, cur = events.pop(0)
            print(f'  [{tt - t0:5.1f}s] BT {name}: {prev} -> {cur}', flush=True)
        if (a.close_gate_at_y is not None and gate_closed_at is None and track and
                track[-1][0] < -0.83 and track[-1][1] < a.close_gate_at_y):
            subprocess.run(['python3', os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                    'gate.py'), 'close'], capture_output=True)
            gate_closed_at = track[-1]
            gate_closed_time = time.time()
            print(f'  [{time.time() - t0:5.1f}s] >>> GATE CLOSED while robot at '
                  f'({gate_closed_at[0]:.2f}, {gate_closed_at[1]:.2f}) in the gate corridor', flush=True)
        if (a.reopen_after is not None and gate_closed_time is not None and not gate_reopened and
                time.time() - gate_closed_time > a.reopen_after):
            subprocess.run(['python3', os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                    'gate.py'), 'open'], capture_output=True)
            gate_reopened = True
            print(f'  [{time.time() - t0:5.1f}s] >>> GATE REOPENED', flush=True)
        if track and time.time() - last_print > 10:
            last_print = time.time()
            print(f'  [{time.time() - t0:5.1f}s] at ({track[-1][0]:.2f}, {track[-1][1]:.2f})', flush=True)
    status = res.result().status if res.done() else None
    dt = time.time() - t0
    if status is None:
        handle.cancel_goal_async()

    tr = np.array(track)
    # which way did it go south past y = -1.0?
    crossings = [tr[i][0] for i in range(1, len(tr)) if tr[i - 1][1] > -1.0 >= tr[i][1]]
    paths = ['PATH 2 (gate corridor)' if x < -0.83 else 'PATH 1 (ramp)' if -0.8 < x < -0.2
             else f'other (x={x:.2f})' for x in crossings]
    furthest_gate = tr[:, 1].min() if len(tr) else float('nan')
    in_gate_corridor = [(x, y) for x, y in tr if x < -0.83 and -1.6 < y < -0.1]
    closest_to_gate = (min(abs(y - (-1.555)) for x, y in in_gate_corridor)
                       if in_gate_corridor else None)

    # clearance: distance from the chassis rectangle to the nearest wall, approx
    # via centre distance minus half-width
    walls = gf.rasterize(gf.load_field_world(), include_gate=False)
    from scipy import ndimage
    dist = ndimage.distance_transform_edt(~walls) * gf.GRID['res']
    cd = [dist[gf.cell_of(x, y)] for x, y in tr[::5]] if len(tr) else [np.nan]

    print('---------------- result ----------------')
    print('status     :', {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                           GoalStatus.STATUS_CANCELED: 'CANCELED', None: 'TIMEOUT'}.get(status, status))
    print(f'time       : {dt:.1f} s (wall clock)')
    print(f'BT         : path blocked {"YES" if seen["blocked"] else "no"}, '
          f'BackUp {"FIRED" if seen["backup"] else "not fired"}, '
          f'gate wait {"done" if seen["gate_wait"] else "not run"}')
    print('route south:', ' then '.join(paths) if paths else 'never crossed y=-1.0')
    if closest_to_gate is not None:
        print(f'gate corr. : entered, got within {closest_to_gate:.2f} m of the gate line')
    print(f'final pos  : ({tr[-1][0]:.2f}, {tr[-1][1]:.2f})  southmost y {furthest_gate:.2f}')
    print(f'clearance  : robot centre to nearest wall min {np.nanmin(cd):.2f} m, '
          f'median {np.nanmedian(cd):.2f} m (half-width 0.15)')


if __name__ == '__main__':
    main()
