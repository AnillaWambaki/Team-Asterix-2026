#!/usr/bin/env python3
"""Asterix mission behavior tree (py_trees_ros).

One waste run, from the team's whiteboard:
  i.   classify the waste (camera)                     /vision/waste_type
  ii.  drive to that waste's loading station            Nav2
  iii. turn 180 deg (hopper to the station), stop, wait to be loaded
  iv.  cross the dynamic obstacle zone                  Nav2 (lidar) + ultrasonic stop
  v.   at the gate: wait up to 3 s for it to open;      lidar / vision
       still closed -> go back and take the ramp
  vi.  drive to the colour section for the waste        BLUE plastic, GREEN organic,
       confirm its colour with the camera,              RED metal (evaluation guide)
       turn 180 deg, open the hopper, close it          /vision/bin_colour
  vii. drive to the finish zone, controlled stop

Nav2's own gate-aware NavigateToPose tree still handles each drive; this tree
only decides where to go next. Poses and timings are in config/mission.yaml.

Run (after asterix_bringup + nav2_bringup + vision):
  ros2 launch mission mission.launch.py
Everything at once, holding still until started (what the boot service runs):
  ros2 launch mission robot.launch.py
  ros2 topic pub --once /mission/start std_msgs/msg/Empty
Print the tree without ROS running:
  ros2 run mission mission_tree.py --render
"""

import math
import sys
import time

import py_trees
import py_trees_ros
import rclpy
from rclpy.executors import ExternalShutdownException

import mission_behaviours as mb

STOP_TOPIC = '/asterixbot/ultrasonic_stop_cm'

# Parameter defaults. Poses are [x, y, yaw] in the map frame - PLACEHOLDERS:
# measure them on the real map (RViz "Publish Point" / 2D Goal Pose).
STAGES = ('classify', 'loading', 'obstacles', 'gate', 'offload', 'finish')

DEFAULTS = {
    # mission parts to run, in this order; for tests a subset, e.g. ['classify', 'offload']
    # (offload needs classify - it goes to the section for the classified waste)
    'stages': list(STAGES),
    'tick_hz': 10.0,
    'wait_for_start': False,         # hold still until /mission/start (autostart service)
    'runs': 1,                       # waste runs before the tree finishes
    'classify_stable_count': 3,      # identical labels in a row (2 Hz -> 1.5 s)
    'classify_timeout': 0.0,         # s, 0 = wait forever
    # a 'none' frame between two identical labels no longer restarts the count
    'classify_ignore_none': True,
    # waste type to carry on with if classify_timeout runs out ('' = fail the run)
    'classify_fallback': '',
    # [x, y, yaw] to drive to before classifying (where the waste is shown to
    # the camera); empty = classify where the robot stands
    'classify_pose': [0.0],
    # one loading station per waste type (all three may be the same pose)
    'loading.plastic': [0.0, 0.0, 0.0],
    'loading.metal': [0.0, 0.0, 0.0],
    'loading.organic': [0.0, 0.0, 0.0],
    # turn at the station so the hopper (at the back) faces it, like the offload
    # turn; 0 = load facing the station
    'loading_turn': math.pi,
    'dock_distance': 0.25,           # m in under the station (reversing if turned), and out
    'dock_speed': 0.06,
    'load_wait': 5.0,                # s stopped at the station, receiving the waste
    'undock': True,                  # leave the way it came in
    'obstacle_zone_exit': [0.0, 0.0, 0.0],
    'esp32_stop_cm': 15.0,           # ESP32 refuses forward drive inside this
    'ultrasonic_stop_distance': 0.15,  # m - tree pauses + retries inside this
    'obstacle_retries': 5,
    'obstacle_pause': 2.0,           # s to let a moving obstacle pass
    'gate_approach': [0.0, 0.0, 0.0],   # ~0.4 m before the gate, facing it
    'gate_through': [0.0, 0.0, 0.0],    # just past the gate
    'gate_wait': 3.0,                # s; still closed after this -> ramp (Path 1)
    'gate_source': 'lidar',          # lidar | vision | either
    'gate_open_range': 0.8,          # m clear straight ahead = open
    # ramp route as flat waypoint list: [x1, y1, yaw1, x2, y2, yaw2, ...]
    'ramp_route': [0.0, 0.0, 0.0],
    'offload.plastic': [0.0, 0.0, 0.0],   # BLUE section
    'offload.organic': [0.0, 0.0, 0.0],   # GREEN section
    'offload.metal': [0.0, 0.0, 0.0],     # RED section
    # colour the camera must see at each section (/vision/bin_colour)
    'bin_colour.plastic': 'blue',
    'bin_colour.organic': 'green',
    'bin_colour.metal': 'red',
    'colour_check_timeout': 3.0,     # s looking for the right colour
    'colour_check_stable': 2,        # matching readings in a row (camera at 2 Hz)
    'colour_check_required': False,  # True: wrong / unseen colour -> no drop, run fails
    # finish zone after depositing: [x, y, yaw]; [0.0] = no finish leg
    'finish': [0.0],
    'stop_hold': 1.0,                # s the robot must stay still to count as stopped
    'offload_turn': math.pi,         # 180 deg turn in the section before dropping
    'hopper_open_angle': 90.0,       # deg - door opens clockwise from 162 (closed) to 90
    'hopper_closed_angle': 162.0,    # deg - closed, also the firmware's power-up position
    'hopper_open_time': 2.0,         # s the door stays open
    'home': [0.0, 0.0, 0.0],         # where the next run starts (runs > 1)
    # Before ticking, wait up to this many s for Nav2 (bt_navigator, controller,
    # planner active) and a map -> base_link pose; 0 = don't wait (fake_robot tests)
    'nav2_ready_timeout': 90.0,
    'trace': True,                   # log every step change + Nav2 progress, with times
}


def params_from_node(node):
    p = {}
    for name, default in DEFAULTS.items():
        node.declare_parameter(name, default)
        p[name] = node.get_parameter(name).value
    return p


def triples(flat):
    return [list(flat[i:i + 3]) for i in range(0, len(flat) - len(flat) % 3, 3)]


def per_waste(p, prefix):
    return {w: list(p['%s.%s' % (prefix, w)]) for w in mb.WASTE_TYPES}


def wait(name, seconds):
    return py_trees.timers.Timer(name=name, duration=float(seconds))


def create_tree(p):
    # i. classify (optionally at a set spot first)
    classify = mb.ClassifyWaste('Classify waste', p['classify_stable_count'],
                                p['classify_timeout'],
                                ignore_none=bool(p['classify_ignore_none']),
                                fallback=str(p['classify_fallback']))
    if len(p['classify_pose']) == 3:
        at_spot = py_trees.composites.Sequence(name='Classify at spot', memory=True)
        at_spot.add_children([mb.navigate_to('To classify spot', list(p['classify_pose'])),
                              classify])
        classify = at_spot

    # ii + iii. loading station
    load = py_trees.composites.Sequence(name='Collect waste', memory=True)
    # The ESP32 refuses forward drive near obstacles; the station itself would
    # trip it, so the auto-stop is off from docking until clear again.
    # dock_distance <= 0: just wait at the loading pose (no drive in/out)
    docking = p['dock_distance'] > 0.0
    turned = abs(p['loading_turn']) > 0.01
    load.add_child(mb.navigate_to('To loading station', per_waste(p, 'loading')))
    if turned:
        load.add_child(mb.spin('Turn 180 (loading)', p['loading_turn']))
    # turned, the hopper leads: reverse in, drive out
    dock_in, dock_out = (mb.back_up, mb.drive_forward) if turned else (mb.drive_forward, mb.back_up)
    if docking:
        load.add_children([
            mb.PublishFloat('Auto-stop off', STOP_TOPIC, 0.0),
            dock_in('Under station', p['dock_distance'], p['dock_speed']),
        ])
    load.add_children([mb.ControlledStop('Stop to receive', p['stop_hold']),
                       wait('Wait for load', p['load_wait'])])
    if docking:
        if p['undock']:
            load.add_child(dock_out('Leave station', p['dock_distance'], p['dock_speed']))
        load.add_child(mb.PublishFloat('Auto-stop on', STOP_TOPIC, p['esp32_stop_cm']))

    # iv. obstacle zone: Nav2 avoids what the lidar sees; the ultrasonic stops
    # the drive for anything closer (cancels the goal), then it waits and retries.
    nav_zone = mb.navigate_to('Through obstacle zone', p['obstacle_zone_exit'])
    guarded = py_trees.composites.Parallel(
        name='Drive, ultrasonic guard',
        policy=py_trees.common.ParallelPolicy.SuccessOnSelected(children=[nav_zone]),
        children=[nav_zone, mb.UltrasonicClear('Ultrasonic clear',
                                               p['ultrasonic_stop_distance'])])
    attempt = py_trees.composites.Selector(name='Cross or pause', memory=True)
    pause_then_fail = py_trees.composites.Sequence(name='Pause', memory=True)
    pause_then_fail.add_children([
        wait('Let obstacle pass', p['obstacle_pause']),
        py_trees.behaviours.Failure(name='Retry crossing'),
    ])
    attempt.add_children([guarded, pause_then_fail])
    obstacles = py_trees.decorators.Retry(name='Obstacle zone', child=attempt,
                                          num_failures=int(p['obstacle_retries']))

    # v. gate or ramp
    via_gate = py_trees.composites.Sequence(name='Via gate', memory=True)
    via_gate.add_children([
        mb.WaitForGate('Gate opens?', p['gate_wait'], p['gate_source'], p['gate_open_range']),
        mb.navigate_to('Through gate', p['gate_through']),
    ])
    gate_or_ramp = py_trees.composites.Selector(name='Gate or ramp', memory=True)
    gate_or_ramp.add_children([via_gate,
                               mb.navigate_route('Via ramp', triples(p['ramp_route']))])
    gate = py_trees.composites.Sequence(name='Closed gate', memory=True)
    gate.add_children([mb.navigate_to('To gate', p['gate_approach']), gate_or_ramp])

    # vi. offload
    offload = py_trees.composites.Sequence(name='Offload', memory=True)
    offload.add_children([
        mb.navigate_to('To colour section', per_waste(p, 'offload')),
        # camera faces the section on arrival - check before turning away
        mb.CheckBinColour('Check bin colour',
                          {w: str(p['bin_colour.%s' % w]) for w in mb.WASTE_TYPES},
                          p['colour_check_timeout'], int(p['colour_check_stable']),
                          bool(p['colour_check_required'])),
        mb.spin('Turn 180', p['offload_turn']),
        mb.PublishFloat('Open hopper', '/asterixbot/hopper_angle', p['hopper_open_angle']),
        wait('Drop waste', p['hopper_open_time']),
        mb.PublishFloat('Close hopper', '/asterixbot/hopper_angle', p['hopper_closed_angle']),
    ])

    # stages: for tests, run only some of the mission (default: all of it, in order)
    stages = [s.strip() for s in p['stages']]
    unknown = sorted(set(stages) - set(STAGES))
    if unknown:
        raise ValueError('unknown stages %s - use any of %s' % (unknown, list(STAGES)))
    built = {'classify': classify, 'loading': load, 'obstacles': obstacles,
             'gate': gate, 'offload': offload}
    run = py_trees.composites.Sequence(name='Waste run', memory=True)
    run.add_children([
        mb.PublishFloat('Close hopper (start)', '/asterixbot/hopper_angle',
                        p['hopper_closed_angle']),
        mb.PublishFloat('Ultrasonic ahead', '/asterixbot/ultrasonic_pan', 90.0),
        mb.PublishFloat('Auto-stop on (start)', STOP_TOPIC, p['esp32_stop_cm']),
    ] + [built[s] for s in STAGES if s in stages and s in built])
    # vii. finish zone + controlled stop (guide: 2 + 2 pts)
    if len(p['finish']) == 3 and 'finish' in stages:
        run.add_children([mb.navigate_to('To finish zone', list(p['finish'])),
                          mb.ControlledStop('Controlled stop', p['stop_hold'])])
    else:
        run.add_child(mb.ControlledStop('Controlled stop', p['stop_hold']))
    if int(p['runs']) > 1:
        run.add_child(mb.navigate_to('Return home', p['home']))
        run = py_trees.decorators.Repeat(name='Mission', child=run, num_success=int(p['runs']))
    if not p['wait_for_start']:
        return run
    root = py_trees.composites.Sequence(name='Start, then run', memory=True)
    root.add_children([mb.WaitForStart('Wait for start'), run])
    return root


NAV2_NODES = ('bt_navigator', 'controller_server', 'planner_server')


def wait_for_nav2(node, timeout, base_frame='base_link'):
    """Block until Nav2's lifecycle nodes are ACTIVE and map -> base_frame
    exists (AMCL / slam_toolbox has a pose), logging what is still missing
    every 5 s. Returns True when ready, False on timeout. timeout <= 0 skips.

    Without this the first goal is sent while Nav2 is still configuring or the
    robot has no pose: the goal stalls or aborts and the robot just sits there.
    Every check is wrapped so a failed diagnostic can never stop the mission.
    """
    if timeout <= 0.0:
        return True
    from lifecycle_msgs.srv import GetState
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    log = node.get_logger()
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    clients = {n: node.create_client(GetState, '/%s/get_state' % n) for n in NAV2_NODES}
    started = time.monotonic()
    last_log = -5.0
    log.info('Waiting for Nav2 (up to %.0f s)...' % timeout)
    while rclpy.ok():
        missing = []
        for name, client in clients.items():
            try:
                if not client.service_is_ready():
                    missing.append('%s not running yet' % name)
                    continue
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
                result = future.result()
                if result is None or result.current_state.id != 3:   # 3 = ACTIVE
                    label = result.current_state.label if result else 'no answer'
                    missing.append('%s is %s' % (name, label))
            except Exception as e:          # diagnostic only
                missing.append('%s check failed (%s)' % (name, e))
        if not missing:
            try:
                if tf_buffer.can_transform('map', base_frame, Time()):
                    log.info('Nav2 is ready (%.0f s).' % (time.monotonic() - started))
                    return True
                missing.append('no map -> %s transform (set the pose in RViz '
                               '"2D Pose Estimate", or is AMCL / SLAM running?)' % base_frame)
            except Exception as e:
                missing.append('transform check failed (%s)' % e)
        elapsed = time.monotonic() - started
        if elapsed >= timeout:
            log.error('Nav2 not ready after %.0f s: %s. Starting anyway.' % (
                elapsed, '; '.join(missing)))
            return False
        if elapsed - last_log >= 5.0:
            last_log = elapsed
            log.info('Waiting for Nav2 (%.0f s): %s' % (elapsed, '; '.join(missing)))
        rclpy.spin_once(node, timeout_sec=0.5)
    return False


class TreeTrace:
    """Post-tick handler: logs each time the tree moves to a different step,
    how long the previous one took, and a "still on ..." line every
    `still_every` s. A long pause then names its step in the log:
        [  41.3 s] now   Classify waste  (waiting (none x0))
    """

    def __init__(self, log, clock=time.monotonic, still_every=10.0):
        self.log = log
        self.clock = clock
        self.still_every = still_every
        self.t0 = None
        self.current = None
        self.since = 0.0
        self.last_report = 0.0

    def __call__(self, tree):
        now = self.clock()
        if self.t0 is None:
            self.t0 = now
        try:
            tip = tree.root.tip()
        except Exception:
            tip = None
        if tip is None:
            return
        t = now - self.t0
        if tip.name != self.current:
            if self.current is not None:
                self.log('[%6.1f s] done  %s (%.1f s)' % (t, self.current, now - self.since))
            self.log('[%6.1f s] now   %s  (%s)' % (t, tip.name, tip.feedback_message))
            self.current, self.since, self.last_report = tip.name, now, now
        elif now - self.last_report >= self.still_every:
            self.last_report = now
            self.log('[%6.1f s] still %s for %.0f s  (%s)' % (
                t, self.current, now - self.since, tip.feedback_message))


class NavFeedbackLogger:
    """Logs Nav2's NavigateToPose feedback: distance to go, how long it has
    been driving and - most useful when a goal "thinks" for a long time - how
    many RECOVERIES it has run (spin / back up / wait / clear costmaps)."""

    def __init__(self, node, every=3.0):
        from nav2_msgs.action import NavigateToPose
        self.node = node
        self.every = every
        self.last_log = 0.0
        self.last_recoveries = 0
        node.create_subscription(NavigateToPose.Impl.FeedbackMessage,
                                 'navigate_to_pose/_action/feedback', self._cb, 10)

    def _cb(self, msg):
        fb = msg.feedback
        now = time.monotonic()
        recoveries = int(fb.number_of_recoveries)
        if recoveries != self.last_recoveries or now - self.last_log >= self.every:
            note = ''
            if recoveries > self.last_recoveries:
                note = '  <- Nav2 is running a RECOVERY (path blocked / controller aborted)'
            self.last_recoveries, self.last_log = recoveries, now
            self.node.get_logger().info(
                'Nav2: %.2f m to go, driving %d s, %d recoveries%s' % (
                    fb.distance_remaining, fb.navigation_time.sec, recoveries, note))


def main():
    if '--render' in sys.argv:
        print(py_trees.display.unicode_tree(create_tree(dict(DEFAULTS))))
        return
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('mission_tree')
    params = params_from_node(node)
    wait_for_nav2(node, float(params['nav2_ready_timeout']))
    root = create_tree(params)
    tree = py_trees_ros.trees.BehaviourTree(root=root, unicode_tree_debug=False)
    try:
        tree.setup(node=node, timeout=15.0)
    except Exception as e:
        node.get_logger().error('tree setup failed: %s' % e)
        tree.shutdown()
        rclpy.try_shutdown()
        sys.exit(1)

    def stop_when_done(t):
        if t.root.status in (py_trees.common.Status.SUCCESS, py_trees.common.Status.FAILURE):
            node.get_logger().info('Mission finished: %s' % t.root.status.value)
            node.get_logger().info('\n' + py_trees.display.unicode_tree(
                t.root, show_status=True))
            raise SystemExit

    trace = None
    if params['trace']:
        trace = TreeTrace(node.get_logger().info)
        try:
            NavFeedbackLogger(node)
        except Exception as e:      # diagnostic only
            node.get_logger().warn('Nav2 feedback logging off: %s' % e)

    def post_tick(t):
        if trace is not None:
            trace(t)
        stop_when_done(t)

    tick_ms = int(1000.0 / float(node.get_parameter('tick_hz').value))
    node.get_logger().info('Mission tree ready.')
    tree.tick_tock(period_ms=tick_ms, post_tick_handler=post_tick)
    try:
        rclpy.spin(tree.node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        tree.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
