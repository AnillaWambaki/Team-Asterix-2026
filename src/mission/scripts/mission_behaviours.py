"""py_trees behaviours for the Asterix mission (see mission_tree.py).

Leaf behaviours only read/write ROS topics or the blackboard; driving goes
through Nav2's action servers via py_trees_ros.action_clients.

Blackboard keys (namespace /mission):
  waste_type   plastic | metal | organic   (set by ClassifyWaste)
  nav_goal     nav2_msgs NavigateToPose.Goal for the next NavigateTo
  gate_open    bool                         (set by WaitForGate)
"""

import math

import py_trees
import py_trees_ros
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Empty, Float32, String

WASTE_TYPES = ('plastic', 'metal', 'organic')


def pose_stamped(node, xyyaw, frame='map'):
    """[x, y, yaw] -> PoseStamped in the map frame."""
    x, y, yaw = xyyaw
    p = PoseStamped()
    p.header.frame_id = frame
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def _duration(seconds):
    from builtin_interfaces.msg import Duration
    return Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))


class _NodeBehaviour(py_trees.behaviour.Behaviour):
    """Grabs the ROS node py_trees_ros passes to setup()."""

    def setup(self, **kwargs):
        try:
            self.node = kwargs['node']
        except KeyError as e:
            raise KeyError('%s needs setup(node=...)' % self.name) from e


# ---------------------------------------------------------------------------
# Start signal
# ---------------------------------------------------------------------------

class WaitForStart(_NodeBehaviour):
    """RUNNING until a std_msgs/Empty arrives on `topic` after this behaviour
    started waiting, then SUCCESS. Keeps an autostarted robot still until the
    run is started on purpose:
      ros2 topic pub --once /mission/start std_msgs/msg/Empty
    """

    def __init__(self, name, topic='/mission/start'):
        super().__init__(name)
        self.topic = topic
        self.started = False

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.node.create_subscription(Empty, self.topic, self._cb, 10)

    def _cb(self, _msg):
        self.started = True

    def initialise(self):
        self.started = False
        self.node.get_logger().info('Waiting for start signal on %s' % self.topic)

    def update(self):
        if self.started:
            self.node.get_logger().info('Start signal received')
            return py_trees.common.Status.SUCCESS
        self.feedback_message = 'waiting for %s' % self.topic
        return py_trees.common.Status.RUNNING


# ---------------------------------------------------------------------------
# Perception
# ---------------------------------------------------------------------------

class ClassifyWaste(_NodeBehaviour):
    """RUNNING until /vision/waste_type has reported the same waste type
    `stable_count` times in a row, then stores it in the blackboard.

    ignore_none (default True): a 'none' / 'uncertain' frame between two
        identical labels no longer resets the count (a camera that flickers to
        'none' every other frame used to keep this waiting for ever). A
        DIFFERENT waste label still restarts the count, and so does silence
        longer than `window` s.
    timeout: FAILURE after this many seconds (0 = wait for ever), unless
        `fallback` names a waste type - then the run carries on with it.
    While waiting it logs, every 5 s, what it has heard and whether anything
    is publishing /vision/waste_type at all, so a long pause explains itself.
    """

    TOPIC = '/vision/waste_type'
    REPORT_EVERY = 5.0   # s between "still waiting" log lines

    def __init__(self, name, stable_count=3, timeout=0.0, ignore_none=True,
                 fallback='', window=3.0):
        super().__init__(name)
        self.stable_count = stable_count
        self.timeout = timeout
        self.ignore_none = ignore_none
        self.fallback = fallback if fallback in WASTE_TYPES else ''
        self.window = window
        self.bb = self.attach_blackboard_client(name=name, namespace='mission')
        self.bb.register_key('waste_type', access=py_trees.common.Access.WRITE)
        self.last = None        # last valid waste label
        self.last_seen = 0.0    # when it was heard (s, node clock)
        self.count = 0
        self.heard = 0          # messages since initialise()
        self.last_raw = None    # last message of any kind
        self.start = 0.0
        self.next_report = 0.0

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.node.create_subscription(String, self.TOPIC, self._cb, 10)

    def _now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def _cb(self, msg):
        now = self._now()
        self.heard += 1
        self.last_raw = msg.data
        label = msg.data
        if label in WASTE_TYPES:
            if label == self.last and now - self.last_seen <= self.window:
                self.count += 1
            else:
                self.count = 1
            self.last, self.last_seen = label, now
        elif not self.ignore_none:
            # old behaviour: any non-waste frame breaks the streak
            self.count, self.last = 0, label
        elif now - self.last_seen > self.window:
            # ignore_none only bridges short gaps
            self.count = 0

    def initialise(self):
        self.last, self.count, self.heard, self.last_raw = None, 0, 0, None
        self.last_seen = 0.0
        self.start = self._now()
        self.next_report = self.start + self.REPORT_EVERY

    def update(self):
        if self.count >= self.stable_count:
            self.bb.waste_type = self.last
            self.feedback_message = 'waste: %s' % self.last
            self.node.get_logger().info('Classified waste as %s' % self.last)
            return py_trees.common.Status.SUCCESS
        now = self._now()
        waited = now - self.start
        if self.timeout > 0.0 and waited > self.timeout:
            if self.fallback:
                self.bb.waste_type = self.fallback
                self.feedback_message = 'no stable label after %.0f s -> %s' % (
                    waited, self.fallback)
                self.node.get_logger().warn(
                    'Classify: %s; carrying on with fallback "%s"' % (
                        self.feedback_message, self.fallback))
                return py_trees.common.Status.SUCCESS
            self.feedback_message = 'no stable classification after %.0f s' % waited
            return py_trees.common.Status.FAILURE
        self.feedback_message = 'waiting (%s x%d)' % (self.last, self.count)
        if now >= self.next_report:
            self.next_report = now + self.REPORT_EVERY
            self._report(waited)
        return py_trees.common.Status.RUNNING

    def _report(self, waited):
        log = self.node.get_logger()
        try:
            publishers = self.node.count_publishers(self.TOPIC)
        except Exception:      # never let a diagnostic stop the run
            publishers = -1
        if publishers == 0:
            log.warn('Classify: waiting %.0f s - NOTHING publishes %s. Is vision '
                     'running (ros2 launch vision vision.launch.py)?' % (waited, self.TOPIC))
        elif self.heard == 0:
            log.warn('Classify: waiting %.0f s - %s has a publisher but sent no '
                     'message yet (camera / model still starting?)' % (waited, self.TOPIC))
        else:
            log.info('Classify: waiting %.0f s - heard %d labels, last "%s", valid '
                     'label "%s" x%d (need %d in a row)' % (
                         waited, self.heard, self.last_raw, self.last, self.count,
                         self.stable_count))


class WaitForGate(_NodeBehaviour):
    """Watches the gate for up to `timeout` s. SUCCESS as soon as it is open,
    FAILURE if it stays closed (-> the tree takes the ramp).

    source 'lidar':  open when nothing is within `open_range` m in the
                     +-`half_angle` rad sector straight ahead (the closed arm
                     is at lidar height, so the lidar sees it).
    source 'vision': open when /vision/gate_status says 'open'
                     (stop-sign colour mask - calibrate it first).
    source 'either': whichever reports open first.
    """

    def __init__(self, name, timeout=3.5, source='lidar', open_range=0.8,
                 half_angle=0.26, scan_topic='/asterixbot/scan'):
        super().__init__(name)
        self.timeout = timeout
        self.source = source
        self.open_range = open_range
        self.half_angle = half_angle
        self.scan_topic = scan_topic
        self.bb = self.attach_blackboard_client(name=name, namespace='mission')
        self.bb.register_key('gate_open', access=py_trees.common.Access.WRITE)
        self.lidar_open = None
        self.vision_open = None

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.node.create_subscription(LaserScan, self.scan_topic, self._scan_cb,
                                      qos_profile_sensor_data)
        self.node.create_subscription(String, '/vision/gate_status', self._vision_cb, 10)

    def _scan_cb(self, scan):
        ahead = [r for i, r in enumerate(scan.ranges)
                 if abs(math.remainder(scan.angle_min + i * scan.angle_increment, 2 * math.pi))
                 <= self.half_angle and scan.range_min <= r <= scan.range_max]
        self.lidar_open = not ahead or min(ahead) > self.open_range

    def _vision_cb(self, msg):
        self.vision_open = {'open': True, 'closed': False}.get(msg.data)

    def initialise(self):
        self.lidar_open = self.vision_open = None
        self.start = self.node.get_clock().now()

    def update(self):
        lidar = self.lidar_open is True and self.source in ('lidar', 'either')
        vision = self.vision_open is True and self.source in ('vision', 'either')
        if lidar or vision:
            self.bb.gate_open = True
            self.feedback_message = 'gate open (%s)' % ('lidar' if lidar else 'vision')
            self.node.get_logger().info(self.feedback_message)
            return py_trees.common.Status.SUCCESS
        waited = (self.node.get_clock().now() - self.start).nanoseconds / 1e9
        if waited > self.timeout:
            self.bb.gate_open = False
            self.feedback_message = 'gate still closed after %.1f s -> ramp' % waited
            self.node.get_logger().info(self.feedback_message)
            return py_trees.common.Status.FAILURE
        self.feedback_message = 'gate closed, waiting %.1f/%.1f s' % (waited, self.timeout)
        return py_trees.common.Status.RUNNING


class UltrasonicClear(_NodeBehaviour):
    """RUNNING while the ultrasonic sees nothing closer than `stop_distance` m,
    FAILURE once it does. Run in parallel with a NavigateTo so a close
    obstacle the lidar misses (below its scan plane) stops the robot.
    No data yet counts as clear, so a missing sensor never blocks the run.
    """

    def __init__(self, name, stop_distance=0.15, topic='/asterixbot/ultrasonic'):
        super().__init__(name)
        self.stop_distance = stop_distance
        self.topic = topic
        self.range = math.inf

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.node.create_subscription(Range, self.topic, self._cb, qos_profile_sensor_data)

    def _cb(self, msg):
        self.range = msg.range

    def initialise(self):
        self.range = math.inf

    def update(self):
        if self.range < self.stop_distance:
            self.feedback_message = 'obstacle at %.2f m' % self.range
            self.node.get_logger().warn('Ultrasonic: %s, stopping' % self.feedback_message)
            return py_trees.common.Status.FAILURE
        self.feedback_message = 'clear (%.2f m)' % self.range
        return py_trees.common.Status.RUNNING


class CheckBinColour(_NodeBehaviour):
    """At the deposit section: confirms with the camera that the section in
    front is the colour for the classified waste (/vision/bin_colour, from
    vision_publisher). SUCCESS once `stable_count` readings in a row match.

    If it doesn't see the right colour within `timeout` s - wrong colour, or
    'none' (uncalibrated / bad light) - it logs what it saw, then either fails
    (required=True: better no drop than a wrong bin) or carries on trusting the
    stored pose (required=False). A missing camera never freezes the run.
    """

    TOPIC = '/vision/bin_colour'

    def __init__(self, name, colours, timeout=3.0, stable_count=2, required=False):
        super().__init__(name)
        self.colours = colours          # {waste_type: 'blue' | 'green' | 'red'}
        self.timeout = timeout
        self.stable_count = stable_count
        self.required = required
        self.bb = self.attach_blackboard_client(name=name, namespace='mission')
        self.bb.register_key('waste_type', access=py_trees.common.Access.READ)
        self.last, self.count, self.seen = None, 0, []

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.node.create_subscription(String, self.TOPIC, self._cb, 10)

    def _cb(self, msg):
        self.count = self.count + 1 if msg.data == self.last else 1
        self.last = msg.data
        self.seen.append(msg.data)

    def initialise(self):
        self.last, self.count, self.seen = None, 0, []
        self.start = self.node.get_clock().now()
        self.want = self.colours.get(self.bb.waste_type, '')

    def update(self):
        if not self.want:
            self.feedback_message = 'no colour set for %s - skipped' % self.bb.waste_type
            return py_trees.common.Status.SUCCESS
        if self.last == self.want and self.count >= self.stable_count:
            self.feedback_message = '%s section confirmed for %s' % (self.want, self.bb.waste_type)
            self.node.get_logger().info('Bin colour: ' + self.feedback_message)
            return py_trees.common.Status.SUCCESS
        waited = (self.node.get_clock().now() - self.start).nanoseconds / 1e9
        if waited < self.timeout:
            self.feedback_message = 'looking for %s (seeing %s)' % (self.want, self.last)
            return py_trees.common.Status.RUNNING
        heard = ', '.join('%s x%d' % (c, self.seen.count(c)) for c in sorted(set(self.seen))) \
            or 'nothing on %s' % self.TOPIC
        self.feedback_message = 'expected %s for %s, saw: %s' % (
            self.want, self.bb.waste_type, heard)
        if self.required:
            self.node.get_logger().error('Bin colour check FAILED - not dropping: '
                                         + self.feedback_message)
            return py_trees.common.Status.FAILURE
        self.node.get_logger().warn('Bin colour not confirmed, trusting the pose: '
                                    + self.feedback_message)
        return py_trees.common.Status.SUCCESS


class ControlledStop(_NodeBehaviour):
    """Clean stop in the finish zone: keeps sending zero velocity until the
    odometry says the robot is still (|v| < 0.02 m/s, |w| < 0.05 rad/s) for
    `hold` s, then succeeds. After `timeout` s it succeeds anyway (logged) -
    the run is over either way.
    """

    def __init__(self, name, hold=1.0, timeout=5.0,
                 cmd_topic='/asterixbot/cmd_vel', odom_topic='/asterixbot/odom'):
        super().__init__(name)
        self.hold, self.timeout = hold, timeout
        self.cmd_topic, self.odom_topic = cmd_topic, odom_topic
        self.v = self.w = None

    def setup(self, **kwargs):
        super().setup(**kwargs)
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        self.TwistStamped = TwistStamped
        self.pub = self.node.create_publisher(TwistStamped, self.cmd_topic, 10)
        self.node.create_subscription(Odometry, self.odom_topic, self._odom, 10)

    def _odom(self, msg):
        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z

    def initialise(self):
        self.start = self.node.get_clock().now()
        self.still_since = None

    def update(self):
        stop = self.TwistStamped()
        stop.header.stamp = self.node.get_clock().now().to_msg()
        self.pub.publish(stop)
        now = self.node.get_clock().now()
        still = self.v is not None and abs(self.v) < 0.02 and abs(self.w) < 0.05
        self.still_since = (self.still_since or now) if still else None
        if self.still_since and (now - self.still_since).nanoseconds / 1e9 >= self.hold:
            self.feedback_message = 'stopped'
            self.node.get_logger().info('Controlled stop: robot still in the finish zone')
            return py_trees.common.Status.SUCCESS
        if (now - self.start).nanoseconds / 1e9 > self.timeout:
            self.feedback_message = 'not still after %.0f s (v %s, w %s) - finishing anyway' % (
                self.timeout, self.v, self.w)
            self.node.get_logger().warn('Controlled stop: ' + self.feedback_message)
            return py_trees.common.Status.SUCCESS
        self.feedback_message = 'braking (v %s, w %s)' % (self.v, self.w)
        return py_trees.common.Status.RUNNING


# ---------------------------------------------------------------------------
# Actuators
# ---------------------------------------------------------------------------

class PublishFloat(_NodeBehaviour):
    """Publishes one Float32 (servo angle, deg) and succeeds."""

    def __init__(self, name, topic, value):
        super().__init__(name)
        self.topic = topic
        self.value = float(value)

    def setup(self, **kwargs):
        super().setup(**kwargs)
        self.pub = self.node.create_publisher(Float32, self.topic, 10)

    def update(self):
        self.pub.publish(Float32(data=self.value))
        self.feedback_message = '%s <- %.0f' % (self.topic, self.value)
        return py_trees.common.Status.SUCCESS


# ---------------------------------------------------------------------------
# Navigation
# ---------------------------------------------------------------------------

class SetNavGoal(_NodeBehaviour):
    """Writes a NavigateToPose goal to /mission/nav_goal.

    pose: [x, y, yaw] in the map frame, or a dict {waste_type: [x, y, yaw]}
    to pick the pose for the classified waste.
    """

    def __init__(self, name, pose):
        super().__init__(name)
        self.pose = pose
        self.bb = self.attach_blackboard_client(name=name, namespace='mission')
        self.bb.register_key('nav_goal', access=py_trees.common.Access.WRITE)
        if isinstance(pose, dict):
            self.bb.register_key('waste_type', access=py_trees.common.Access.READ)

    def update(self):
        pose = self.pose
        if isinstance(pose, dict):
            pose = pose.get(self.bb.waste_type)
            if pose is None:
                self.feedback_message = 'no pose for %s' % self.bb.waste_type
                return py_trees.common.Status.FAILURE
        goal = NavigateToPose.Goal()
        goal.pose = pose_stamped(self.node, pose)
        self.bb.nav_goal = goal
        self.feedback_message = 'goal (%.2f, %.2f, %.2f)' % tuple(pose)
        return py_trees.common.Status.SUCCESS


def navigate_to(name, pose, action='navigate_to_pose'):
    """Sequence: set the goal, then hand it to Nav2 (gate-aware NavigateToPose tree)."""
    seq = py_trees.composites.Sequence(name=name, memory=True)
    seq.add_children([
        SetNavGoal('%s goal' % name, pose),
        py_trees_ros.action_clients.FromBlackboard(
            name='%s nav' % name, action_type=NavigateToPose, action_name=action,
            key='/mission/nav_goal'),
    ])
    return seq


def navigate_route(name, poses):
    """Visit waypoints in order (forces a route, e.g. over the ramp)."""
    seq = py_trees.composites.Sequence(name=name, memory=True)
    seq.add_children([navigate_to('%s %d' % (name, i + 1), p) for i, p in enumerate(poses)])
    return seq


def spin(name, yaw, time_allowance=10.0):
    goal = Spin.Goal(target_yaw=float(yaw), time_allowance=_duration(time_allowance))
    return py_trees_ros.action_clients.FromConstant(
        name=name, action_type=Spin, action_name='spin', action_goal=goal)


def drive_forward(name, distance, speed=0.08, time_allowance=10.0):
    goal = DriveOnHeading.Goal(speed=float(speed), time_allowance=_duration(time_allowance))
    goal.target.x = float(distance)
    return py_trees_ros.action_clients.FromConstant(
        name=name, action_type=DriveOnHeading, action_name='drive_on_heading', action_goal=goal)


def back_up(name, distance, speed=0.08, time_allowance=10.0):
    goal = BackUp.Goal(speed=float(speed), time_allowance=_duration(time_allowance))
    goal.target.x = float(distance)
    return py_trees_ros.action_clients.FromConstant(
        name=name, action_type=BackUp, action_name='backup', action_goal=goal)
