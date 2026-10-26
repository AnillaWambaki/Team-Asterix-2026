"""Tests for the mission tree's non-ROS logic: classification, the step trace,
the Nav2 feedback logger, parameter names and the fast Nav2 behavior tree.

    python3 -m pytest src/mission/test/test_mission_logic.py -q

Needs only py_trees (pip install py_trees). When ROS isn't installed the ROS
modules are replaced by tiny stand-ins, so this also runs on a laptop.
"""
import importlib
import os
import sys
import types
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import pytest

py_trees = pytest.importorskip('py_trees')

HERE = Path(__file__).resolve().parent
SCRIPTS = HERE.parent / 'scripts'
SRC = HERE.parents[1]
sys.path.insert(0, str(SCRIPTS))


def _stub_ros_if_missing():
    """Stand-ins for the ROS packages mission_*.py import, only if absent."""
    def need(name):
        try:
            importlib.import_module(name)
            return False
        except ImportError:
            return True

    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m

    class Msg:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    if need('rclpy'):
        mod('rclpy', ok=lambda: True, init=lambda *a, **k: None)
        mod('rclpy.qos', qos_profile_sensor_data=object())
        mod('rclpy.executors', ExternalShutdownException=RuntimeError)
    if need('geometry_msgs'):
        mod('geometry_msgs')
        mod('geometry_msgs.msg', PoseStamped=Msg)
    if need('sensor_msgs'):
        mod('sensor_msgs')
        mod('sensor_msgs.msg', LaserScan=Msg, Range=Msg)
    if need('std_msgs'):
        mod('std_msgs')
        mod('std_msgs.msg', Empty=Msg, Float32=Msg, String=Msg)
    if need('nav2_msgs'):
        class Action:
            class Goal(Msg):
                def __init__(self, **kw):
                    super().__init__(**kw)
                    self.target = SimpleNamespace(x=0.0, y=0.0, z=0.0)

            class Impl:
                FeedbackMessage = Msg
        mod('nav2_msgs')
        mod('nav2_msgs.action', BackUp=Action, DriveOnHeading=Action,
            NavigateToPose=Action, Spin=Action)
    if need('builtin_interfaces'):
        mod('builtin_interfaces')
        mod('builtin_interfaces.msg', Duration=Msg)
    if need('py_trees_ros'):
        class Leaf(py_trees.behaviour.Behaviour):
            def __init__(self, name, **kw):
                super().__init__(name)

            def update(self):
                return py_trees.common.Status.SUCCESS
        ac = mod('py_trees_ros.action_clients', FromBlackboard=Leaf, FromConstant=Leaf)
        mod('py_trees_ros', action_clients=ac, trees=types.SimpleNamespace())


_stub_ros_if_missing()
mb = importlib.import_module('mission_behaviours')
mt = importlib.import_module('mission_tree')


# --------------------------------------------------------------------------
# fakes
# --------------------------------------------------------------------------
class FakeLog:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(('info', m))

    def warn(self, m):
        self.lines.append(('warn', m))

    error = warn

    def text(self):
        return '\n'.join(m for _, m in self.lines)


class FakeNode:
    def __init__(self, publishers=1):
        self.t = 100.0
        self.log = FakeLog()
        self.publishers = publishers
        self.subs = []

    def get_clock(self):
        node = self
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(node.t * 1e9)))

    def get_logger(self):
        return self.log

    def create_subscription(self, typ, topic, cb, qos):
        self.subs.append((topic, cb))

    def count_publishers(self, topic):
        return self.publishers


def classifier(node, **kw):
    py_trees.blackboard.Blackboard.clear()
    c = mb.ClassifyWaste('Classify', **kw)
    c.setup(node=node)
    c.initialise()
    return c


def hear(node, c, label, dt=0.5):
    node.t += dt
    c._cb(SimpleNamespace(data=label))


S = py_trees.common.Status


# --------------------------------------------------------------------------
# ClassifyWaste
# --------------------------------------------------------------------------
def test_three_identical_labels_succeed():
    n = FakeNode()
    c = classifier(n, stable_count=3)
    for _ in range(3):
        hear(n, c, 'metal')
    assert c.update() == S.SUCCESS
    assert py_trees.blackboard.Blackboard.get('/mission/waste_type') == 'metal'


def test_none_flicker_is_bridged_by_default():
    n = FakeNode()
    c = classifier(n, stable_count=3)
    for label in ('metal', 'none', 'metal', 'none', 'metal'):
        hear(n, c, label)
    assert c.update() == S.SUCCESS


def test_none_flicker_resets_with_old_behaviour():
    n = FakeNode()
    c = classifier(n, stable_count=3, ignore_none=False)
    for label in ('metal', 'none', 'metal', 'none', 'metal'):
        hear(n, c, label)
    assert c.update() == S.RUNNING


def test_different_label_restarts_the_count():
    n = FakeNode()
    c = classifier(n, stable_count=3)
    for label in ('metal', 'metal', 'plastic', 'plastic'):
        hear(n, c, label)
    assert c.update() == S.RUNNING
    hear(n, c, 'plastic')
    assert c.update() == S.SUCCESS
    assert py_trees.blackboard.Blackboard.get('/mission/waste_type') == 'plastic'


def test_long_silence_restarts_the_count():
    n = FakeNode()
    c = classifier(n, stable_count=3, window=3.0)
    hear(n, c, 'metal')
    hear(n, c, 'metal')
    hear(n, c, 'metal', dt=10.0)      # 10 s gap > window: starts again at 1
    assert c.update() == S.RUNNING


def test_timeout_without_fallback_fails():
    n = FakeNode()
    c = classifier(n, stable_count=3, timeout=20.0)
    n.t += 25.0
    assert c.update() == S.FAILURE


def test_timeout_with_fallback_continues():
    n = FakeNode()
    c = classifier(n, stable_count=3, timeout=20.0, fallback='organic')
    n.t += 25.0
    assert c.update() == S.SUCCESS
    assert py_trees.blackboard.Blackboard.get('/mission/waste_type') == 'organic'
    assert 'fallback' in n.log.text()


def test_invalid_fallback_is_ignored():
    n = FakeNode()
    c = classifier(n, stable_count=3, timeout=20.0, fallback='glass')
    n.t += 25.0
    assert c.update() == S.FAILURE


def test_zero_timeout_waits_forever():
    n = FakeNode()
    c = classifier(n, stable_count=3, timeout=0.0, fallback='metal')
    n.t += 10000.0
    assert c.update() == S.RUNNING


def test_waiting_names_a_missing_vision_node():
    n = FakeNode(publishers=0)
    c = classifier(n, stable_count=3)
    n.t += 6.0
    assert c.update() == S.RUNNING
    assert ('warn' in [lvl for lvl, _ in n.log.lines]
            and 'NOTHING publishes' in n.log.text())


def test_waiting_reports_labels_heard():
    n = FakeNode(publishers=1)
    c = classifier(n, stable_count=3)
    hear(n, c, 'none')
    n.t += 6.0
    c.update()
    assert 'heard 1 labels' in n.log.text()


# --------------------------------------------------------------------------
# TreeTrace
# --------------------------------------------------------------------------
def make_tree():
    seq = py_trees.composites.Sequence(name='Run', memory=True)
    seq.add_children([
        py_trees.behaviours.StatusQueue(
            name='Step A', queue=[S.RUNNING, S.RUNNING, S.RUNNING], eventually=S.SUCCESS),
        py_trees.behaviours.StatusQueue(
            name='Step B', queue=[S.RUNNING], eventually=S.SUCCESS),
    ])
    return py_trees.trees.BehaviourTree(seq)


def test_trace_logs_step_changes_with_times():
    lines = []
    now = [1000.0]
    trace = mt.TreeTrace(lines.append, clock=lambda: now[0], still_every=10.0)
    tree = make_tree()
    for _ in range(6):
        tree.tick()
        trace(tree)
        now[0] += 5.0
    text = '\n'.join(lines)
    assert 'now   Step A' in text
    assert 'done  Step A' in text
    assert 'now   Step B' in text
    assert 'still Step A' in text          # sat on Step A for >= 10 s


def test_trace_survives_an_untouched_tree():
    lines = []
    trace = mt.TreeTrace(lines.append)
    trace(make_tree())                      # never ticked: tip() is None
    assert lines == []


# --------------------------------------------------------------------------
# NavFeedbackLogger / wait_for_nav2
# --------------------------------------------------------------------------
def feedback(dist, recoveries, secs=10):
    return SimpleNamespace(feedback=SimpleNamespace(
        distance_remaining=dist, number_of_recoveries=recoveries,
        navigation_time=SimpleNamespace(sec=secs)))


def test_nav_feedback_flags_recoveries_and_is_throttled(monkeypatch):
    n = FakeNode()
    clock = [0.0]
    monkeypatch.setattr(mt.time, 'monotonic', lambda: clock[0])
    clock[0] = 10.0
    fb = mt.NavFeedbackLogger(n, every=3.0)
    assert n.subs[0][0] == 'navigate_to_pose/_action/feedback'
    cb = n.subs[0][1]
    cb(feedback(2.0, 0))
    cb(feedback(1.9, 0))                   # inside the 3 s window: not logged
    assert len(n.log.lines) == 1
    clock[0] += 1.0
    cb(feedback(1.8, 1))                   # a recovery started: logged at once
    assert len(n.log.lines) == 2 and 'RECOVERY' in n.log.lines[-1][1]
    clock[0] += 5.0
    cb(feedback(1.7, 1))                   # same recovery count, interval passed
    assert 'RECOVERY' not in n.log.lines[-1][1]


def test_wait_for_nav2_zero_timeout_skips():
    assert mt.wait_for_nav2(FakeNode(), 0.0) is True


# --------------------------------------------------------------------------
# parameters and tree construction
# --------------------------------------------------------------------------
def flatten(d, prefix=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flatten(v, prefix + k + '.'))
        else:
            out[prefix + k] = v
    return out


@pytest.mark.parametrize('yaml_name', ['mission.yaml', 'mission_test.yaml'])
def test_every_yaml_parameter_is_a_known_parameter(yaml_name):
    yaml = pytest.importorskip('yaml')
    path = SRC / 'mission' / 'config' / yaml_name
    if not path.exists():
        pytest.skip('%s not present' % yaml_name)
    params = yaml.safe_load(path.read_text())['mission_tree']['ros__parameters']
    unknown = set(flatten(params)) - set(mt.DEFAULTS)
    assert not unknown, 'typo or unsupported parameters: %s' % sorted(unknown)


def test_new_defaults_exist():
    for key in ('classify_ignore_none', 'classify_fallback', 'nav2_ready_timeout', 'trace'):
        assert key in mt.DEFAULTS


def test_tree_builds_with_defaults_and_with_a_fallback():
    p = dict(mt.DEFAULTS)
    root = mt.create_tree(p)
    assert py_trees.display.unicode_tree(root)
    p.update(classify_timeout=20.0, classify_fallback='plastic', wait_for_start=True)
    root = mt.create_tree(p)
    classify = [n for n in root.iterate() if isinstance(n, mb.ClassifyWaste)][0]
    assert classify.fallback == 'plastic' and classify.timeout == 20.0


# --------------------------------------------------------------------------
# the fast Nav2 tree
# --------------------------------------------------------------------------
NAV_TREES = SRC / 'navigation' / 'behavior_trees'


def attrs_by_tag(path):
    out = {}
    for el in ET.parse(path).getroot().iter():
        out.setdefault(el.tag, set()).update(el.attrib)
    return out


def test_fast_tree_uses_only_known_nodes_and_ports():
    gate_path = NAV_TREES / 'navigate_to_pose_gate_aware.xml'
    fast_path = NAV_TREES / 'navigate_to_pose_fast.xml'
    if not (gate_path.exists() and fast_path.exists()):
        pytest.skip('behavior trees not present')
    gate, fast = attrs_by_tag(gate_path), attrs_by_tag(fast_path)
    # Only RateController (a stock Nav2 decorator, port "hz") is new
    assert set(fast) - set(gate) <= {'RateController'}
    for tag, ports in fast.items():
        if tag in gate:
            assert ports <= gate[tag], '%s: unknown ports %s' % (tag, ports - gate[tag])
    assert fast['RateController'] == {'hz'}


def test_fast_tree_is_well_formed_and_bounded():
    root = ET.parse(NAV_TREES / 'navigate_to_pose_fast.xml').getroot()
    assert root.get('main_tree_to_execute') == 'MainTree'
    ids = {t.get('ID') for t in root.iter('BehaviorTree')}
    assert 'MainTree' in ids
    top = next(root.iter('RecoveryNode'))
    assert int(top.get('number_of_retries')) <= 4          # aborts, never dithers
    waits = [float(w.get('wait_duration')) for w in root.iter('Wait')]
    assert waits and max(waits) <= 2.0                     # no 5 s gate waits
