"""ROS-free core of the mission manager: which bin goal to drive to, and when.

Kept separate from mission_manager.py so it can be unit-tested without ROS
(see test/test_mission_logic.py).
"""

from collections import Counter, deque

IGNORED_LABELS = ('', 'none', 'uncertain', 'unknown')


def select_goal(label, bins):
    """Return (x, y, yaw) in the map frame for a waste label, or None."""
    label = (label or '').strip().lower()
    if label in IGNORED_LABELS:
        return None
    goal = bins.get(label)
    if goal is None or len(goal) != 3:
        return None
    return tuple(float(v) for v in goal)


class LabelVoter:
    """Debounce the vision output: a label only counts once it has made up
    `needed` of the last `window` messages, so a single misclassified frame
    can't send the robot to the wrong bin."""

    def __init__(self, window=5, needed=4):
        self.window = window
        self.needed = needed
        self.history = deque(maxlen=window)

    def add(self, label):
        self.history.append((label or '').strip().lower())
        if len(self.history) < self.needed:
            return None
        label, count = Counter(self.history).most_common(1)[0]
        if count >= self.needed and label not in IGNORED_LABELS:
            return label
        return None

    def clear(self):
        self.history.clear()


class Mission:
    """IDLE -> NAVIGATING -> (SUCCEEDED | FAILED) -> IDLE.

    Only one goal at a time. After a finished trip the same label is ignored
    until `rearm_s` has passed (the waste is still in front of the camera while
    the robot drives away), unless a different label shows up."""

    def __init__(self, bins, bins_calibrated=False, allow_uncalibrated=False,
                 window=5, needed=4, rearm_s=10.0):
        self.bins = bins
        self.enabled = bins_calibrated or allow_uncalibrated
        self.voter = LabelVoter(window, needed)
        self.rearm_s = rearm_s
        self.state = 'IDLE'
        self.current_label = None
        self.last_done_label = None
        self.last_done_time = None

    def on_label(self, label, now):
        """Feed a vision label. Returns (label, (x, y, yaw)) when a new goal
        should be sent, else None."""
        voted = self.voter.add(label)
        if self.state != 'IDLE' or voted is None or not self.enabled:
            return None
        if (voted == self.last_done_label and self.last_done_time is not None
                and now - self.last_done_time < self.rearm_s):
            return None
        goal = select_goal(voted, self.bins)
        if goal is None:
            return None
        self.state = 'NAVIGATING'
        self.current_label = voted
        return voted, goal

    def on_result(self, success, now):
        self.state = 'SUCCEEDED' if success else 'FAILED'
        self.last_done_label = self.current_label
        self.last_done_time = now
        self.current_label = None
        self.voter.clear()
        self.state = 'IDLE'
        return 'SUCCEEDED' if success else 'FAILED'
