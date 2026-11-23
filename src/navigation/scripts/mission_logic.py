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


def placeholder_bins(bins):
    """Names of bins still at the (0, 0, 0) placeholder pose."""
    return sorted(name for name, goal in bins.items()
                  if goal is not None and len(goal) == 3
                  and all(float(v) == 0.0 for v in goal))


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
    """IDLE -> NAVIGATING -> IDLE (result recorded in `last_result`).

    Only one goal at a time. After a finished trip the same label is ignored
    until `rearm_s` has passed (the waste is still in front of the camera while
    the robot drives away), unless a different label shows up.

    Safety:
      * a trip that has not finished after `nav_timeout_s` is reported by
        check_timeout() so the caller can cancel it (0 disables the timeout);
      * stop() aborts the current trip and blocks new goals until resume();
      * calibrated bins still sitting at the (0, 0, 0) placeholder keep the
        mission disabled, so a forgotten bin can't send the robot to the origin.
    """

    def __init__(self, bins, bins_calibrated=False, allow_uncalibrated=False,
                 window=5, needed=4, rearm_s=10.0, nav_timeout_s=120.0):
        self.bins = bins
        self.placeholders = placeholder_bins(bins)
        self.enabled = allow_uncalibrated or (bins_calibrated and not self.placeholders)
        self.voter = LabelVoter(window, needed)
        self.rearm_s = rearm_s
        self.nav_timeout_s = nav_timeout_s
        self.state = 'IDLE'
        self.stopped = False
        self.current_label = None
        self.started_at = None
        self.last_result = None
        self.last_done_label = None
        self.last_done_time = None

    def on_label(self, label, now):
        """Feed a vision label. Returns (label, (x, y, yaw)) when a new goal
        should be sent, else None."""
        voted = self.voter.add(label)
        if self.stopped or self.state != 'IDLE' or voted is None or not self.enabled:
            return None
        if (voted == self.last_done_label and self.last_done_time is not None
                and now - self.last_done_time < self.rearm_s):
            return None
        goal = select_goal(voted, self.bins)
        if goal is None:
            return None
        self.state = 'NAVIGATING'
        self.current_label = voted
        self.started_at = now
        return voted, goal

    def check_timeout(self, now):
        """True if the current trip has run longer than nav_timeout_s. The caller
        cancels the Nav2 goal and then calls on_result(False, now)."""
        return (self.state == 'NAVIGATING' and self.nav_timeout_s > 0
                and self.started_at is not None
                and now - self.started_at >= self.nav_timeout_s)

    def on_result(self, success, now):
        """Record the end of a trip. Returns 'SUCCEEDED' / 'FAILED', or None
        when no trip was running (a late or duplicate result is ignored)."""
        if self.state != 'NAVIGATING':
            return None
        self.last_result = 'SUCCEEDED' if success else 'FAILED'
        self.last_done_label = self.current_label
        self.last_done_time = now
        self.current_label = None
        self.started_at = None
        self.voter.clear()
        self.state = 'IDLE'
        return self.last_result

    def stop(self, now):
        """Abort any trip and refuse new goals until resume(). Returns the label
        of the aborted trip, or None."""
        label = self.current_label
        self.on_result(False, now)
        self.stopped = True
        return label

    def resume(self):
        self.stopped = False
        self.voter.clear()
