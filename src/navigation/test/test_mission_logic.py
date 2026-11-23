import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from mission_logic import LabelVoter, Mission, placeholder_bins, select_goal  # noqa: E402

BINS = {'plastic': [1.0, 2.0, 0.5], 'metal': [3.0, 4.0, 1.0], 'organic': [5.0, 6.0, 1.5]}


def test_select_goal():
    assert select_goal('Metal', BINS) == (3.0, 4.0, 1.0)
    assert select_goal('uncertain', BINS) is None
    assert select_goal('glass', BINS) is None
    assert select_goal(None, BINS) is None


def test_voter_needs_agreement():
    v = LabelVoter(window=5, needed=4)
    for lab in ['metal', 'metal', 'plastic', 'metal']:
        assert v.add(lab) is None or lab == 'metal'
    assert v.add('metal') == 'metal'
    assert LabelVoter(5, 4).add('uncertain') is None


def test_one_noisy_frame_does_not_send_goal():
    m = Mission(BINS, bins_calibrated=True, needed=4)
    sent = [m.on_label(l, t) for t, l in enumerate(['metal', 'metal', 'plastic', 'metal', 'plastic'])]
    assert all(s is None for s in sent)


def test_sends_once_then_waits_for_result():
    m = Mission(BINS, bins_calibrated=True)
    out = [m.on_label('plastic', t) for t in range(5)]
    sent = [o for o in out if o]
    assert len(sent) == 1 and sent[0][1] == (1.0, 2.0, 0.5)
    assert m.state == 'NAVIGATING'
    assert m.on_label('plastic', 6) is None          # busy


def test_rearm_and_different_label():
    m = Mission(BINS, bins_calibrated=True, rearm_s=10.0)
    for t in range(5):
        m.on_label('plastic', t)
    m.on_result(True, 5.0)
    assert m.state == 'IDLE'
    assert all(m.on_label('plastic', 6 + i) is None for i in range(5))   # still rearming
    got = None
    for i in range(5):
        got = m.on_label('organic', 7 + i) or got
    assert got and got[0] == 'organic'


def test_uncalibrated_never_moves():
    m = Mission(BINS, bins_calibrated=False)
    assert all(m.on_label('metal', t) is None for t in range(10))
    assert Mission(BINS, False, allow_uncalibrated=True).enabled


def _send(m, label='metal', t0=0.0):
    out = None
    for i in range(5):
        out = m.on_label(label, t0 + i * 0.2) or out
    return out


def test_placeholder_bins_keep_mission_disabled():
    zeros = {'plastic': [0, 0, 0], 'metal': [3.0, 4.0, 1.0], 'organic': [0.0, 0.0, 0.0]}
    assert placeholder_bins(zeros) == ['organic', 'plastic']
    m = Mission(zeros, bins_calibrated=True)
    assert not m.enabled and _send(m) is None
    assert Mission(zeros, bins_calibrated=True, allow_uncalibrated=True).enabled
    assert Mission(BINS, bins_calibrated=True).enabled


def test_timeout_only_while_navigating():
    m = Mission(BINS, bins_calibrated=True, nav_timeout_s=30.0)
    assert not m.check_timeout(1000.0)                  # idle
    assert _send(m, t0=0.0)
    assert not m.check_timeout(20.0)
    assert m.check_timeout(30.8)                        # 30.8 - 0.0 (sent on 5th label at t=0.8)
    assert m.on_result(False, 31.0) == 'FAILED' and m.state == 'IDLE'
    assert not m.check_timeout(500.0)


def test_timeout_disabled_with_zero():
    m = Mission(BINS, bins_calibrated=True, nav_timeout_s=0)
    _send(m)
    assert not m.check_timeout(1e6)


def test_stray_or_duplicate_result_is_ignored():
    m = Mission(BINS, bins_calibrated=True)
    assert m.on_result(True, 1.0) is None               # nothing running
    _send(m)
    assert m.on_result(True, 2.0) == 'SUCCEEDED'
    assert m.on_result(False, 2.5) is None              # duplicate
    assert m.last_result == 'SUCCEEDED'


def test_stop_aborts_and_blocks_until_resume():
    m = Mission(BINS, bins_calibrated=True)
    _send(m, 'plastic')
    assert m.stop(5.0) == 'plastic'
    assert m.state == 'IDLE' and m.stopped and m.last_result == 'FAILED'
    assert _send(m, 'organic', 6.0) is None             # blocked while stopped
    m.resume()
    assert _send(m, 'organic', 20.0)[0] == 'organic'


def test_failed_trip_can_retry_after_rearm():
    m = Mission(BINS, bins_calibrated=True, rearm_s=10.0)
    _send(m, 'metal', 0.0)
    m.on_result(False, 3.0)
    assert _send(m, 'metal', 4.0) is None
    assert _send(m, 'metal', 14.0)[0] == 'metal'
