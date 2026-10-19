import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from mission_logic import LabelVoter, Mission, select_goal  # noqa: E402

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
