import numpy as np
import pytest

from adapter import measure
from refinement import RefinementPolicy, reachable_slack, v3


@pytest.mark.parametrize('mode', ['hybrid_adaptive_21', 'hybrid_selective_21'])
@pytest.mark.parametrize('seed', [42, 51000101, 51000102, 51000103])
def test_frozen_contract(mode, seed):
    policy = RefinementPolicy(mode, seed)
    assert policy.model.observation_space.shape == (50,)
    for hidden in (False, False, False, True, False, False, False):
        frame, visible = measure(np.full(36, 6.), [2,5,0], [3.45,5,0],
                                 ([2,5,0], [3.42,5,0]), [], hidden)
        v, w, data = policy.step(frame, bool(visible))
        assert 0 <= v <= .60 and abs(w) <= 1.5
        if hidden:
            assert not data.get('adaptive') and not data.get('predictive_override')


def test_stopping_is_not_a_clearance_witness():
    tracker = v3.Tracker()
    disk = v3.Track(np.array([0., .95]), .36, np.array([0., -.19]), 4)
    stop, escape = reachable_slack([[0.,0.], [.60,0.]], np.zeros(2), np.zeros(2),
                                   [disk], tracker.cfg, .2)
    assert stop < 0 < escape


def test_motion_disagreement_expands_stop_path():
    tracker = v3.Tracker()
    disk = v3.Track(np.array([.95,0.]), .36, np.zeros(2), 4)
    at_rest = reachable_slack([[0.,0.]], [0.,0.], [0.,0.], [disk], tracker.cfg, .2)
    still_moving = reachable_slack([[0.,0.]], [.4,0.], [0.,0.], [disk], tracker.cfg, .2)
    assert still_moving[0] < at_rest[0]
