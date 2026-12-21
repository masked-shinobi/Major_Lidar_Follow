"""Lesson 15A unit tests plus one short frozen inference check."""
import numpy as np
import pytest

from src.environments import dynamic_predictive_safety_filter as f
from src.environments import dynamic_predictive_safety_filter_eval as x
from src.environments.predictive_safety_filter import DISTANCE_SCALE, RELATIVE_VELOCITY_SCALE


def scan(center=None, ego=0., yaw=0., velocity=(0.,0.)):
    obs=np.ones(50,np.float32)
    obs[36:38]=[3/DISTANCE_SCALE,0]
    obs[38:40]=(np.asarray(velocity)-f.rotation(-yaw)@[ego,0])/RELATIVE_VELOCITY_SCALE
    obs[40:42]=ego/f.V,yaw/(f.W*f.DT)
    if center is not None:
        p=np.array(center)
        dot=f.BEAM_DIRECTIONS@p
        disc=dot**2-p@p+.34**2
        ok=(dot>0)&(disc>=0)
        obs[:36][ok]=(dot[ok]-np.sqrt(disc[ok]))/6
    return obs


@pytest.mark.parametrize("vel",[(0.,0.),(0.,-.16)])
def test_association_with_translation_and_yaw(vel):
    tracker=f.Tracker()
    p=np.array([1.,.2])
    tracker.update(scan(p))
    for _ in range(4):
        p=f.rotation(-.05)@(p+f.DT*(np.asarray(vel)-[.3,0]))
        vel=f.rotation(-.05)@vel
        tracker.update(scan(p,.3,.05))
        assert len(tracker.tracks)==1
    o=tracker.tracks[0]
    np.testing.assert_allclose(o.center,p,atol=.001)
    np.testing.assert_allclose(o.velocity,vel,atol=.001)
    assert o.quality==5


def test_sparse_uncertainty_and_expiry():
    tr=f.Tracker()
    obs=scan()
    obs[18]=.3
    tr.update(obs)
    assert tr.tracks[0].quality==0
    before=tr.tracks[0].uncertainty(1,tr.cfg)
    tr.update(scan())
    assert tr.tracks[0].uncertainty(1,tr.cfg)>before
    for _ in range(tr.cfg.memory):
        tr.update(scan())
    assert not tr.tracks


def test_turn_change_in_current_axes():
    tr=f.Tracker()
    tr.update(scan(velocity=(.25,0)))
    tr.update(scan(yaw=.08,velocity=f.rotation(-.125)@[.25,0]))
    assert tr.turn==pytest.approx(-.45,abs=1e-5)
    assert tr.future[-1,1]<-.1


def test_crossing_and_stop_risk():
    tr=f.Tracker()
    for k in range(5):
        obs=scan([.86,-.25+.02*k])
        tr.update(obs)
    _,d=f.decide(obs,[.55,0],[0.,0.],tr)
    assert "obstacle_forecast" in d["intervention_reason"]
    assert d["mode"]=="classical_fallbacks" and not d["unresolved"]
    for turn in (0.,1.):
        tr.tracks=[f.Track(np.array([.95,0]),.34,np.array([-.2,0]),5)]
        _,d=f.decide(obs,[0.,turn],[0.,0.],tr)
        assert "obstacle_forecast" in d["stop_rejection"] and d["intervention"]


def test_no_safe_action_and_wall():
    tr=f.Tracker()
    obs=scan()
    obs[42]=.01
    tr.update(obs)
    _,d=f.decide(obs,[.6,0],[0.,0.],tr)
    assert "boundary" in d["intervention_reason"]
    obs[:36]=.03
    tr.update(obs)
    command,d=f.decide(obs,[.6,0],[.3,0],tr)
    assert d["unresolved"]
    np.testing.assert_equal(command,[0,0])


def test_frozen_and_reset_isolation():
    x.archive.verify_lock()
    policy=x.ev.frozen()
    s=x.fixed()[1]
    with x.ScheduledV3(s["file"],s) as child:
        env=f.DynamicEnv(x._V4Task(child,x.COMMON))
        obs,_=env.reset(seed=42)
        assert obs.shape==(50,)
        a=policy(obs)
        assert env.action_space.contains(a)
        result,*_=env.step(a)
        assert env.observation_space.contains(result) and env.tracker.tracks
        new,_=env.reset(seed=42)
        assert not env.tracker.tracks and env.tracker.previous is None
        np.testing.assert_allclose(new,obs)


def test_fresh_generation_and_duplicate_key():
    old={x.signature(s) for s in x.archived()}
    new=list(x.archive.generate(x.DESIGN))
    assert len({x.signature(s) for s in new}-old)==120
    assert [sum(s["phase"]==k for s in new) for k in "AB"]==[60,60]
