from contextlib import closing
import numpy as np
import pytest

from src.environments.predictive_safety_filter import (
    Prediction, PredictiveEnv, assess, choose, paths, target_state, DT, V, W,
    DISTANCE_SCALE, RELATIVE_VELOCITY_SCALE, ResidualConfig, rejection,
)
from src.environments import predictive_safety_filter_eval as ev


def scene(distance=.8,velocity=-.25):
    o=np.zeros(50,np.float32)
    o[:36]=1
    o[42:46]=.45
    o[36]=distance/DISTANCE_SCALE
    o[38]=velocity/RELATIVE_VELOCITY_SCALE
    return o


def test_current_body_velocity():
    o=scene(1,0)
    o[40:42]=[.5,-.8]
    angle=-.8*W*DT
    own=.5*V*np.array([np.cos(angle),-np.sin(angle)])
    o[38:40]=(np.array([.12,.2])-own)/RELATIVE_VELOCITY_SCALE
    pos,vel=target_state(o)
    np.testing.assert_allclose(pos,[1,0],atol=1e-6)
    np.testing.assert_allclose(vel,[.12,.2],atol=1e-6)


@pytest.mark.parametrize("w",[0.,1.5,-1.5])
def test_stationary_prediction(w):
    config=Prediction()
    plans=np.tile([0.,w],(1,config.ticks,1))
    for speed in [-.25,.25]:
        slack,gap,wall,lidar=assess(scene(velocity=speed),plans,config,ResidualConfig())
        assert gap[0,-1]==pytest.approx(.8+speed*1.5-.45,abs=1e-6)
        assert (slack[0]<0)==(speed<0)
        _,d=choose(scene(velocity=speed),[0,w],[0,w])
        assert ("moving_target" in d["stop_rejection"])==(speed<0)


def test_turn_first_and_escape():
    plans=np.array([[[0,1.5],[.6,0]]])
    np.testing.assert_allclose(paths(plans)[0,1],.06*np.array([np.cos(.15),np.sin(.15)]))
    # Approaching from behind. Moving forward opens the gap.
    o=scene(-.8,.25)
    cmd,d=choose(o,[0,0],[0,0])
    assert d["evasive"] and not d["unresolved"] and d["target_slack"]>0
    assert 0<=cmd[0]<=V and abs(cmd[1])<=W


def test_no_safe_and_reset_uncertainty():
    cmd,d=choose(scene(.46),[0,0],[0,0])
    assert d["unresolved"]
    assert 0<=cmd[0]<=V and abs(cmd[1])<=W
    _,d=choose(scene(.9,0),[0,0],[0,0],initial=True)
    assert "moving_target" in d["stop_rejection"]


@pytest.mark.parametrize("hazard",["lidar","boundary"])
def test_v1_protection(hazard):
    o=scene(3.,0)
    if hazard=="lidar":
        o[17]=.4/6
    else:
        o[42]=.01
    assert rejection(o,[.6,0],ResidualConfig())==hazard
    cmd,info=choose(o,[.6,0],[0,0])
    assert hazard in info["intervention_reason"]
    assert info["mode"]=="classical_fallbacks"
    assert cmd[0]==0


def test_frozen_model_and_history():
    policy=ev.frozen()
    with closing(PredictiveEnv(ev.MovingTargetFollowingEnvV4(reward_config=ev.COMMON))) as env:
        obs,_=env.reset(seed=42)
        assert obs.shape==(50,) and env.observation_space.contains(obs)
        for i in range(3):
            new,reward,_,_,info=env.step(policy(obs))
            assert env.observation_space.contains(new)
            assert reward==pytest.approx(sum(info["reward_terms"].values()))
            assert np.isfinite(info["forecast_next"])
            if i:
                assert abs(info["forecast_next"]-(info["distance"]-.45))<.001
            obs=new
        _,info=env.reset(seed=42)
        assert env.initial and info["unresolved_count"]==0


def test_gate_and_preservation():
    rows=[]
    for label in ev.POLICIES:
        for i in range(2):
            row=dict.fromkeys(ev.METRICS,0.)
            row.update(policy=label,category="empty",scenario=str(i),completed=True,
                       physical_collision=False,boundary_violation=False,
                       following_pct={"HybridV1":70,"HybridV2":60}.get(label,44))
            rows.append(row)
    e=ev.pd.DataFrame(rows)
    gate=ev.analyze(e,draws=20)[2]["overall"]
    assert gate["primary"] and not gate["tracking_preserved"]
    e.loc[e.policy=="HybridV2","physical_collision"]=True
    assert not ev.analyze(e,draws=20)[2]["overall"]["primary"]


def test_duplicate_signature():
    a=dict(follower=[1,2,0],target=[3,4,1],obstacles=[[6,7,.3],[5,8,.4]])
    assert ev.signature(a)==ev.signature(dict(a,seed=17,obstacles=a["obstacles"][::-1]))
