"""Lesson 14G7. Only definition and configuration cells are imported."""
from contextlib import closing
from pathlib import Path
import json

import nbformat
import numpy as np
import pandas as pd
import pytest
from stable_baselines3 import SAC
from stable_baselines3.common.env_checker import check_env

from src.environments.hybrid_residual import (
    HybridResidualEnv, ResidualConfig, decode_action, encode, rejection,
)
from src.environments.mixed_world_following_env_v4 import MixedWorldFollowingEnvV4


@pytest.fixture(scope="module")
def api():
    path = Path(__file__).resolve().parents[1]/"notebooks/05_robot_simulation/12_hybrid_residual_sac_training.ipynb"
    doc = nbformat.read(path, 4)
    nbformat.validate(doc)
    ns = {}
    for j, cell in enumerate(doc.cells):
        if cell.cell_type == "code":
            compiled = compile(cell.source, str(j), "exec")
            if j in (1,3,6,9,12,15):
                exec(compiled, ns)
    return ns


@pytest.mark.parametrize("action", [(-1,0),(1,-1),(-.2,.8),(0,1)])
def test_inverse(action):
    np.testing.assert_allclose(encode(decode_action(action).ravel()), action, atol=1e-7)


def test_config():
    for cfg in [dict(linear=-1),dict(angular=np.nan),dict(ticks=0)]:
        with pytest.raises(ValueError):
            ResidualConfig(**cfg)


def test_mixed(api):
    with closing(api["mixed"](api["ARMS"]["Hybrid"])) as env:
        check_env(env)
        worlds = set()
        for seed in range(12):
            obs,info = env.reset(seed=seed)
            worlds.add(info["world_id"])
            assert obs.shape==(50,) and obs.dtype==np.float32 and env.observation_space.contains(obs)
            assert info["interventions"]==0
            obs[-2:]=0
            new,r,_,_,d = env.step([1,-1])
            assert env.observation_space.contains(new)
            assert np.isclose(r,sum(d["reward_terms"].values()))
            np.testing.assert_allclose(decode_action(new[46:48]).ravel(),d["executed_command"],atol=1e-6)
            np.testing.assert_allclose(d["applied_residual"], d["executed_command"]-d["nominal_command"])
        assert worlds=={5,6,7}
    env.close()


@pytest.mark.parametrize("gap,mode",[(.19,"classical_fallbacks"),(.05,"emergency_stops"),(1,"candidate")])
def test_shield(gap,mode):
    with closing(HybridResidualEnv(MixedWorldFollowingEnvV4())) as env:
        env.reset(seed=42)
        env._obs[:36]=1
        env._obs[42:46]=gap/10
        env._base=encode([.5,0])
        _,_,_,_,d=env.step([1,0])
        assert d["mode"]==mode
        assert d["interventions"]==int(mode!="candidate")
        expected=dict(classical_fallbacks=.5,emergency_stops=0,candidate=.6)
        np.testing.assert_allclose(d["executed_command"],[expected[mode],0],atol=1e-6)
        assert d["reward_terms"]["linear_smoothness"]==pytest.approx(-.2*expected[mode])


def test_lidar_and_limits():
    obs=np.ones(48)
    obs[17]=.4/6
    assert rejection(obs,[.6,0],ResidualConfig())=="lidar"
    with closing(HybridResidualEnv(MixedWorldFollowingEnvV4(),ResidualConfig(.05,.15,False))) as env:
        env.reset(seed=42)
        env._base=encode([.3,0])
        with pytest.raises(ValueError):
            env.step([0,np.inf])
        info=env.step([-1,1])[-1]
        np.testing.assert_allclose(info["applied_residual"],[-.05,.15],atol=1e-6)


def test_checkpoint(api,tmp_path):
    with closing(api["mixed"](api["ARMS"]["Hybrid"])) as env:
        model=SAC("MlpPolicy",env,**api["PARAMS"])
        json.dumps(api["resolved"](model))
        assert model.replay_buffer.size()==0
        path=tmp_path/"fresh.zip"
        model.save(path)
    fresh=SAC.load(path,device="cpu")
    assert fresh.observation_space.shape==(50,)
    with closing(api["mixed"](api["ARMS"]["Hybrid"])) as env:
        obs,_=env.reset(seed=42)
        a=fresh.predict(obs,deterministic=True)[0]
        assert env.action_space.contains(a)
        env.step(a)


def test_metrics_selection_artifacts(api,tmp_path):
    pairs=api["baseline_gate"](limit=4)
    e=pd.DataFrame([r for r,t in pairs])
    traces=pd.concat([t for r,t in pairs],ignore_index=True)
    assert np.isclose(e.mae.iloc[0],abs(pairs[0][1].distance.iloc[1:]-1).mean())
    e["following_pct"]=44.
    e["mae"]=.3812196
    e["completed"]=True
    for label in ["B60","Hybrid_010000"]:
        e=pd.concat([e,e[e.policy=="Shielded"].assign(policy=label,family=label.split("_")[0])],ignore_index=True)
    m=e.family=="Hybrid"
    choose=lambda:api["summarize"](e)[-1]
    assert choose() is None
    e.loc[m,"following_pct"]=50.
    assert choose()=="Hybrid_010000"
    for key,val in [("unsafe",True),("completed",False),("mae",.4),("following_pct",0)]:
        mask=m & (e.world==7)
        old=e.loc[mask,key].copy()
        e.loc[mask,key]=val
        assert choose() is None
        e.loc[mask,key]=old
    frames,selected=api["tables"](e,traces)
    api["save_tables"](tmp_path,frames)
    assert len(pd.read_csv(tmp_path/"baseline_comparison.csv"))==3
    assert pd.read_csv(tmp_path/"acceptance.csv").eligible.all()
