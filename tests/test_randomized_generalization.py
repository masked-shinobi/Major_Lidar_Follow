from collections import Counter
import numpy as np
import pandas as pd
import pytest
from src.environments import randomized_generalization as h


def test_scenarios():
    scenes = list(h.generate())
    assert scenes == list(h.generate())
    assert len({r["seed"] for r in scenes}) == 90
    assert all(r["seed"] != 42 for r in scenes)
    assert Counter(len(r["obstacles"]) for r in scenes) == {0:30, 1:30, 3:30}
    for r in scenes:
        f,t,obs = r["follower"],r["target"],r["obstacles"]
        assert h.valid(f,t,obs)
        path = h.target_path(t)
        assert path.shape == (151,2)
        assert np.all((path>=.55)&(path<=9.45))
        for x,y,radius in obs:
            assert .25<=radius<=.45
            assert np.min(np.linalg.norm(path-[x,y],axis=1))>=radius+.5
    assert list(h.generate(h.Design(seed=9000000,count=1)))[0]!=scenes[0]


@pytest.mark.parametrize("obstacles", [[[3,2,.3]],[[6,6,.3],[6.2,6,.4]],[[.1,1,.3]],[[5,3,.3]]])
def test_invalid_geometry(obstacles):
    assert not h.valid([2,2,0],[4,2,0],obstacles)


def test_compatibility(tmp_path):
    scenes=h.manifest(tmp_path,h.Design(seed=8100000,count=1))
    for r in scenes:
        path=tmp_path/r["file"]
        assert h.digest(path)==r["sha256"]
        for label,cfg in [("Classical",None),("Shielded",h.SHIELD)]:
            row,t=h.rollout(label,lambda o:np.zeros(2,np.float32),path,r,limit=4)
            assert len(t)==5 and np.isfinite(row["common_reward"])
            assert np.isclose(row["mae"],abs(t.distance.iloc[1:]-1).mean())
            assert np.isclose(row["horizon_following_pct"],row["following_pct"]*4/150)
            assert np.isnan(row["min_obstacle"]) == (r["category"]=="empty")
            if cfg:
                assert row["proposed_norm"]==0


def test_pairing_and_gate():
    rows=[]
    for k in range(6):
        for name in h.POLICIES:
            row = dict.fromkeys(h.METRICS,0.)
            row.update(scenario=str(k),category=h.CATEGORIES[k//2],policy=name,
                       completed=True,physical_collision=False,boundary_violation=False,
                       following_pct=10*k+(5 if name==h.HYBRID else 0))
            rows.append(row)
    e=pd.DataFrame(rows).sample(frac=1,random_state=10)
    s,p,g=h.analyze(e,draws=100)
    assert g["passed"]
    x=p[(p.left==h.HYBRID)&(p.right=="Shielded")&(p.metric=="following_pct")]
    assert len(x)==4 and (x[["mean","lower","upper"]]==5).all().all()
    assert (x.sd==0).all()
    mask=e.policy==h.HYBRID
    e.loc[mask,"following_pct"]-=5
    assert not h.analyze(e,draws=50)[2]["passed"]
    e.loc[mask,"following_pct"]+=5
    e.loc[mask,"physical_collision"]=True
    assert not h.analyze(e,draws=50)[2]["passed"]
    with pytest.raises(ValueError):
        h.analyze(e.iloc[1:])
