from contextlib import closing
import json

import numpy as np
import pandas as pd
import pytest
import torch
import yaml

from src.environments import dynamic_environment_evaluation as d


@pytest.fixture(scope="module")
def models():
    d.verify_lock()
    torch.set_num_threads(2)
    return d.ev.frozen()


def test_fixed_and_frozen(models):
    data=d.fixed_check(models)
    assert len(data)==12 and data.completed.all()


@pytest.mark.parametrize("group",d.GROUPS["A"])
def test_profile(group):
    a,events=d.schedule(group,880005)
    b,other=d.schedule(group,880005)
    np.testing.assert_array_equal(a,b)
    assert other==events and a.shape==(150,2)
    assert np.all((a[:,0]>=0)&(a[:,0]<=.38)) and abs(a[:,1]).max()<=.45
    if group=="stop_resume":
        assert (a[:,0]==0).sum()==30 and a[-1,0]>.2
    elif group=="direction":
        assert a[:,1].min()<0
    elif group=="gradual":
        assert 0 < abs(np.diff(a[:,0])).max()<.01
    elif group=="sudden":
        assert abs(np.diff(a[:,0])).max()>.2
    else:
        assert np.all(a==[.25,.2])


def test_geometry():
    design=d.Design(3,2,1800000,1802000)
    scenes=list(d.generate(design))
    assert scenes==list(d.generate(design)) and len(scenes)==23
    assert len({s["seed"] for s in scenes})==23
    for s in scenes:
        path=d.robot_path(s["target"],np.array(s["commands"]))
        assert d.valid(np.array(s["follower"][:2]),path,s["objects"])
        if s["phase"]=="B":
            assert np.all(np.array(s["commands"])==[.25,.2])
    a=np.array([[0.,0.],[1.,1.]])
    assert d.separation(a,a[::-1])==pytest.approx(0)


def test_sim_and_artifacts(tmp_path,models):
    scenes=d.manifest(tmp_path,d.Design(1,1,1820000,1822000))
    e,t,r=d.evaluate(tmp_path,scenes,models,limit=4)
    assert len(e)==36 and np.isfinite(e.mae).all()
    for s in scenes:
        g=t[(t.scenario==s["scenario"])&(t.policy=="HybridV2")]
        if s["phase"]=="B":
            np.testing.assert_allclose(g[["obs0_x","obs0_y"]].iloc[1:],d.object_path(s["objects"][0])[1:5],atol=1e-6)
    data,decision=d.tables(e,t,r,draws=30)
    d.save_data(tmp_path,data,decision)
    assert set(decision)=={"A","B"}
    assert len(pd.read_csv(tmp_path/"target_motion_schedules.csv"))==1350
    assert len(pd.read_csv(tmp_path/"dynamic_obstacle_schedules.csv"))==1050
    assert len(json.loads((tmp_path/"scenario_manifest.json").read_text())["scenes"])==9


def test_contact(tmp_path):
    # A moving obstacle approaches a stationary follower in an isolated fixture.
    s=next(d.generate(d.Design(1,1,1810000,1812000)))
    s.update(follower=[2,2,0],target=[4,2,0],
             objects=[dict(xy=[2.65,2],velocity=[-.2,0],moving=True,radius=.25)])
    world=yaml.safe_load(d.h.WORLD_PATHS[5].read_text())
    world["obstacle"]=[dict(kinematics=dict(name="omni"),state=[2.65,2,0],static=False,
                           vel_min=[-.3,-.3],vel_max=[.3,.3],shape=dict(name="circle",radius=.25))]
    path=tmp_path/"contact.yaml"
    path.write_text(yaml.safe_dump(world))
    with closing(d.ScheduledV3(path,s)) as env:
        _,initial=env.reset(seed=s["seed"])
        for _ in range(15):
            _,_,term,_,info=env.step([-1,0])
            if term:
                break
        assert term and info["dynamic_collision"] and not info["static_collision"]
        assert not info["target_contact"]
        assert info["lidar_ranges"].min()<initial["lidar_ranges"].min()


def test_recovery():
    t=pd.DataFrame(dict(step=range(1,11),distance=[2,2]+[1]*8))
    rows=d.recovery(dict(events={"1":"stop","8":"resume","15":"turn"}),t)
    assert rows[0]["recovery_s"]==pytest.approx(.2)
    assert [x["status"] for x in rows]==["recovered","censored","not_reached"]


def test_classification():
    i=dict(follower_collision_partner_ids=(4,),target_collision_partner_ids=(),robot_to_robot_collision=False)
    assert d.classify(i,{3},{4})==dict(static_collision=True,dynamic_collision=False,target_contact=False)


def test_stats():
    rows=[]
    for name in d.POLICIES:
        for i in range(3):
            row=dict.fromkeys(d.METRICS,0.)
            row.update(policy=name,category="mixed",scenario=str(i),completed=True,physical_collision=False,
                       boundary_violation=False,following_pct=i+5*(name=="HybridV2"))
            rows.append(row)
    e=pd.DataFrame(rows).sample(frac=1,random_state=9)
    _,pairs,g=d.analyze(e,draws=50)
    assert g["overall"]["passed"]
    pair=pairs.query("left=='HybridV2' and right=='ClassicalV2' and metric=='following_pct'")
    assert len(pair)==2 and (pair[["mean","lower","upper"]]==5).all().all()
    e.loc[e.policy=="HybridV2","physical_collision"]=True
    assert not d.analyze(e,draws=50)[2]["overall"]["passed"]
