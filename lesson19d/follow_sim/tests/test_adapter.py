import sys
from pathlib import Path
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).parents[1]/'nodes'))
from adapter import measure,ranges
from controller import Policy
from apps.interactive_robot_sim import simulation as archived
from apps.interactive_robot_sim.worlds import scene
from src.agents.obstacle_aware_controller import obstacle_aware_controller
from src.environments import target_occlusion


@pytest.mark.parametrize('seed',archived.SEEDS)
def test_sac(seed):
    p = Policy('hybrid_v5',seed)
    x,_ = measure(np.full(36,6.),[2,5,0],[4,5,0],None,[],False)
    v,w,d = p.step(x,True)
    assert d['inference_ms'] is not None and 0<=v<=.6 and abs(w)<=1.5
    assert p.model.num_timesteps==80000
    print(seed,p.digest,d['residual_v'],d['residual_w'])


@pytest.mark.parametrize('mode',['classical_v4','classical_v5','hybrid_v4','hybrid_v5'])
def test_against_archived_loop(mode):
    layout = scene('Multiple static obstacles')
    original = archived.Simulation(layout,mode.replace('_',' ').title())
    try:
        p = Policy(mode,51000101)
        original.paused = False
        prev = None
        for _ in range(5):
            row = original.row
            f,t = np.array(row['follower']),np.array(row['target'])
            frame,visible = measure(original.child._read_lidar_ranges(),f,t,prev,
                                    row['objects'],False)
            prev = f,t
            old = original.env.control
            np.testing.assert_allclose(np.r_[frame,p.previous],old.obs,atol=1e-6)
            encoded = obstacle_aware_controller(old.obs[:42],old.shield.controller)
            features = np.r_[old.obs,encoded]
            v,w,d = p.step(frame,visible)
            after = original.step((.4,.25))
            np.testing.assert_allclose([v,w],after['executed'],atol=1e-6)
            if p.model:
                np.testing.assert_allclose(p.model.predict(features,deterministic=True)[0],
                                           after['raw_residual'],atol=1e-6)
    finally:
        original.close()


def test_censorship_and_recovery():
    f = [2.,5.,0.]
    objects = [dict(xy=[3.,5.],radius=.36)]
    a,visible = measure(np.ones(36),f,[4,5,0],None,objects,False)
    b,_ = measure(np.full(36,3.),f,[9,5,0],None,objects,True)
    assert not visible
    np.testing.assert_array_equal(a,b)
    assert not a[36:40].any()
    p = Policy('hybrid_v5',51000101)
    assert p.step(a,False)[2]['recovery']
    for invalid in [a[:45],a*np.nan,a+2]:
        with pytest.raises(ValueError):
            p.step(invalid,True)


def test_scan():
    from sensor_msgs.msg import LaserScan
    m = LaserScan(angle_min=-np.pi,angle_max=np.pi,angle_increment=2*np.pi/35,
                  range_min=.05,range_max=6.,ranges=[float('inf')]*36)
    assert (ranges(m)==6).all()
    m.angle_increment *= -1
    with pytest.raises(ValueError):
        ranges(m)


def test_physics():
    import xml.etree.ElementTree as ET
    for name,r in [('follower',.2),('target',.25)]:
        model = ET.parse(Path(__file__).parents[1]/'models'/name/'model.sdf')
        links = model.findall('.//link')
        assert len(links)==3
        assert float(links[0].findtext('collision/geometry/cylinder/radius'))==r
        for link in links:
            m = float(link.findtext('inertial/mass'))
            c = link.find('collision/geometry/cylinder')
            radius,h = float(c.findtext('radius')),float(c.findtext('length'))
            assert m>0 and radius>0 and h>0
            values = [float(link.findtext('inertial/inertia/'+a)) for a in ('ixx','iyy','izz')]
            np.testing.assert_allclose(values,[m*(3*radius**2+h**2)/12]*2+[m*radius**2/2])
            if link!=links[0]:
                assert radius==.06 and abs(float(link.findtext('pose').split()[1]))==.15
                assert float(link.findtext('collision/surface/friction/ode/mu'))==1.2


def test_reverse_slip_is_clipped_to_archived_low():
    x,_ = measure(np.full(36,6.),[1.999,5,0],[4,5,0],([2,5,0],[4,5,0]),[],False)
    assert x[40]==0
    assert Policy('hybrid_v5',51000101).step(x,True)[2]['inference_ms'] is not None


def test_guard_serialization():
    from common import packet
    x,_ = measure(np.full(36,6.),[2,5,0],[4,5,0],None,[],False)
    _,_,data = Policy('classical_v4',42).step(x,True)
    assert '"restart_slack": null' in packet(**data).data
