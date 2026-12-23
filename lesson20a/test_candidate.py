import hashlib,json
import numpy as np
import pytest
from candidate import StudyPolicy, crossing, v3
from study import ROOT,HISTORY,sim
from controller import Policy
from design import generate,target_gap
from analysis20 import interval
from adapter import measure
import pandas as pd

def frame(hidden=False):
    return measure(np.full(36,6.),[2,5,0],[4,5,0],None,[],hidden)

@pytest.mark.parametrize('seed',sim.SEEDS)
@pytest.mark.parametrize('mode',['hybrid_v6','hybrid_tracking'])
def test_contract(seed,mode):
    p=StudyPolicy(mode,seed)
    assert p.model.observation_space.shape==(50,)
    for hide in [False,True,True,False,False,False]:
        x,vis=frame(hide)
        v,w,d=p.step(x,bool(vis))
        assert 0<=v<=.6 and abs(w)<=1.5
        assert abs(d['residual_v'])<=1 and abs(d['residual_w'])<=1
        if hide:
            assert p.control.observer.sigma>0 and d['recovery']
            assert d['residual_v']==d['residual_w']==d.get('boost',0)==0
    assert not d['recovery']
    x[0]=np.nan
    with pytest.raises(ValueError):
        p.step(x,True)

@pytest.mark.parametrize('mode',['classical_v4','hybrid_v4','hybrid_v5'])
def test_identity(mode):
    a,b=[cls(mode,51000101) for cls in [Policy,StudyPolicy]]
    for hidden in [False,True,True,False,False,False]:
        x,vis=frame(hidden)
        np.testing.assert_array_equal(a.step(x,bool(vis))[:2],b.step(x,bool(vis))[:2])

def test_closing_and_uncertainty():
    tracker=v3.Tracker()
    disk=v3.Track(np.array([1.,.65]),.36,np.array([0.,-.19]),4)
    tracker.tracks=[disk]
    assert crossing(tracker,[.4,0],.4)
    before=disk.uncertainty(1.,tracker.cfg)
    disk.missed=1
    assert disk.uncertainty(1.,tracker.cfg)>before
    disk.velocity*=-1
    assert not crossing(tracker,[.4,0],.4)

def test_yield_decision():
    p=StudyPolicy('hybrid_v6',51000101)
    file=next((HISTORY/'dynamic-4-F_hybrid_v4_Gazebo').glob('trace.jsonl'))
    for r in map(json.loads,file.read_text().splitlines()):
        v,w,d=p.step(r['frame'],r['visible'])
        if d['yielded']:
            assert v==w==0 and d['intervention'] and not d['unresolved']
            return
    pytest.fail('no crossing response')

def test_scenarios():
    plan=generate()
    assert plan==json.loads((ROOT/'development.json').read_text())
    cases=plan['cases']
    old=json.loads((HISTORY/'plan.json').read_text())['scenarios']
    assert len(set(s['id'] for s in cases))==18
    assert len(set(json.dumps(s['commands']) for s in cases))==18
    for s in cases:
        assert target_gap(s)>.1 and len(s['commands'])==150
        assert all(s['commands']!=o['commands'] and s['id']!=o['id'] for o in old)

def test_stats():
    assert interval([2,2,np.nan])==(2,2,2,2)
    assert interval([2])[2:] == (None,None)
    assert interval([-1,1])[2:]==(-1,1)

def test_archive():
    hashes={path:sha for sha,path in (l.split('  ',1) for l in (ROOT/'history.sha256').read_text().splitlines())}
    for name in ['episodes.csv','failures.json','plan.json']:
        file=HISTORY/name
        assert hashlib.sha256(file.read_bytes()).hexdigest()==hashes['./'+str(file.relative_to(ROOT.parent))]
    for mode in ['hybrid_v4','hybrid_v5']:
        f=HISTORY/('dynamic-4-F_'+mode+'_Gazebo')/'trace.jsonl'
        r=json.loads(f.read_text().splitlines()[-1])
        assert r['f_contact'] and not r['t_contact'] and r['geometric_contacts']==['follower/object0']
        assert r['step']==114

def test_historical_protections():
    df=pd.read_csv(ROOT/'legacy.csv')
    assert len(df)==8
    for mode in ['Reserve','SafetyV6']:
        group=df[df['mode']==mode]
        assert len(group)==2 and group.gap.min()>.2 and group.steps.min()==150 and not group.contact.any()
