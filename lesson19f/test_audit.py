import json
from geometry import clearance
from register import ROOT,target_gap
from backends import LAYOUTS
from apps.interactive_robot_sim.worlds import validate
from contact_routes import scoped

def test_crossing_and_positive_margin():
    def sample(y):
        return dict(f=[1,1],t=[5,5],objects=[dict(xy=[5,y],radius=.4)])
    assert clearance(sample(4),sample(6))['target/object0']==-.65
    assert 0<clearance(sample(5.655),sample(5.655))['target/object0']<.01
    assert clearance(sample(4),sample(6))['follower/boundary']==.8

def test_registration():
    plan=json.loads((ROOT/'registered.json').read_text())
    assert len(set(s['id'] for s in plan['scenarios']))==30
    for s in plan['scenarios']:
        layout=s['layout']
        LAYOUTS[layout['scenario']]=layout['objects']
        validate(layout)
        assert target_gap(s)==s['target_reference_clearance_m']>.1
        assert len(s['commands'])==150

def test_contact_evidence():
    records=json.loads((ROOT/'historical-audit.json').read_text())
    contacts=[r for r in records if r['native']]
    assert len(contacts)==72
    for r in contacts:
        event,=r['native']
        assert event['nearest'].startswith('target/object')
        assert event['gaps'][event['nearest']]<0
    assert len({(r['scenario'],r['steps']) for r in contacts})==18
    assert sum(bool(r['flags']) for r in records)==108

def test_routes():
    assert scoped('target')=='/world/arena/model/target/link/base_link/sensor/bumper/contact'

def test_nominal_historical_invalidity():
    from register import HISTORY
    records=json.loads((ROOT/'historical-audit.json').read_text())
    cases=json.loads(HISTORY.read_text())['scenarios']
    predicted={s['id'] for s in cases if target_gap(s)<=0}
    assert predicted=={r['scenario'] for r in records if r['native']}

def test_failure_evidence_and_controller_replication():
    from collections import defaultdict

    records = json.loads((ROOT/'historical-audit.json').read_text())
    hits = defaultdict(list)
    for record in records:
        evidence = record['failure_evidence']
        for label, entries in evidence.items():
            assert bool(entries) == (label in record['flags'])
        for event in record['native']:
            assert record['sim'] == 'IR'
            assert event['target_native'] and not event['follower_native']
            hits[record['scenario']].append((record['mode'],event))
    assert len(hits) == 18
    for episodes in hits.values():
        assert {mode for mode,_ in episodes} == {
            'classical_v4', 'classical_v5', 'hybrid_v4', 'hybrid_v5'
        }
        assert len({(e['tick'],e['nearest']) for _,e in episodes}) == 1

def test_corrected_positive_and_negative_controls():
    replay=ROOT/'replays/1797919936879648602'
    for name,obstacle in [('single-0','disk6'),('dynamic-0','disk0')]:
        result=json.loads((replay/(name+'_Gazebo')/'result.json').read_text())
        pairs=[pair for owner,stamp,ps in result['last']['contacts'] if owner=='target' for pair in ps]
        assert any(set(p)=={'target::base_link::body',obstacle+'::disk::body'} for p in pairs)
    empty=json.loads((replay/'empty-0_Gazebo/result.json').read_text())
    assert empty['steps']==150 and not empty['last']['contacts']
    path=sorted((ROOT/'probes').glob('*/trace.jsonl'))[-1]
    last=json.loads(path.read_text().splitlines()[-1])
    assert last['f_contact'] and last['t_contact']

def test_generated_routes(tmp_path,monkeypatch):
    import generate
    import yaml
    from contact_routes import install
    monkeypatch.setattr(generate,'ROOT',tmp_path)
    monkeypatch.setattr(generate,'generate',generate.generate)
    for name in ('worlds','config'):
        (tmp_path/name).mkdir()
    install()
    s=json.loads((ROOT/'registered.json').read_text())['scenarios'][0]
    generate.generate('trial',s['layout'])
    routes=yaml.safe_load((tmp_path/'config/trial.yaml').read_text())
    actual={r['gz_topic_name']:r['ros_topic_name'] for r in routes if r['gz_type_name']=='gz.msgs.Contacts' and r['direction']=='GZ_TO_ROS'}
    assert actual=={scoped(owner):f'/{owner}/contacts' for owner in ('target','follower')}


def test_grazing_replay():
    from register import HISTORY

    case = next(s for s in json.loads(HISTORY.read_text())['scenarios']
                if s['id'] == 'occlusion-2')
    replay = ROOT/'replays/1797950499262260602'
    for backend, steps in [('IR', 53), ('Gazebo', 150)]:
        trace = replay/f'occlusion-2_{backend}'/'trace.jsonl'
        rows = list(map(json.loads, trace.read_text().splitlines()))
        assert len(rows) == steps
        assert [r['command'] for r in rows] == case['commands'][:steps]
        start = dict(f=case['layout']['follower'], t=case['layout']['target'],
                     objects=case['layout']['objects'])
        minimum = min(clearance(a,b)['target/object0']
                      for a,b in zip([start]+rows,rows))
        if backend == 'IR':
            assert minimum < 0 and rows[-1]['t_contact']
        else:
            assert .011 < minimum < .012
            assert all(not r['contacts'] for r in rows)
