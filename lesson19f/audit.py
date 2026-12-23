import csv
import hashlib
import json
from collections import Counter
from pathlib import Path
import xml.etree.ElementTree as ET
from geometry import clearance
from replay import ROOT,HISTORY
import yaml

def audit():
    plan=json.loads((HISTORY/'plan.json').read_text())
    failures=json.loads((HISTORY/'failures.json').read_text())
    flags={r['file']:r for r in failures}
    assert len(flags)==len(failures)
    table={(r['scenario'],r['mode'],r['sim']):r for r in csv.DictReader((HISTORY/'episodes.csv').open())}
    records=[]
    for s in plan['scenarios']:
        for mode in plan['modes']:
            for sim in ('IR','Gazebo'):
                folder=HISTORY/f"{s['id']}_{mode}_{sim}"
                ep=json.loads((folder/'episode.json').read_text())
                prev=dict(**ep['initial'],objects=s['layout']['objects'])
                minima={}
                native=[]
                first={}
                unresolved_ticks=[]
                for k,line in enumerate((folder/'trace.jsonl').open(),1):
                    row=json.loads(line)
                    assert row['step']==k and row['command']==s['commands'][k-1]
                    gaps=clearance(prev,row)
                    if row['unresolved']:
                        unresolved_ticks.append(k)
                    for pair,gap in gaps.items():
                        minima[pair]=min(gap,minima.get(pair,gap))
                        if gap<=0:
                            first.setdefault(pair,k)
                    if row['f_contact'] or row['t_contact']:
                        native.append(dict(tick=k,time_s=row['time'],command=row['command'],target=row['t'],follower=row['f'],objects=row['objects'],gaps=gaps,nearest=min(gaps,key=gaps.get),target_native=row['t_contact'],follower_native=row['f_contact']))
                    prev=row
                assert k==ep['steps']
                r=table[s['id'],mode,sim]
                evidence = {
                    'unconfirmed': [event for event in ep['events'] if event['censored']],
                    'unstable': [event for event in ep['events'] if event['stable_censored']],
                    'unresolved': unresolved_ticks,
                }
                assert all(len(items)==int(r[key]) for key,items in evidence.items())
                reasons=[key for key in ('unconfirmed','unstable','unresolved') if int(r[key])]
                if not int(r['safe']):
                    reasons.append(ep['reason'])
                path=str((folder/'episode.json').relative_to(HISTORY))
                assert bool(reasons)==(path in flags)
                if reasons:
                    assert flags[path]==dict(file=path, **ep)
                bridge_log = {}
                if sim=='Gazebo':
                    world=ET.parse(folder/'worlds/trial.sdf')
                    layout=json.loads((folder/'config/trial.json').read_text())
                    assert layout['objects']==s['layout']['objects']
                    for i,pos in enumerate(layout['positions']):
                        assert list(map(float,world.findtext(f".//model[@name='disk{i}']/pose").split()[:3]))==pos
                    log=(folder/'server.log').read_text(errors='replace')
                    routes=yaml.safe_load((folder/'config/trial.yaml').read_text())
                    for name in ('target','follower'):
                        topic=f'/{name}/contacts'
                        bridge_log[name] = topic in log
                        assert any(v['ros_topic_name']==topic and v['direction']=='GZ_TO_ROS' for v in routes)
                records.append(dict(scenario=s['id'],mode=mode,sim=sim,steps=k,bridge_log_mentions=bridge_log,native=native,first_overlap=first,minima=minima,flags=reasons,failure_evidence=evidence))
    (ROOT/'historical-audit.json').write_text(json.dumps(records,indent=2))
    print(Counter(tuple(r['flags']) for r in records))
    print(Counter(r['sim'] for r in records if r['first_overlap']))
    baseline = ROOT/'production.sha256'
    lines = [f"{hashlib.sha256(f.read_bytes()).hexdigest()}  {f.relative_to(HISTORY)}\n"
             for f in sorted(HISTORY.rglob('*')) if f.is_file()]
    if baseline.exists():
        if baseline.read_text() != ''.join(lines):
            raise ValueError("Production files differ from audit snapshot")
    else:
        baseline.write_text(''.join(lines))


if __name__=='__main__':
    audit()
