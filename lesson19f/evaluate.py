from pathlib import Path
import sys,json,time
from backends import IR,Gazebo,LAYOUTS,sim
from episode import episode, SEED
import report as historical
from register import ROOT

def summarize(ep,rows):
    stats=original(ep,rows)
    pairs={p for row in rows for p in row['geometric_contacts']}
    stats['geometric_contact']=int(bool(pairs))
    for label in ('follower/target','follower/object','target/object','follower/boundary','target/boundary'):
        stats['geometric_'+label.replace('/','_')]=int(any(p.startswith(label) for p in pairs))
    if rows:
        gaps=[g for row in rows for g in row['geometric_gaps'].values()]
        stats.update(min_all_clearance=min(gaps), within_1cm=int(min(gaps)<.01),
                     positive_gap_under_1cm=int(any(0 < g < .01 for g in gaps)))
    return stats

original=historical.summarize
historical.summarize=summarize
from contact_routes import install
install()
action=sys.argv[1]
out=ROOT/'runs'/action
out.mkdir(parents=True,exist_ok=True)
plan=json.loads((ROOT/'registered.json').read_text())
assert plan['checkpoint']==sim.checkpoint(SEED)[1]
if action=='smoke':
    plan.update(action='smoke',episodes=2,modes=['hybrid_v5'],scenarios=plan['scenarios'][-1:])
manifest=out/'plan.json'
encoded=json.dumps(plan)
if manifest.exists() and manifest.read_text()!=encoded:
    raise ValueError('Registration changed')
if not manifest.exists():
    tmp=manifest.with_suffix('.tmp')
    tmp.write_text(encoded)
    tmp.replace(manifest)
for s in plan['scenarios']:
    LAYOUTS[s['layout']['scenario']]=s['layout']['objects']
    for m in plan['modes']:
        for backend in (IR,Gazebo):
            folder=out/f"{s['id']}_{m}_{backend.__name__}"
            if (folder/'episode.json').exists() and json.loads((folder/'episode.json').read_text())['reason']!='error':
                continue
            if folder.exists():
                folder.rename(out/f'interrupted-{folder.name}-{time.time_ns()}')
            folder.mkdir()
            episode(folder,s,m,backend)
historical.report(out)
if any(json.loads(f.read_text())['reason']=='error' for f in out.glob('*/episode.json') if not f.parent.name.startswith('interrupted-')):
    raise SystemExit('Execution errors recorded')
