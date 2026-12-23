"""Compare independent live replays and diagnostic hashes without changing old locks."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import json,math
from src.environments import target_occlusion_eval as ev
ROOT=Path(__file__).resolve().parent
for mode in ('hybrid_v4','hybrid_v5'):
    key='dynamic-4-F_'+mode+'_Gazebo'
    old=ROOT.parent/'lesson19f/runs/full'/key
    new=ROOT/'runs/replay'/('51000101_'+key)
    def load(folder):
        return list(map(json.loads,(folder/'trace.jsonl').read_text().splitlines()))
    a,b=load(old),load(new)
    assert len(a)==len(b)==114
    for field in ['f','t','frame']:
        delta=max(math.dist(i[field],j[field]) for i,j in zip(a,b))
        print(mode,field,delta)
        assert delta<1e-6
    assert b[-1]['contacts'][0]==a[-1]['contacts'][0]
    assert b[-1]['geometric_contacts']==['follower/object0']
    print(b[-1]['contacts'][0])
archived=json.loads((ev.PREVIOUS/'frozen_filter.json').read_text())
current=json.loads(json.dumps(ev.prior.lock()))
def portable(lock):
    return {k.replace('D:\\MAJOR PROJECT',str(ROOT.parent)).replace('\\','/'):v for k,v in lock.items()}
for k in archived:
    print(k,archived[k]==current[k])
print('Source contents match after path translation:',portable(archived['source'])==current['source'])
