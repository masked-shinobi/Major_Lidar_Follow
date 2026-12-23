from copy import deepcopy
from math import cos,sin
import json
import random
from pathlib import Path
from geometry import clearance

ROOT=Path(__file__).resolve().parent
HISTORY=ROOT.parent/'lesson19e/runs/full-1797915576310216453/plan.json'

def target_gap(s):
    layout=s['layout']
    state=dict(t=layout['target'],f=layout['follower'],objects=deepcopy(layout['objects']))
    minimum=10.
    for v,w in s['commands']:
        x,y,a=state['t']
        nxt=deepcopy(state)
        nxt['t']=[x+.1*v*cos(a),y+.1*v*sin(a),a+.1*w]
        for obj in nxt['objects']:
            obj['xy'][1]+=.1*obj['velocity'][1]
            if not obj['radius']<=obj['xy'][1]<=10-obj['radius']:
                raise ValueError('Registration requires shuttle paths inside arena')
        gaps=clearance(state,nxt)
        minimum=min(minimum,*(g for pair,g in gaps.items() if pair.startswith('target/')))
        state=nxt
    return minimum

def register():
    plan=json.loads(HISTORY.read_text())
    rng=random.Random(1906001)
    rejected=[]
    for s in plan['scenarios']:
        base=deepcopy(s)
        for attempt in range(10000):
            s.update(deepcopy(base))
            s['id']+='-F'
            s['layout']['scenario']='Lesson 19F '+s['id']
            speed=rng.uniform(.90,1.09)
            turn=rng.uniform(.88,1.12)
            s['commands']=[[v*speed,w*turn] for v,w in s['commands']]
            for o in s['layout']['objects']:
                o['xy'][1]+=rng.uniform(-1.5,1.5)
            try:
                gap=target_gap(s)
            except ValueError:
                gap=None
            if gap is not None and gap>.10:
                s['target_reference_clearance_m']=gap
                break
            rejected.append(dict(candidate=deepcopy(s),attempt=attempt,gap=gap))
        else:
            raise RuntimeError(base['id'])
    plan.update(action='full',registration_seed=1906001)
    (ROOT/'registered.json').write_text(json.dumps(plan))
    (ROOT/'rejected.json').write_text(json.dumps(rejected))

if __name__=='__main__':
    register()
