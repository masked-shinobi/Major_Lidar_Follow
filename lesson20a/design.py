import random,json
from register import target_gap
from study import ROOT,HISTORY
from backends import scenarios,LAYOUTS
from apps.interactive_robot_sim.worlds import validate
from copy import deepcopy

def generate():
    rng=random.Random(2001001)
    accepted=[]
    rejects=[]
    for template in scenarios():
        kind,i=template['id'].split('-')
        if int(i) not in (0,2,4):
            continue
        for attempt in range(500):
            s=deepcopy(template)
            s['id']='dev-'+template['id']
            a=s['layout']
            a['scenario']='Lesson 20A '+s['id']
            for o in a['objects']:
                o['xy'][1]+=rng.uniform(-1.35,1.35)
                o['xy'][0]+=rng.uniform(-.35,.35)
            speed=rng.uniform(.94,1.08)
            turn=rng.uniform(.8,1.2)
            s['commands']=[[v*speed,w*turn] for v,w in s['commands']]
            if kind in ('varied','occlusion') and i=='2':
                # Turn while stopped, then approach and restart during loss.
                s['commands'][30:90]=[[0,1.25]]*25+[[.28,0]]*9+[[0,0]]*12+[[.25,0]]*14
                if kind=='occlusion':
                    s['windows']=[[70,92]]
            LAYOUTS[a['scenario']]=a['objects']
            try:
                validate(a)
                gap=target_gap(s)
            except ValueError:
                gap=None
            if gap is not None and gap>.1:
                s['target_reference_clearance_m']=gap
                accepted.append(s)
                break
            rejects.append(dict(case=s,gap=gap))
        else:
            raise ValueError(kind)
    return dict(seed=2001001,cases=accepted,rejected=rejects)

if __name__=='__main__':
    plan=generate()
    file=ROOT/'development.json'
    if file.exists():
        assert json.loads(file.read_text())==plan
    else:
        file.write_text(json.dumps(plan,indent=2))
    print(len(plan['cases']),len(plan['rejected']))
