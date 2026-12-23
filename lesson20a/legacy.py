"""Use the project archive directly for the two historical stop/restart worlds."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from contextlib import closing
from src.environments import robust_occlusion_eval as c
from candidate import SafetyV6, Tracking
from geometry import clearance
import pandas as pd
import numpy as np

def legacy():
    policy=c.prev.prior.ev.frozen()
    records=[]
    for root,s in [(c.ARCHIVE,c.previous(c.FAIL)),(c.d.ARCHIVE,c.d.failed_scene())]:
        path=root/s['file']
        assert c.h.digest(path)==s['sha256']
        def sample(info):
            objects=[dict(o,xy=[info[f'obs{i}_x'],info[f'obs{i}_y']]) for i,o in enumerate(s['objects'])]
            return dict(f=info['follower_state'].copy(),t=info['target_state'].copy(),objects=objects)
        for cls in [c.b.safety.Guarded,c.v5.Reserve,Tracking,SafetyV6]:
            with closing(c.sim.ScheduledV3(path,s)) as child:
                task=c.prev.prior._V4Task(child,c.h.COMMON)
                env=c.d.old.VisibilityEnv(task,s,policy,'search')
                env.tick=0
                env.control=cls(policy,'search') if cls in [Tracking,c.b.safety.Guarded] else cls(policy)
                raw,info=task.reset(seed=s['seed'])
                env._sense(raw,info)
                prev=sample(info)
                gap=np.inf
                for tick in range(1,151):
                    info,data,done=env.step()
                    state=sample(info)
                    gap=min(gap,*clearance(prev,state).values())
                    prev=state
                    if done:
                        break
                records.append(dict(scenario=s['scenario'],mode=cls.__name__,steps=tick,
                    gap=gap,contact=bool(info['collision'] or info['target_collision']),reason=info['termination_reason']))
    return pd.DataFrame(records)

if __name__=='__main__':
    df=legacy()
    print(df.to_string(index=False))
    df.to_csv(Path(__file__).with_suffix('.csv'),index=False)
