"""Open-loop replay with fixed stopped follower and the registered target commands."""
import json
import time
import traceback
from pathlib import Path
from types import SimpleNamespace
import matplotlib.pyplot as plt
import numpy as np
from backends import IR, Gazebo, LAYOUTS
import os
import sys
from contact_routes import install
from main import dump

ROOT = Path(__file__).resolve().parent
HISTORY = ROOT.parent/'lesson19e/runs/full-1797915576310216453'

def run(case_ids):
    if os.environ.get("CORRECTED_ROUTES") == "1":
        install()
        os.environ["ROS_DOMAIN_ID"]="92"
    out = ROOT/'replays'/str(time.time_ns())
    out.mkdir(parents=True)
    cases = json.loads((HISTORY/'plan.json').read_text())['scenarios']
    unknown = set(case_ids) - {s['id'] for s in cases}
    if unknown:
        raise ValueError(f"Unknown replay cases: {sorted(unknown)}")
    print(out)
    for s in cases:
        if s['id'] not in case_ids:
            continue
        paths = {}
        LAYOUTS[s["layout"]["scenario"]] = s["layout"]["objects"]
        for backend in (IR,Gazebo):
            folder = out/(s['id']+'_'+backend.__name__)
            folder.mkdir()
            env = backend(folder,s)
            rows = []
            try:
                f,t,_,a = env.start()
                if backend is Gazebo:
                    (folder/'topics.json').write_text(dump(env.transport.topic_list()))
                with (folder/'trace.jsonl').open('w') as stream:
                    for k,cmd in enumerate(s['commands'],1):
                        f,t,_,a = env.advance(SimpleNamespace(previous=np.array([-1.,0.],np.float32)),0.,0.,cmd)
                        row = dict(step=k,f=f,t=t,command=cmd,objects=env.objects,**a)
                        stream.write(dump(row)+'\n')
                        rows.append(t[:2].copy())
                        if a['f_contact'] or a['t_contact']:
                            break
                (folder/'result.json').write_text(dump(dict(steps=len(rows),last=a)))
            except Exception:
                (folder/'error.txt').write_text(traceback.format_exc())
            finally:
                env.close()
            paths[backend.__name__]=np.array(rows)
        if all(map(len,paths.values())):
            fig,axes=plt.subplots(1,2,figsize=(10,4))
            for name,xy in paths.items():
                axes[0].plot(*xy.T,label=name)
            axes[0].axis('equal')
            axes[0].legend()
            n=min(map(len,paths.values()))
            axes[1].plot(np.arange(1,n+1)/10,np.linalg.norm(paths['IR'][:n]-paths['Gazebo'][:n],axis=1))
            axes[1].set(xlabel='Time (s)',ylabel='Target position difference (m)')
            fig.savefig(out/(s['id']+'.png'))
            plt.close(fig)
    if list(out.glob('*/error.txt')):
        raise SystemExit('Replay failures retained under '+str(out))

if __name__=='__main__':
    run(sys.argv[1:] or ('single-0','empty-0','dynamic-0'))
