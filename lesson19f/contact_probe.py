"""Positive control for both body sensors on a single physical collision."""
from contact_routes import install
from backends import Gazebo
from replay import ROOT,HISTORY
import json,time,traceback
from main import dump

def probe():
    install()
    s=json.loads((HISTORY/'plan.json').read_text())['scenarios'][0]
    out=ROOT/'probes'/str(time.time_ns())
    out.mkdir(parents=True)
    env=Gazebo(out,s)
    try:
        env.start()
        with (out/'trace.jsonl').open('w') as stream:
            for step in range(1,61):
                f,t,_,a=env.advance(None,.45,0.,[0.,0.])
                stream.write(dump(dict(step=step,f=f,t=t,**a))+'\n')
                if a['f_contact'] and a['t_contact']:
                    return
        raise AssertionError('Both bumper routes must identify contact')
    except BaseException:
        (out/'error.txt').write_text(traceback.format_exc())
        raise
    finally:
        env.close()

if __name__=='__main__':
    probe()
