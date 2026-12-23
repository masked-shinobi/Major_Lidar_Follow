"""Compare both route configurations to the registered free-space path by control tick."""
import csv,json,math
import matplotlib.pyplot as plt
from geometry import clearance
from replay import ROOT,HISTORY

def analyze():
    old=ROOT/'replays/1797919732616072463'
    new=ROOT/'replays/1797919936879648602'
    scenarios=json.loads((HISTORY/'plan.json').read_text())['scenarios']
    with (ROOT/'replay-comparison.csv').open('w') as out:
        writer=csv.writer(out)
        writer.writerow(['scenario','routes','backend','tick','nominal_error_m','paired_error_m','min_target_gap_m','native_target','native_follower'])
        for s in scenarios:
            if not (new/(s['id']+'.png')).exists():
                continue
            fig,axes=plt.subplots(2,2,figsize=(11,7))
            for desc,folder in [('historical',old),('corrected',new)]:
                series={}
                for backend in ['IR','Gazebo']:
                    code=desc+' '+backend
                    prev=dict(f=s['layout']['follower'],t=s['layout']['target'],objects=s['layout']['objects'])
                    x,y,a=prev['t']
                    rows=list(map(json.loads,(folder/(s['id']+'_'+backend)/'trace.jsonl').open()))
                    series[backend]=rows
                    errors=[]
                    gaps=[]
                    for row in rows:
                        v,w=row['command']
                        x+=.1*v*math.cos(a)
                        y+=.1*v*math.sin(a)
                        a+=.1*w
                        err=math.dist((x,y),row['t'][:2])
                        gap=min(g for p,g in clearance(prev,row).items() if p.startswith('target/'))
                        errors.append(err)
                        gaps.append(gap)
                        k=row['step']
                        paired=(math.dist(row['t'][:2],series['IR'][k-1]['t'][:2]) if backend=='Gazebo' and k<=len(series['IR']) else None)
                        writer.writerow([s['id'],desc,backend,k,err,paired,gap,row['t_contact'],row['f_contact']])
                        prev=row
                    axes[0,0].plot(*zip(*(row['t'][:2] for row in rows)),label=code)
                    ticks=range(1,len(rows)+1)
                    axes[0,1].plot(ticks,errors)
                    axes[1,0].plot(ticks,gaps)
                    axes[1,1].plot(ticks,[int(r['t_contact']) for r in rows])
            axes[0,0].set(xlabel='World x (m)',ylabel='World y (m)',aspect='equal')
            axes[0,0].legend(fontsize=7)
            for ax,label in zip([axes[0,1],*axes[1]],['Free-path error (m)','Swept target gap (m)','Native target contact']):
                ax.set(xlabel='Control tick',ylabel=label)
            fig.tight_layout()
            fig.savefig(ROOT/(s['id']+'-diagnostics.png'))
            plt.close(fig)

if __name__=='__main__':
    analyze()
