"""Paired scenario bootstrap. Never pool seeds or backends."""
import json
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from report import summarize as original

CFG=json.loads(Path(__file__).with_name('config.json').read_text())

def interval(delta):
    a=np.asarray(delta,float)
    a=a[np.isfinite(a)]
    if len(a)<2:
        return len(a),a.mean() if len(a) else None,None,None
    draws=np.random.default_rng(CFG['bootstrap_seed']).choice(a,(CFG['replicates'],len(a)))
    return len(a),a.mean(),*np.percentile(draws.mean(axis=1),[2.5,97.5])

def record(folder):
    ep=json.loads((folder/'episode.json').read_text())
    rows=list(map(json.loads,(folder/'trace.jsonl').read_text().splitlines()))
    assert len(rows)==ep['steps'] and ep['reason']!='error'
    r=original(ep,rows)
    pairs=sorted({p for x in rows for p in x['geometric_contacts']})
    x=pd.DataFrame(rows)
    r.update(seed=int(folder.name.split('_')[0]),category=ep['scenario'].removeprefix('dev-').split('-')[0],
        executed_pct=x.following.mean()*100,rmse_m=np.sqrt((x.error**2).mean()),
        geometric_contact=int(bool(pairs)),pairs='|'.join(pairs),
        all_gap=min(min(row['geometric_gaps'].values()) for row in rows),
        reacquired=r['losses']-r['unconfirmed'],stable=r['losses']-r['unconfirmed']-r['unstable'],
        intervention_pct=x.intervention.mean()*100,unresolved_pct=x.unresolved.mean()*100,
        boost_ticks=sum(row.get('boost',0)>0 for row in rows),yield_ticks=sum(row.get('yielded',False) for row in rows))
    for key in ['controller_ms','inference_ms']:
        for q in [95,99]:
            r[f'{key}_p{q}']=pd.to_numeric(x[key]).quantile(q/100)
    flags=[k for k in ['collision','geometric_contact','boundary','unresolved','unstable','unconfirmed'] if r[k]]
    if not r['safe']:
        flags.append(ep['reason'])
    r['flags']='|'.join(flags)
    return r,dict(folder=folder.name,flags=flags,events=ep['events'],
        unresolved=x.step[x.unresolved].tolist(),contacts=[{k:a.get(k) for k in ['step','contacts','f_contact','t_contact','geometric_contacts']} for a in rows if a['f_contact'] or a['t_contact'] or a['geometric_contacts']])

def summarize(out,folders):
    records,details=zip(*(record(f) for f in folders))
    df=pd.DataFrame(records)
    df.to_csv(out/'episodes.csv',index=False)
    (out/'failures.json').write_text(json.dumps([a for a in details if a['flags']],indent=2))
    for name,extra in [('means',[]),('categories',['category'])]:
        g=df.groupby(['seed','sim','mode']+extra)
        summary=g.mean(numeric_only=True)
        summary['n']=g.size()
        for k in ['reacquired','stable']:
            summary[k+'_rate']=g[k].sum()/g.losses.sum()
        summary.to_csv(out/(name+'.csv'))
    contrasts=[]
    for (seed,sim),group in df.groupby(['seed','sim']):
        arms={m:x.set_index('scenario').select_dtypes('number') for m,x in group.groupby('mode')}
        for base in ['hybrid_v4','hybrid_v5']:
            for m,a in arms.items():
                if base not in arms or m==base or (base=='hybrid_v5' and m!='hybrid_v6'):
                    continue
                assert set(a.index)==set(arms[base].index) and a.index.is_unique
                for k,d in (a-arms[base]).items():
                    if k!='seed':
                        n,mean,lo,hi=interval(d)
                        contrasts.append(dict(seed=seed,sim=sim,mode=m,reference=base,metric=k,n=n,mean=mean,low=lo,high=hi))
    pd.DataFrame(contrasts).to_csv(out/'paired.csv',index=False)
    if out.name in ('replay','challenge'):
        return
    fig,axes=plt.subplots(1,2,figsize=(10,4),layout='constrained')
    for ax,k,label in zip(axes,['following_pct','clearance_m'],['Horizon following (%)','Minimum follower gap (m)']):
        for (seed,s),a in df.groupby(['seed','scenario']):
            ax.plot(a['mode'].str.replace('_',' '),a[k],marker='o',lw=1,label=f'{seed} {s}',alpha=.78)
        ax.tick_params(axis='x',rotation=35)
        ax.set_ylabel(label)
        ax.grid(axis='y',alpha=.25)
    fig.suptitle(out.name.upper()+' · matched scenarios · '+df.sim.iloc[0])
    if out.name=='smoke':
        axes[0].legend(fontsize=7,frameon=False)
    for ext in ['png','pdf']:
        fig.savefig(out/('paired.'+ext),dpi=320)
    plt.close(fig)
