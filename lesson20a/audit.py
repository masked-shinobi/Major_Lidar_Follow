"""Offline diagnostics only. Never import into the controller."""
import json, math
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from study import HISTORY, ROOT
from controller import Policy
from src.environments import target_occlusion as old

v3=old.v3
def inspect_collision(rows,mode):
    p=Policy(mode,51000101)
    details=[]
    prev=np.array([2.,5.,0.])
    for r in rows:
        v,w,d=p.step(r['frame'],r['visible'])
        assert np.allclose([v,w],[r['v'],r['w']],atol=1e-6,rtol=0)
        assert all(d[key]==r[key] for key in ('mode','unresolved','intervention'))
        c=p.control
        base=v3.decode_action(old.obstacle_aware_controller(c.obs[:42],c.shield.controller)).ravel() if not d['recovery'] else np.zeros(2)
        _,score=v3.decide(c.obs,[d['proposed_v'],d['proposed_w']],base,c.tracker,c.shield)
        obj=r['objects'][0]['xy']
        rays=np.array(r['frame'][:36])*6
        f=np.array(r['f'])
        tracks=c.tracker.tracks
        gap=min((np.linalg.norm(t.center+.1*t.velocity-[.1*v,0])-t.radius-.2 for t in tracks),default=np.nan)
        # Offline witness, disk zero only, fixed velocity after this frame.
        plans=np.array([[[speed,yaw]]*20 for speed in [0,.3,.6] for yaw in [-1.5,-.8,0,.8,1.5]])
        future=f[:2]+v3.paths(plans)@v3.rotation(f[2]).T
        witness=(np.linalg.norm(future-obj-np.arange(1,21)[:,None]*[0,.019],axis=2)-.56).min(1).max()
        details.append(dict(step=r['step'],x=f[0],y=f[1],yaw=f[2],ox=obj[0],oy=obj[1],
            actual=r['geometric_gaps']['follower/object0'],forecast_next_disk=gap,
            slack=score['obstacle_slack'],tracks=len(tracks),uncertain=score['uncertain_tracks'],
            beam_m=rays.min(),bearing_deg=rays.argmin()*360/35-180,front_m=rays[15:21].min(),
            sigma=c.observer.sigma,visible=r['visible'],base_v=base[0],base_w=base[1],
            dv=.1*d['residual_v'],dw=.3*d['residual_w'],proposed_v=d['proposed_v'],proposed_w=d['proposed_w'],
            v=v,w=w,observed_v=10*np.linalg.norm(f[:2]-prev[:2]),observed_w=10*math.remainder(f[2]-prev[2],2*np.pi),
            mode=d['mode'],reason=d['reason'],unresolved=d['unresolved'],best_arc_gap=witness,
            wheel_error=np.linalg.norm(f[:2]-[2,5]-r['wheel'][:2])))
        prev=f
    return pd.DataFrame(details)

def audit():
    df=pd.read_csv(HISTORY/'episodes.csv')
    flags={e['file'] for e in json.loads((HISTORY/'failures.json').read_text())}
    assert (len(df),df.safe.sum(),df.failed.sum(),len(flags))==(240,238,0,65)
    data=[]
    for e in df.itertuples():
        folder=HISTORY/f'{e.scenario}_{e.mode}_{e.sim}'
        rows=list(map(json.loads,(folder/'trace.jsonl').read_text().splitlines()))
        causes=[k for k in ('collision','boundary','unresolved','unconfirmed','unstable') if getattr(e,k)]
        assert bool(causes)==(folder.name+'/episode.json' in flags)
        if e.collision:
            assert e.scenario=='dynamic-4-F' and e.steps==114 and rows[-1]['contacts'][0][2][0][1]=='disk0::disk::body'
            z=inspect_collision(rows,e.mode)
            z.to_csv(ROOT/(e.mode+'.csv'),index=False)
        x=pd.DataFrame(rows)
        dist=np.linalg.norm(np.stack(x.f)[:,:2]-np.stack(x.t)[:,:2],axis=1)
        miss=~x.following
        conditions=dict(far=dist>1.2,near=dist<.8,hidden=~x.visible,recovery=x.recovery,
            avoidance=x.reason.str.contains('lidar|obstacle'),intervention=x.intervention,
            unresolved=x.unresolved,oscillation=(x.w*x.w.shift()<-.04),
            ineffective=(x.v<.05)&(dist>1.2),negative=x.residual_v<0,
            open_aligned=x.frame.map(lambda a:min(a[:36])*6>.85 and abs(math.atan2(a[37],a[36]))<.35)&x.visible,
            saturated=x.v>.59)
        data.append(dict(id=folder.name,sim=e.sim,mode=e.mode,scenario=e.scenario,pct=e.following_pct,
            causes='+'.join(causes),steps=len(x),miss=miss.sum(),wheel=e.wheel_mae_m,
            unresolved_ticks=','.join(map(str,x.step[x.unresolved])),events=json.dumps(json.loads((folder/'episode.json').read_text())['events']),
            **{prefix+k:int((a&mask).sum()) for prefix,mask in [('',True),('miss_',miss)] for k,a in conditions.items()}))
    a=pd.DataFrame(data)
    a.to_csv(ROOT/'conditions.csv',index=False)
    a[a.causes!=''].to_csv(ROOT/'flags.csv',index=False)
    print(a.causes.value_counts())
    b=a[(a.sim=='Gazebo')&(a['mode']=='hybrid_v4')]
    print(b.filter(regex='^miss|^steps').sum(),b.wheel.mean(),b.wheel.corr(b.pct))
    print(b[b.pct<20][['scenario','pct','far','hidden','intervention','unresolved']])
    print(z.loc[94:,['step','actual','forecast_next_disk','slack','best_arc_gap','v','observed_v','w','observed_w']].round(3).to_string(index=False))
    fig,ax=plt.subplots(1,2,figsize=(10,3.8),layout='constrained')
    t=z[z.step>=75]
    ax[0].plot(t.step,t.actual,label='Swept gap',color='#136b72',lw=2.5)
    ax[0].plot(t.step,t.forecast_next_disk,'--',label='One-step disk estimate',color='#d46a21')
    ax[0].axvspan(105,114,alpha=.12,color='red',label='Unresolved')
    ax[0].set(xlabel='Control tick',ylabel='Clearance (m)',title='A    Gazebo dynamic-4-F · V4 and V5')
    ax[0].legend(frameon=False)
    g=b.groupby(b.scenario.str.split('-').str[0])[['far','near']].sum()*.1
    g.plot.barh(stacked=True,ax=ax[1],color=['#136b72','#d46a21'])
    ax[1].set(title='B    Gazebo Hybrid V4 · five runs per group',xlabel='Executed seconds outside band',ylabel='')
    for ext in ['png','pdf']:
        fig.savefig(ROOT/('diagnostics.'+ext),dpi=320)

if __name__=='__main__':
    audit()
