"""Lesson 15A. Body-frame estimates only. All raw hits also retain V2 static protection."""
from dataclasses import dataclass
from time import perf_counter_ns

import numpy as np

from .predictive_safety_filter import (
    DT, V, W, LIDAR_MAX, BEAM_DIRECTIONS, PredictiveEnv, Prediction, assess,
    paths, target_state, decode_action, encode, ResidualConfig, rejection,
)


@dataclass(frozen=True)
class Forecast(Prediction):
    ticks: int = 15
    association: float = .30
    memory: int = 5
    max_speed: float = .24
    cluster_gap: float = .40
    padding: float = .10
    drift: float = .035
    turn_limit: float = .65
    reserve: int = 15
    tentative_ticks: int = 6
    static_threshold: float = .04

    def __post_init__(self):
        super().__post_init__()
        if not (0 < self.association <= 1 and 0 < self.cluster_gap <= 1
                and 0 < self.max_speed <= 1 and 0 <= self.padding <= 1
                and 0 < self.drift <= self.max_speed and 0 < self.turn_limit <= W
                and type(self.memory) is int and 0 <= self.memory <= 20
                and 0 <= self.static_threshold < self.max_speed
                and type(self.tentative_ticks) is int and 1 <= self.tentative_ticks <= self.ticks+self.reserve
                and type(self.reserve) is int and 0 <= self.reserve <= 30):
            raise ValueError("Invalid temporal tracking configuration")


def rotation(a):
    c,s=np.cos(a),np.sin(a)
    return np.array([[c,-s],[s,c]])


@dataclass
class Track:
    center: np.ndarray
    radius: float
    velocity: np.ndarray
    quality: int = 0
    missed: int = 0

    def uncertainty(self,t,c):
        return (.01 + self.missed*DT*c.max_speed +
                (c.drift if self.quality>=3 and not self.missed else c.max_speed)*t)


def clusters(obs,pos,c):
    # Discard the duplicated pi endpoint for clustering only. Mask likely
    # target returns only in the motion estimator. assess() keeps every hit.
    p=BEAM_DIRECTIONS[:-1]*obs[:35,None]*LIDAR_MAX
    valid=(obs[:35]<1)&(abs(np.linalg.norm(p-pos,axis=1)-.25)>.015)
    edges=valid & np.roll(valid,1) & (np.linalg.norm(p-np.roll(p,1,axis=0),axis=1)<c.cluster_gap)
    for i in np.flatnonzero(valid & ~edges):
        j=i+1
        while edges[j%35]:
            j+=1
        q=p[np.arange(i,j)%35]
        if len(q)>=3:
            a=q[1:]-q[0]
            offset=np.linalg.lstsq(2*a,(a*a).sum(1),rcond=None)[0]
            r=np.linalg.norm(offset)
            if .18<=r<=.48 and abs(np.linalg.norm(q-q[0]-offset,axis=1)-r).max()<.012:
                yield q[0]+offset,r,True
                continue
        # Sparse chords have ambiguous centers. Use a radius prior and a
        # larger envelope until several consistent fits support velocity.
        mid=q.mean(0)
        n=mid/max(np.linalg.norm(mid),1e-9)
        if len(q)>1:
            a=q[-1]-q[0]
            n=np.array([a[1],-a[0]])/max(np.linalg.norm(a),1e-9)
            if n@mid<0:
                n=-n
        yield mid+.30*n,.40,False


class Tracker:
    def __init__(self,c=Forecast()):
        self.cfg=c
        self.tracks=[]
        self.previous=None
        self.turn=0.

    def update(self,obs):
        c=self.cfg
        R=rotation(-float(obs[41])*W*DT)
        shift=np.array([float(obs[40])*V*DT,0.])
        pos,v=target_state(obs)
        self.turn=0.
        if self.previous is not None and min(np.linalg.norm(self.previous),np.linalg.norm(v))>.04:
            u=R@self.previous
            self.turn=float(np.clip(np.arctan2(u[0]*v[1]-u[1]*v[0],u@v)/DT,-c.turn_limit,c.turn_limit))
        initial=self.previous is None
        self.previous=v
        t=DT*np.arange(1,c.ticks+1)
        a=t*self.turn
        delta=np.column_stack((np.cos(a),np.sin(a)))@np.array([[v[0],v[1]],[-v[1],v[0]]])
        self.future=pos+DT*delta.cumsum(0)
        self.allowance=c.unknown_speed*t if initial else .5*c.acceleration*t*(t+DT)
        old=self.tracks
        for o in old:
            o.center=R@(o.center-shift)
            o.velocity=R@o.velocity
        self.tracks=[]
        for center,r,fit in sorted(clusters(obs,pos,c),key=lambda x:-int(x[2])):
            errors=[np.linalg.norm(center-o.center-DT*o.velocity) for o in old]
            track=Track(center,r,np.zeros(2),int(fit))
            if errors and min(errors)<c.association:
                o=old.pop(int(np.argmin(errors)))
                if fit and o.quality and not o.missed and abs(o.radius-r)<.04:
                    speed=(center-o.center)/DT
                    if np.linalg.norm(speed)<=c.max_speed+.08:
                        track.velocity=.5*(speed+o.velocity) if o.quality>=2 else speed
                        track.quality=o.quality+1
                elif not fit and o.quality>=3 and o.missed<c.memory:
                    o.center+=DT*o.velocity
                    o.missed+=1
                    track=o
            self.tracks.append(track)
        for o in old:
            if o.missed<c.memory:
                o.center+=DT*o.velocity
                o.missed+=1
                self.tracks.append(o)


def decide(obs,candidate,base,tracker,shield=ResidualConfig()):
    c=tracker.cfg
    names=["candidate","classical_fallbacks","emergency_stops"]
    plans=np.repeat(np.array([candidate,base,[0.,0.]])[:,None,:],c.ticks,axis=1)
    # Reuse V2's wall diamond and all stationary beam buffers. Add a
    # stopped tail for encroaching objects. Half-step inflation covers sampling.
    def score(batch):
        _,_,wall,lidar=assess(obs,batch,c,shield)
        xy=paths(batch)
        gap=np.linalg.norm(xy-tracker.future,axis=2)-shield.radius-.25
        target=(gap-tracker.allowance-c.margin-.025).min(1)
        obstacle=np.full(len(batch),np.inf)
        t=DT*np.arange(1,c.ticks+c.reserve+1)
        for o in tracker.tracks:
            path=o.center+t[:,None]*o.velocity
            extend=np.concatenate((xy,np.repeat(xy[:, -1:],c.reserve,axis=1)),axis=1)
            # Sparse tracks are re-observed each tick. Limit open-loop
            # extrapolation of unconfirmed motion to the first few ticks. Stable near-static fits retain full V2 guards.
            stationary=o.quality>=3 and not o.missed and np.linalg.norm(o.velocity)<c.static_threshold
            horizon=len(t) if o.quality>=3 and not stationary else c.tentative_ticks
            margin=(np.linalg.norm(extend[:,:horizon]-path[:horizon],axis=2)
                    -o.radius-shield.radius-(shield.margin if stationary else c.padding)-o.uncertainty(t[:horizon],c))
            obstacle=np.minimum(obstacle,margin.min(1))
        return target,obstacle,gap,wall,lidar

    target,obstacle,gap,wall,lidar=score(plans)
    reasons=["+".join(k for k,flag in (("moving_target",target[i]<=0),
             ("obstacle_forecast",obstacle[i]<=0),("boundary",wall[i]),("lidar",lidar[i])) if flag)
             for i in range(3)]
    unresolved=False
    if not reasons[0]:
        i=0
    elif not reasons[1]:
        i=1
    else:
        extra=[]
        for v in c.speeds:
            for w in c.turns:
                extra.append(np.tile([v,w],(c.ticks,1)))
                names.append("arc")
            for w in (-W,W):
                for k in c.delays:
                    if k>=c.ticks:
                        continue
                    plan=np.tile([float(v),0.],(c.ticks,1))
                    plan[:k]=[0.,w]
                    extra.append(plan)
                    names.append(f"turn_{k}_then_go")
        plans=np.concatenate((plans,extra))
        target,obstacle,gap,wall,lidar=score(plans)
        ok=~(wall|lidar)
        for j in np.flatnonzero(ok):
            if rejection(obs,plans[j,0],shield):
                ok[j]=False
        slack=np.minimum(target,obstacle)
        feasible=ok & (slack>0)
        deviation=np.linalg.norm((plans[:,0]-base)/[V,W],axis=1)
        if feasible.any():
            rank=np.minimum(slack,.20)-.10*abs(gap[:,-1]-.55)-.025*deviation
            i=int(np.argmax(np.where(feasible,rank,-np.inf)))
        else:
            unresolved=True
            rank=slack+.001*gap[:,-1]
            i=int(np.argmax(np.where(ok,rank,-np.inf))) if ok.any() else 2
    return plans[i,0],dict(mode=names[i],intervention=i!=0,intervention_reason=reasons[0],
        nominal_rejection=reasons[1],stop_rejection=reasons[2],unresolved=unresolved,
        evasive=i>=3,forecast_min=float(gap[i].min()),forecast_next=float(gap[i,0]),
        target_slack=float(target[i]),candidate_min=float(gap[0].min()),nominal_min=float(gap[1].min()),
        track_count=len(tracker.tracks),turn_estimate=tracker.turn,
        uncertain_tracks=sum(o.quality<3 or o.missed>0 for o in tracker.tracks),
        obstacle_slack=float(obstacle[i]) if tracker.tracks else np.nan,
        candidate_obstacle_slack=float(obstacle[0]) if tracker.tracks else np.nan,
        max_speed_estimate=max((np.linalg.norm(o.velocity) for o in tracker.tracks),default=0.))


class DynamicEnv(PredictiveEnv):
    def __init__(self,env,forecast=Forecast()):
        super().__init__(env,forecast)

    def reset(self,**kwargs):
        self.tracker=Tracker(self.forecast)
        return super().reset(**kwargs)

    def step(self,action):
        if self._obs is None:
            raise RuntimeError("Reset before stepping")
        a=np.asarray(action,dtype=float)
        if a.shape!=(2,) or not np.all(abs(a)<=1):
            raise ValueError("Invalid residual")
        start=perf_counter_ns()
        base=decode_action(self._base).ravel()
        candidate=np.clip(base+a*[self.config.linear,self.config.angular],[0,-W],[V,W])
        self.tracker.update(self._obs)
        command,decision=decide(self._obs,candidate,base,self.tracker,self.config)
        sent=self._base.copy() if np.array_equal(command,base) else encode(command)
        decision["filter_us"]=(perf_counter_ns()-start)/1000
        self._obs=None
        obs,r,term,trunc,info=self.env.step(sent)
        self.initial=False
        for key,flag in (("interventions",decision["intervention"]),("evasions",decision["evasive"]),
                         ("unresolved_count",decision["unresolved"])):
            self.counts[key]+=int(flag)
        if decision["mode"] in ("classical_fallbacks","emergency_stops"):
            self.counts[decision["mode"]]+=1
        actual=np.array([info["commanded_linear_velocity"],info["commanded_angular_velocity"]])
        info.update(nominal_command=base,candidate_command=candidate,executed_command=actual,
                    proposed_residual=a.copy(),applied_residual=actual-base,**decision,**self.counts)
        result=self._augment(obs)
        if term or trunc:
            self._obs=None
        return result,r,term,trunc,info
