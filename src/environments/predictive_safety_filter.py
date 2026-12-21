"""Observation-only predictive shield. World 05-07 geometry and V4 encoding."""
from dataclasses import dataclass
from time import perf_counter_ns

import numpy as np

from .hybrid_residual import (BEAM_DIRECTIONS, BOUNDARY_SCALE, DT, LIDAR_MAX,
                              V, W, ResidualConfig, decode_action, encode, rejection)
from .moving_target_following_env import DISTANCE_SCALE
from .moving_target_following_env_v2 import RELATIVE_VELOCITY_SCALE
from .randomized_generalization import TimedHybrid


@dataclass(frozen=True)
class Prediction:
    ticks: int = 15
    margin: float = .05
    acceleration: float = .09
    unknown_speed: float = .4
    speeds: tuple = (.3, .6)
    turns: tuple = (-1.5, -.8, 0., .8, 1.5)
    delays: tuple = (3, 6, 9)

    def __post_init__(self):
        if not (type(self.ticks) is int and 3 <= self.ticks <= 40
                and 0 <= self.margin < 1 and 0 < self.acceleration <= 2
                and 0 < self.unknown_speed <= 2 and self.speeds and self.turns
                and all(0 < v <= V for v in self.speeds)
                and all(abs(w) <= W for w in self.turns)
                and all(type(k) is int and k > 0 for k in self.delays)):
            raise ValueError("Invalid forecast or maneuver bounds")


def target_state(obs):
    """Last displacement velocity in current body axes, not relative-coordinate derivative."""
    yaw = float(obs[41])*W*DT
    own = float(obs[40])*V*np.array([np.cos(yaw), -np.sin(yaw)])
    return (obs[36:38].astype(float)*DISTANCE_SCALE,
            obs[38:40].astype(float)*RELATIVE_VELOCITY_SCALE + own)


def paths(plans):
    """Batch of body-frame Euler paths, translate before turning."""
    yaw = np.cumsum(plans[:,:,1],axis=1)*DT
    yaw = np.column_stack((np.zeros(len(plans)),yaw[:,:-1]))
    return np.cumsum(np.stack((np.cos(yaw),np.sin(yaw)),axis=2)*plans[:,:,:1]*DT,axis=1)


def assess(obs, plans, cfg, shield, initial=False):
    # Constant velocity with a growing allowance for turn/acceleration error.
    # Reset has no velocity history. Cover an expanding disc instead.
    pos,vel = target_state(obs)
    t = DT*np.arange(1,cfg.ticks+1)
    allowance = cfg.unknown_speed*t if initial else .5*cfg.acceleration*t*(t+DT)
    future = pos + t[:,None]*vel
    xy = paths(plans)
    rel = future-xy
    gap = np.linalg.norm(rel,axis=2) - shield.radius - .25
    # Closest point on every relative displacement segment covers inter-tick crossings.
    start = np.concatenate((np.broadcast_to(pos,(len(plans),1,2)),rel[:,:-1]),axis=1)
    delta = rel-start
    u = np.clip(-(start*delta).sum(2)/np.maximum((delta*delta).sum(2),1e-16),0,1)
    swept = np.linalg.norm(start+u[:,:,None]*delta,axis=2)-shield.radius-.25
    slack = (swept-allowance-cfg.margin).min(1)
    x,y = xy.transpose(2,0,1)
    f,l,b,r = np.maximum(obs[42:46]*BOUNDARY_SCALE-shield.margin,1e-9)
    wall = (abs(x)/np.where(x>=0,f,b)+abs(y)/np.where(y>=0,l,r)).max(1)>=1
    # Keep all hits (even target-like ones). Inflate for discrete travel and
    # angular sampling. No extrapolation outside the observed radial range.
    scan = obs[:36]
    mask = scan<1
    ranges = scan[mask]*LIDAR_MAX
    hits = BEAM_DIRECTIONS[mask]*ranges[:,None]
    guard = max(shield.radius+shield.margin,shield.controller.stop_distance)
    buffers = guard + plans[:,:,0,None]*DT/2 + ranges*np.sin(np.pi/35)
    lidar = (((xy[:,:,None,:]-hits)**2).sum(3)<=buffers**2).any((1,2))
    lidar |= (np.linalg.norm(xy,axis=2).max(1)+guard>=LIDAR_MAX)
    return slack, gap, wall, lidar


def choose(obs,candidate,base,cfg=Prediction(),shield=ResidualConfig(),initial=False):
    """Try candidate then nominal. Search only if both fail. No reverse motion."""
    plans = np.repeat(np.array([candidate,base,[0.,0.]])[:,None,:],cfg.ticks,axis=1)
    names = ["candidate","classical_fallbacks","emergency_stops"]
    slack,gap,wall,lidar = assess(obs,plans,cfg,shield,initial)
    def reason(i):
        return "+".join(k for k,flag in (("moving_target",slack[i]<=0),
                        ("boundary",wall[i]),("lidar",lidar[i])) if flag)
    reasons = [reason(j) for j in range(3)]
    unresolved=False
    if not reasons[0]:
        i=0
    elif not reasons[1]:
        i=1
    else:
        extra=[]
        for v in cfg.speeds:
            for w in cfg.turns:
                extra.append(np.tile([v,w],(cfg.ticks,1)))
                names.append("arc")
            for w in (-W,W):
                for k in cfg.delays:
                    if k>=cfg.ticks:
                        continue
                    plan=np.tile([float(v),0.],(cfg.ticks,1))
                    plan[:k]=[0.,w]
                    extra.append(plan)
                    names.append(f"turn_{k}_then_go")
        plans=np.concatenate((plans,np.array(extra)))
        slack,gap,wall,lidar=assess(obs,plans,cfg,shield,initial)
        # V1 checks the first action held for its original three ticks.
        static_ok=~(wall|lidar)
        for j in np.flatnonzero(static_ok):
            if rejection(obs,plans[j,0],shield):
                static_ok[j]=False
        feasible=static_ok & (slack>0)
        deviation=np.linalg.norm((plans[:,0]-base)/[V,W],axis=1)
        tracking=abs(gap[:,-1]-.55)
        if feasible.any():
            score=np.minimum(slack,.20)-.10*tracking-.025*deviation
            i=int(np.argmax(np.where(feasible,score,-np.inf)))
        else:
            # Preserve static constraints. Maximize worst moving clearance;
            # break ties by final separation. Brake if no static-safe plan.
            unresolved=True
            score=slack+.001*gap[:,-1]
            i=int(np.argmax(np.where(static_ok,score,-np.inf))) if static_ok.any() else 2
    return plans[i,0],dict(mode=names[i],intervention=i!=0,intervention_reason=reasons[0],
                           nominal_rejection=reasons[1],stop_rejection=reasons[2],
                           unresolved=unresolved,evasive=i>=3,forecast_min=float(gap[i].min()),
                           forecast_next=float(gap[i,0]),target_slack=float(slack[i]),
                           candidate_min=float(gap[0].min()),nominal_min=float(gap[1].min()))


class PredictiveEnv(TimedHybrid):
    """Same cached 50-feature input as V1. Only the first command is executed."""
    def __init__(self,env,forecast=Prediction()):
        super().__init__(env,ResidualConfig())
        self.forecast=forecast

    def reset(self,**kwargs):
        self.initial=True
        obs,info=super().reset(**kwargs)
        self.counts.update(evasions=0,unresolved_count=0)
        return obs,{**info,**self.counts}

    def step(self,action):
        if self._obs is None:
            raise RuntimeError("Reset before stepping")
        a=np.asarray(action,dtype=float)
        if a.shape!=(2,) or not np.all(abs(a)<=1):
            raise ValueError("Invalid residual")
        start=perf_counter_ns()
        base=decode_action(self._base).ravel()
        candidate=np.clip(base+a*[self.config.linear,self.config.angular],[0,-W],[V,W])
        command,decision=choose(self._obs,candidate,base,self.forecast,self.config,self.initial)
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
