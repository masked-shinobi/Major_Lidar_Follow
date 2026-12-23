"""Sensor-only challengers. Original proposals and interventions remain in telemetry."""
import numpy as np
from controller import Policy
from src.environments.occlusion_safety_v5 import Reserve, v3
from src.environments.occlusion_safety_v4 import Guarded

def crossing(tracker,command,ego_speed):
    """Sample continued motion with one reaction interval and swept inflation."""
    c=tracker.cfg
    t=v3.DT*np.arange(1,c.ticks+c.reserve+1)
    path=v3.paths(np.tile(command,(1,len(t),1)))[0]
    for o in tracker.tracks:
        speed=np.linalg.norm(o.velocity)
        if speed<c.static_threshold or o.center@o.velocity>=0:
            continue
        gap=np.linalg.norm(path-o.center-t[:,None]*o.velocity,axis=1)-o.radius-.2
        pad=c.padding+o.uncertainty(t,c)+v3.DT*(ego_speed+.5*(v3.V+max(speed,c.max_speed)))
        if np.any(gap<=pad):
            return True
    return False

class SafetyV6(Reserve):
    def command(self):
        sent,d=super().command()
        d['yielded']=False
        if d['unresolved'] or d['restart_alert'] or d.get('reserve_alert') or d['recovery']:
            return sent,d
        u=v3.decode_action(sent).ravel()
        if u[0]>.001 and crossing(self.tracker,u,self.obs[40]*v3.V):
            # A stop must itself pass the entire V3 horizon and stopped reserve.
            zero=np.zeros(2)
            _,check=v3.decide(self.obs,zero,zero,self.tracker,self.shield)
            if check['mode']=='candidate' and not check['unresolved']:
                sent=v3.encode(zero)
                d.update(yielded=True,intervention=True,mode='yield',reason='crossing')
        return sent,d

class Tracking(Guarded):
    def command(self):
        sent,d=super().command()
        d['boost']=0.
        if d['recovery'] or d['intervention'] or d['unresolved'] or self.observer.sigma>0:
            return sent,d
        p,velocity=v3.target_state(self.obs)
        distance=np.linalg.norm(p)
        if distance<=1.1 or p[0]<distance*np.cos(.35) or min(self.obs[:36])*6<=.85:
            return sent,d
        u=v3.decode_action(sent).ravel()
        radial=p@velocity/distance
        desired=(radial+.8*(distance-1))*distance/p[0]
        new=min(v3.V,u[0]+.1,desired)
        if new<=u[0]:
            return sent,d
        proposal=np.array([new,u[1]])
        _,check=v3.decide(self.obs,proposal,u,self.tracker,self.shield)
        if check['mode']=='candidate' and not v3.rejection(self.obs,proposal,self.shield):
            d.update(boost=new-u[0],tracking_v=new)
            sent=v3.encode(proposal)
        return sent,d

class StudyPolicy(Policy):
    def reset(self):
        super().reset()
        if self.mode=='hybrid_v6':
            self.control=SafetyV6(self.predict)
        elif self.mode=='hybrid_tracking':
            self.control=Tracking(self.predict,'search')
