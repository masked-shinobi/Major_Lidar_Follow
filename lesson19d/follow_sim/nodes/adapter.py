"""Simulated detector boundary. Controller receives only the censored frame."""
import math
import numpy as np
from src.environments import target_occlusion as original
from src.environments.moving_target_following_env import DISTANCE_SCALE
from src.environments.moving_target_following_env_v2 import DT, RELATIVE_VELOCITY_SCALE
from src.environments.moving_target_following_env_v4 import _boundary_clearances, BOUNDARY_SCALE


def ranges(msg):
    metadata = [msg.angle_min,msg.angle_max,msg.angle_increment,msg.range_min,msg.range_max]
    if not np.allclose(metadata, [-math.pi,math.pi,2*math.pi/35,.05,6], atol=1e-6):
        raise ValueError(f'Unexpected laser metadata {metadata}')
    x = np.asarray(msg.ranges, float)
    if x.shape != (36,) or np.isnan(x).any() or (x < .05).any() or ((x > 6) & np.isfinite(x)).any():
        raise ValueError('Invalid laser sample')
    return np.minimum(x,6)


def measure(scan, follower, target, previous, objects, blackout):
    """First 46 features. Last command belongs to the controller process."""
    f, t = np.asarray(follower), np.asarray(target)
    rot = original.v3.rotation(-f[2])
    relative = rot @ (t[:2]-f[:2])
    velocity = np.zeros(2)
    linear = angular = 0.
    if previous is not None:
        pf, pt = previous
        vf = (f[:2]-pf[:2])/DT
        velocity = rot @ ((t[:2]-pt[:2])/DT-vf)
        linear = vf @ [math.cos(pf[2]),math.sin(pf[2])]
        angular = math.remainder(f[2]-pf[2],2*math.pi)/DT
    walls, _ = _boundary_clearances(f,.2,{})
    raw = np.concatenate([scan/6, relative/DISTANCE_SCALE, velocity/RELATIVE_VELOCITY_SCALE,
                          [linear/.6,angular/1.5], walls/BOUNDARY_SCALE])
    if not np.isfinite(raw).all():
        raise ValueError('Non-finite measurement')
    info = dict(follower_state=f,target_state=t)
    for i,obj in enumerate(objects):
        info[f'obs{i}_x'],info[f'obs{i}_y'] = obj['xy']
    raw[40] = max(0.,raw[40])  # V2 Box.low[40], including small reverse slip
    return original.detect(np.clip(raw,-1,1).astype(np.float32),info,objects,blackout,True)
