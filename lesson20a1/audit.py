"""Offline diagnostics using pre-step line of sight and post-step world displacement."""
import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd

from src.environments.occlusion_safety_v4 import v3
from src.environments.target_occlusion import obstacle_aware_controller

ROOT = Path(__file__).resolve().parent
PROJECT = ROOT.parent
SHIELD = v3.ResidualConfig()


def audit(folder):
    ep = json.loads((folder / 'episode.json').read_text())
    f, t = (np.asarray(ep['initial'][k]) for k in ('f', 't'))
    for row in map(json.loads, (folder / 'trace.jsonl').read_text().splitlines()):
        after_f, after_t = np.array(row['f']), np.array(row['t'])
        p = t[:2] - f[:2]
        distance = np.linalg.norm(p)
        unit = p / distance
        heading = np.array([np.cos(f[2]), np.sin(f[2])])
        alignment = float(unit @ heading)
        target = (after_t[:2] - t[:2]) / v3.DT
        follower = (after_f[:2] - f[:2]) / v3.DT
        radial = float(unit @ target)
        actual_closure = float(unit @ follower - radial)
        command_closure = row['v'] * alignment - radial
        capped = v3.V * max(0., alignment) - radial
        best = v3.V - radial
        left = (151 - row['step']) * v3.DT
        excess = max(0., distance - 1.2)
        scan = min(row['frame'][:36]) * v3.LIDAR_MAX
        if excess == 0:
            label = 'within_upper_limit'
        elif not row['visible'] or row['recovery']:
            label = 'visibility_or_confirmation'
        elif excess > max(0., best) * left:
            label = 'speed_time_limited_at_current_radial_rate'
        elif alignment < np.cos(.35):
            label = 'alignment_limited'
        elif scan <= .85 or row['intervention'] or row['unresolved']:
            label = 'geometry_or_shield'
        elif excess > max(0., capped) * left:
            label = 'projected_speed_time_limited'
        else:
            label = 'potential_catchup'
        base = 0. if row['recovery'] else v3.decode_action(obstacle_aware_controller(
            np.array(row['frame'][:42], dtype=np.float32), SHIELD.controller)).ravel()[0]
        yaw_delta = np.arctan2(np.sin(after_f[2]-f[2]), np.cos(after_f[2]-f[2]))
        target_yaw = np.arctan2(np.sin(after_t[2]-t[2]), np.cos(after_t[2]-t[2]))
        yield dict(batch=folder.parent.name, case=ep['scenario'], mode=ep['mode'], sim=ep['sim'],
                   run=folder.name, step=row['step'], range_m=distance, too_far=excess>0,
                   radial_mps=radial, base_mps=base, residual_mps=row['residual_v']*SHIELD.linear,
                   proposed_mps=row['proposed_v'], command_mps=row['v'], measured_mps=follower@heading,
                   target_speed_mps=np.linalg.norm(target), target_command_mps=row['command'][0],
                   target_w=target_yaw/v3.DT, target_cmd_w=row['command'][1],
                   command_w=row['w'], measured_w=yaw_delta/v3.DT, alignment=alignment,
                   max_aligned_closure_mps=best, projected_closure_mps=capped,
                   command_closure_mps=command_closure, realized_closure_mps=actual_closure,
                   extra_projected_mps=capped-command_closure, left_s=left,
                   saturated=row['v']>=.59, visible=row['visible'], recovering=row['recovery'],
                   minimum_scan_m=scan, intervention=row['intervention'], unresolved=row['unresolved'],
                   yielded=row.get('yielded',False), clearance=row['clearance'], class_=label)
        f, t = after_f, after_t


def main():
    roots = [PROJECT/'lesson19f/runs/full', *[PROJECT/'lesson20a/runs'/name
             for name in ('ir','gazebo','smoke','pilot','seeds','replay','challenge')]]
    frames = []
    for root in roots:
        for trace in sorted(root.glob('*/trace.jsonl')):
            if not trace.parent.name.startswith('interrupted'):
                frames.extend(audit(trace.parent))
    df = pd.DataFrame(frames)
    df.to_csv(ROOT/'tracking-ticks.csv.gz', index=False, compression={'method':'gzip','mtime':0})
    far = df[df.too_far]
    group = far.groupby(['batch','sim','mode','class_'])
    summary = group[['radial_mps','base_mps','residual_mps','command_mps','measured_mps',
                     'alignment','projected_closure_mps','realized_closure_mps','left_s',
                     'extra_projected_mps','saturated']].mean()
    summary['seconds'] = group.size() * v3.DT
    summary.to_csv(ROOT/'tracking-summary.csv')
    print(len(df), 'ticks;', len(far), 'pre-step too-far ticks')


if __name__ == '__main__':
    main()
