"""Compare intended kinematics with the independently sampled target path."""
import json
from pathlib import Path

import numpy as np
import pandas as pd

from geometry import clearance
from register import target_gap

ROOT = Path(__file__).resolve().parent


def main():
    folder = ROOT/'feasibility/dev-occlusion-2-1'
    case = next(c for c in json.loads((ROOT.parent/'lesson20a/development.json').read_text())['cases']
                if c['id'] == 'dev-occlusion-2')
    prior = np.array(case['layout']['target'], dtype=float)
    archive = ROOT.parent/'lesson20a/runs/gazebo/51000101_dev-occlusion-2_hybrid_v4_Gazebo'
    reference = list(map(json.loads, (archive/'trace.jsonl').read_text().splitlines()))
    results = []
    rows = list(map(json.loads, (folder/'trace.jsonl').read_text().splitlines()))
    for row, ref in zip(rows, reference, strict=True):
        x, y, yaw = prior
        v, w = row['command']
        nominal = prior + .1*np.array([v*np.cos(yaw), v*np.sin(yaw), w])
        actual = np.array(row['t'])
        physical_prior = np.array(row['prior']['t'])
        xy_error = np.linalg.norm(actual[:2]-nominal[:2])
        wrap = lambda angle: np.arctan2(np.sin(angle), np.cos(angle))
        a = dict(f=row['f'], t=prior, objects=case['layout']['objects'])
        b = dict(a, t=nominal)
        nominal_gap = clearance(a, b)['target/object0']
        results.append(dict(tick=row['step'], v_cmd=v, w_cmd=w,
                            v_actual=np.linalg.norm(actual[:2]-physical_prior[:2])/.1,
                            w_actual=wrap(actual[2]-physical_prior[2])/.1,
                            yaw_nominal=wrap(nominal[2]), yaw_actual=actual[2],
                            yaw_error=wrap(actual[2]-nominal[2]), xy_error=xy_error,
                            gap_nominal=nominal_gap, gap_actual=row['gaps']['target/object0'],
                            archived_target_pose_error=np.linalg.norm(actual-ref['t'])))
        prior = nominal
    frame = pd.DataFrame(results)
    frame.to_csv(ROOT/'target-discrepancy.csv', index=False)
    print('Nominal full horizon target minimum', target_gap(case))
    print(frame[frame.tick.isin([1,30,31,55,56,60,61])].to_string(index=False))
    print('Maximum pose delta vs archived hybrid', frame.archived_target_pose_error.max())


if __name__ == '__main__':
    main()
