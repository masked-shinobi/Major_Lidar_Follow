"""Sample the selective continuation model on archived collision sensor streams."""
import json
from pathlib import Path

import numpy as np
import pandas as pd

from refinement import RefinementPolicy, reachable_slack, v3

ROOT = Path(__file__).resolve().parent
OLD = ROOT.parent/'lesson20a'
SOURCES = {
    'historical_v4': OLD/'runs/replay/51000101_dynamic-4-F_hybrid_v4_Gazebo',
    'new_v6': OLD/'runs/gazebo/51000101_dev-dynamic-0_hybrid_v6_Gazebo',
}


def main():
    records = []
    for name, path in SOURCES.items():
        policy = RefinementPolicy('hybrid_selective_21', 51000101)
        for line in (path/'trace.jsonl').read_text().splitlines():
            row = json.loads(line)
            policy.step(row['frame'], row['visible'])
            control = policy.control
            measured = np.asarray(control.obs[40:42], dtype=float)*[v3.V, v3.W]
            previous = v3.decode_action(control.obs[46:48]).ravel()
            alternatives = [[row['v'],row['w']], [0,0], [.3,0], [.6,0], [.3,-.75],
                            [.3,.75], [.6,-1.5], [.6,1.5], [0,-1.5], [0,1.5]]
            scores = reachable_slack(alternatives, measured, previous, control.tracker.tracks,
                                     control.tracker.cfg, control.shield.radius)
            records.append(dict(source=name, tick=row['step'], traces=len(control.tracker.tracks),
                                executed_v=row['v'], executed_w=row['w'], measured_v=measured[0],
                                measured_w=measured[1], executed_slack=scores[0],
                                stop_slack=scores[1], best_sampled_escape_slack=max(scores[2:]),
                                actual_swept_clearance=row['clearance']))
            # The trace records an actual prior command. Preserve it at each tick.
            policy.previous = v3.encode([row['v'], row['w']])
    frame = pd.DataFrame(records)
    frame.to_csv(ROOT/'continuations.csv', index=False)
    print(frame[frame.tick.isin([68,96,108,114,123,130,144,145])].to_string(index=False))


if __name__ == '__main__':
    main()
