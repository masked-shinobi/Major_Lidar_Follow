"""All frozen seeds on archived sensor inputs, without inferring outcomes."""
import json
from pathlib import Path

import pandas as pd

from checkpoint21 import sim
from refinement import RefinementPolicy, v3
from study21 import MODES

ROOT = Path(__file__).resolve().parent


def main():
    results = []
    for folder in sorted((ROOT.parent/'lesson20a/runs/smoke').glob('*_hybrid_v4_IR')):
        rows = list(map(json.loads, (folder/'trace.jsonl').read_text().splitlines()))
        for seed in sim.SEEDS:
            for mode in MODES:
                policy = RefinementPolicy(mode, seed)
                assert policy.model.observation_space.shape == (50,)
                assert policy.control.shield.linear == .10 and policy.control.shield.angular == .30
                counts = dict(adaptive=0, predictive=0)
                for row in rows:
                    v, w, data = policy.step(row['frame'], row['visible'])
                    assert 0 <= v <= .60 and abs(w) <= 1.5
                    assert abs(data['residual_v']) <= 1 and abs(data['residual_w']) <= 1
                    counts['adaptive'] += data.get('adaptive', False)
                    counts['predictive'] += data.get('predictive_override', False)
                    policy.previous = v3.encode([row['v'], row['w']])
                results.append(dict(seed=seed, mode=mode, source=folder.name, ticks=len(rows),
                                    sha256=policy.digest, **counts))
    df = pd.DataFrame(results)
    df.to_csv(ROOT/'compatibility.csv', index=False)
    print(df.groupby(['seed','mode'])[['ticks','adaptive','predictive']].sum())


if __name__ == '__main__':
    main()
