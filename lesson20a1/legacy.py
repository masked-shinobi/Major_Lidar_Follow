"""Archived stop and restart regressions with the unchanged evaluator inputs."""
from contextlib import closing
from pathlib import Path
import sys
from time import perf_counter

import pandas as pd

from candidate import SafetyV6, Tracking
from refinement import AdaptiveTracking, SelectiveSafety
from backends import sim
from checkpoint21 import checkpoint as frozen_checkpoint
from geometry import clearance
from src.environments import robust_occlusion_eval as c


def replay(path, scene, controller, predict, seed):
    def sample(info):
        objects = [dict(o, xy=[info[f'obs{i}_x'], info[f'obs{i}_y']])
                   for i, o in enumerate(scene['objects'])]
        return dict(f=info['follower_state'].copy(), t=info['target_state'].copy(),
                    objects=objects)

    with closing(c.sim.ScheduledV3(path, scene)) as child:
        task = c.prev.prior._V4Task(child, c.h.COMMON)
        env = c.d.old.VisibilityEnv(task, scene, predict, 'search')
        env.tick = 0
        env.control = (controller(predict, 'search') if controller in (Tracking, c.b.safety.Guarded)
                       else controller(predict))
        raw, info = task.reset(seed=scene['seed'])
        env._sense(raw, info)
        previous = sample(info)
        gap, wall, maximum = float('inf'), float('inf'), 0.
        command = env.control.command

        def timed_command():
            nonlocal maximum
            start = perf_counter()
            output = command()
            maximum = max(maximum, (perf_counter() - start) * 1000)
            return output

        env.control.command = timed_command
        for tick in range(1, 151):
            info, _, done = env.step()
            current = sample(info)
            gaps = clearance(previous, current)
            gap = min(gap, *gaps.values())
            wall = min(wall, gaps['follower/boundary'], gaps['target/boundary'])
            previous = current
            if done or gap <= 0:
                break
        return dict(seed=seed, scenario=scene['scenario'], mode=controller.__name__, steps=tick,
                    gap=gap, contact=bool(info['collision'] or info['target_collision'] or gap <= 0),
                    boundary=wall <= 0, controller_ms_max=maximum, reason=info['termination_reason'])


def main(seeds):
    trials = [(c.ARCHIVE, c.previous(c.FAIL)), (c.d.ARCHIVE, c.d.failed_scene())]
    records = []
    for seed in seeds:
        checkpoint, digest = frozen_checkpoint(seed)
        model = sim.load_model(checkpoint, seed, digest)

        def predict(frame):
            assert model.observation_space.contains(frame)
            action = model.predict(frame, deterministic=True)[0]
            assert model.action_space.contains(action)
            return action

        for root, scene in trials:
            path = root / scene['file']
            assert c.h.digest(path) == scene['sha256']
            for cls in (c.b.safety.Guarded, c.v5.Reserve, Tracking, SafetyV6,
                        AdaptiveTracking, SelectiveSafety):
                row = replay(path, scene, cls, predict, seed)
                print(row, flush=True)
                records.append(row)
    pd.DataFrame(records).to_csv(Path(__file__).with_name(
        'legacy-' + '-'.join(map(str, seeds)) + '.csv'), index=False)


if __name__ == '__main__':
    main([int(seed) for seed in sys.argv[1:]] or [51000101])
