"""Controller-independent route registration and physical checks."""
from copy import deepcopy
import json
from pathlib import Path
import random
import sys
from time import time_ns

import numpy as np

from backends import scenarios, LAYOUTS
from contact_routes import install
from episode import dump
from gazebo_backend import Gazebo
from geometry import clearance
from register import target_gap
from apps.interactive_robot_sim.worlds import validate

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'feasibility'
PREVIOUS = ROOT.parent / 'lesson20a'


def write(path, data):
    temp = path.with_suffix('.tmp')
    temp.write_text(dump(data) + '\n')
    temp.replace(path)


def generate():
    rng = random.Random(20010137)
    accepted, rejected = [], []
    for template in scenarios():
        if not template['id'].endswith('-1'):
            continue
        for attempt in range(100):
            case = deepcopy(template)
            case['id'] = 'fresh-' + template['id']
            layout = case['layout']
            layout['scenario'] = 'Lesson 20A.1 ' + case['id']
            for disk in layout['objects']:
                disk['xy'][0] += rng.uniform(-.22, .22)
                disk['xy'][1] += rng.uniform(-.85, .85)
            scale, turn = rng.uniform(.94, 1.14), rng.uniform(.8, 1.2)
            case['commands'] = [[v * scale, w * turn] for v, w in case['commands']]
            LAYOUTS[layout['scenario']] = layout['objects']
            try:
                validate(layout)
                gap = target_gap(case)
                if gap > .15:
                    case['target_reference_clearance_m'] = gap
                    accepted.append(case)
                    break
                reason = f'nominal target clearance {gap:.6f} <= 0.15 m'
            except ValueError as exc:
                reason = str(exc)
            rejected.append(dict(case=case, attempt=attempt, reason=reason))
        else:
            raise RuntimeError(template['id'])
    return dict(seed=20010137, cases=accepted, rejected=rejected)


def physical(case, run):
    folder = OUT / f"{case['id']}-{run}"
    record = folder / 'result.json'
    if record.exists() and json.loads(record.read_text())['reason'] != 'error':
        return json.loads(record.read_text())
    if folder.exists():
        folder.rename(OUT / f'interrupted-{folder.name}-{time_ns()}')
    folder.mkdir(parents=True)
    probe = deepcopy(case)
    probe['layout']['follower'] = [1.0, 1.0, 0.0]
    backend = Gazebo(folder, probe)
    install()
    result = dict(case=case['id'], reason='horizon', steps=0)
    try:
        f, t, _, diagnostics = backend.start()
        with (folder / 'trace.jsonl').open('w') as trace:
            for tick, command in enumerate(case['commands'], 1):
                prior = dict(f=f.copy(), t=t.copy(), objects=deepcopy(backend.objects))
                f, t, _, current = backend.advance(None, 0., 0., command)
                gaps = clearance(prior, dict(f=f, t=t, objects=backend.objects))
                if (not np.isfinite([*f, *t, *gaps.values(), current['scan_time']]).all()
                        or abs(current['scan_time'] - diagnostics['scan_time'] - .1) > .011):
                    raise RuntimeError('Non-finite or discontinuous physical sample')
                target_gap = min(g for key, g in gaps.items() if key.startswith('target/'))
                observer_gap = min(g for key, g in gaps.items() if key.startswith('follower/'))
                print(dump(dict(step=tick, prior=prior, f=f, t=t, command=command,
                                gaps=gaps, **current)), file=trace, flush=True)
                result.update(steps=tick, target_gap=min(target_gap, result.get('target_gap', 10.)),
                              observer_gap=min(observer_gap, result.get('observer_gap', 10.)))
                if current['t_contact'] or target_gap <= 0 or current['f_contact'] or observer_gap <= 0:
                    result.update(reason='contact_or_boundary', contacts=current['contacts'], gaps=gaps)
                    break
                diagnostics = current
    except Exception as exc:
        result.update(reason='error', error=repr(exc))
    finally:
        backend.close()
        result['accepted'] = (result['reason'] == 'horizon' and result['steps'] == 150
                              and result['target_gap'] > .10 and result['observer_gap'] > .10)
        if result['reason'] == 'horizon' and not result['accepted']:
            result['reason'] = 'insufficient physical clearance'
        write(record, result)
    print(result, flush=True)
    if result['reason'] == 'error':
        raise RuntimeError(result['error'])
    return result


def main(action):
    manifest = ROOT / 'development.json'
    if action == 'generate':
        design = generate()
        if manifest.exists():
            assert json.loads(manifest.read_text()) == design
        else:
            write(manifest, design)
        print(len(design['cases']), 'nominal cases;', len(design['rejected']), 'rejected')
    elif action == 'historical':
        case = next(c for c in json.loads((PREVIOUS / 'development.json').read_text())['cases']
                    if c['id'] == 'dev-occlusion-2')
        physical(case, 1)
    elif action in ('smoke', 'full'):
        cases = json.loads(manifest.read_text())['cases']
        if action == 'smoke':
            cases = [c for c in cases if c['id'] in ('fresh-empty-1', 'fresh-dynamic-1')]
        outcomes = {c['id']: [physical(c, repeat) for repeat in (1, 2)] for c in cases}
        write(OUT / f'{action}.json', outcomes)
    else:
        raise ValueError(action)


if __name__ == '__main__':
    main(sys.argv[1])
