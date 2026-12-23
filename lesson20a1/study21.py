"""Fixed resumable batch plans. Completed contacts are valid results."""
import hashlib
import json
from pathlib import Path
import sys
from time import time_ns

from analysis20 import summarize
from backends import IR, LAYOUTS
from checkpoint21 import checkpoint
from contact_routes import install
import episode
from feasibility import ROOT, OUT, write
from gazebo_backend import Gazebo
from refinement import RefinementPolicy

MODES = ['hybrid_v4', 'hybrid_v5', 'hybrid_tracking', 'hybrid_v6',
         'hybrid_adaptive_21', 'hybrid_selective_21']
PRIMARY = 51000101
SECONDARY = [51000102, 51000103, 42]
GAZEBO_IDS = ['fresh-dynamic-1', 'fresh-varied-1', 'fresh-occlusion-1']


def load(path):
    return json.loads(path.read_text())


def design(batch):
    project = ROOT.parent
    if batch == 'replay':
        prod = load(project/'lesson19f/runs/full/plan.json')['scenarios']
        prior = load(project/'lesson20a/development.json')['cases']
        cases = [next(c for c in source if c['id'] == key) for source, key in
                 [(prod, 'dynamic-4-F'), (prior, 'dev-dynamic-0')]]
        return cases, Gazebo, [PRIMARY], MODES
    cases = load(ROOT/'development.json')['cases']
    if batch == 'smoke':
        cases = [c for c in cases if c['id'] in ('fresh-empty-1', 'fresh-dynamic-1')]
        outcomes = load(OUT/'smoke.json')
        if any(not all(r['accepted'] for r in outcomes[c['id']]) for c in cases):
            raise ValueError('A smoke route failed physical feasibility. See feasibility/smoke.json.')
        return cases, IR, [PRIMARY], MODES
    outcomes = load(OUT/'full.json')
    admitted = [c for c in cases if len(outcomes[c['id']]) == 2
                and all(r['accepted'] for r in outcomes[c['id']])]
    if batch == 'gazebo':
        return [c for c in admitted if c['id'] in GAZEBO_IDS], Gazebo, [PRIMARY], MODES
    if batch == 'seeds':
        return [c for c in admitted if c['id'] in
                ('fresh-empty-1', 'fresh-dynamic-1', 'fresh-occlusion-1')], IR, SECONDARY, MODES
    if batch == 'ir':
        return admitted, IR, [PRIMARY], MODES
    raise ValueError(batch)


def frozen(path, value):
    if path.exists():
        if load(path) != value:
            raise ValueError(f'Changed registration or evidence: {path}')
    else:
        write(path, value)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(batch, plan_only=False):
    cases, backend, seeds, modes = design(batch)
    if not cases:
        raise ValueError('No physically admitted routes for this batch')
    out = ROOT/'runs'/batch
    gate_files = [] if batch == 'replay' else [OUT/('smoke.json' if batch == 'smoke' else 'full.json')]
    files = [ROOT/name for name in ('study21.py', 'refinement.py', 'feasibility.py',
                                   'development.json', 'checkpoint21.py', 'PROTOCOL.md', 'lesson20a.sha256')] + gate_files
    plan = dict(cases=cases, backend=backend.__name__, modes=modes,
                seeds={str(seed):checkpoint(seed)[1] for seed in seeds})
    if not plan_only:
        out.mkdir(parents=True, exist_ok=True)
        frozen(out/'plan.json', plan)
        frozen(out/'versions.json', {str(f.relative_to(ROOT)):digest(f) for f in files})
        install()
        episode.Policy = RefinementPolicy
        episode.Gazebo = Gazebo
    folders = []
    for seed in seeds:
        episode.SEED = seed
        for case in cases:
            layout = case['layout']
            LAYOUTS[layout['scenario']] = layout['objects']
            for mode in modes:
                folder = out/f"{seed}_{case['id']}_{mode}_{backend.__name__}"
                folders.append(folder)
                record = folder/'episode.json'
                receipt = folder/'receipt.json'
                if record.exists() and load(record)['reason'] != 'error':
                    evidence = {name:digest(folder/name) for name in ('episode.json','trace.jsonl')}
                    if not plan_only:
                        frozen(receipt, evidence)
                    continue
                if plan_only:
                    print(folder.name, 'retry' if folder.exists() else 'pending')
                    continue
                if folder.exists():
                    folder.rename(out/f'interrupted-{folder.name}-{time_ns()}')
                folder.mkdir()
                episode.episode(folder, case, mode, backend)
                if load(record)['reason'] == 'error':
                    raise SystemExit('Backend error. Resume to preserve and retry the failed attempt.')
                frozen(receipt, {name:digest(folder/name) for name in ('episode.json','trace.jsonl')})
    if not plan_only:
        frozen(out/'records.json', {str(f.relative_to(out)):load(f/'receipt.json') for f in folders})
        summarize(out, folders)


if __name__ == '__main__':
    args = sys.argv[1:]
    run(args[-1], plan_only=args[0] == 'plan')
