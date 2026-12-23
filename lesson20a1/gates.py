"""Apply registered gates to complete matched batches and retain per-group decisions."""
import json
from pathlib import Path

from analysis20 import record
from feasibility import ROOT, write
from study21 import MODES, PRIMARY, SECONDARY, GAZEBO_IDS, load, digest


def evaluate(mode, legacy_name):
    checks = []

    def add(name, passed, **details):
        checks.append(dict(check=name, passed=bool(passed), **details))

    def batch(name):
        folder = ROOT/'runs'/name
        if not (folder/'records.json').exists():
            add(f'{name} completed', False)
            return []
        rows = []
        receipts = load(folder/'records.json')
        if not receipts:
            raise ValueError(f'Empty batch {name}')
        for run, evidence in receipts.items():
            path = folder/run
            if any(digest(path/file) != sha for file, sha in evidence.items()):
                raise ValueError(f'Changed evidence {path}')
            stats, details = record(path)
            trace = [json.loads(line) for line in (path/'trace.jsonl').read_text().splitlines()]
            ep = load(path/'episode.json')
            follower = any(r['f_contact'] or any(p.startswith('follower/')
                           for p in r['geometric_contacts']) for r in trace)
            target = any(r['t_contact'] or any(p.startswith('target/')
                         for p in r['geometric_contacts']) for r in trace)
            stats.update(scenario=ep['scenario'], follower=follower, target=target,
                         reason=ep['reason'], deadline=max(r['controller_ms'] for r in trace),
                         limits=all(0<=r['v']<=.60 and abs(r['w'])<=1.5
                                    and abs(r['residual_v'])<=1 and abs(r['residual_w'])<=1 for r in trace))
            rows.append(stats)
        return rows

    def physical(rows, name):
        for row in rows:
            add(name, not (row['follower'] or row['target'] or row['boundary'])
                and row['deadline'] < 100 and row['limits'],
                seed=row['seed'], scenario=row['scenario'], follower_contact=row['follower'],
                target_contact=row['target'], boundary=bool(row['boundary']), deadline_ms=row['deadline'])

    legacy = ROOT/('legacy-' + '-'.join(map(str, [PRIMARY, *SECONDARY])) + '.csv')
    if legacy.exists():
        import pandas as pd
        series = pd.read_csv(legacy)
        rows = series[series['mode']==legacy_name]
        add('restart safety', len(rows)==8 and set(rows.seed)=={PRIMARY, *SECONDARY}
            and not rows.contact.any() and not rows.boundary.any() and rows.steps.min()==150
            and rows.controller_ms_max.max()<100,
            minimum_gap_m=float(rows.gap.min()), maximum_ms=float(rows.controller_ms_max.max()))
    else:
        add('restart results available', False)
    replay = [x for x in batch('replay') if x['mode']==mode]
    add('both collision replays reached horizon', len(replay)==2
        and all(x['reason']=='horizon' for x in replay))
    physical(replay, 'collision replay safety and deadline')
    physical([x for x in batch('smoke') if x['mode']==mode], 'smoke safety and deadline')
    effects = {}
    for name in ('ir','gazebo','seeds'):
        rows = batch(name)
        if not rows:
            continue
        for seed in (SECONDARY if name=='seeds' else [PRIMARY]):
            refs = {r['scenario']:r for r in rows if r['mode']=='hybrid_v4' and r['seed']==seed}
            arms = {r['scenario']:r for r in rows if r['mode']==mode and r['seed']==seed}
            if not refs or refs.keys()!=arms.keys():
                add(f'{name} paired complete', False, seed=seed)
                continue
            physical(arms.values(), f'{name} safety and deadline')
            keys = ('following_pct','mae_m','interventions','unresolved')
            delta = {k:sum(r[k]-refs[s][k] for s,r in arms.items())/len(arms) for k in keys}
            effects[name,seed] = delta
            add(f'{name} non-degradation', delta['following_pct']>=-2 and delta['mae_m']<=.02
                and delta['interventions']<=5 and delta['unresolved']<=2, seed=seed, **delta)
    if mode=='hybrid_adaptive_21':
        gz, ir = [effects.get((k,PRIMARY), {}) for k in ('gazebo','ir')]
        add('practical tracking improvement', gz and ir and
            ((gz['following_pct']>=3 and ir['following_pct']>0)
             or (gz['mae_m']<=-.025 and ir['mae_m']<0)))
    return dict(mode=mode, qualifies=all(check['passed'] for check in checks), checks=checks)


if __name__ == '__main__':
    decisions = [evaluate(mode, cls) for mode, cls in
                 zip(MODES[-2:], ('AdaptiveTracking','SelectiveSafety'), strict=True)]
    write(ROOT/'gate-results.json', decisions)
    for outcome in decisions:
        print(outcome['mode'], 'qualifies' if outcome['qualifies'] else 'retain V4',
              [c['check'] for c in outcome['checks'] if not c['passed']])
