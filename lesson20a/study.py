from pathlib import Path
import hashlib, json, sys, time
import episode
from backends import IR, Gazebo, LAYOUTS, sim
from contact_routes import install

ROOT = Path(__file__).resolve().parent
HISTORY = ROOT.parent/'lesson19f/runs/full'
def design(action):
    from candidate import StudyPolicy
    episode.Policy=StudyPolicy
    cfg=json.loads((ROOT/'config.json').read_text())
    seeds=[cfg['primary']]
    modes=cfg['modes']
    engines=[IR]
    cases=json.loads((ROOT/'development.json').read_text())['cases']
    if action=='challenge':
        cases=[s for s in json.loads((HISTORY/'plan.json').read_text())['scenarios'] if s['id']=='dynamic-4-F']
        return cases,['hybrid_v6','hybrid_tracking'],[Gazebo],seeds
    if action=='pilot':
        return [s for s in cases if s['id']=='dev-dynamic-2'],['hybrid_v4','hybrid_v6'],[Gazebo],seeds
    if action=='seeds':
        seeds=cfg['other']
        modes=modes[1:]
    if action=='gazebo':
        engines=[Gazebo]
    if action!='ir':
        ids=cfg['gazebo' if action=='gazebo' else 'smoke']
        cases=[s for s in cases if s['id'] in ids]
        assert len(cases)==len(ids)
    return cases,modes,engines,seeds


def complete(folder):
    record = folder/'episode.json'
    return record.exists() and json.loads(record.read_text())['reason'] != 'error'


def run(action, *, out=None, plan_only=False):
    out = ROOT/'runs'/action if out is None else out
    if not plan_only:
        install()
        out.mkdir(parents=True,exist_ok=True)
    if action == 'replay':
        cases = [s for s in json.loads((HISTORY/'plan.json').read_text())['scenarios'] if s['id']=='dynamic-4-F']
        modes = ['hybrid_v4','hybrid_v5']
        engines = [Gazebo]
        seeds = [51000101]
    else:
        cases,modes,engines,seeds = design(action)
    plan = dict(cases=cases,modes=modes,engines=[b.__name__ for b in engines],
                seeds={str(i):sim.checkpoint(i)[1] for i in seeds})
    manifest = out/'plan.json'
    if manifest.exists() and json.loads(manifest.read_text())!=plan:
        raise ValueError('Changed plan')
    if not manifest.exists() and not plan_only:
        manifest.write_text(json.dumps(plan,indent=2))
    versions={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
              for name in ['candidate.py','config.json','development.json','../lesson19f/episode.py',
                           '../lesson19f/geometry.py','../lesson19f/contact_routes.py',
                           '../lesson19e/backends.py','../lesson19d/follow_sim/nodes/controller.py']}
    lock=out/'versions.json'
    if lock.exists() and json.loads(lock.read_text())!=versions:
        raise ValueError('Controller or evaluator changed since registration')
    if not lock.exists() and not plan_only:
        lock.write_text(json.dumps(versions,indent=2))
    folders=[]
    if action == 'gazebo' and not plan_only:
        from gazebo_backend import Gazebo as DevelopmentGazebo
    for seed in seeds:
        episode.SEED=seed
        for s in cases:
            LAYOUTS[s['layout']['scenario']]=s['layout']['objects']
            for b in engines:
                for m in modes:
                    folder=out/f"{seed}_{s['id']}_{m}_{b.__name__}"
                    folders.append(folder)
                    record=folder/'episode.json'
                    if complete(folder):
                        continue
                    if plan_only:
                        print(folder.name, 'retry' if folder.exists() else 'pending')
                        continue
                    if folder.exists():
                        folder.rename(out/f'interrupted-{folder.name}-{time.time_ns()}')
                    folder.mkdir()
                    if action == 'gazebo':
                        # Lesson 19F uses class identity for its Gazebo timing and
                        # error diagnostics. Preserve those checks with this backend.
                        previous = episode.Gazebo
                        episode.Gazebo = DevelopmentGazebo
                        try:
                            episode.episode(folder,s,m,DevelopmentGazebo)
                        finally:
                            episode.Gazebo = previous
                    else:
                        episode.episode(folder,s,m,b)
                    if json.loads(record.read_text())['reason']=='error':
                        raise SystemExit('Backend error. Resume after correction.')
    if plan_only:
        return
    # Refuse to aggregate altered episodes on subsequent resumes.
    digest=out/'records.json'
    hashes={str(f.relative_to(out)):hashlib.sha256(f.read_bytes()).hexdigest()
            for folder in folders for f in (folder/'episode.json',folder/'trace.jsonl')}
    if digest.exists() and json.loads(digest.read_text())!=hashes:
        raise ValueError('Changed episode evidence')
    if not digest.exists():
        digest.write_text(json.dumps(hashes,indent=2))
    from analysis20 import summarize
    summarize(out,folders)

if __name__=='__main__':
    if sys.argv[1] == 'gazebo-plan':
        run('gazebo', plan_only=True)
    else:
        run(sys.argv[1])
