"""Open-loop seed diagnostics. No inferred counterfactual outcomes."""
import json
import pandas as pd
from study import ROOT,sim
from candidate import StudyPolicy

rows=[]
for file in sorted((ROOT/'runs/smoke').glob('*_hybrid_v4_IR/trace.jsonl')):
    frames=list(map(json.loads,file.read_text().splitlines()))
    for seed in sim.SEEDS:
        for mode in ['hybrid_v4','hybrid_v5','hybrid_tracking','hybrid_v6']:
            policy=StudyPolicy(mode,seed)
            decisions=[]
            for r in frames:
                v,w,d=policy.step(r['frame'],r['visible'])
                assert 0<=v<=.6 and abs(w)<=1.5
                decisions.append(d)
                # Restore the actual previous action from the recorded sensor stream.
                from candidate import v3
                policy.previous=v3.encode([r['v'],r['w']])
            rows.append(dict(seed=seed,digest=policy.digest,case=file.parent.name,mode=mode,
                ticks=len(frames),boost=sum(d.get('boost',0)>0 for d in decisions),
                yields=sum(d.get('yielded',False) for d in decisions),
                unresolved=sum(d['unresolved'] for d in decisions)))
df=pd.DataFrame(rows)
df.to_csv(ROOT/'compatibility.csv',index=False)
print(df.groupby(['seed','mode'])[['ticks','boost','yields','unresolved']].sum())
