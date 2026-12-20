"""Nonlinear bicycle stress screen for sweep controllers on fixed development origins.

Two linear-bound-attaining disturbances and eight seeded random disturbances per
plan, through two seconds. This is a diagnostic, not exhaustive verification.
"""
import argparse
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np
import pandas as pd

from horizon_pipeline.raw.store import sha256
from horizon_pipeline.scene.build import code_version
from scripts import t028_ego_tube as ex
from scripts.sweep_horizon_subsystems import settings


def run(out):
    _, models, _ = settings()
    protocol=Path('configs/object_coverage_candidate_v1.json')
    clips=json.loads(protocol.read_text())['development_clips']
    out.mkdir(parents=True,exist_ok=False)
    meta=dict(complete=False,code=code_version(),controllers={n:asdict(m) for n,m in models.items()},
              clip_ids=clips,origin_stride_ticks=10,horizon_s=2.,random_seed=51052,random_trials=8,
              attaining_trials=2,model='no-slip kinematic bicycle; ideal longitudinal speed',
              claim='Exploratory nonlinear stress screen, not a proof of disturbance coverage or hardware validation',
              source_hashes={str(p):sha256(p) for root in ('scripts','horizon_pipeline') for p in sorted(Path(root).rglob('*.py'))},
              inputs={str(protocol):sha256(protocol)})
    (out/'meta.json').write_text(json.dumps(meta,indent=2)+'\n')
    rows=[]
    for clip in clips:
        path=Path('data/reference')/clip/'offline/recorded/reference.parquet'
        meta['inputs'][str(path)]=sha256(path)
        ref=pd.read_parquet(path)
        for (tick,sample),plan in ref.groupby(['tick','sample']):
            if tick%10 or plan.tau_s.max()<2.-1e-9: continue
            plan=plan[plan.tau_s<=2.+1e-9]
            for name,model in models.items():
                tau,xy,yaw,v,wref=ex.plan_inputs(plan,model)
                bounds=model.tube(v,wref,keep_generators=True)
                worst,_=ex.worst_sequences(model,bounds,len(v))
                rng=np.random.default_rng(np.random.SeedSequence([51052,clips.index(clip),int(tick),int(sample)]))
                random=ex.random_sequences(model,len(v),8,rng)
                seq={k:np.concatenate([worst[k],random[k]]) for k in worst}
                e,theta=ex.simulate(tau,xy,yaw,model,seq)
                length=min(e.shape[1],len(bounds['e_bound']))
                for j in range(len(e)):
                    ee=np.abs(e[j,:length])-1.2*bounds['e_bound'][:length]
                    te=np.abs(theta[j,:length])-1.35*bounds['theta_bound'][:length]
                    rows.append(dict(clip_id=clip,tick=int(tick),sample=int(sample),controller=name,trial=j,
                        disturbance='attaining' if j<2 else 'random',lateral_excess_m=float(ee.max()),
                        heading_excess_rad=float(te.max()),lateral_peak_m=float(np.abs(e[j,:length]).max()),
                        heading_peak_rad=float(np.abs(theta[j,:length]).max()),speed_max=float(v.max())))
        print(f'controller stress screen {clip}',flush=True)
        pd.DataFrame(rows).to_parquet(out/'trials.parquet',index=False)
    frame=pd.DataFrame(rows)
    grouped=frame.groupby(['controller','clip_id','tick','sample'])[['lateral_excess_m','heading_excess_rad']].max().reset_index()
    summary=[]
    for name,g in grouped.groupby('controller'):
        summary.append(dict(controller=name,plans=len(g),lateral_failed=int((g.lateral_excess_m>1e-3).sum()),
            heading_failed=int((g.heading_excess_rad>1e-4).sum()),max_lateral_excess_m=g.lateral_excess_m.max(),
            max_heading_excess_rad=g.heading_excess_rad.max()))
    pd.DataFrame(summary).to_csv(out/'summary.csv',index=False)
    meta.update(complete=True,artifacts={p.name:sha256(p) for p in out.iterdir() if p.name!='meta.json'})
    (out/'meta.json').write_text(json.dumps(meta,indent=2)+'\n')
    print(pd.DataFrame(summary).to_string(index=False),flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    run(parser.parse_args().out)
