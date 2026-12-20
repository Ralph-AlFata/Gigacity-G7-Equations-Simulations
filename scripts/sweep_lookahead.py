"""Lookahead-only tuning with fixed hardware/uncertainty and a nonlinear screen."""
import argparse
from dataclasses import asdict,replace
import json
from pathlib import Path
import numpy as np
import pandas as pd
from horizon_pipeline.directional import directional_hits
from horizon_pipeline.horizon.occupancy import OccupancyConfig,followers,predict_snapshot
from horizon_pipeline.horizon.tube import PurePursuit
from horizon_pipeline.raw.store import sha256
from horizon_pipeline.scene.build import code_version
from scripts import t028_ego_tube as ex
from scripts.compare_directional_horizons import horizon


def run(out):
    out.mkdir(parents=True,exist_ok=False)
    protocol=Path('configs/object_coverage_candidate_v1.json')
    clips=json.loads(protocol.read_text())['development_clips']
    base=ex.models()['PP k 1.0 s (Snider), Xu steering']
    models={f'k_{k:g}':replace(base,controller=PurePursuit(k,3.,25.)) for k in (.6,.8,1.,1.2,1.5,2.,2.4)}
    config=OccupancyConfig('state_turn',version='state-v1',eps_v=1.)
    meta=dict(complete=False,code=code_version(),models={n:asdict(m) for n,m in models.items()},
        occupancy=config.effective(),inputs={str(protocol):sha256(protocol)},
        source_hashes={str(p):sha256(p) for root in ('scripts','horizon_pipeline') for p in sorted(Path(root).rglob('*.py'))},
        claim='Development controller tuning; nonlinear screen on 95 two-second origins, 10 disturbances each; not exhaustive verification')
    (out/'meta.json').write_text(json.dumps(meta,indent=2)+'\n')
    rows=[];trials=[]
    for clip,sm,ego,by_tick,ref,empty in ex.t25.load_clips():
        if clip not in clips:continue
        for root in (Path('data/scene')/clip/'offline',Path('data/reference')/clip/'offline/recorded'):
            for p in root.iterdir():
                if p.is_file():meta['inputs'][str(p)]=sha256(p)
        fp=sm['footprint']
        for (tick,sample),plan in ref.groupby(['tick','sample']):
            objects=by_tick.get(tick,empty)
            objects=objects[~followers(objects,ego.loc[tick],fp)]
            pred=predict_snapshot(objects,config,6.4)
            cap=min(plan.tau_s.iloc[-1],6.4); grid=np.arange(0,cap+.025,.05)
            xy=np.c_[np.interp(grid,plan.tau_s,plan.x),np.interp(grid,plan.tau_s,plan.y)]
            yaw=np.interp(grid,plan.tau_s,np.unwrap(plan.yaw))
            for name,model in models.items():
                inp=ex.plan_inputs(plan,model)
                value=0.
                if inp is not None:
                    bounds=model.tube(inp[3],inp[4])
                    k=np.minimum(np.rint(grid/.05).astype(int),len(bounds['e_bound'])-1)
                    hits=directional_hits(pred,xy,yaw,grid,fp,1.2*bounds['e_bound'][k],1.35*bounds['theta_bound'][k],.2)
                    value=horizon(hits,grid,cap)
                rows.append(dict(clip_id=clip,tick=int(tick),sample=int(sample),controller=name,H_s=value))
                if tick%10==0 and cap>=2.:
                    pin=ex.plan_inputs(plan[plan.tau_s<=2.+1e-9],model)
                    tb=model.tube(pin[3],pin[4],keep_generators=True)
                    worst,_=ex.worst_sequences(model,tb,len(pin[3]))
                    rng=np.random.default_rng(np.random.SeedSequence([51052,clips.index(clip),int(tick),int(sample)]))
                    random=ex.random_sequences(model,len(pin[3]),8,rng)
                    seq={key:np.concatenate([worst[key],random[key]]) for key in worst}
                    e,theta=ex.simulate(*pin[:3],model,seq)
                    n=min(e.shape[1],len(tb['e_bound']))
                    trials.append(dict(clip_id=clip,tick=int(tick),sample=int(sample),controller=name,
                        lateral_excess_m=float((np.abs(e[:,:n])-1.2*tb['e_bound'][:n]).max()),
                        heading_excess_rad=float((np.abs(theta[:,:n])-1.35*tb['theta_bound'][:n]).max())))
        print(f'lookahead {clip}',flush=True)
    frame=pd.DataFrame(rows); screen=pd.DataFrame(trials)
    frame.to_parquet(out/'horizons.parquet',index=False);screen.to_parquet(out/'screen.parquet',index=False)
    summary=frame.groupby('controller').H_s.agg(['count','median','mean'])
    for name,g in screen.groupby('controller'):
        summary.loc[name,'screen_plans']=len(g)
        summary.loc[name,'lateral_failed']=int((g.lateral_excess_m>1e-3).sum())
        summary.loc[name,'heading_failed']=int((g.heading_excess_rad>1e-4).sum())
    summary.to_csv(out/'summary.csv')
    meta.update(complete=True,artifacts={p.name:sha256(p) for p in out.iterdir() if p.name!='meta.json'})
    (out/'meta.json').write_text(json.dumps(meta,indent=2)+'\n')
    print(summary.to_string(),flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--out',type=Path,required=True)
    run(parser.parse_args().out)
