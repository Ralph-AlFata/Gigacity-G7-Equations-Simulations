"""Paired development sweep: horizon utility, bottlenecks, and two-second coverage.

Every variant runs on the same five development clips and recorded plans. No
variant is promoted automatically. Diagnostic removals are not operating models.
"""
import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path

import numpy as np
import pandas as pd

from horizon_pipeline.directional import directional_hits
from horizon_pipeline.horizon.occupancy import OccupancyConfig, followers, predict_snapshot
from horizon_pipeline.horizon.tube import Disturbances, Steering, TubeModel
from horizon_pipeline.raw.store import sha256
from horizon_pipeline.scene.build import code_version
from horizon_pipeline.validation.coverage import body_excess, truth_at, window_outcomes
from scripts import t028_ego_tube as ex
from scripts.compare_directional_horizons import horizon


def settings():
    base = OccupancyConfig('state_turn', version='state-v1', eps_v=1.)
    configs = dict(candidate=base, velocity_half=replace(base, eps_v=.5),
                   position_half=replace(base, eps_p=.15), heading_half=replace(base, eps_psi=.025),
                   state_half=replace(base, eps_p=.15, eps_v=.5, eps_psi=.025),
                   lane=OccupancyConfig('foreseeable', eps_v=1.),
                   acceleration_ball=OccupancyConfig('acceleration_ball', version='cartesian-v1',
                                                    eps_v=1., acceleration_mps2=5.))
    base_model = ex.models()['PP k 1.0 s (Snider), Xu steering']
    d = base_model.disturbances
    controllers = dict(base=base_model,
        localization_half=replace(base_model, disturbances=replace(d, n_e=d.n_e/2, n_theta=d.n_theta/2)),
        actuation_half=replace(base_model, disturbances=replace(d, w_a=d.w_a/2)),
        steering_fast=replace(base_model, steering=Steering(.1, .1)),
        smooth_noise=replace(base_model, disturbances=replace(d, noise_time_constant_s=1.)),
        short_lookahead=ex.models()['PP k 0.46 s (Snider), Xu steering'],
        long_lookahead=ex.models()['PP MIT Talos (2.24 v, 3-12 m), Talos lag'])
    controllers['ego_combined'] = replace(controllers['localization_half'], steering=Steering(.1,.1),
                                         disturbances=replace(controllers['localization_half'].disturbances, w_a=d.w_a/2))
    variants = {'baseline': dict(category='reference')}
    for name in controllers:
        if name != 'base':
            variants[name] = dict(controller=name, category='hardware_or_controller_assumption')
    for name in configs:
        if name != 'candidate':
            variants[name] = dict(occupancy=name, category='object_assumption')
    variants.update(longitudinal_half=dict(longitudinal=.1, category='tracking_assumption'),
        margins_one=dict(margin_e=1., margin_theta=1., category='diagnostic_unvalidated_linearization'),
        perfect_ego=dict(perfect=True, longitudinal=0., category='diagnostic'),
        include_followers=dict(follower=False, category='accounting_sensitivity'),
        missing_static=dict(missing_static=True, category='unvalidated_missing_velocity_policy'),
        remove_vehicles=dict(remove='vehicle', category='diagnostic'),
        remove_vru=dict(remove='vru', category='diagnostic'),
        remove_static=dict(remove='static', category='diagnostic'),
        combined=dict(controller='ego_combined', occupancy='state_half', longitudinal=.1,
                      category='joint_unvalidated_assumptions'))
    defaults = dict(controller='base', occupancy='candidate', longitudinal=.2, margin_e=1.2,
                    margin_theta=1.35, follower=True, perfect=False, missing_static=False, remove=None)
    return configs, controllers, {n: defaults | v for n,v in variants.items()}


def run(out):
    configs, controllers, variants = settings()
    protocol_path=Path('configs/object_coverage_candidate_v1.json')
    protocol=json.loads(protocol_path.read_text())
    out.mkdir(parents=True,exist_ok=False)
    metadata=dict(complete=False, code=code_version(), variants=variants,
        occupancy={n:c.effective() for n,c in configs.items()}, controllers={n:asdict(c) for n,c in controllers.items()},
        grid_s=.05, coverage_grid_s=.1, cohort=protocol['development_clips'],
        claim='Exploratory development sweep, sampled geometry; no safety certification or held-out evaluation.',
        inputs={str(protocol_path):sha256(protocol_path)},
        source_hashes={str(p):sha256(p) for root in ('scripts','horizon_pipeline') for p in sorted(Path(root).rglob('*.py'))})
    for clip in protocol['development_clips']:
        for root in (Path('data/scene')/clip/'offline', Path('data/reference')/clip/'offline/recorded'):
            for p in root.iterdir():
                if p.is_file(): metadata['inputs'][str(p)]=sha256(p)
    (out/'meta.json').write_text(json.dumps(metadata,indent=2)+'\n')
    records=[]
    tau_cov=np.arange(21)/10
    for clip in protocol['development_clips']:
        root=Path('data/scene')/clip/'offline'
        fp=json.loads((root/'meta.json').read_text())['ego']['footprint']
        ego=pd.read_parquet(root/'ego.parquet').set_index('tick')
        objects=pd.read_parquet(root/'objects.parquet')
        truth=objects.set_index(['track_id','tick'])
        last=objects.groupby('track_id').tick.max()
        refs=pd.read_parquet(Path('data/reference')/clip/'offline/recorded/reference.parquet')
        ref_groups=dict(tuple(refs.groupby('tick')))
        grouped=dict(tuple(objects.groupby('tick')))
        coverage=[]
        clip_rows=[]
        for tick in ego.index:
            raw=grouped.get(tick,objects.iloc[:0])
            seen=raw[raw.in_scene.fillna(False)].copy()
            missing=~np.isfinite(seen[['vx','vy']].to_numpy()).all(axis=1)
            eligible=seen[~missing].copy()
            follow=followers(eligible,ego.loc[tick],fp)
            predictions={n:predict_snapshot(eligible,c,6.4) for n,c in configs.items()}
            geometry,reason,_=truth_at(truth,eligible,tau_cov,last,int(ego.index.max()))
            for name,pred in predictions.items():
                measured=body_excess(pred,tau_cov,geometry[...,:2],geometry[...,2],geometry[...,3],geometry[...,4])
                complete,failed,outcome=window_outcomes(reason=='supported',measured['excess_m'],tau_cov,2.,1e-6)
                coverage.append(pd.DataFrame(dict(clip_id=clip,track_id=eligible.track_id.to_numpy(),
                    tick=tick,model=name,class_group=eligible.class_group.to_numpy(),complete=complete,
                    failed=failed,unknown=outcome=='unknown',area_m2=measured['area_m2'][:,-1],
                    max_excess_m=np.where(reason=='supported',measured['excess_m'],0).max(axis=1))))
            if tick not in ref_groups: continue
            for sample,plan in ref_groups[tick].groupby('sample'):
                cap=min(float(plan.tau_s.iloc[-1]),6.4)
                grid=np.arange(0,cap+.025,.05)
                xy=np.c_[np.interp(grid,plan.tau_s,plan.x),np.interp(grid,plan.tau_s,plan.y)]
                yaw=np.interp(grid,plan.tau_s,np.unwrap(plan.yaw))
                tubes={}
                for n,model in controllers.items():
                    inp=ex.plan_inputs(plan,model)
                    tubes[n]=None if inp is None else model.tube(inp[3],inp[4])
                if missing.any():
                    static=seen.copy()
                    static.loc[missing,['vx','vy']]=0.
                    predictions['missing_static']=predict_snapshot(static,configs['candidate'],6.4)
                for name,v in variants.items():
                    pred=predictions[v['occupancy']]
                    selected=eligible
                    following=follow
                    if v['missing_static'] and missing.any():
                        pred=predictions['missing_static']; selected=static
                        following=followers(selected,ego.loc[tick],fp)
                    keep=~following if v['follower'] else np.ones(len(selected),bool)
                    if v['remove']: keep &= selected.class_group.to_numpy()!=v['remove']
                    tube=tubes[v['controller']]
                    row=dict(clip_id=clip,tick=int(tick),sample=int(sample),variant=name,
                        n_observed=len(seen),n_missing_velocity=int(missing.sum()),n_followers=int(following.sum()),
                        n_used=int(keep.sum()),category=v['category'],limiting_class=None,limiting_track=None,
                        limiting_rel_x=None,limiting_rel_y=None,limiting_speed=None)
                    if tube is None:
                        row.update(H_s=0.,capped=True,status='zero_duration')
                    else:
                        k=np.minimum(np.rint(grid/.05).astype(int),len(tube['e_bound'])-1)
                        lat=tube['e_bound'][k]*v['margin_e']
                        heading=tube['theta_bound'][k]*v['margin_theta']
                        if v['perfect']: lat=np.zeros(len(grid)); heading=np.zeros(len(grid))
                        hit=directional_hits(pred,xy,yaw,grid,fp,lat,heading,v['longitudinal'])
                        hit[~keep]=False
                        cols=np.flatnonzero(hit.any(axis=0))
                        row.update(H_s=horizon(hit,grid,cap),capped=not len(cols),status='sampled')
                        if len(cols):
                            idx=int(np.flatnonzero(hit[:,cols[0]])[0]); obj=selected.iloc[idx]
                            row.update(limiting_class=obj.class_group,limiting_track=str(obj.track_id),
                                       limiting_rel_x=float(obj.rel_x),limiting_rel_y=float(obj.rel_y),
                                       limiting_speed=float(np.hypot(obj.vx,obj.vy)))
                    clip_rows.append(row)
            if int(tick)%50==0: print(f'{clip} tick {tick}',flush=True)
        records.extend(clip_rows)
        pd.DataFrame(clip_rows).to_parquet(out/f'{clip}.horizons.parquet',index=False)
        pd.concat(coverage,ignore_index=True).to_parquet(out/f'{clip}.coverage.parquet',index=False)
        print(f'completed {clip}',flush=True)
    frame=pd.DataFrame(records)
    frame.to_parquet(out/'horizons.parquet',index=False)
    base=frame[frame.variant=='baseline'].set_index(['clip_id','tick','sample']).H_s
    rows=[]
    for name,g in frame.groupby('variant'):
        gain=g.set_index(['clip_id','tick','sample']).H_s-base
        rows.append(dict(variant=name,category=variants[name]['category'],plans=len(g),median_s=g.H_s.median(),
                         mean_s=g.H_s.mean(),p10_s=g.H_s.quantile(.1),zero_fraction=(g.H_s==0).mean(),
                         at_least_2s=(g.H_s>=2).mean(),improved=int((gain>1e-8).sum()),
                         worsened=int((gain< -1e-8).sum()),mean_gain_s=gain.mean()))
    summary=pd.DataFrame(rows).sort_values(['median_s','mean_s'],ascending=False)
    summary.to_csv(out/'summary.csv',index=False)
    coverage=pd.concat([pd.read_parquet(out/f'{c}.coverage.parquet') for c in protocol['development_clips']])
    coverage_rows=[]
    for (name,cls),g in coverage.groupby(['model','class_group']):
        complete=g[g.complete]
        coverage_rows.append(dict(model=name,class_group=cls,origins=len(g),complete_windows=len(complete),
            complete_failures=int(complete.failed.sum()),complete_failure_rate=float(complete.failed.mean()) if len(complete) else None,
            known_failures=int(g.failed.sum()),unknown_windows=int(g.unknown.sum()),median_area_m2=g.area_m2.median()))
    pd.DataFrame(coverage_rows).to_csv(out/'coverage_summary.csv',index=False)
    frame.groupby(['variant','clip_id']).H_s.agg(['count','median','mean']).to_csv(out/'per_clip.csv')
    frame[frame.variant=='baseline'].groupby('limiting_class').size().to_csv(out/'bottlenecks.csv')
    metadata.update(complete=True,artifacts={p.name:sha256(p) for p in out.iterdir() if p.name!='meta.json'})
    (out/'meta.json').write_text(json.dumps(metadata,indent=2)+'\n')
    print(summary.to_string(index=False),flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    run(p.parse_args().out)
