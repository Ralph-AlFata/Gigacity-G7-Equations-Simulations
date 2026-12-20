"""Sampled nominal recorded-path contact audit against all supported labelled boxes.

Includes unobserved actors, followers and missing-velocity actors. This does not
certify contact-free intervals or provide counterfactual actor responses.
"""
import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd
from horizon_pipeline.raw.store import sha256


def contacts(ego, objects, fp):
    ue=np.array([np.cos(ego.yaw),np.sin(ego.yaw)])
    ne=np.array([-ue[1],ue[0]])
    ec=ego[['x','y']].to_numpy(float)+(fp['x_min']+fp['x_max'])/2*ue+(fp['y_min']+fp['y_max'])/2*ne
    a=(fp['x_max']-fp['x_min'])/2; b=(fp['y_max']-fp['y_min'])/2
    yaw=objects.yaw.to_numpy(float)
    uo=np.c_[np.cos(yaw),np.sin(yaw)]; no=np.c_[-uo[:,1],uo[:,0]]
    delta=objects[['x','y']].to_numpy()-ec
    clear=np.zeros(len(objects),bool)
    for axis in (np.broadcast_to(ue,uo.shape),np.broadcast_to(ne,uo.shape),uo,no):
        re=a*np.abs(axis@ue)+b*np.abs(axis@ne)
        ro=objects.length.to_numpy()/2*np.abs((axis*uo).sum(-1))+objects.width.to_numpy()/2*np.abs((axis*no).sum(-1))
        clear |= np.abs((delta*axis).sum(-1))>re+ro+1e-9
    return ~clear


def run(out,sweep):
    protocol=Path('configs/object_coverage_candidate_v1.json')
    clips=json.loads(protocol.read_text())['development_clips']
    out.mkdir(parents=True,exist_ok=False)
    meta=dict(complete=False,grid_s=.1,claim='Supported labelled sample contacts only; no continuous-time clearance claim',
        inputs={str(protocol):sha256(protocol)},source_sha256=sha256(Path(__file__)))
    (out/'meta.json').write_text(json.dumps(meta,indent=2)+'\n')
    ticks=[]; plans=[]
    for clip in clips:
        root=Path('data/scene')/clip/'offline'
        fp=json.loads((root/'meta.json').read_text())['ego']['footprint']
        ego=pd.read_parquet(root/'ego.parquet').set_index('tick')
        objects=pd.read_parquet(root/'objects.parquet')
        for file in root.iterdir():
            if file.is_file(): meta['inputs'][str(file)]=sha256(file)
        contact_ticks={}; unsupported={}
        for tick,objects_at in objects.groupby('tick'):
            valid=(np.isfinite(objects_at[['x','y','yaw','length','width']]).all(axis=1)
                   &(objects_at.gap_s==0)&(objects_at[['length','width']]>0).all(axis=1))
            unsupported[tick]=int((~valid).sum())
            selected=objects_at[valid]
            touching=selected[contacts(ego.loc[tick],selected,fp)]
            contact_ticks[tick]=touching.track_id.astype(str).tolist()
            for _,obj in touching.iterrows():
                ticks.append(dict(clip_id=clip,tick=int(tick),track_id=str(obj.track_id),class_group=obj.class_group,
                                  observed=bool(obj.in_scene) if pd.notna(obj.in_scene) else False))
        for tick in ego.index:
            future=list(range(int(tick),min(int(ego.index.max()),int(tick)+64)+1))
            hits=[t for t in future if contact_ticks.get(t)]
            first=(hits[0]-tick)/10 if hits else np.nan
            plans.append(dict(clip_id=clip,tick=int(tick),first_sampled_contact_s=first,
                              unsupported_box_samples=sum(unsupported.get(t,0) for t in future)))
    frame=pd.DataFrame(plans)
    frame.to_parquet(out/'plans.parquet',index=False)
    pd.DataFrame(ticks,columns=['clip_id','tick','track_id','class_group','observed']).to_csv(out/'contact_ticks.csv',index=False)
    horizons=pd.read_parquet(sweep/'horizons.parquet')
    meta['inputs'][str(sweep/'horizons.parquet')]=sha256(sweep/'horizons.parquet')
    joined=horizons.merge(frame,on=['clip_id','tick'],validate='many_to_one')
    joined['contact_at_or_before_H']=joined.first_sampled_contact_s<=joined.H_s+1e-9
    joined['future_contact_at_or_before_H']=joined.contact_at_or_before_H&(joined.first_sampled_contact_s>0)
    joined.to_parquet(out/'joined.parquet',index=False)
    summary=joined.groupby('variant').agg(plans=('H_s','size'),
        contact_at_or_before_H=('contact_at_or_before_H','sum'),
        future_contact_at_or_before_H=('future_contact_at_or_before_H','sum'),
        plans_with_unsupported_box_samples=('unsupported_box_samples',lambda x:int((x>0).sum())))
    summary.to_csv(out/'summary.csv')
    meta.update(complete=True,artifacts={p.name:sha256(p) for p in out.iterdir() if p.name!='meta.json'})
    (out/'meta.json').write_text(json.dumps(meta,indent=2)+'\n')
    print(summary.to_string())

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--sweep',type=Path,required=True)
    args=parser.parse_args();run(args.out,args.sweep)
