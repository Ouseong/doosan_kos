"""Reproducible synthetic comparison; no Isaac or real-world claims."""
import csv
import json
import time
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from geometric_pose import GeometricPose, predict_depths, NAMES
from model import record_from_vector
from position import PositionModel, ROOT
from sequential_position import SequentialPosition, OFFSETS

DEST = ROOT/'results/geometry'

def main():
    DEST.mkdir(parents=True, exist_ok=True)
    rng=np.random.default_rng(610)
    geometry=GeometricPose()
    pos=PositionModel(); seq=SequentialPosition()
    inputs=[]; truths=[]; predictions=[]; rows=[]
    for i in range(24):
        stress=i>=12; corner=i%2==1
        y=rng.choice([-1,1])*rng.uniform(125,144) if corner else rng.uniform(-60,60)
        p=np.r_[rng.uniform(-60,60),rng.uniform(-7,7,2),y,rng.uniform(-5,15),rng.uniform(-.25,.25)]
        frames=[]
        for j,dy in enumerate(OFFSETS):
            v=p.copy();v[3]+=dy
            depth=predict_depths(v,27,blur=rng.uniform(.5,3 if stress else 1.8))
            depth+=rng.normal(0,.3 if stress else .1,50)
            if stress:depth[rng.random(50)<.02]=0
            frames.append(dict(probe_id=j,delta_plate_yz_mm=[dy,0.],contact=record_from_vector(np.r_[np.clip(depth,0,12.5),27],'server_long_edge')))
        sequence=dict(motion_basis='fixture_known_plate_y',object_fixed=True,orientation_held_fixed=True,frames=frames)
        inputs.append(dict(case_id=i,sequence=sequence))
        truths.append(dict(case_id=i,parameters=dict(zip(NAMES,p.tolist())),noise_group='stress' if stress else 'nominal',region='corner' if corner else 'middle'))
        for n in [1,3,7]:
            start=time.monotonic()
            result=geometry.estimate({**sequence,'frames':frames[:n]})
            predictions.append(dict(case_id=i,probes=n,result=result))
            row=dict(case_id=i,group='stress' if stress else 'nominal',region='corner' if corner else 'middle',method='geometry',probes=n,seconds=time.monotonic()-start)
            accepted=result.get('parameter_accepted',{})
            for idx,key in enumerate(NAMES[:5]):
                cand=(result.get('candidate_angles_deg',{}) if idx<3 else result.get('candidate_position_mm',{})).get(key)
                row[key+'_accepted']=bool(accepted.get(key,False))
                row[key+'_error']=None if cand is None else abs(cand-p[idx])
            rows.append(row)
        for n in [1,3,7]:
            pp=pos.estimate(frames[0]['contact']) if n==1 else seq.estimate({**sequence,'frames':frames[:n]})
            ap={}  # Old angle model has a narrower near-edge domain; not a fair corner comparator.
            row=dict(case_id=i,group='stress' if stress else 'nominal',region='corner' if corner else 'middle',method='learned',probes=n,seconds=None)
            for idx,key in enumerate(NAMES[:5]):
                src=ap if idx<3 else pp
                cand=(src.get('candidate_angles_deg',{}) if idx<3 else src.get('candidate_position_mm',{})).get(key)
                row[key+'_accepted']=(src.get('angles_deg') or {}).get(key) is not None if idx<3 else (src.get('position_mm') or {}).get(key) is not None
                row[key+'_error']=None if cand is None else abs(cand-p[idx])
            rows.append(row)
        print('case',i+1,'/24 completed',flush=True)
    for name,data in [('inputs',inputs),('truth_evaluation_only',truths),('predictions',predictions)]:
        (DEST/(name+'.jsonl')).write_text(''.join(json.dumps(x,allow_nan=False)+'\n' for x in data))
    with (DEST/'cases.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n");w.writeheader();w.writerows(rows)
    summary=[]
    for group in ['nominal','stress']:
        for method in ['geometry','learned']:
            for n in [1,3,7]:
                selected=[r for r in rows if (r['group'],r['method'],r['probes'])==(group,method,n)]
                metrics=dict(group=group,method=method,probes=n,n=len(selected))
                for key in NAMES[:5]:
                    ok=[r[key+'_error'] for r in selected if r[key+'_accepted']]
                    allerr=[r[key+'_error'] for r in selected if r[key+'_error'] is not None]
                    metrics[key]=dict(accepted=len(ok),accepted_mae=float(np.mean(ok)) if ok else None,
                                      all_candidate_mae=float(np.mean(allerr)) if allerr else None)
                metrics['both_position_accepted']=sum(r['along_edge_y_accepted'] and r['inward_z_accepted'] for r in selected)
                summary.append(metrics)
    (DEST/'summary.json').write_text(json.dumps(dict(seed=610,cases=24,synthetic_only=True,isaac_validated=False,real_world_validated=False,
        note='Small engineering smoke comparison, 12 cases/group. Shared forward sensor family; no calibrated geometry uncertainty. Independent truth excluded from inference. Learned multi-probe predicts position only.',results=summary),indent=2))
    (DEST/'example_sequence.json').write_text(json.dumps(inputs[1]['sequence'],indent=2))
    (DEST/'example_contact.json').write_text(json.dumps(inputs[1]['sequence']['frames'][0]['contact'],indent=2))
    fig,axes=plt.subplots(1,2,figsize=(13,5))
    for ax,group in zip(axes,['nominal','stress']):
        for method,color in [('geometry','#078780'),('learned','#ce702b')]:
            ss=[m for m in summary if m['group']==group and m['method']==method]
            ax.plot([m['probes'] for m in ss],[100*m['both_position_accepted']/m['n'] for m in ss],'o-',label=method,color=color)
        ax.set(title=group+' (12 cases)',xlabel='Known-fixture probes',ylabel='Both position axes accepted (%)',xticks=[1,3,7],ylim=(-3,103));ax.legend();ax.grid(alpha=.2)
    fig.suptitle('Known ingot localization: geometry vs learned baseline\nSynthetic smoke test, acceptance is NOT accuracy; different rejection rules')
    fig.tight_layout();fig.savefig(DEST/'comparison.png',dpi=150);plt.close(fig)
    # One observed contact cloud, not a completed or ground-truth object mesh.
    r=predictions[3]['result'];points=np.array(r.get('contact_points_G_mm',[]))
    fig=plt.figure(figsize=(8,6));ax=fig.add_subplot(111,projection='3d')
    if len(points):ax.scatter(*points.T,c=points[:,0],cmap='coolwarm',s=35)
    ax.set(xlabel='G x (mm)',ylabel='G y (mm)',zlabel='G z (mm)',title='Measured pin tips, first grasp\nApproximate contacts; unseen surface not reconstructed')
    fig.tight_layout();fig.savefig(DEST/'contact_points.png',dpi=150);plt.close(fig)
    render_fit(predictions)
    print('Saved',DEST,flush=True)

def render_fit(predictions):
    from itertools import product
    valid=[r for r in predictions if r['probes']==7 and r['result'].get('T_G_plate_center_mm') is not None]
    if not valid:
        return
    sample=valid[0];r=sample['result'];T=np.array(r['T_G_plate_center_mm'])
    vertices=np.array(list(product([-5,5],[-148.5,148.5],[-52.5,52.5])))
    pts=vertices@T[:3,:3].T+T[:3,3]
    measured=np.array(r['contact_points_G_mm'])
    fig=plt.figure(figsize=(10,7));ax=fig.add_subplot(111,projection='3d')
    for i in range(8):
        for j in range(i+1,8):
            if np.count_nonzero(vertices[i]!=vertices[j])==1:
                ax.plot(*pts[[i,j]].T,color='#008b87',alpha=.7,lw=1.5)
    ax.scatter(*measured.T,color='#dd681b',s=24,label='First-grasp measured pin tips')
    ax.scatter([0],[0],[0],color='black',s=30,label='First gripper origin')
    ax.plot([],[],[],color='#008b87',label='Known 297 x 105 x 10 mm box fit')
    ax.set(xlabel='G x (mm)',ylabel='G y (mm)',zlabel='G z (mm)',
           title=f"Known-shape pose fit | 7 fixed-fixture probes | case {sample['case_id']}\nBox dimensions are supplied; unseen surface is NOT reconstructed")
    ax.set_box_aspect(np.maximum(np.ptp(pts,axis=0),20));ax.legend(loc='upper left',fontsize=8)
    fig.tight_layout();fig.savefig(DEST/'known_shape_fit.png',dpi=150);plt.close(fig)

if __name__=='__main__':main()
