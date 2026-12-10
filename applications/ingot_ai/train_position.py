"""Train/evaluate grasp location from pin depths only; synthetic known rigid ingot."""
import json
import hashlib
from pathlib import Path
import numpy as np
from sklearn.ensemble import ExtraTreesRegressor
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from sensor import observe, rotation
from model import record_from_vector
from position import PositionModel, ROOT

def generate_position(n,seed,stress=False):
    rng=np.random.default_rng(seed)
    angles=rng.uniform([-75,-10,-10],[75,10,10],(n,3))
    # Entire long edge, with gripper origin close to that edge; uniform prior.
    yz=rng.uniform([-148.5,-8],[148.5,20],(n,2))
    R=rotation(angles);q=np.c_[np.zeros(n),yz]
    t=-np.einsum('nij,nj->ni',R,q)+R[:,:,0]*rng.uniform(-.4,.4,n)[:,None]
    gap=rng.uniform(24,30,n)
    d=observe(angles,t[:,1:],gap,x_offset=t[:,0],profile='server_long_edge',blur=rng.uniform(.5,3 if stress else 1.8,n))
    d+=rng.normal(0,.3 if stress else .1,d.shape)
    if stress:d=np.where(rng.random(d.shape)<.02,0,d)
    return np.c_[np.clip(d,0,12.5),gap+rng.normal(0,.15 if stress else .05,n)],yz,angles

def export(forest,path,scale):
    out={k:[] for k in ['left','right','feature','threshold','value']};roots=[];offset=0
    for e in forest.estimators_:
        t=e.tree_;roots.append(offset)
        for k,a in [('left',t.children_left),('right',t.children_right)]:out[k].extend(np.where(a>=0,a+offset,a))
        out['feature'].extend(t.feature);out['threshold'].extend(t.threshold);out['value'].extend(t.value[:,:,0]);offset+=t.node_count
    arrays={k:np.asarray(v,dtype=np.int32 if k in ['left','right','feature'] else float) for k,v in out.items()}
    np.savez_compressed(path,**arrays,roots=np.array(roots),max_depth=np.array(forest.max_depth),conformal_scale=scale,std_floor=[2.,.5],accept_halfwidth_mm=[20.,5.],metadata=np.array(json.dumps(dict(version='ingot-server-long-edge-position-v1',profile='server_long_edge',target='projected gripper origin in plate near-edge coordinates',training_position_range_mm=[[-148.5,148.5],[-8,20]],angle_range_deg=[[-75,75],[-10,10],[-10,10]],synthetic_only=True))))

def stats(y,p,half,accepted,mask):
    err=abs(y-p);dist=np.linalg.norm(y-p,axis=1);full=accepted.all(1)&mask
    def values(a):return a.tolist() if hasattr(a,'tolist') else a
    return dict(samples=int(mask.sum()),mae_mm=values(err[mask].mean(0)),p90_abs_mm=values(np.quantile(err[mask],.9,axis=0)),median_distance_mm=float(np.median(dist[mask])),p90_distance_mm=float(np.quantile(dist[mask],.9)),axis_acceptance=values(accepted[mask].mean(0)),full_acceptance=float(full.sum()/mask.sum()),accepted_samples=int(full.sum()),accepted_axis_mae_mm=[float(err[mask&accepted[:,j],j].mean()) if (mask&accepted[:,j]).any() else None for j in range(2)],accepted_mae_mm=values(err[full].mean(0)) if full.any() else None,accepted_mean_distance_mm=float(dist[full].mean()) if full.any() else None,interval_coverage=values((err[mask]<=half[mask]).mean(0)))

def main():
    dest=ROOT/'results/position';dest.mkdir(parents=True,exist_ok=True)
    x,y,_=generate_position(30000,410);cx,cy,_=generate_position(4000,411)
    f=ExtraTreesRegressor(n_estimators=80,max_depth=18,min_samples_leaf=4,n_jobs=2,random_state=410).fit(x,y)
    cp=np.array([e.predict(cx) for e in f.estimators_]);score=abs(cp.mean(0)-cy)/np.maximum(cp.std(0),[2.,.5])
    scale=np.quantile(score,np.ceil((len(cy)+1)*.9)/len(cy),axis=0,method='higher')
    export(f,ROOT/'models/position_forest.npz',scale);model=PositionModel()
    np.testing.assert_allclose(model.predict_batch(cx[:50])[0],f.predict(cx[:50]),atol=1e-10)
    import sklearn
    metrics=dict(numpy_version=np.__version__,sklearn_version=sklearn.__version__,training_samples=30000,calibration_samples=4000,seeds=dict(train=410,calibration=411,test=412,stress=413),accept_halfwidth_mm=[20,5],synthetic_only=True,isaac_validated=False,real_world_validated=False,tests={})
    for name,seed,stress in [('held_out',412,False),('noise_shift',413,True)]:
        xx,yy,aa=generate_position(3000,seed,stress);pred,std=model.predict_batch(xx);half=scale*np.maximum(std,[2.,.5])
        records=[model.estimate(record_from_vector(row,'server_long_edge')) for row in xx]
        accepted=np.array([list(r['axis_accepted'].values()) for r in records])
        metrics['tests'][name]={label:stats(yy,pred,half,accepted,mask) for label,mask in [('all',np.ones(len(xx),bool)),('near_corner_ground_truth',abs(yy[:,0])>120),('edge_middle_ground_truth',abs(yy[:,0])<=120)]}
        np.savez_compressed(dest/(name+'.npz'),truth_mm=yy,prediction_mm=pred,interval_halfwidth_mm=half,axis_accepted=accepted,truth_angles_deg=aa,inputs=xx)
        np.savetxt(dest/(name+'.csv'),np.c_[yy,pred,half,accepted.astype(int)],delimiter=',',header='true_y_mm,true_z_mm,pred_y_mm,pred_z_mm,half_y_mm,half_z_mm,accepted_y,accepted_z',comments='')
        if not stress:
            for label,idx in [('accepted',int(np.flatnonzero(accepted.all(1))[0])),('corner',int(np.flatnonzero(abs(yy[:,0])>135)[0])),('middle',int(np.flatnonzero(abs(yy[:,0])<30)[0]))]:
                (dest/(label+'_contact.json')).write_text(json.dumps(record_from_vector(xx[idx],'server_long_edge'),indent=2))
                (dest/(label+'_prediction.json')).write_text(json.dumps(records[idx],indent=2))
    # Identical tactile inputs at distinct middle-edge positions: exact counterexample.
    d1=observe([0,0,0],[[-60,0]],27,profile='server_long_edge')[0]
    d2=observe([0,0,0],[[60,0]],27,profile='server_long_edge')[0]
    np.testing.assert_allclose(d1,d2,atol=0)
    ambiguity=model.estimate(record_from_vector(np.r_[d1,27],'server_long_edge'))
    assert ambiguity['position_mm']['along_edge_y'] is None,ambiguity
    metrics['ambiguity_check']=dict(true_y_pair_mm=[60,-60],max_depth_difference_mm=float(abs(d1-d2).max()),prediction=ambiguity)
    (dest/'metrics.json').write_text(json.dumps(metrics,indent=2))
    make_figures(dest,metrics)
    files=[Path(__file__),Path(__file__).with_name('position.py'),Path(__file__).with_name('sensor.py'),ROOT/'models/position_forest.npz',dest/'metrics.json']
    (dest/'hashes.json').write_text(json.dumps({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in files},indent=2))
    print(json.dumps(metrics,indent=2),flush=True)

def make_figures(dest,m):
    d=np.load(dest/'held_out.npz');y=d['truth_mm'];p=d['prediction_mm'];ok=d['axis_accepted'];half=d['interval_halfwidth_mm']
    fig,axes=plt.subplots(1,3,figsize=(15,4.8))
    for j,ax in enumerate(axes[:2]):
        ax.scatter(y[:,j],p[:,j],c=np.where(ok[:,j],'#008c87','#b6bec9'),s=5,alpha=.35)
        lo,hi=([-148.5,148.5],[-8,20])[j];ax.plot([lo,hi],[lo,hi],'k--',lw=1)
        s=m['tests']['held_out']['all'];ax.set(xlabel='True position (mm)',ylabel='Predicted position (mm)',title=('Along long edge y','Inward from edge z')[j]+f"\nAll-case MAE {s['mae_mm'][j]:.2f} mm | accepted {100*s['axis_acceptance'][j]:.1f}%")
    axes[2].axis('off');rows=[]
    for k,title in [('all','All'),('near_corner_ground_truth','Near corners'),('edge_middle_ground_truth','Edge middle')]:
        s=m['tests']['held_out'][k];rows.append([title,str(s['samples']),f"{s['mae_mm'][0]:.1f}",f"{s['mae_mm'][1]:.1f}",f"{100*s['full_acceptance']:.1f}%"])
    table=axes[2].table(cellText=rows,colLabels=['Group','N','y MAE','z MAE','Both OK'],loc='center');table.auto_set_font_size(False);table.set_fontsize(9);table.scale(1,1.8)
    axes[2].text(0,.95,'Held-out synthetic test (3,000 grasps)',fontsize=11)
    axes[2].text(0,.1,'Teal: accepted axis; gray: withheld\nAcceptance: half-width <=20 mm y / <=5 mm z\nNo Isaac / real-world validation',fontsize=10)
    fig.suptitle('Grasp position from 50 pin depths + gap | 297 x 105 x 10 mm known plate',fontsize=14);fig.tight_layout();fig.savefig(dest/'position_accuracy.png',dpi=170);plt.close(fig)
    fig,grid=plt.subplots(2,2,figsize=(12,8));axes=grid.ravel()
    groups=[('Accepted case (first in test set)',ok.all(1)),('Withheld corner (first matching)',(abs(y[:,0])>135)&~ok.all(1)),('Middle-edge case (first matching)',abs(y[:,0])<30)]
    for ax,(label,mask) in zip(axes[:3],groups):
        i=int(np.flatnonzero(mask)[0]);ax.add_patch(plt.Rectangle((-148.5,0),297,105,facecolor='#edf2f7',edgecolor='#8291a5'))
        ax.scatter(*y[i],c='#147bd1',s=80,label='True projected grasp center')
        ax.errorbar(p[i,0],p[i,1],xerr=half[i,0],yerr=half[i,1],fmt='x',color='#df7427',capsize=4,label='Candidate + interval')
        ax.set(xlim=(-175,175),ylim=(-25,115),xlabel='Along edge y (mm)',ylabel='Inward z (mm)',title=label+'\nAccepted y/z: '+str(ok[i].tolist()));ax.legend(fontsize=8,loc='upper center');ax.set_aspect('equal')
    axes[3].axis('off');axes[3].text(0,.95,'OBSERVABILITY LIMIT',fontsize=14,weight='bold');axes[3].text(0,.83,'Two grasp centers:\ny = -60 mm and +60 mm\nz = 0 mm, angles = 0 deg\n\nExactly identical 50-pin depths.\n\nAlong-edge position is withheld.\nA single touch cannot distinguish\nthese two locations.\n\nMove toward a corner or add\nknown-motion observations.',va='top',fontsize=10,linespacing=1.2)
    fig.suptitle('Position overlays: synthetic truth vs model candidate (not physical contact centroids)',fontsize=13);fig.tight_layout();fig.savefig(dest/'position_examples.png',dpi=170);plt.close(fig)

if __name__=='__main__':main()
