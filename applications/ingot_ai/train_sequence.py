"""Multi-probe position learning with known fixture translations; no oracle targeting."""
import json
from pathlib import Path
import numpy as np
from sklearn.ensemble import ExtraTreesRegressor
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from sensor import observe,rotation
from train_position import export
from model import AngleModel,record_from_vector
from position import PositionModel,ROOT
from sequential_position import OFFSETS,SequentialPosition

DEST=ROOT/'results/sequence'
def generate(n,seed,stress=False):
    rng=np.random.default_rng(seed);angles=rng.uniform([-75,-10,-10],[75,10,10],(n,3));yz=rng.uniform([-148.5,-8],[148.5,20],(n,2));R=rotation(angles)
    center_offset=rng.uniform(-.4,.4,n);blur=rng.uniform(.5,3 if stress else 1.8,n);frames=[]
    for offset in OFFSETS:
        q=np.c_[np.zeros(n),yz]+[0,offset,0]
        # Perturbed execution is NOT handed to the estimator: robustness test of tracking errors.
        if stress and offset:q[:,1:]+=rng.normal(0,.5,(n,2))
        t=-np.einsum('nij,nj->ni',R,q)+R[:,:,0]*center_offset[:,None];gap=rng.uniform(24,30,n)
        d=observe(angles,t[:,1:],gap,blur=blur,x_offset=t[:,0],profile='server_long_edge')
        d+=rng.normal(0,.3 if stress else .1,d.shape)
        if stress:d=np.where(rng.random(d.shape)<.02,0,d)
        frames.append(np.c_[np.clip(d,0,12.5),gap+rng.normal(0,.15 if stress else .05,n)])
    return np.stack(frames,axis=1),yz

def acceptance(xx,pred,half):
    valid=half<=np.array([20.,5.]);valid&=np.all((xx[:,:,-1]>=23.5)&(xx[:,:,-1]<=30.5),axis=1)[:,None]
    valid&=(np.sum(xx[:,:,:50]>.6,axis=(1,2))>=5)[:,None]
    return valid

def summary(y,pred,accepted):
    err=np.linalg.norm(pred-y,axis=1);ok=accepted.all(1)
    return dict(samples=len(y),accepted=int(ok.sum()),acceptance_rate=float(ok.mean()),all_mae_mm=abs(pred-y).mean(0).tolist(),accepted_mean_distance_mm=float(err[ok].mean()) if ok.any() else None,accepted_p90_distance_mm=float(np.quantile(err[ok],.9)) if ok.any() else None,accepted_within_5mm_rate=float((err[ok]<=5).mean()) if ok.any() else None)

def main():
    DEST.mkdir(parents=True,exist_ok=True)
    x,y=generate(24000,510);cx,cy=generate(3000,511)
    for k in [3,5,7]:
        print('Training probes:',k,flush=True)
        f=ExtraTreesRegressor(n_estimators=60,max_depth=18,min_samples_leaf=3,n_jobs=2,random_state=510+k).fit(x[:,:k].reshape(len(x),-1),y)
        cp=np.array([t.predict(cx[:,:k].reshape(len(cx),-1)) for t in f.estimators_]);scores=abs(cp.mean(0)-cy)/np.maximum(cp.std(0),[2.,.5]);scale=np.quantile(scores,np.ceil((len(cy)+1)*.9)/len(cy),axis=0,method='higher')
        path=ROOT/f'models/sequence_{k}.npz';export(f,path,scale)
        with np.load(path,allow_pickle=False) as d:arrays={key:d[key] for key in d.files}
        arrays['metadata']=np.array(json.dumps(dict(version=f'fixture-sequence-{k}-v1',profile='server_long_edge',probe_offsets_mm=OFFSETS[:k],motion_basis='fixture_known_plate_y',object_fixed=True)))
        np.savez_compressed(path,**arrays)
        np.testing.assert_allclose(AngleModel(path).predict_batch(cx[:10,:k].reshape(10,-1))[0],f.predict(cx[:10,:k].reshape(10,-1)),atol=1e-10)
    evaluate()

def evaluate():
    metrics=dict(training=24000,calibration=3000,seeds=[510,511,512,513],synthetic_only=True,fixture_axis_known=True,object_fixed=True,isaac_validated=False,tests={})
    single=PositionModel()
    for name,seed,stress in [('held_out',512,False),('noise_and_motion_shift',513,True)]:
        x,y=generate(1500,seed,stress);predictions=[];oks=[];halves=[];runs={}
        for k in [1,3,5,7]:
            if k==1:
                p,s=single.predict_batch(x[:,0]);h=single.data['conformal_scale']*np.maximum(s,[2.,.5]);records=[single.estimate(record_from_vector(row,'server_long_edge')) for row in x[:,0]];ok=np.array([list(r['axis_accepted'].values()) for r in records])
            else:
                model=AngleModel(ROOT/f'models/sequence_{k}.npz');p,s=model.predict_batch(x[:,:k].reshape(len(x),-1));h=model.data['conformal_scale']*np.maximum(s,[2.,.5]);ok=acceptance(x[:,:k],p,h)
            runs[str(k)]=summary(y,p,ok);runs[str(k)]['marginal_coverage']=(abs(p-y)<=h).mean(0).tolist();predictions.append(p);oks.append(ok);halves.append(h)
        # Early stop at first accepted complete position, otherwise withhold after final probe.
        pp=np.stack(predictions,axis=1);oo=np.stack(oks,axis=1);hh=np.stack(halves,axis=1);complete=oo.all(2);first=np.where(complete.any(1),complete.argmax(1),3);ii=np.arange(len(x));ap=pp[ii,first];aok=oo[ii,first];counts=np.array([1,3,5,7])[first]
        runs['early_stop']=summary(y,ap,aok);runs['early_stop']['mean_probes']=float(counts.mean());runs['early_stop']['probe_count_histogram']={str(k):int((counts==k).sum()) for k in [1,3,5,7]};metrics['tests'][name]=runs
        np.savez_compressed(DEST/(name+'.npz'),truth=y,predictions=pp,axis_accepted=oo,interval_halfwidth=hh,early_stop_prediction=ap,early_stop_accepted=aok,probe_counts=counts,inputs=x)
        np.savetxt(DEST/(name+'.csv'),np.c_[y,ap,aok,counts],delimiter=',',header='true_y,true_z,pred_y,pred_z,accepted_y,accepted_z,probe_count',comments='')
        if not stress:
            selected=int(np.flatnonzero((~complete[:,0])&complete[:,-1])[0])
            seq=dict(motion_basis='fixture_known_plate_y',object_fixed=True,orientation_held_fixed=True,frames=[dict(probe_id=i,delta_plate_yz_mm=[offset,0],contact=record_from_vector(x[selected,i],'server_long_edge')) for i,offset in enumerate(OFFSETS)])
            (DEST/'example_sequence.json').write_text(json.dumps(seq,indent=2));(DEST/'example_result.json').write_text(json.dumps(SequentialPosition().estimate(seq),indent=2))
    (DEST/'metrics.json').write_text(json.dumps(metrics,indent=2));plot(metrics);print(json.dumps(metrics,indent=2),flush=True)

def plot(metrics):
    plot_episode()
    fig,axes=plt.subplots(1,2,figsize=(12,4.5))
    for name,label,c in [('held_out','Synthetic held-out','#008c87'),('noise_and_motion_shift','Noise + 0.5 mm motion error','#df7427')]:
        r=metrics['tests'][name];steps=[1,3,5,7]
        axes[0].plot(steps,[100*r[str(k)]['acceptance_rate'] for k in steps],'-o',label=label,color=c)
        axes[1].plot(steps,[r[str(k)]['accepted_mean_distance_mm'] for k in steps],'-o',label=label,color=c)
    axes[0].set(xlabel='Number of contact probes (including no-contact attempts)',ylabel='Both-position acceptance (%)',ylim=(0,100),xticks=[1,3,5,7]);axes[1].set(xlabel='Number of contact probes',ylabel='Accepted mean 2D error (mm)',xticks=[1,3,5,7]);axes[0].legend();axes[1].legend();axes[1].text(.02,.02,'Stress / 1 probe: only 1 accepted case',transform=axes[1].transAxes,fontsize=9)
    fig.suptitle('Known fixture axis + fixed object + measured translations | Synthetic only',fontsize=13);fig.tight_layout();fig.savefig(DEST/'multi_probe_accuracy.png',dpi=170);plt.close(fig)
def plot_episode():
    data=np.load(DEST/'held_out.npz');ok=data['axis_accepted'].all(2)
    i=int(np.flatnonzero((~ok[:,0])&ok[:,-1])[0]);truth=data['truth'][i]
    fig,axes=plt.subplots(1,2,figsize=(13,5))
    ax=axes[0];ax.add_patch(plt.Rectangle((-148.5,0),297,105,facecolor='#edf2f7',edgecolor='#8291a5'))
    points=truth+np.c_[OFFSETS,np.zeros(7)]
    ax.scatter(points[:,0],points[:,1],c=np.arange(7),cmap='viridis',s=60)
    for j,point in enumerate(points):ax.annotate(str(j+1),point,xytext=(0,-17),textcoords='offset points',ha='center')
    ax.set(xlim=(min(-170,points[:,0].min()-15),max(170,points[:,0].max()+15)),ylim=(-30,115),xlabel='Plate long-edge coordinate y (mm)',ylabel='Inward z (mm)',title='Known 48 mm fixture scan; numbers = probe order')
    ax.text(.02,.96,'Some attempts are outside the plate (no contact).',transform=ax.transAxes,va='top',fontsize=9)
    ax=axes[1]
    for j,k in enumerate([1,3,5,7]):
        pred=data['predictions'][i,j,0];half=data['interval_halfwidth'][i,j,0]
        ax.errorbar(pred,k,xerr=half,fmt='o',capsize=5,color='#008c87' if ok[i,j] else '#df7427')
    ax.axvline(truth[0],color='#147bd1',linestyle='--',label='True initial y');ax.legend();ax.set(yticks=[1,3,5,7],ylabel='Probes combined',xlabel='Initial along-edge location estimate (mm)',title='Uncertainty shrinks after corner information')
    fig.suptitle('First test example improving by probe 7 | Fixed object and known axis | Synthetic only')
    fig.tight_layout();fig.savefig(DEST/'probe_sequence_example.png',dpi=170);plt.close(fig)

if __name__=='__main__':main()
