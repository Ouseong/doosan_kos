"""Fit a known-plate angle regressor, calibrate uncertainty, evaluate held-out seeds."""
import json
from pathlib import Path
import numpy as np
import sklearn
from sklearn.ensemble import ExtraTreesRegressor
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from sensor import generate, ANGLE_NAMES, PINS
from model import AngleModel, record_from_vector

ROOT=Path(__file__).resolve().parent

def export_forest(model,path,scale):
    parts={k:[] for k in ['left','right','feature','threshold','value']};roots=[];offset=0
    for estimator in model.estimators_:
        t=estimator.tree_;roots.append(offset)
        for name,a in [('left',t.children_left),('right',t.children_right)]:parts[name].extend(np.where(a>=0,a+offset,a))
        parts['feature'].extend(t.feature);parts['threshold'].extend(t.threshold);parts['value'].extend(t.value[:,:,0]);offset+=t.node_count
    meta=dict(version='ingot-210x297x1-v1',angle_names=ANGLE_NAMES,dimensions_mm=[1,210,297],angle_ranges_deg=[[-75,75],[-10,10],[-10,10]],
              geometry='R_GO = Ry(beta) @ Rz(gamma) @ Rx(psi); known near-end grasp; rigid plate',
              calibration='synthetic only; pin pitch 12 mm, reference pin extension 12.5 mm')
    arrays={k:np.asarray(v,dtype=np.int32 if k in ['left','right','feature'] else np.float64) for k,v in parts.items()}
    np.savez_compressed(path,**arrays,roots=np.array(roots),max_depth=np.array(model.max_depth),conformal_scale=scale,
                        std_floor=np.array([1.,.2,.2]),metadata=np.array(json.dumps(meta)))

def main():
    (ROOT/'models').mkdir(exist_ok=True);(ROOT/'results').mkdir(exist_ok=True)
    x,y,_=generate(18000,310);cal,cal_y,_=generate(2500,311)
    forest=ExtraTreesRegressor(n_estimators=80,max_depth=16,min_samples_leaf=3,n_jobs=2,random_state=310).fit(x,y)
    cp=np.array([t.predict(cal) for t in forest.estimators_]);score=abs(cp.mean(0)-cal_y)/np.maximum(cp.std(0),[1,.2,.2])
    level=min(1,np.ceil((len(cal)+1)*.9)/len(cal));scale=np.quantile(score,level,axis=0,method='higher')
    export_forest(forest,ROOT/'models/angle_forest.npz',scale)
    model=AngleModel();np.testing.assert_allclose(model.predict_batch(cal[:50])[0],forest.predict(cal[:50]),atol=1e-10)
    results=dict(numpy_version=np.__version__,sklearn_version=sklearn.__version__,training_samples=len(x),calibration_samples=len(cal),training_seed=310,calibration_seed=311,
                 angle_names=ANGLE_NAMES,plate_mm=[210,297,1],training_angles_deg=[[-75,75],[-10,10],[-10,10]],
                 real_world_validated=False,isaac_runtime_validated=False,scope='known near-end grasp, synthetic rigid plate with ray/pad-blur approximation',tests={})
    figure,axes=plt.subplots(1,3,figsize=(12,4))
    for name,seed,stress in [('held_out',312,False),('noise_shift',313,True)]:
        xx,yy,_=generate(2000,seed,stress);pred,std=model.predict_batch(xx);error=abs(pred-yy)
        estimates=[model.estimate(record_from_vector(v)) for v in xx];accepted=np.array([r['status']=='estimate' for r in estimates])
        half=scale*np.maximum(std,[1,.2,.2])
        results['tests'][name]=dict(samples=len(xx),seed=seed,mae_deg=error.mean(0).tolist(),p90_abs_error_deg=np.quantile(error,.9,axis=0).tolist(),
            accepted_count=int(accepted.sum()),acceptance_rate=float(accepted.mean()),accepted_mae_deg=error[accepted].mean(0).tolist() if accepted.any() else None,
            marginal_interval_coverage=(error<=half).mean(0).tolist(),depth_noise_mm=.3 if stress else .1,dead_pin_probability=.02 if stress else 0)
        if not stress:
            np.savez_compressed(ROOT/'results/held_out_predictions.npz',truth_deg=yy,prediction_deg=pred,accepted=accepted)
            for j,ax in enumerate(axes):
                ax.scatter(yy[:,j],pred[:,j],s=3,alpha=.15);lo,hi=results['training_angles_deg'][j];ax.plot([lo,hi],[lo,hi],'k--')
                ax.set(title=f'{ANGLE_NAMES[j]}\nMAE {error[:,j].mean():.2f} deg',xlabel='True (synthetic), deg',ylabel='Predicted, deg')
            (ROOT/'results/example_contact.json').write_text(json.dumps(record_from_vector(xx[0]),indent=2))
            (ROOT/'results/example_prediction.json').write_text(json.dumps(estimates[0],indent=2))
    figtitle='Held-out synthetic data only | 210 x 297 x 1 mm | no real calibration'
    figure.suptitle(figtitle);figure.tight_layout();figure.savefig(ROOT/'results/angle_predictions.png',dpi=160);plt.close(figure)
    full=np.r_[np.full(50,4.),18.];results['unobservable_full_contact_example']=model.estimate(record_from_vector(full))
    (ROOT/'results/metrics.json').write_text(json.dumps(results,indent=2))
    print(json.dumps(results,indent=2),flush=True)

if __name__=='__main__':main()
