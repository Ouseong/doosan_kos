"""Portable NumPy-only forest inference. No pickle/joblib or sklearn on server."""
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent

class AngleModel:
    def __init__(self,path=ROOT/'models/angle_forest.npz'):
        with np.load(path,allow_pickle=False) as data:self.data={k:data[k] for k in data.files}
        self.meta=json.loads(str(self.data['metadata']))

    def predict_batch(self,x):
        x=np.atleast_2d(np.asarray(x,float));out=[]
        for start in self.data['roots']:
            node=np.full(len(x),start,dtype=int)
            for _ in range(int(self.data['max_depth'])+1):
                active=self.data['left'][node]>=0
                if not active.any():break
                idx=np.where(active)[0];nd=node[idx];feature=self.data['feature'][nd]
                go=x[idx,feature]<=self.data['threshold'][nd]
                node[idx]=np.where(go,self.data['left'][nd],self.data['right'][nd])
            out.append(self.data['value'][node])
        preds=np.array(out)
        return preds.mean(0),preds.std(0)

    def estimate(self,record):
        if record.get('profile','a4')!=self.meta.get('profile','a4'):raise ValueError('Contact profile does not match model geometry')
        if record.get('pin_order')!='z_ascending_y_ascending':raise ValueError('Explicit physical pin_order is required')
        if record.get('gap_definition')!='reference_jaw_gap_mm_extension_12.5':raise ValueError('Gap definition/calibration does not match this model')
        left=np.asarray(record['left_depth_mm'],float);right=np.asarray(record['right_depth_mm'],float)
        if left.shape!=(25,) or right.shape!=(25,):raise ValueError('Expected 25 depths per side')
        x=np.r_[left,right,float(record['gap_mm'])]
        if not np.isfinite(x).all() or (x[:50]<0).any() or (x[:50]>12.5).any():raise ValueError('Invalid depth/gap values')
        reasons=[];active=(left+right)/2>.6;count=int(active.sum())
        if count<5:reasons.append('insufficient_contact')
        if count>22:reasons.append('edge_not_visible_in_plane_angle_unobservable')
        gap_min,gap_max=self.meta.get('gap_range_mm',[14.5,21.5])
        if not gap_min<=x[-1]<=gap_max:reasons.append('gap_outside_training_range')
        if np.count_nonzero((left>=12.4)|(right>=12.4))>2:reasons.append('pin_stroke_saturated')
        mean,std=self.predict_batch(x)
        interval=self.data['conformal_scale']*np.maximum(std[0],self.data['std_floor'])
        if interval[0]>15:reasons.append('in_plane_interval_too_wide')
        candidate=dict(zip(self.meta['angle_names'],mean[0].tolist()))
        return dict(status='abstain' if reasons else 'estimate',angles_deg=None if reasons else candidate,candidate_angles_deg=candidate,
            interval_halfwidth_deg=dict(zip(self.meta['angle_names'],interval.tolist())),
            reasons=reasons,contact_count=count,model_version=self.meta['version'],
            synthetic_only=True,real_world_validated=False,robot_command_issued=False,
            interval_note='Marginal 90% split-conformal interval under the synthetic calibration distribution only')

def record_from_vector(x,profile="a4"):
    return dict(profile=profile,left_depth_mm=x[:25].tolist(),right_depth_mm=x[25:50].tolist(),gap_mm=float(x[50]),
                pin_order='z_ascending_y_ascending',gap_definition='reference_jaw_gap_mm_extension_12.5',source='synthetic')
