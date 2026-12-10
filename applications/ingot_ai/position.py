"""Known-plate grasp-location estimator. No robot commands; NumPy-only inference."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
if __package__:
    from .model import AngleModel
    from .observer import AngleObserver
else:
    from model import AngleModel
    from observer import AngleObserver
ROOT=Path(__file__).resolve().parent/'profiles/server_long_edge'

class PositionModel(AngleModel):
    def __init__(self,path=ROOT/'models/position_forest.npz'):super().__init__(path)

    def estimate(self,record):
        if record.get('profile')!='server_long_edge':raise ValueError('Position model requires server_long_edge profile')
        if record.get('pin_order')!='z_ascending_y_ascending':raise ValueError('Wrong pin order')
        if record.get('gap_definition')!='reference_jaw_gap_mm_extension_12.5':raise ValueError('Wrong gap calibration')
        l=np.asarray(record['left_depth_mm'],float);r=np.asarray(record['right_depth_mm'],float)
        if l.shape!=(25,) or r.shape!=(25,):raise ValueError('Expected 25 pins per side')
        x=np.r_[l,r,float(record['gap_mm'])]
        if not np.isfinite(x).all() or (x[:50]<0).any() or (x[:50]>12.5).any():raise ValueError('Invalid depths/gap')
        mean,std=self.predict_batch(x);half=self.data['conformal_scale']*np.maximum(std[0],self.data['std_floor'])
        count=int(np.count_nonzero((l+r)/2>.6));reasons=[]
        if count<5 or count>22:reasons.append('insufficient_edge_information')
        if not 23.5<=x[-1]<=30.5:reasons.append('gap_outside_training_range')
        if np.count_nonzero((l>=12.4)|(r>=12.4))>2:reasons.append('pin_stroke_saturated')
        valid=(half<=self.data['accept_halfwidth_mm']) & (not reasons)
        names=['along_edge_y','inward_z'];position={k:float(mean[0,j]) if valid[j] else None for j,k in enumerate(names)}
        if not reasons:
            reasons.extend(k+'_uncertain' for j,k in enumerate(names) if not valid[j])
        status='estimate' if valid.all() else 'partial' if valid.any() else 'abstain'
        return dict(status=status,position_mm=position,candidate_position_mm=dict(zip(names,mean[0].tolist())),
            interval_halfwidth_mm=dict(zip(names,half.tolist())),axis_accepted=dict(zip(names,valid.tolist())),
            reasons=reasons,contact_count=count,model_version=self.meta['version'],synthetic_only=True,
            real_world_validated=False,robot_command_issued=False,
            position_definition='Projection of gripper-frame origin onto plate midplane; y from long-edge midpoint, z inward from near long edge. Not contact centroid.',
            interval_note='Marginal 90% split-conformal intervals under synthetic calibration distribution; not per-frame guarantees.')

def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='mode',required=True)
    one=sub.add_parser('predict');one.add_argument('input',type=Path)
    watch=sub.add_parser('watch');watch.add_argument('--input',required=True);watch.add_argument('--output',required=True)
    a=p.parse_args();model=PositionModel()
    if a.mode=='predict':print(json.dumps(model.estimate(json.loads(a.input.read_text())),indent=2));return
    observer=AngleObserver(a.input,a.output,model=model)
    while True:observer.poll();time.sleep(.05)

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:pass
