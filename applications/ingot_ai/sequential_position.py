"""Fixture-based tactile scan localization. Read-only proposals, no motion commands."""
import argparse
import json
from pathlib import Path
import numpy as np
if __package__:
    from .model import AngleModel
    from .position import PositionModel, ROOT
else:
    from model import AngleModel
    from position import PositionModel, ROOT
OFFSETS=[0.,48.,-48.,96.,-96.,144.,-144.]

class SequentialPosition:
    def __init__(self):self.single=PositionModel();self.models={}

    def estimate(self,sequence):
        if sequence.get('motion_basis')!='fixture_known_plate_y':raise ValueError('Known fixture plate-y translation required; do not substitute object ground truth')
        if sequence.get('object_fixed') is not True:raise ValueError('Object must remain fixed between probes')
        if sequence.get('orientation_held_fixed') is not True:raise ValueError('Gripper orientation must remain fixed across probes')
        frames=sequence['frames'];n=len(frames)
        if not 1<=n<=7:raise ValueError('Expected 1..7 probes')
        vectors=[]
        for i,frame in enumerate(frames):
            if frame.get('probe_id')!=i:raise ValueError('Distinct ordered probe_id required')
            delta=np.asarray(frame['delta_plate_yz_mm'],float)
            if delta.shape!=(2,) or not np.allclose(delta,[OFFSETS[i],0],atol=.5):raise ValueError('Unexpected measured probe displacement; supported schedule +/-0.5 mm')
            # Reuse physical schema validation; rejection due to no contact is NOT invalid schema.
            self.single.estimate(frame['contact'])
            r=frame['contact'];vectors.append(r['left_depth_mm']+r['right_depth_mm']+[r['gap_mm']])
        k=max(s for s in [1,3,5,7] if s<=n)
        if k==1:
            result=self.single.estimate(frames[0]['contact']);result['interval_kind']='single_model_conformal'
        else:
            if k not in self.models:self.models[k]=AngleModel(ROOT/f'models/sequence_{k}.npz')
            model=self.models[k];pred,std=model.predict_batch(np.asarray(vectors[:k]).ravel())
            half=model.data['conformal_scale']*np.maximum(std[0],[2.,.5]);valid=half<=np.array([20.,5.])
            reasons=[]
            if any(not 23.5<=v[-1]<=30.5 for v in vectors[:k]):valid[:]=False;reasons.append('gap_outside_training_range')
            if sum(np.count_nonzero(np.asarray(v[:50])>.6) for v in vectors[:k])<5:valid[:]=False;reasons.append('insufficient_sequence_contact')
            for j,name in enumerate(['along_edge_y','inward_z']):
                if not valid[j]:reasons.append(name+'_uncertain')
            names=['along_edge_y','inward_z']
            result=dict(status='estimate' if valid.all() else 'partial' if valid.any() else 'abstain',position_mm={key:float(pred[0,j]) if valid[j] else None for j,key in enumerate(names)},candidate_position_mm=dict(zip(names,pred[0].tolist())),interval_halfwidth_mm=dict(zip(names,half.tolist())),axis_accepted=dict(zip(names,valid.tolist())),reasons=reasons,model_version=f'fixture-sequence-{k}-v1',interval_kind='marginal_90_percent_synthetic_fixed_probe_count_not_optional_stopping_guarantee')
        result.update(probes_received=n,probes_used=k,position_reference='FIRST probe projected gripper origin in plate near-edge frame',synthetic_only=True,real_world_validated=False,robot_command_issued=False)
        if result['status']=='estimate':result['next_probe']=None
        elif n<7:result['next_probe']=dict(probe_id=n,delta_plate_yz_mm=[OFFSETS[n],0.],relative_to='first_probe',requires='fixed object, known fixture axis, collision/reachability checked by simulator',command_issued=False)
        else:result['next_probe']=None;result['reasons'].append('scan_budget_exhausted')
        return result

def main():
    p=argparse.ArgumentParser();p.add_argument('input',type=Path);p.add_argument('--output',type=Path);a=p.parse_args()
    result=SequentialPosition().estimate(json.loads(a.input.read_text()));text=json.dumps(result,indent=2)
    if a.output:a.output.write_text(text)
    print(text)
if __name__=='__main__':main()
