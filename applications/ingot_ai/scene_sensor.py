"""Adapter for TA scene owners: object pose -> synthetic pin JSON -> independent AI.
This does not subscribe to ROS, move objects or control robots.
"""
import time
import numpy as np
if __package__:
    from .sensor import observe, PROFILES
    from .model import record_from_vector
    from .observer import atomic_json
else:
    from sensor import observe, PROFILES
    from model import record_from_vector
    from observer import atomic_json

def write_contact_from_plate_transform(T_G_plate_center_mm,gap_mm,path,rng=None,profile="a4",scope="angle"):
    """G = calibrated tactile frame; plate axes x thickness/y width/z length.
    Supply the actual scene transform after converting metres to mm. If the
    scene uses different object axes, compose that axis mapping first.
    Ground truth is returned to the simulator caller, NEVER written to AI input.
    """
    cfg=PROFILES[profile]
    t=np.asarray(T_G_plate_center_mm,dtype=float)
    if t.shape!=(4,4) or not np.isfinite(t).all():raise ValueError('Expected finite 4x4 transform in mm')
    r=t[:3,:3]
    if not np.allclose(r.T@r,np.eye(3),atol=1e-5) or np.linalg.det(r)<.999:raise ValueError('Invalid rotation')
    if not np.allclose(t[3],[0,0,0,1]):raise ValueError('Invalid homogeneous transform')
    gamma=np.arcsin(np.clip(r[1,0],-1,1));beta=np.arctan2(-r[2,0],r[0,0]);psi=np.arctan2(-r[1,2],r[1,1])
    angles=np.rad2deg([psi,beta,gamma]);near=t[:3,3]-r[:,2]*cfg['length']/2
    if scope not in ('angle','position'):raise ValueError('Unknown sensor scope')
    if scope=='position' and profile!='server_long_edge':raise ValueError('Position scope requires server_long_edge')
    projected=-r.T@near
    outside_position=abs(projected[0])>.4 or abs(projected[1])>148.5 or not -8<=projected[2]<=20
    outside_angle=abs(near[0])>.4 or abs(near[1])>30 or abs(near[2])>8
    if abs(angles[0])>75 or np.max(abs(angles[1:]))>10 or (outside_position if scope=='position' else outside_angle) or not cfg['thickness']+14<=gap_mm<=cfg['thickness']+20:
        # Don't manufacture an apparently in-domain reading for an unsupported pose.
        raise ValueError('Scene pose/gap outside trained near-end envelope; expand data before using this pose')
    depths=observe(angles,near[None,1:],gap_mm,x_offset=near[0],profile=profile)[0]
    if rng is not None:depths=np.clip(depths+rng.normal(0,.1,50),0,12.5)
    record=record_from_vector(np.r_[depths,gap_mm],profile);record['source']='synthetic_scene_ray_model';record['timestamp_unix_s']=time.time()
    atomic_json(path,record)
    return dict(ground_truth_angles_deg=angles.tolist(),near_edge_mm=near.tolist(),projected_grasp_yz_mm=projected[1:].tolist())
