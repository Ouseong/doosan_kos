"""Offline/live file interface; only NumPy required at inference time."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
from model import AngleModel, record_from_vector
from observer import AngleObserver, atomic_json
from sensor import observe, PROFILES

def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='mode',required=True)
    one=sub.add_parser('predict');one.add_argument('input',type=Path)
    watch=sub.add_parser('watch');watch.add_argument('--input',required=True);watch.add_argument('--output',required=True)
    demo=sub.add_parser('synthetic');demo.add_argument('--output',required=True);demo.add_argument('--seconds',type=float,default=30)
    demo.add_argument('--angles',type=float,nargs=3,default=[30,3,-2],metavar=('PSI','BETA','GAMMA'))
    for command in (one,watch,demo):command.add_argument('--profile',choices=PROFILES,default='a4')
    a=p.parse_args()
    root=Path(__file__).resolve().parent
    model_path=root/'models/angle_forest.npz' if a.profile=='a4' else root/'profiles'/a.profile/'models/angle_forest.npz'
    gap=PROFILES[a.profile]['demo_gap']
    if a.mode=='predict':print(json.dumps(AngleModel(model_path).estimate(json.loads(a.input.read_text())),indent=2));return
    if a.mode=='watch':
        observer=AngleObserver(a.input,a.output,model_path)
        while True:observer.poll();time.sleep(.05)
    else:
        if a.seconds<=0 or not np.isfinite(a.seconds):p.error('seconds must be finite and positive')
        if not np.isfinite(a.angles).all() or abs(a.angles[0])>75 or max(abs(v) for v in a.angles[1:])>10:p.error('angles must be within +/-75, +/-10, +/-10 deg')
        rng=np.random.default_rng(5);end=time.monotonic()+a.seconds
        while time.monotonic()<end:
            d=observe(a.angles,[[0,0]],gap,profile=a.profile)[0]+rng.normal(0,.1,50)
            r=record_from_vector(np.r_[np.clip(d,0,12.5),gap],a.profile);r['timestamp_unix_s']=time.time()
            # Ground truth deliberately excluded from estimator input.
            atomic_json(a.output,r);time.sleep(.1)

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:pass
