import contextlib
import io
import json
import tempfile
import time
import unittest
from pathlib import Path
import numpy as np
from sensor import observe,rotation,LENGTH
from model import AngleModel,record_from_vector
from observer import AngleObserver,atomic_json
from scene_sensor import write_contact_from_plate_transform

class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.model=AngleModel()

    def test_flat_plate_depth_and_rotation(self):
        d=observe([0,0,0],[[0,-8]],18.)[0]
        np.testing.assert_allclose(d[:25],d[25:])
        # (plate thickness - (jaw gap - 2*extension))/2 = (1-(18-25))/2.
        np.testing.assert_allclose(d[10:25],4.)
        r=rotation([31,6,-4]);np.testing.assert_allclose(r.T@r,np.eye(3),atol=1e-12)

    def test_unobservable_or_invalid_inputs(self):
        full=self.model.estimate(record_from_vector(np.r_[np.full(50,4.),18.]))
        self.assertEqual(full['status'],'abstain');self.assertIsNone(full['angles_deg'])
        self.assertEqual(self.model.estimate(record_from_vector(np.r_[np.zeros(50),18.]))['status'],'abstain')
        bad=record_from_vector(np.zeros(51));bad['pin_order']='unknown'
        with self.assertRaises(ValueError):self.model.estimate(bad)
        bad=record_from_vector(np.full(51,np.nan))
        with self.assertRaises(ValueError):self.model.estimate(bad)

    def test_scene_adapter_excludes_ground_truth_and_recovers_angles(self):
        with tempfile.TemporaryDirectory() as td:
            angles=np.array([30.,3.,-2.]);t=np.eye(4);t[:3,:3]=rotation(angles);t[:3,3]=t[:3,2]*LENGTH/2
            path=Path(td)/'contact.json';truth=write_contact_from_plate_transform(t,18.,path)
            np.testing.assert_allclose(truth['ground_truth_angles_deg'],angles,atol=1e-8)
            record=json.loads(path.read_text());self.assertNotIn('ground_truth_angles_deg',record)
            predicted=self.model.estimate(record)
            self.assertEqual(predicted['status'],'estimate')
            np.testing.assert_allclose(list(predicted['angles_deg'].values()),angles,atol=7)
            t[:3,3]+=[0,0,300]
            with self.assertRaises(ValueError):write_contact_from_plate_transform(t,18.,path)

    def test_server_profile_and_mismatched_model(self):
        model=AngleModel(Path(__file__).resolve().parent/'profiles/server_long_edge/models/angle_forest.npz')
        d=observe([0,0,0],[[0,-8]],27.,profile='server_long_edge')[0]
        np.testing.assert_allclose(d[10:25],4.)
        with tempfile.TemporaryDirectory() as td:
            t=np.eye(4);t[:3,:3]=rotation([30,3,-2]);t[:3,3]=t[:3,2]*105/2
            path=Path(td)/'contact.json'
            write_contact_from_plate_transform(t,27.,path,profile='server_long_edge')
            record=json.loads(path.read_text())
            self.assertEqual(model.estimate(record)['status'],'estimate')
            with self.assertRaises(ValueError):self.model.estimate(record)
            record['profile']='a4'
            with self.assertRaises(ValueError):model.estimate(record)

    def test_observer_fail_closed_and_recover(self):
        with tempfile.TemporaryDirectory() as td,contextlib.redirect_stdout(io.StringIO()):
            input=Path(td)/'contact.json';output=Path(td)/'prediction.json';observer=AngleObserver(input,output)
            self.assertEqual(observer.poll()['status'],'abstain')
            x=np.r_[observe([30,3,-2],[[0,0]],18.)[0],18.];record=record_from_vector(x);record['timestamp_unix_s']=time.time()
            atomic_json(input,record);observer.next_poll=0
            self.assertEqual(observer.poll()['status'],'estimate')
            record['timestamp_unix_s']=time.time()-5;atomic_json(input,record);observer.next_poll=0
            result=observer.poll();self.assertEqual(result['status'],'abstain');self.assertIsNone(result['angles_deg'])
            self.assertFalse(json.loads(output.read_text())['robot_command_issued'])
            with self.assertRaises(ValueError):AngleObserver(input,input)

if __name__=='__main__':unittest.main()
