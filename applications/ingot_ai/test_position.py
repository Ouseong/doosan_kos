import contextlib
import io
import json
import tempfile
import time
import unittest
from pathlib import Path
import numpy as np
from position import PositionModel
from sensor import observe,rotation
from model import record_from_vector
from observer import AngleObserver,atomic_json
from scene_sensor import write_contact_from_plate_transform

class PositionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.model=PositionModel()

    def test_indistinguishable_edge_positions_withheld(self):
        a=observe([0,0,0],[[-60,0]],27,profile='server_long_edge')[0]
        b=observe([0,0,0],[[60,0]],27,profile='server_long_edge')[0]
        np.testing.assert_array_equal(a,b)
        result=self.model.estimate(record_from_vector(np.r_[a,27],'server_long_edge'))
        self.assertIsNone(result['position_mm']['along_edge_y'])
        self.assertFalse(result['robot_command_issued'])

    def test_no_contact_and_profile_mismatch(self):
        r=record_from_vector(np.r_[np.zeros(50),27],'server_long_edge')
        self.assertEqual(self.model.estimate(r)['status'],'abstain')
        r['profile']='a4'
        with self.assertRaises(ValueError):self.model.estimate(r)

    def test_scene_coordinate_roundtrip_and_no_truth_leak(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'contact.json';R=rotation([20,3,-2]);q=np.array([0,140,5.])
            T=np.eye(4);T[:3,:3]=R;T[:3,3]=R@(np.array([0,0,52.5])-q)
            truth=write_contact_from_plate_transform(T,27,path,profile='server_long_edge',scope='position')
            np.testing.assert_allclose(truth['projected_grasp_yz_mm'],q[1:],atol=1e-10)
            data=json.loads(path.read_text())
            self.assertNotIn('projected_grasp_yz_mm',data)
            self.assertNotIn('ground_truth_angles_deg',data)
            expected=observe([20,3,-2],(-R@q)[None,1:],27,x_offset=(-R@q)[0],profile='server_long_edge')[0]
            np.testing.assert_allclose(data['left_depth_mm']+data['right_depth_mm'],expected)
            self.assertIn(self.model.estimate(data)['status'],['estimate','partial','abstain'])
            with self.assertRaises(ValueError):write_contact_from_plate_transform(T,27,path,profile='server_long_edge')

    def test_stale_position_cleared(self):
        with tempfile.TemporaryDirectory() as td,contextlib.redirect_stdout(io.StringIO()):
            inp=Path(td)/'in.json';out=Path(td)/'out.json'
            obs=AngleObserver(inp,out,model=self.model)
            r=record_from_vector(np.r_[observe([0,0,0],[[-140,-5]],27,profile='server_long_edge')[0],27],'server_long_edge')
            r['timestamp_unix_s']=time.time();atomic_json(inp,r)
            self.assertIn('position_mm',obs.poll())
            r['timestamp_unix_s']=time.time()-10;atomic_json(inp,r);obs.next_poll=0
            result=obs.poll();self.assertEqual(result['status'],'abstain');self.assertIsNone(result['position_mm'])

if __name__=='__main__':unittest.main()
