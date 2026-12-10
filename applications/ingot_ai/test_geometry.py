import json
import unittest
import numpy as np
from geometric_pose import GeometricPose, predict_depths, contact_points
from model import record_from_vector
from sensor import rotation


def contact(p):
    return record_from_vector(np.r_[predict_depths(np.asarray(p,float),27),27],'server_long_edge')


class GeometryTests(unittest.TestCase):
    def test_edge_middle_is_not_localized_from_identical_inputs(self):
        a=contact([0,0,0,-60,5,0]); b=contact([0,0,0,60,5,0])
        np.testing.assert_array_equal(a['left_depth_mm'],b['left_depth_mm'])
        r=GeometricPose().estimate(a)
        self.assertIsNone(r['position_mm']['along_edge_y'])
        self.assertIsNone(r['T_G_plate_center_mm'])
        self.assertFalse(r['robot_command_issued'])
        json.dumps(r,allow_nan=False)

    def test_pin_tips_have_correct_sides_and_units(self):
        pts=contact_points(contact([0,0,0,0,5,0]))
        np.testing.assert_allclose(np.abs(pts[:,0]),5.)
        self.assertTrue((pts[:,2]>=0).all())

    def test_fixed_fixture_multiple_measurements_fit(self):
        p=np.array([20.,3,-2,60,5,0]); frames=[]
        for i,dy in enumerate([0,48,-48,96,-96,144,-144]):
            v=p.copy();v[3]+=dy
            frames.append(dict(probe_id=i,delta_plate_yz_mm=[dy,0],contact=contact(v)))
        s=dict(motion_basis='fixture_known_plate_y',object_fixed=True,orientation_held_fixed=True,frames=frames)
        r=GeometricPose().estimate(s)
        self.assertLess(r['residual_rmse_mm'],.05)
        self.assertLess(abs(r['candidate_position_mm']['along_edge_y']-60),5)
        self.assertFalse(r['robot_command_issued'])
        s['object_fixed']=False
        with self.assertRaises(ValueError):GeometricPose().estimate(s)
        s['object_fixed']=True;s['frames'][1]['delta_plate_yz_mm']=[0,0]
        with self.assertRaises(ValueError):GeometricPose().estimate(s)

    def test_corner_edge_exchange_ambiguity_is_withheld(self):
        c=contact([47,0,0,-140,8,0])
        r=GeometricPose().estimate(c)
        self.assertFalse(r['parameter_accepted']['in_plane_psi_deg'])
        self.assertIsNone(r['position_mm']['along_edge_y'])

    def test_bad_input_and_no_contacts(self):
        c=contact([0,0,0,0,5,0]);c['gap_mm']=31
        with self.assertRaises(ValueError):GeometricPose().estimate(c)
        c['gap_mm']=27;c['left_depth_mm'][0]=float('nan')
        with self.assertRaises(ValueError):GeometricPose().estimate(c)
        c=record_from_vector(np.r_[np.zeros(50),27],'server_long_edge')
        self.assertEqual(GeometricPose().estimate(c)['status'],'abstain')

    def test_truth_metadata_is_not_used(self):
        c=contact([20,3,-2,140,5,0])
        a=GeometricPose().estimate(c)
        c['gt_angles_deg']=[999]*3;c['gt_position_mm']=[999]*2
        b=GeometricPose().estimate(c)
        self.assertEqual(a,b)

if __name__=='__main__':unittest.main()
