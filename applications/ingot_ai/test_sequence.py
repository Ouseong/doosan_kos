import copy
import json
import unittest
from sequential_position import SequentialPosition
from position import ROOT

class SequenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=SequentialPosition()
        cls.sequence=json.loads((ROOT/'results/sequence/example_sequence.json').read_text())
        cls.sequence['orientation_held_fixed']=True

    def test_episode_position_and_stop(self):
        result=self.model.estimate(self.sequence)
        self.assertEqual(result['status'],'estimate')
        self.assertIsNone(result['next_probe'])
        self.assertFalse(result['robot_command_issued'])
        self.assertEqual(result['probes_used'],7)

    def test_start_is_uncertain_and_next_is_relative(self):
        seq=copy.deepcopy(self.sequence);seq['frames']=seq['frames'][:1]
        result=self.model.estimate(seq)
        self.assertNotEqual(result['status'],'estimate')
        self.assertEqual(result['next_probe']['delta_plate_yz_mm'],[48.,0.])
        self.assertFalse(result['next_probe']['command_issued'])

    def test_no_fabricated_motion_or_duplicate_probe(self):
        for field in ['object_fixed','orientation_held_fixed']:
            seq=copy.deepcopy(self.sequence);seq[field]=False
            with self.assertRaises(ValueError):self.model.estimate(seq)
        seq=copy.deepcopy(self.sequence);seq['motion_basis']='unknown_object_axis'
        with self.assertRaises(ValueError):self.model.estimate(seq)
        seq=copy.deepcopy(self.sequence);seq['frames'][1]['delta_plate_yz_mm']=[0,0]
        with self.assertRaises(ValueError):self.model.estimate(seq)
        seq=copy.deepcopy(self.sequence);seq['frames'][1]['probe_id']=0
        with self.assertRaises(ValueError):self.model.estimate(seq)

    def test_partial_prefix_does_not_assume_future(self):
        seq=copy.deepcopy(self.sequence);seq['frames']=seq['frames'][:2]
        result=self.model.estimate(seq)
        self.assertEqual(result['probes_used'],1)
        self.assertEqual(result['probes_received'],2)
        self.assertEqual(result['next_probe']['delta_plate_yz_mm'],[-48.,0.])

if __name__=='__main__':unittest.main()
