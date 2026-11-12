import unittest
import numpy as np
from lite6lab.swing.approved_swing import load_approved
from lite6lab.swing.golfer_variant import GolferVariant


class GolferVariantTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        (_,cls.original),_=load_approved()
        cls.variant=GolferVariant(cls.original,.6)

    def test_address_passage_and_finish_are_preserved(self):
        times=[0.,self.original.times[self.original.phase_indices['passage']],self.original.duration]
        for derivative in range(3):
            np.testing.assert_allclose(self.variant.at(times,derivative),self.original.at(times,derivative),atol=1e-11)

    def test_top_changes_with_less_elbow_fold(self):
        top=self.original.times[self.original.phase_indices['top']]
        self.assertAlmostEqual(np.rad2deg((self.variant.at(top)-self.original.at(top))[2]),-7.2)
        self.assertGreater(np.linalg.norm(self.variant.at(top)-self.original.at(top)),.1)

    def test_geometry_is_c2_at_every_offset_join(self):
        for t in self.variant.offset.x[1:-1]:
            for derivative in range(3):
                np.testing.assert_allclose(self.variant.at(t-1e-7,derivative),self.variant.at(t+1e-7,derivative),atol=2e-5)

    def test_invalid_strength_is_rejected(self):
        for strength in (0,1.01,float('nan')):
            with self.assertRaises(ValueError):GolferVariant(self.original,strength)
