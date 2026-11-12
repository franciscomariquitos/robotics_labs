"""A bounded continuous speed can produce an excessive derivative of held targets."""
import unittest
import numpy as np

from scripts.quantify_tcp_sampling import derivatives,align_target_clock


class TcpSamplingAttributionTests(unittest.TestCase):
    def test_100hz_target_hold_sampled_at_250hz_inflates_speed_and_acceleration(self):
        native_t=np.arange(0.,2.,.004)
        commands=np.arange(0.,2.01,.01)
        index=np.searchsorted(commands,native_t+1e-12,side='right')-1
        continuous=np.column_stack([native_t*.4,np.zeros((len(native_t),2))])
        held=np.column_stack([commands[index]*.4,np.zeros((len(native_t),2))])
        _,v,_,a=derivatives(native_t,continuous)
        _,held_v,_,held_a=derivatives(native_t,held)
        self.assertAlmostEqual(np.linalg.norm(v,axis=1).max(),.4)
        self.assertLess(np.linalg.norm(a,axis=1).max(),1e-9)
        self.assertAlmostEqual(np.linalg.norm(held_v,axis=1).max(),1.)
        self.assertAlmostEqual(np.linalg.norm(held_a,axis=1).max(),250.)

    def test_single_offset_reconstructs_target_ids_without_per_sample_fitting(self):
        send=1000.+np.arange(0.,3.,.01)
        native=1000.+np.arange(.02,2.98,.004)
        index=np.searchsorted(send+.003,native,side='right')-1
        offset,predicted,match=align_target_clock(native,send,index,np.ones(len(index),dtype=bool))
        self.assertGreater(match,.99)
        np.testing.assert_array_equal(predicted,index)
        self.assertLess(abs(offset-.003),.002)


if __name__=='__main__':unittest.main()
