"""Replay-only checks, no plant or wind data."""
import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from persistent_bias import BiasConsensus


class TestBiasConsensus(unittest.TestCase):
    def setUp(self):
        self.est=BiasConsensus(65.,.02)

    def feed(self,k,i=2,weight=.95,accepted=True):
        return self.est.update(.01*k,i,150.,160.,weight,159.,accepted)

    def test_no_adjustment_before_full_window(self):
        for k in range(40):
            self.assertEqual(self.feed(k),(159.,0.))
        v,b=self.feed(40)
        self.assertGreater(b,0.)
        self.assertLess(v,159.)

    def test_reject_resets_history(self):
        for k in range(45):self.feed(k)
        v,b=self.feed(45,accepted=False)
        self.assertTrue(np.isnan(v))
        self.assertEqual(self.feed(46),(159.,0.))

    def test_gap_or_new_channel_resets(self):
        for k in range(45):self.feed(k)
        self.assertEqual(self.feed(46),(159.,0.))
        for k in range(47,92):self.feed(k)
        self.assertEqual(self.feed(92,1),(159.,0.))

    def test_poor_gyro_keeps_baseline(self):
        for k in range(200):
            self.assertEqual(self.feed(k,weight=.01),(159.,0.))

    def test_raw_buffer_bounded(self):
        for k in range(205):self.feed(k)
        self.assertEqual(len(self.est.history),81)
