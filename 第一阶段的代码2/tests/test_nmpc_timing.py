import unittest
from project_paths import ROOT
from nmpc_report import phase_timing
class TimingTests(unittest.TestCase):
    def test_initialization_is_reported_separately_not_hidden(self):
        r=phase_timing([-2,0,.2],[97,.1,.25],.2)
        self.assertEqual(r['预热最大_秒'],97.)
        self.assertEqual(r['运输最大_秒'],.25)
        self.assertEqual(r['运输超周期次数'],1)
        self.assertEqual(r['运输次数'],2)
