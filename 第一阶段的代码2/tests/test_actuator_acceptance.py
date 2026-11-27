import csv
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import project_paths
from assess_stage_completion import actuator_coverage

class ActuatorAcceptanceTests(unittest.TestCase):
 def make_trace(self, folder, *, clip=False, missing=False):
  native=folder/'原生物理状态.csv'
  with native.open('w',encoding='utf-8-sig',newline='') as f:
   w=csv.writer(f); w.writerow(['任务时间_秒','物理时间_秒']); w.writerows([[0.,2.31],[.02,2.33]])
  trace=folder/'执行器请求与实际.csv'
  fields=['物理时间_秒','无人机1请求总推力_牛','无人机1限幅后总推力_牛','无人机1实际总推力_牛']
  fields += [f'无人机1{kind}力矩{axis}_牛米' for kind in ['请求','限幅后','实际'] for axis in 'XYZ']
  first=[2.31,4.,4.,4.,0.,0.,0.,0.,0.,0.,0.,0.,0.]
  rows=[first,[2.32,4.,4.,4.,2. if clip else 1.,0.,0.,1.,0.,0.,.7,0.,0.], first.copy()]
  rows[-1][0]=2.33
  with trace.open('w',encoding='utf-8-sig',newline='') as f:
   w=csv.writer(f); w.writerow(fields); w.writerows([rows[0],rows[-1]] if missing else rows)

 def test_reports_torque_clip_without_force_clip(self):
  with tempfile.TemporaryDirectory() as tmp:
   p=Path(tmp);self.make_trace(p,clip=True)
   report=actuator_coverage(p,np.array([0.,.02]),1,.01)
   self.assertTrue(report['覆盖完整'])
   self.assertEqual(report['总推力限幅周期数'],0)
   self.assertEqual(report['力矩限幅周期数'],1)

 def test_missing_intermediate_record_fails(self):
  with tempfile.TemporaryDirectory() as tmp:
   p=Path(tmp);self.make_trace(p,missing=True)
   self.assertFalse(actuator_coverage(p,np.array([0.,.02]),1,.01)['覆盖完整'])

if __name__=='__main__':
 unittest.main()
