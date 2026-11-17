import sys,unittest,tempfile,csv,json
from pathlib import Path
from unittest.mock import patch
import numpy as np
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r));import project_paths
from transport_acceptance import assess
class IntegrityTests(unittest.TestCase):
 def check_times(self,times,render=True,publish=True):
  with tempfile.TemporaryDirectory() as tmp:
   d=Path(tmp);h=['任务时间_秒']+['载荷实际'+a+'_米' for a in 'XYZ']+['载荷参考'+a+'_米' for a in 'XYZ']+['载荷实际速度'+a+'_米每秒' for a in 'XYZ']+['载荷四元数'+a+'_无量纲' for a in ['qw','qx','qy','qz']]
   with (d/'中文采样数据.csv').open('w',encoding='utf-8',newline='') as f:
    w=csv.writer(f);w.writerow(h)
    for t in times:w.writerow([t]+[0]*9+[1,0,0,0])
   for name,v in [('初始参数与来源.json',{'任务':{'总任务时间_秒':6.},'记录采样周期_秒':.05}),('结果摘要.json',{'异常':None}),('原生物理推进记录.json',{'事件':[]})]:(d/name).write_text(json.dumps(v),encoding='utf-8')
   with patch('core_charts.render_core') as drawing,patch('simple_results.publish_safely') as publishing:
    result=assess(d,render=render,publish=publish)
    if not render:drawing.assert_not_called()
    if not publish:publishing.assert_not_called()
    return result
 def test_batch_mode_does_not_redraw(self):self.assertTrue(self.check_times(np.arange(121)*.05,render=False)['终点条件通过'])
 def test_batch_can_skip_republishing(self):self.assertTrue(self.check_times(np.arange(121)*.05,render=False,publish=False)['终点条件通过'])
 def test_full_record_passes(self):self.assertTrue(self.check_times(np.arange(121)*.05)['终点条件通过'])
 def test_truncated_record_cannot_pass(self):self.assertFalse(self.check_times([5.95,6.])['终点条件通过'])
 def test_missing_samples_cannot_pass(self):self.assertFalse(self.check_times([0.,3.,6.])['终点条件通过'])
 def test_reversed_timestamps_cannot_pass(self):
  t=list(np.arange(121)*.05);t[90],t[91]=t[91],t[90];self.assertFalse(self.check_times(t)['终点条件通过'])
 def test_empty_record_is_recorded_failure(self):self.assertFalse(self.check_times([])['终点条件通过'])
if __name__=='__main__':unittest.main()
