import sys,tempfile,csv,json,hashlib,unittest
from pathlib import Path
for root in Path(__file__).resolve().parents:
    if (root/'project_paths.py').exists():sys.path.insert(0,str(root));break
from project_paths import ROOT
from core_charts import render_core,display_unit

class CoreChartTests(unittest.TestCase):
    def test_display_units_preserve_physical_dimensions(self):
        self.assertEqual(display_unit('位置误差'),('毫米',1000.))
        self.assertEqual(display_unit('中心距离'),('厘米',100.))
        self.assertEqual(display_unit('推力'),('牛',1.))
    def test_render_is_read_only_and_does_not_invent_missing_uav_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);source=p/'中文采样数据.csv'
            columns=['任务时间_秒']+['载荷'+kind+a+'_米' for kind in ['实际','参考'] for a in 'XYZ']
            with source.open('w',encoding='utf-8-sig',newline='') as f:
                w=csv.writer(f);w.writerow(columns);w.writerows([[0,0,0,0,0,0,0],[1,1.001,0,0,1,0,0],[2,0,0,0,0,0,0]])
            before=hashlib.sha256(source.read_bytes()).hexdigest()
            result=render_core(p)
            self.assertEqual(len(result['图片']),2)
            self.assertEqual(hashlib.sha256(source.read_bytes()).hexdigest(),before)
            self.assertTrue(all((p/n).exists() for n in result['图片']))
            self.assertFalse(any('无人机' in n for n in result['图片']))
            self.assertAlmostEqual(result['位置误差RMSE_米'],(.001**2/3)**.5)
    def test_one_row_is_reported_not_drawn_as_a_complete_trajectory(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);(p/'中文采样数据.csv').write_text('任务时间_秒,载荷实际X_米\n0,0\n',encoding='utf-8-sig')
            result=render_core(p)
            self.assertEqual(result['图片'],[])
            self.assertIn('不足',result['状态'])

if __name__=='__main__':unittest.main()
