import sys,tempfile,csv,json,hashlib,unittest
from pathlib import Path
for root in Path(__file__).resolve().parents:
    if (root/'project_paths.py').exists():sys.path.insert(0,str(root));break
from project_paths import ROOT
from individual_charts import export_individual
import numpy as np

class IndividualTests(unittest.TestCase):
    def test_each_recorded_aircraft_gets_its_own_plot_with_correct_units(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);c={'任务时间_秒':np.array([0.,1.,2.])}
            for i in [1,2]:
                for group,unit in [('位置','米'),('速度','米每秒'),('角速度','弧度每秒'),('力矩指令','牛米')]:
                    for a in 'XYZ':c['无人机%d%s%s_%s'%(i,group,a,unit)]=np.ones(3)*(.001 if group=='力矩指令' else 0.)
                for a,value in [('qw',1.),('qx',0.),('qy',0.),('qz',0.)]:c['无人机%d四元数%s_无量纲'%(i,a)]=np.ones(3)*value
                c['无人机%d推力指令_牛'%i]=np.ones(3)*10
            for group in ['实际','参考']:
                for a in 'XYZ':c['载荷'+group+a+'_米']=np.zeros(3)
            result=export_individual(p,c,{},save=None)
            self.assertTrue((p/'整体08_三维协同轨迹.png').exists())
            self.assertEqual(len(result['单机图片']),2)
            self.assertEqual(set(result['单机摘要']),{'1','2'})
            self.assertAlmostEqual(result['单机摘要']['1']['力矩模峰值_毫牛米'],np.sqrt(3))
            self.assertTrue(all((p/name).exists() for name in result['单机图片']))

if __name__=='__main__':unittest.main()
