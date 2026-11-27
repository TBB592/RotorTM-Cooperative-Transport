import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import project_paths
from scene_configuration import headless_arguments
class SceneConfigurationTests(unittest.TestCase):
 def test_headless_keeps_true_estimated_profiles_and_experiment(self):
  base=Path('/project');s={'控制器':'spread_inner_bounded','非理想条件':'local_imu_delay','随机种子':73,'物理积分步_秒':.005,'任务类型':'山地圆柱','参数配置':'params/estimate.json','真实参数配置':'params/truth.json','研究实验配置':'params/actuator.json'}
  a=headless_arguments(s,{'完整八字圈数':2},base)
  self.assertEqual(a.experiment,str(base/'params/actuator.json'));self.assertEqual(a.profile,str(base/'params/estimate.json'));self.assertEqual(a.plant_profile,str(base/'params/truth.json'));self.assertEqual(a.mission,'mountain');self.assertEqual(a.seed,73);self.assertEqual(a.condition,'local_imu_delay')
 def test_no_experiment_stays_none(self):
  s={'控制器':'spread_integral','非理想条件':'ideal','随机种子':0,'物理积分步_秒':.005,'任务类型':'八字'};a=headless_arguments(s,{'完整八字圈数':2},Path('/project'));self.assertIsNone(a.experiment);self.assertEqual(a.profile,a.plant_profile);self.assertEqual(a.laps,2)
if __name__=='__main__':unittest.main()
