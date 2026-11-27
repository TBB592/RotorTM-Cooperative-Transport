import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_paths
from large_transport_replay import load_record, write_replay

class ReplayTests(unittest.TestCase):
    @staticmethod
    def trial(root, times=(0,.05), error=None):
        payload = [1, 2, 3, 1, 0, 0, 0]
        vehicles = ([4,5,6,1,0,0,0], [7,8,9,1,0,0,0], [11,12,13,1,0,0,0])
        axes='XYZ'
        qfields=['qw','qx','qy','qz']
        header = ['任务时间_秒', *(f'载荷实际{a}_米' for a in axes), *(f'载荷四元数{q}_无量纲' for q in qfields)]
        header.extend(f'载荷参考{a}_米' for a in axes)
        for i in range(1,4):
            header.extend([*(f'无人机{i}位置{a}_米' for a in axes), *(f'无人机{i}四元数{q}_无量纲' for q in qfields)])
        with (root/'中文采样数据.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(header)
            for t in times: w.writerow([t,*payload,90,91,92,*sum((list(v) for v in vehicles),[])])
        (root/'初始参数与来源.json').write_text(json.dumps({
            '任务':{'总任务时间_秒':.05,'环境':{}},
            '真实参数组':{'几何':{'箱体尺寸_米':[4,3,1],'无人机展开尺寸_米':[3,3,1],
                '几何中心相对质心_米':[0,0,0], '吊点相对质心_米':[[0,0,0],[0,1,0],[1,0,0]]}},
            '实际生效参数':{'真实生效参数':{'吊点相对质心_米':[[0.1,0,0],[0,1,0],[1,0,0]],'绳长_米':[5,5,5]}}
        },ensure_ascii=False),encoding='utf-8')
        (root/'结果摘要.json').write_text(json.dumps({'异常':error},ensure_ascii=False),encoding='utf-8')
        return root

    def test_uses_actual_state_and_effective_geometry(self):
        with tempfile.TemporaryDirectory() as tmp:
            data=load_record(self.trial(Path(tmp)))
            self.assertEqual(data['frames'][0][:8],[0.,1.,2.,3.,1.,0.,0.,0.])
            self.assertEqual(data['reference'][0],[90.,91.,92.])
            self.assertEqual(data['anchors'][0],[.1,0.,0.])
            self.assertTrue(data['complete'])

    def test_failure_and_old_measurements_are_retained(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=self.trial(Path(tmp),error='</script>未完成')
            original=(root/'中文采样数据.csv').read_bytes()
            output=write_replay(root)
            self.assertIn('未完成', output.read_text(encoding='utf-8'))
            self.assertNotIn('</script>未完成', output.read_text(encoding='utf-8'))
            self.assertEqual(original,(root/'中文采样数据.csv').read_bytes())
            self.assertFalse(load_record(root)['complete'])

    def test_refuses_duplicated_times(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError, '递增'):
                load_record(self.trial(Path(tmp),(0,0)))

if __name__=='__main__':
    unittest.main()
