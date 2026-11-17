import sys,tempfile,json,unittest
from pathlib import Path
for root in Path(__file__).resolve().parents:
    if (root/'project_paths.py').exists():sys.path.insert(0,str(root));break
from project_paths import ROOT
from simple_results import publish_run

class SimpleResultTests(unittest.TestCase):
    def source(self,base,group='箱体实验',failure=None):
        p=base/'01_箱体研究'/group/'第0001次_2026年11月10日_12时00分00秒';p.mkdir(parents=True)
        (p/'中文采样数据.csv').write_bytes(b't,x\n0,1\n')
        (p/'01_轨迹.png').write_bytes(b'example-image')
        (p/'结果摘要.json').write_text(json.dumps({'异常':failure,'样本数':1}),encoding='utf-8')
        (p/'初始参数与来源.json').write_text(json.dumps({'任务':{'类型':'八字绕行—返回起点—保持'},'非理想条件':'ideal'}),encoding='utf-8')
        (p/'NMPC失败现场.json').write_text('{}',encoding='utf-8')
        return p
    def test_numbering_is_global_and_republishing_is_idempotent(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);a=self.source(root,'A');b=self.source(root,'B')
            x=publish_run(a,data_root=root);y=publish_run(b,data_root=root)
            self.assertEqual(x.parent,root/'八字运输实验/理想条件')
            self.assertTrue(x.name.startswith('第0001次_'));self.assertTrue(y.name.startswith('第0002次_'))
            self.assertEqual(publish_run(a,data_root=root),x)
            self.assertEqual({p.name for p in x.iterdir()},{'数据表格','图片','详细记录','实验说明.md'})
    def test_raw_bytes_and_failure_evidence_survive(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);p=self.source(root,failure='Maximum_Iterations_Exceeded')
            before=(p/'中文采样数据.csv').read_bytes();out=publish_run(p,data_root=root)
            self.assertEqual((out/'数据表格/中文采样数据.csv').read_bytes(),before)
            self.assertEqual((p/'中文采样数据.csv').read_bytes(),before)
            self.assertIn('Maximum_Iterations_Exceeded',(out/'实验说明.md').read_text(encoding='utf-8'))
            self.assertTrue((out/'详细记录/NMPC失败现场.json').exists())
    def test_late_analysis_adds_images_without_new_experiment(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);p=self.source(root);out=publish_run(p,data_root=root)
            (p/'19_扰动估计.png').write_bytes(b'later-image')
            self.assertEqual(publish_run(p,data_root=root),out)
            self.assertTrue((out/'图片/19_扰动估计.png').exists())
    def test_hook_is_opt_in_for_external_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);p=self.source(root)
            self.assertIsNone(publish_run(p));self.assertFalse((root/'.实验目录映射.json').exists())
    def test_manual_edits_are_not_silently_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);p=self.source(root);out=publish_run(p,data_root=root)
            (out/'数据表格/中文采样数据.csv').write_text('user edit',encoding='utf-8')
            with self.assertRaises(RuntimeError):publish_run(p,data_root=root)
            self.assertEqual((out/'数据表格/中文采样数据.csv').read_text(encoding='utf-8'),'user edit')
    def test_new_experiment_automatically_reserves_a_simple_folder(self):
        from data_paths import new_run_directory
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'.简洁目录启用.json').write_text('{}',encoding='utf-8')
            raw=new_run_directory(root,'箱体自动测试')
            views=[p for p in root.glob('*/*/第*次_*') if (p/'实验说明.md').exists()]
            self.assertEqual(len(views),1)
            self.assertIn('状态未记录',(views[0]/'实验说明.md').read_text(encoding='utf-8'))
            self.assertTrue(raw.exists())
    def test_different_conditions_share_one_trajectory_experiment(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);a=self.source(root,'A');b=self.source(root,'B')
            c=json.loads((b/'初始参数与来源.json').read_text(encoding='utf-8'));c['非理想条件']='mass_bias'
            (b/'初始参数与来源.json').write_text(json.dumps(c),encoding='utf-8')
            x=publish_run(a,data_root=root);y=publish_run(b,data_root=root)
            self.assertEqual(x.parent.parent,y.parent.parent)
            self.assertEqual(y.parent.name,'未知增重15%')
            self.assertTrue(y.name.startswith('第0001次_'))
    def test_core_manifest_keeps_only_core_pictures_in_default_folder(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);p=self.source(root);out=publish_run(p,data_root=root)
            (p/'核心01_路线.png').write_bytes(b'core-image')
            (p/'核心图表清单.json').write_text(json.dumps({'图片':['核心01_路线.png']}),encoding='utf-8')
            self.assertEqual(publish_run(p,data_root=root),out)
            self.assertEqual([q.name for q in (out/'图片').iterdir()],['核心01_路线.png'])
            self.assertEqual((out/'详细记录/历史诊断图/01_轨迹.png').read_bytes(),b'example-image')
            self.assertTrue((p/'01_轨迹.png').exists())
    def test_interrupted_archive_can_resume_with_a_consistent_manifest(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);p=self.source(root);out=publish_run(p,data_root=root)
            destination=out/'详细记录/历史诊断图/01_轨迹.png';destination.parent.mkdir(parents=True)
            (out/'图片/01_轨迹.png').rename(destination)
            (p/'核心图表清单.json').write_text(json.dumps({'图片':[]}),encoding='utf-8')
            publish_run(p,data_root=root)
            manifest=json.loads((out/'详细记录/文件来源与校验.json').read_text(encoding='utf-8'))
            self.assertTrue(all((out/k).exists() for k in manifest['文件']))

if __name__=='__main__':unittest.main()
