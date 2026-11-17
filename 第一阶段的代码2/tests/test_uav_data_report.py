
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import unittest
import numpy as np
from uav_data_report import build_uav_columns,register_plot_font


class UAVReportTests(unittest.TestCase):
    def test_old_matplotlib_font_registration(self):
        from types import SimpleNamespace
        manager=SimpleNamespace(ttflist=[])
        api=SimpleNamespace(fontManager=manager,createFontList=lambda paths:['registered:'+paths[0]])
        register_plot_font(api,'test-font.ttf')
        self.assertEqual(manager.ttflist,['registered:test-font.ttf'])
    def test_derived_units_and_raw_columns_are_preserved(self):
        c={}
        for group,unit in [('位置','米'),('速度','米每秒'),('角速度','弧度每秒'),('力矩指令','牛米')]:
            for axis in 'XYZ':c['无人机1'+group+axis+'_'+unit]=np.zeros(3)
        c['无人机1速度X_米每秒']=np.ones(3)*3
        c['无人机1速度Y_米每秒']=np.ones(3)*4
        for axis,value in zip(['qw','qx','qy','qz'],[np.sqrt(.75),0,.5,0]):
            c['无人机1四元数'+axis+'_无量纲']=np.ones(3)*value
        c['无人机1推力指令_牛']=np.ones(3)*6
        c['无人机1消息年龄_秒']=np.zeros(3)
        out=build_uav_columns(np.arange(3),c,1,10)
        np.testing.assert_allclose(out['无人机1速度大小_米每秒'],5)
        np.testing.assert_allclose(out['无人机1机体倾角_度'],60)
        np.testing.assert_allclose(out['无人机1名义推力余量比例'],.4)
        for key,value in c.items():np.testing.assert_array_equal(out[key],value)

    def test_missing_limit_is_not_reported_as_zero(self):
        c={'无人机1四元数qw_无量纲':np.ones(2)}
        for a in ['qx','qy','qz']:c['无人机1四元数'+a+'_无量纲']=np.zeros(2)
        for group,unit in [('速度','米每秒'),('角速度','弧度每秒'),('力矩指令','牛米')]:
            for axis in 'XYZ':c['无人机1'+group+axis+'_'+unit]=np.zeros(2)
        out=build_uav_columns(np.arange(2),c,1,None)
        self.assertNotIn('无人机1名义推力余量比例',out)
