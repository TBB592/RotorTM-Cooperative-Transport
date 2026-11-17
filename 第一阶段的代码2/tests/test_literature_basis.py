
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import unittest
from literature_basis import validate_inertia,scenario_spec

class LiteratureBasisTests(unittest.TestCase):
    def test_upstream_example_is_not_automatically_physically_valid(self):
        with self.assertRaisesRegex(ValueError,'主惯量'):
            validate_inertia({'Ixx':.000601,'Iyy':.000589,'Izz':.01076})
        validate_inertia({'Ixx':.004053,'Iyy':.000013225,'Izz':.004053})

    def test_scenarios_are_explicit_not_fixed_three(self):
        self.assertEqual([scenario_spec(k)['n'] for k in ['single_point','dual_bar','triple_rigid']],[1,2,3])
        with self.assertRaises(ValueError):scenario_spec('automatic_best')

if __name__=='__main__':unittest.main()
