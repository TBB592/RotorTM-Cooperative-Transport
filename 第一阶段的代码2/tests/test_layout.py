
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import unittest,tempfile
from pathlib import Path
from project_paths import source_file,ROOT
from data_paths import group_path,new_run_directory
class LayoutTests(unittest.TestCase):
    def test_control_source_is_classified_and_resolvable(self):
        self.assertEqual(source_file('control_candidates.py'),ROOT/'src/control/control_candidates.py')
        self.assertTrue(source_file('control_candidates.py').is_file())
    def test_data_groups_preserve_run_numbers(self):
        with tempfile.TemporaryDirectory() as tmp:
            a=new_run_directory(tmp,'箱体测试');b=new_run_directory(tmp,'箱体测试')
            self.assertEqual(a.parent,Path(tmp)/'01_箱体研究/箱体测试')
            self.assertTrue(a.name.startswith('第0001次'));self.assertTrue(b.name.startswith('第0002次'))
            self.assertEqual(group_path(tmp,'箱体测试'),a.parent)
