
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import unittest
from transport_view import follow_actual_payload
class ViewTests(unittest.TestCase):
    def test_follow_camera_preserves_original_view_and_world(self):
        original={'Visualization Manager':{'Global Options':{'Fixed Frame':'simulator'},'Views':{'Current':{'Target Frame':'<Fixed Frame>','Focal Point':{'X':1,'Y':2,'Z':3},'Distance':4}}}}
        result=follow_actual_payload(original)
        self.assertEqual(original['Visualization Manager']['Views']['Current']['Target Frame'],'<Fixed Frame>')
        self.assertEqual(result['Visualization Manager']['Global Options']['Fixed Frame'],'simulator')
        view=result['Visualization Manager']['Views']['Current']
        self.assertEqual(view['Target Frame'],'transport_camera')
        self.assertEqual(view['Focal Point'],{'X':0.,'Y':0.,'Z':0.})
        self.assertGreaterEqual(view['Distance'],6.)
if __name__=='__main__':unittest.main()
