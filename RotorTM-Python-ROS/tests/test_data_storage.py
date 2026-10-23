import sys,tempfile,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from data_paths import new_run_directory

class DataStorageTests(unittest.TestCase):
    def test_repeated_runs_never_overwrite_existing_data(self):
        with tempfile.TemporaryDirectory() as d:
            a=new_run_directory(Path(d),'circle');(a/'marker.txt').write_text('original')
            b=new_run_directory(Path(d),'circle')
            self.assertNotEqual(a,b)
            self.assertEqual((a/'marker.txt').read_text(),'original')
            self.assertEqual(a.parent,Path(d)/'circle')
            self.assertTrue(b.is_dir())
