
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import os,subprocess,tempfile,unittest
from pathlib import Path
BASE=PROJECT_ROOT
class WindowsLauncherTests(unittest.TestCase):
    def test_bootstrap_is_ascii_to_avoid_console_codepage_parsing(self):
        self.assertTrue((BASE/'启动RotorTM.cmd').read_bytes().isascii(),'CMD bootstrap must not depend on decoding Chinese UTF-8 source')
    @unittest.skipUnless(os.name=='nt','Windows CMD integration')
    def test_default_entry_dispatches_wsl_without_parser_errors(self):
        with tempfile.TemporaryDirectory() as tmp:
            stub=Path(tmp)/'wsl.cmd'
            stub.write_bytes(b'@echo off\r\necho WSL_DISPATCH_OK %*\r\nexit /b 0\r\n')
            env=dict(os.environ);env['PATH']=tmp+os.pathsep+env['PATH'];env['LAUNCHER_UNDER_TEST']=str(BASE/'启动RotorTM.cmd')
            driver=Path(tmp)/'driver.cmd'
            driver.write_bytes(b'@echo off\r\nchcp 936 >nul\r\ncall "%LAUNCHER_UNDER_TEST%"\r\n')
            result=subprocess.run(['cmd.exe','/d','/c',str(driver)],input='\n',capture_output=True,encoding='utf-8',errors='replace',env=env,timeout=15)
            text=result.stdout+result.stderr
            self.assertIn('WSL_DISPATCH_OK',text)
            self.assertNotIn('is not recognized',text)
            self.assertNotIn('cannot find the path',text.lower())
if __name__=='__main__':unittest.main()
