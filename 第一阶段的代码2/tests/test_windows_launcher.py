import os,subprocess,tempfile,unittest
from pathlib import Path
BASE=Path(__file__).resolve().parents[1]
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
