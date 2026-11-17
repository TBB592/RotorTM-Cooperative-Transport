
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import unittest
from unittest.mock import patch,MagicMock
from wsl_clock_session import WslClockSession

class ClockTests(unittest.TestCase):
    def test_terminal_termination_becomes_cleanup_interrupt(self):
        from wsl_clock_session import interruption_handler
        with self.assertRaises(KeyboardInterrupt):interruption_handler(15,None)

    def test_restores_ntp_on_body_failure(self):
        with patch('wsl_clock_session._is_wsl',return_value=True),patch('wsl_clock_session._acquire_lock',return_value=MagicMock()),patch('wsl_clock_session._service_active',return_value=True),patch('wsl_clock_session._set_service') as service,patch('wsl_clock_session._align_hyperv',return_value={'校时后相差_秒':0}):
            with self.assertRaisesRegex(RuntimeError,'experiment failed'):
                with WslClockSession():raise RuntimeError('experiment failed')
            self.assertEqual([c.args[0] for c in service.call_args_list],[False,True])
    def test_does_not_enable_previously_stopped_service(self):
        with patch('wsl_clock_session._is_wsl',return_value=True),patch('wsl_clock_session._acquire_lock',return_value=MagicMock()),patch('wsl_clock_session._service_active',return_value=False),patch('wsl_clock_session._set_service') as service,patch('wsl_clock_session._align_hyperv',return_value={}):
            with WslClockSession():pass
            service.assert_not_called()
    def test_failed_alignment_restores_service_and_propagates(self):
        with patch('wsl_clock_session._is_wsl',return_value=True),patch('wsl_clock_session._acquire_lock',return_value=MagicMock()),patch('wsl_clock_session._service_active',return_value=True),patch('wsl_clock_session._set_service') as service,patch('wsl_clock_session._align_hyperv',side_effect=RuntimeError('no PHC')):
            with self.assertRaisesRegex(RuntimeError,'no PHC'):
                with WslClockSession():self.fail('unsafe body must not run')
            self.assertEqual([c.args[0] for c in service.call_args_list],[False,True])
    def test_non_wsl_does_not_change_clock(self):
        with patch('wsl_clock_session._is_wsl',return_value=False),patch('wsl_clock_session._set_service') as service,patch('wsl_clock_session._align_hyperv') as align:
            with WslClockSession():pass
            service.assert_not_called();align.assert_not_called()
if __name__=='__main__':unittest.main()
