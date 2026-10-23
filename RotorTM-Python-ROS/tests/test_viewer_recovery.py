import os,subprocess,tempfile,unittest,re
from pathlib import Path

class ViewerRecoveryTests(unittest.TestCase):
    def run_case(self,busy,sim_alive=True):
        root=Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as d:
            d=Path(d);(d/'env.sh').write_text('')
            for name in ['start-rotortm.sh','show-rviz.sh']:
                source=root/name
                if source.exists():
                    text=re.sub(r'^source .*rotortm-env.sh.*$',lambda m:'source '+str(d/'env.sh'),source.read_text(),flags=re.M)
                    (d/name).write_text(text)
            commands={'flock':'#!/bin/bash\nif [[ "$2" == "9" && "$BUSY" == "1" ]]; then exit 1; fi\nexit 0\n',
                      'python':'#!/bin/bash\n[[ "${@: -1}" == "/sim" && "$SIM_ALIVE" == "1" ]]\n',
                      'roslaunch':'#!/bin/bash\nprintf "%s\\n" "$*" >> "$CALLS"\n'}
            for name,text in commands.items():
                f=d/name;f.write_text(text);f.chmod(0o755)
            env=dict(os.environ,PATH=str(d)+':'+os.environ['PATH'],CALLS=str(d/'calls'),BUSY=str(int(busy)),SIM_ALIVE=str(int(sim_alive)))
            r=subprocess.run(['bash',str(d/'start-rotortm.sh')],env=env,capture_output=True,text=True,timeout=8)
            self.assertEqual(r.returncode,0,r.stderr)
            calls=(d/'calls').read_text() if (d/'calls').exists() else ''
            if sim_alive:
                self.assertIn('rviz.launch',calls)
                self.assertNotIn('editable_launch.launch',calls)
            else:
                self.assertIn('editable_launch.launch',calls)
    def test_active_simulator_recovers_viewer_without_restarting_sim(self):self.run_case(False)
    def test_busy_scene_lock_can_still_recover_viewer(self):self.run_case(True)

    def test_missing_simulator_starts_fresh_scene(self):self.run_case(False,False)
