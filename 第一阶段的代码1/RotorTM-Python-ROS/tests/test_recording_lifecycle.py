import unittest,sys,os,time,tempfile,subprocess
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rotor_tm_sim/src/rotor_tm_sim'))
from recording_lifecycle import GracefulStop
class RecorderTests(unittest.TestCase):
 @unittest.skipIf(os.name=='nt','POSIX ROS recorder lifecycle')
 def test_real_child_receives_single_interrupt_when_cleanup_called_twice(self):
  with tempfile.TemporaryDirectory() as d:
   ready=Path(d)/'ready';count=Path(d)/'count'
   code="import signal,time,sys;from pathlib import Path;signal.signal(signal.SIGINT,lambda s,f:Path(sys.argv[2]).open('a').write('1'));Path(sys.argv[1]).touch();time.sleep(1.5)"
   p=subprocess.Popen([sys.executable,'-c',code,str(ready),str(count)],start_new_session=True)
   try:
    deadline=time.monotonic()+5
    while not ready.exists() and time.monotonic()<deadline:time.sleep(.01)
    self.assertTrue(ready.exists());stop=GracefulStop(p);stop();stop();p.wait(timeout=5)
    self.assertEqual(count.read_text(),'1')
   finally:
    if p.poll() is None:p.kill();p.wait()
