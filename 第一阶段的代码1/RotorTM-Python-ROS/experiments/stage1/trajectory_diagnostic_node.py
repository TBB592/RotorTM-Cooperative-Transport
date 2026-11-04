import sys,runpy,importlib.util
from pathlib import Path
live=Path('/root/rotortm_ws/src/RotorTM/rotor_tm_traj/traj')
sys.path.insert(0,str(live))
source=Path(sys.argv[1]);spec=importlib.util.spec_from_file_location('traj',source)
module=importlib.util.module_from_spec(spec);sys.modules['traj']=module;spec.loader.exec_module(module)
sys.argv=[str(live/'traj_node.py')]
runpy.run_path(str(live/'traj_node.py'),run_name='__main__')