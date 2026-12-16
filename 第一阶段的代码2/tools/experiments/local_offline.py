"""Windows offline adapter. No ROS nodes, publishing or ROS timing."""
import sys
from types import ModuleType, SimpleNamespace
from pathlib import Path

def install():
    root=Path(__file__).resolve().parents[2]
    sys.path.insert(0,str(root))
    import project_paths
    from literature_basis import SOURCE
    for package in ['rotor_tm_utils','rotor_tm_control','rotor_tm_sim']:
        sys.path.insert(0,str(SOURCE/package/'src'))
    class Wrench:
        def __init__(self):
            self.force=SimpleNamespace(x=0.,y=0.,z=0.)
            self.torque=SimpleNamespace(x=0.,y=0.,z=0.)
    class Unsupported:
        def __init__(self,*args,**kwargs):
            raise RuntimeError('Offline only')
    for name,labels in [('rospy',''),('rotor_tm_utils.rosutilslib',''),
                        ('geometry_msgs.msg','Wrench PoseStamped'),('visualization_msgs.msg','MarkerArray Marker'),
                        ('nav_msgs.msg','Odometry Path'),('sensor_msgs.msg','Imu'),('rotor_tm_msgs.msg','RPMCommand FMCommand')]:
        m=ModuleType(name)
        for label in labels.split():
            setattr(m,label,Wrench if label=='Wrench' else Unsupported)
        sys.modules[name]=m

if __name__=='__main__' or __name__=='__mp_main__':
    install()
    import eq_probe as probe

def execute(job):
    probe.initial=initial
    return probe.simulate(job)

def setup(cache):
    global initial
    initial=cache

if __name__=='__main__':
    import multiprocessing as mp
    import json
    batch=sys.argv[1]
    out=probe.ROOT.parent/'报告/协同抗扰_20261215'
    tasks=json.loads((out/('参数_'+batch+'.json')).read_text(encoding='utf8'))
    index=int(sys.argv[2])
    dest=out/('本地筛查_'+batch+'_'+str(index)+'.json')
    if dest.exists():
        raise FileExistsError(dest)
    task=tasks[index]
    setup({task[0]:probe.preload(task[0])})
    rows=[execute(task)]
    dest.write_text(json.dumps(rows,ensure_ascii=False),encoding='utf8')
