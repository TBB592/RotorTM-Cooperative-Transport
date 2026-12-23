"""Timing sensitivity on an isolated worker. Only this process changes affinity."""
from pathlib import Path
import sys
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
import psutil
from joint_timing import run,OUT

if __name__=='__main__':
    p=psutil.Process()
    available=p.cpu_affinity()
    cpu=available[min(2,len(available)-1)]
    path=OUT/'亲和性复核'
    path.mkdir(exist_ok=True)
    with (path/'运行说明.txt').open('w',encoding='utf8') as f:
        f.write(f'同一进程依次回放，不改变其他进程、调度优先级和系统设置。可用处理器 {available}，固定逻辑处理器 {cpu}。\n')
    try:
        p.cpu_affinity([cpu])
        for i in range(2):
            run('裕度',7246,1,'亲和性复核/第'+str(i+1)+'次')
    finally:
        p.cpu_affinity(available)
