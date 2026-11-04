"""Stop only recorder binaries whose output path belongs to this completed batch."""
from pathlib import Path
import os,sys,json,signal,time
folder=Path(sys.argv[1]).resolve();records=[]
for d in Path('/proc').iterdir():
 if not d.name.isdigit() or int(d.name)==os.getpid():continue
 try:args=(d/'cmdline').read_bytes().split(b'\x00');args=[x.decode('utf-8') for x in args if x]
 except (OSError,UnicodeError):continue
 if not args or args[0]!='/opt/ros/noetic/lib/rosbag/record' or '-O' not in args:continue
 target=Path(args[args.index('-O')+1]).resolve()
 if folder not in target.parents:continue
 case=next((p for p in target.parents if (p/'配置与运行状态.json').exists()),None)
 if case is None:continue
 pid=int(d.name);os.kill(pid,signal.SIGINT);records.append({'PID':pid,'输出路径':str(target.relative_to(folder)),'动作':'向该批次残留录制二进制发送一次SIGINT；未干预仿真状态'})
 time.sleep(.1)
(folder/'残留录制进程关闭记录.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8');print('closed',len(records))
