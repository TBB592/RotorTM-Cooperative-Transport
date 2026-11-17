"""Use the existing Hyper-V host clock during a run; no RotorTM patches."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
from pathlib import Path
import json,os,subprocess,time

def _is_wsl():
    f=Path('/proc/sys/kernel/osrelease')
    return f.exists() and 'microsoft' in f.read_text().lower()

def _acquire_lock():
    import fcntl
    lock=open('/tmp/rotortm-system-clock.lock','a+')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close();raise RuntimeError('已有RotorTM实验管理WSL时钟，请先结束已有实验')
    return lock

def _service_active():
    result=subprocess.run(['systemctl','is-active','systemd-timesyncd.service'],capture_output=True,text=True)
    if result.returncode not in (0,3):raise RuntimeError('无法核对Ubuntu时间服务状态，未启动实验：'+result.stderr)
    return result.returncode==0

def _set_service(active):
    subprocess.run(['systemctl','start' if active else 'stop','systemd-timesyncd.service'],check=True,capture_output=True,text=True)

def _align_hyperv():
    name=Path('/sys/class/ptp/ptp0/clock_name')
    if not name.exists() or name.read_text().strip()!='hyperv':
        raise RuntimeError('缺少已确认的Hyper-V宿主时钟/dev/ptp0，拒绝猜测系统时间')
    fd=os.open('/dev/ptp0',os.O_RDONLY)
    try:
        clock_id=((~fd)<<3)|3
        before=time.time()-time.clock_gettime(clock_id)
        # Exactly one pre-run alignment to the existing host-provided clock.
        # No time transformation or state reconstruction occurs inside RotorTM.
        if abs(before)>.001:time.clock_settime(time.CLOCK_REALTIME,time.clock_gettime(clock_id))
        after=time.time()-time.clock_gettime(clock_id)
        if abs(after)>.02:raise RuntimeError('对齐宿主时间后残差超过20毫秒，未启动实验')
        return {'来源':'/dev/ptp0，clock_name=hyperv','校时前相差_秒':before,'校时后相差_秒':after}
    finally:os.close(fd)

def interruption_handler(signum,frame):
    raise KeyboardInterrupt('收到终端结束信号%d，清理进程并恢复时钟服务'%signum)

class WslClockSession:
    def __init__(self,enabled=True):
        self.enabled=enabled;self.lock=None;self.was_active=None;self.stopped=False;self.record_path=None
        self.record={'策略':'仿真期间只使用Hyper-V宿主时间；暂停Ubuntu NTP，退出恢复原状态','已启用':False}
    def attach(self,path):
        self.record_path=Path(path);self.save()
    def save(self):
        if self.record_path:self.record_path.write_text(json.dumps(self.record,ensure_ascii=False,indent=2),encoding='utf-8')
    def __enter__(self):
        if not self.enabled or not _is_wsl():
            self.record['策略']='未管理系统时钟（诊断选项或非WSL环境）';return self
        try:
            self.lock=_acquire_lock();self.was_active=_service_active()
            self.record['实验前UbuntuNTP运行']=self.was_active
            if self.was_active:
                # Mark before calling stop so partial failures still restore.
                self.stopped=True;_set_service(False)
            self.record['宿主校时']=_align_hyperv();self.record['已启用']=True
            self.record['退出恢复完成']=False;self.save()
            return self
        except BaseException:
            self.__exit__(None,None,None);raise
    def __exit__(self,exc_type,exc,tb):
        try:
            if self.stopped:
                _set_service(True);self.stopped=False
            self.record['退出恢复完成']=True
            self.record['实验前UbuntuNTP运行']=self.was_active
            self.save()
        finally:
            if self.lock:self.lock.close();self.lock=None
        return False
