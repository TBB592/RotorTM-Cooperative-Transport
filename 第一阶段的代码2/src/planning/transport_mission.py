"""External trajectory references only; never a replacement dynamics model."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import numpy as np

class TransportMission:
    def __init__(self, distance=20., corner=5., speed=1., acceleration=1., hold=5.):
        vals=np.asarray([distance,corner,speed,acceleration,hold],float)
        if not np.isfinite(vals).all() or min(vals[:4])<=0 or hold<0 or corner>=distance:
            raise ValueError('距离、拐角尺度、速度、加速度须为有限正数，拐角尺度小于单边距离；保持时间非负')
        self.request=vals.tolist();self.hold=float(hold)
        L,R,v=distance,corner,speed
        points=np.array([[0,0,0],[L-R,0,0],[L,R,0],[L,L,0]],float)
        velocities=np.array([[0,0,0],[v,0,0],[0,v,0],[0,0,0]],float)
        self.times=np.array([2*(L-R)/v,1.6*R/v,2*(L-R)/v])
        self.coefficients=[]
        A=np.array([[1,1,1],[3,4,5],[6,12,20]],float)
        for k,T in enumerate(self.times):
            c=np.zeros((6,3));c[0]=points[k];c[1]=velocities[k]*T
            c[3:]=np.linalg.solve(A,np.array([points[k+1]-c[0]-c[1],velocities[k+1]*T-c[1],np.zeros(3)]))
            self.coefficients.append(c)
        # Conservative margin on a dense numerical reference audit, not a proof
        # of continuous-time extrema or coupled-system feasibility.
        samples=[self.sample(t) for t in np.linspace(0,sum(self.times),6001)]
        peakv=max(np.linalg.norm(x[1]) for x in samples)
        peaka=max(np.linalg.norm(x[2]) for x in samples)
        scale=max(1.,peakv/speed,np.sqrt(peaka/acceleration))*1.001
        self.times*=scale
        self.motion_duration=float(sum(self.times));self.duration=self.motion_duration+self.hold
        samples=[self.sample(t) for t in np.linspace(0,self.motion_duration,6001)]
        self.peak_speed=float(max(np.linalg.norm(x[1]) for x in samples))
        self.peak_acceleration=float(max(np.linalg.norm(x[2]) for x in samples))
    def sample(self,t):
        ends=np.cumsum(self.times)
        if t>=ends[-1]:
            c=self.coefficients[-1]
            return c.sum(axis=0),np.zeros(3),np.zeros(3),np.zeros(3)
        k=min(int(np.searchsorted(ends,max(0.,t),side='right')),2)
        T=self.times[k];s=max(0.,t-(ends[k-1] if k else 0.))/T;c=self.coefficients[k]
        result=[]
        for order in range(4):
            value=np.zeros(3)
            for power in range(order,6):
                factor=1
                for j in range(order):factor*=power-j
                value+=c[power]*factor*s**(power-order)/T**order
            result.append(value)
        return tuple(result)
    def summary(self):
        return {'类型':'直线—平滑转弯—直线—保持','单边距离_米':self.request[0],
          '拐角尺度_米':self.request[1],'请求峰值速度_米每秒':self.request[2],
          '加速度限制_米每二次方秒':self.request[3],'终点保持_秒':self.hold,
          '运动时间_秒':float(sum(self.times)),'总任务时间_秒':float(sum(self.times))+self.hold,
          '参考峰值速度_米每秒':self.peak_speed,'参考峰值加速度_米每二次方秒':self.peak_acceleration,
          '峰值计算':'6001点数值检查并留0.1%时间缩放余量，不是严格连续极值或动力学可行性证明',
          '方法':'分段五次Hermite边界插值，C2连续，解析速度/加速度/jerk；不是最小snap优化',
          '注意':'拐角尺度不是恒定圆弧半径；加速度受限时实际参考峰值低于请求值；研究任务非厂商认证'}

def publish_reference(mission,origin,start):
    """Return stop event and thread. Only publish desired states, never actual ones."""
    import threading
    import rospy
    from rotor_tm_msgs.msg import PositionCommand
    publisher=rospy.Publisher('/payload/des_traj',PositionCommand,queue_size=1)
    stop=threading.Event()
    def run():
        while not stop.is_set() and not rospy.is_shutdown():
            p,v,a,j=mission.sample(max(0.,rospy.get_time()-start))
            msg=PositionCommand();msg.header.stamp=rospy.get_rostime();msg.quaternion.w=1.
            for target,values in [(msg.position,p+origin),(msg.velocity,v),(msg.acceleration,a),(msg.jerk,j)]:
                target.x,target.y,target.z=map(float,values)
            publisher.publish(msg)
            stop.wait(.01)
    worker=threading.Thread(target=run,daemon=True);worker.start()
    return stop,worker
