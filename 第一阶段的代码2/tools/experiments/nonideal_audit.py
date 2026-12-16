"""Verify realized communication, actuator and motion traces from recorded RotorTM data."""
import sys
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg


def audit(folder,out):
    config=json.loads((folder/"初始参数与来源.json").read_text(encoding="utf8"))
    exp=config["研究实验配置"]
    def load(file):
        return np.loadtxt(folder/(file+".csv"),skiprows=1,delimiter=",")
    a=load("中文采样数据")
    motor=load("执行器请求与实际")
    ext=load("廊道扰动与几何检查")
    feedback=load("载荷反馈与估计")
    t=a[:,0]
    if not np.all(np.diff(t)>0) or not np.isfinite(a).all():raise ValueError("记录不连续")
    for signal in (ext,feedback):
        if not np.allclose(signal[signal[:,0]>=0,0],t,rtol=0,atol=1.e-6):
            raise ValueError("时钟错位")
    force=ext[ext[:,0]>=0,1:4]
    measured=feedback[feedback[:,0]>=0,7:10]
    velocity=a[:,12:15]
    norm=lambda z:np.linalg.norm(z,axis=1)
    acceleration=np.gradient(velocity,t,axis=0)
    jerk=np.gradient(acceleration,t,axis=0)
    attitude=Rotation.from_quat(a[:,[9,10,11,8]])
    angular=np.degrees((attitude[:-1].inv()*attitude[1:]).magnitude()/np.diff(t))
    age=a[:,[35,53,71]]
    np.testing.assert_allclose(age,exp["通信时延_秒"],atol=1.e-7)
    b=exp["执行器"]
    dt=np.diff(motor[:,0])[:,None]
    alpha=-np.expm1(-dt/b["时间常数_秒"])
    results={}
    for label,target,applied,rate in [
            ('推力',motor[:,4:7],motor[:,7:10],b['推力变化率_牛每秒']),
            ('力矩',motor[:,19:28],motor[:,28:37],b['力矩变化率_牛米每秒'])]:
        step=np.diff(applied,axis=0)
        expected=np.clip((target[1:]-applied[:-1])*alpha,-dt*rate,dt*rate)
        np.testing.assert_allclose(step,expected,rtol=0,atol=1.e-7)
        results[label+'单轴最大变化率']=float(abs(step/dt).max())
        results[label+'一阶响应最大绝对残差']=float(abs(step-expected).max())
    lo,hi=config["任务"]["环境"]["廊道扰动"]["区域_米"]
    inside=np.all((a[:,1:4]>=lo)&(a[:,1:4]<=hi),axis=1)
    results.update(延迟秒=float(np.median(age)),箱体峰值速度=float(norm(velocity).max()),
                   箱体角速度峰值度每秒=float(angular.max()),箱体峰值倾角度=float(max(a[:,7])),
                   位置测量与当前真值最大差米=float(norm(measured-a[:,1:4]).max()),
                   风廊外气动力峰值牛=float(norm(force[~inside]).max()),风廊内气动力峰值牛=float(norm(force[inside]).max()),
                   逆风阻力做正功次数=int(np.sum((force[~inside]*velocity[~inside]).sum(axis=1)>1e-7)),
                   箱体加速度差分峰值=float(norm(acceleration).max()),箱体加加速度差分峰值=float(norm(jerk).max()),
                   对象采样秒=float(np.median(np.diff(t))),来源=folder.name)
    fig=Figure(figsize=(11,9),layout="constrained")
    FigureCanvasAgg(fig)
    axes=fig.subplots(4,1,sharex=True)
    axes[0].plot(t,norm(a[:,15:18]),'--',label="Reference",color="#b56826")
    axes[0].plot(t,norm(velocity),label="Actual",color="#007a74")
    axes[0].legend()
    axes[1].plot(t,norm(force),color="#79479c")
    axes[2].plot(t,a[:,7],color="#006494")
    axes[3].plot(t[:-1],angular,color="#854b25")
    for ax,label in zip(axes,("Load speed (m/s)","Aerodynamic force (N)","Tilt from vertical (deg)","Angular speed (deg/s)")):
        ax.set_xlim(0,t[-1])
        ax.set_ylim(bottom=0)
        ax.set_ylabel(label)
        ax.grid(alpha=.22)
        ax.fill_between(t,0,1,where=inside,transform=ax.get_xaxis_transform(),alpha=.12,color="#3286b0")
    axes[-1].set_xlabel("Mission time (s)")
    fig.suptitle("RotorTM   /   Physical load response   •   Blue shading marks the wind corridor")
    out.mkdir(exist_ok=True,parents=True)
    fig.savefig(out/"实际载荷响应.png",dpi=140)
    (out/"执行器与状态核查.json").write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding="utf8")
    return results


if __name__=="__main__":
    print(audit(Path(sys.argv[1]),Path(sys.argv[2])))
