"""World-force NMPC output -> original RotorTM geometric attitude controller."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import csv
import numpy as np


def hermite_reference(p0,v0,p1,v1,h,s):
    s=float(np.clip(s,0,1))
    p=(2*s**3-3*s*s+1)*p0+(s**3-2*s*s+s)*h*v0+(-2*s**3+3*s*s)*p1+(s**3-s*s)*h*v1
    v=(6*s*s-6*s)/h*p0+(3*s*s-4*s+1)*v0+(-6*s*s+6*s)/h*p1+(3*s*s-2*s)*v1
    return p,v


def tracking_force(nominal,pref,vref,position,velocity,mass,Kp,Kd):
    return nominal+mass*(Kp@(pref-position)+Kd@(vref-velocity))


def trajectory_commands(qd,controllers,parameters,planner,elapsed):
    result=planner.last;X=result['states'];U=result['inputs']
    a=planner.model.evaluate(X[:,0],U[:,0]);b=planner.model.evaluate(X[:,1],U[:,0])
    pref,vref=hermite_reference(a['uav_positions'],a['uav_velocities'],b['uav_positions'],b['uav_velocities'],planner.dt,elapsed/planner.dt)
    corrected=[]
    for i,q in enumerate(parameters):
        corrected.append(tracking_force(result['forces'][i],pref[i],vref[i],qd[i]['pos'].ravel(),qd[i]['vel'].ravel(),q.mass,q.Kp,q.Kd))
    corrected=np.asarray(corrected)
    thrust,moments,rotations=attitude_commands(qd,controllers,parameters,corrected)
    return thrust,moments,rotations,pref,vref,corrected


def attitude_commands(qd,controllers,parameters,forces):
    thrust=[];moments=[];rotations=[]
    for i,force in enumerate(forces):
        z=np.asarray(force)/np.linalg.norm(force);x=np.cross([0,1,0],z);x/=np.linalg.norm(x)
        R=np.column_stack([x,np.cross(z,x),z])
        qd[i]['rot_des']=R;qd[i]['omega_des']=np.zeros((3,1))
        F=float(np.asarray(force)@qd[i]['rot'][:,2])
        M=controllers[i].quadrotor_attitude_controller(qd[i],parameters[i])
        thrust.append(F);moments.append(np.asarray(M).ravel());rotations.append(R)
    return np.asarray(thrust),np.asarray(moments),rotations


def log_header(n):
    return ['任务时间_秒','求解耗时_秒','迭代次数','最大约束越界','目标函数值','初节点最小预测拉力_牛','最大期望合力利用率']+[
        '下一节点预测载荷'+k+a+unit for k,unit in [('位置','_米'),('速度','_米每秒')] for a in 'XYZ']+[
        '无人机%d期望世界合力%s_牛'%(i,a) for i in range(1,n+1) for a in 'XYZ']


def write_records(folder,policy):
    if getattr(policy,'cpu_records',None):
        with (folder/'控制策略计算耗时.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(['任务时间_秒','控制策略计算耗时_秒']);w.writerows(policy.cpu_records)
    if not getattr(policy,'nmpc_records',None):return
    if getattr(policy.nmpc,'bias_records',None):
        with (folder/'NMPC扰动估计.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(['任务时间_秒']+['估计广义力'+a+'_牛' for a in 'XYZ']+['反馈速度差分加速度'+a+'_米每二次方秒' for a in 'XYZ']+['名义预测加速度'+a+'_米每二次方秒' for a in 'XYZ']);w.writerows(policy.nmpc.bias_records)
    with (folder/'NMPC预测与求解.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(log_header(len(policy.u)));w.writerows(policy.nmpc_records)
    np.savez_compressed(folder/'NMPC完整预测计划.npz',
        任务时间_秒=np.asarray([p[0] for p in policy.nmpc_plans]),
        预测状态=np.asarray([p[1] for p in policy.nmpc_plans]),
        预测世界合力=np.asarray([p[2] for p in policy.nmpc_plans]))
    if getattr(policy,'nmpc_tracking',None):
        header=['任务时间_秒']
        for i in range(1,len(policy.u)+1):
            header+=['无人机%dNMPC参考%s%s%s'%(i,k,a,unit) for k,unit in [('位置','_米'),('速度','_米每秒')] for a in 'XYZ']
            header+=['无人机%d轨迹跟踪请求世界合力%s_牛'%(i,a) for a in 'XYZ']
        with (folder/'NMPC各机轨迹跟踪.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(header);w.writerows(policy.nmpc_tracking)
