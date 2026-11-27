"""Replace only outer virtual-force allocation; reuse original inner control."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import numpy as np
from constrained_allocation import wrench_matrix,skew

def commands(pl,qd,p,u,controllers,allocator):
    from rotor_tm_utils import utilslib
    from rotor_tm_utils.vee import vee
    R=pl['rot'];Rd=utilslib.QuatToRot(pl['quat_des']);omega=pl['omega']
    ac=pl['acc_des']+p.Kp@(pl['pos_des']-pl['pos'])+p.Kd@(pl['vel_des']-pl['vel'])
    F=p.mass*(ac+p.grav*np.array([[0.],[0.],[1.]]))
    er=vee(Rd.T@R-R.T@Rd)/2;ew=omega-R.T@Rd@pl['omega_des']
    M=-p.Kpe@er-p.Kde@ew
    attach=ac+p.grav*np.array([[0.],[0.],[1.]])+R@skew(omega)@skew(omega)@p.rho_vec_list
    bias=np.array([u[i].mass*attach[:,i] for i in range(len(u))])
    result=allocator.solve(wrench_matrix(R,p.rho_vec_list),np.r_[F.ravel(),(R@M).ravel()],bias,[q.maxF for q in u])
    forces=[];moments=[];rotations=[]
    for i,c in enumerate(controllers):
        qd[i].update(yaw_des=0.,yawdot_des=0.,mu_des=result['mu'][i].reshape(3,1),attach_accel=attach[:,i:i+1])
        f,m,rd=c.cooperative_attitude_controller(qd,i,u[i])
        forces.append(float(np.asarray(f).item()));moments.append(m.reshape(3));rotations.append(rd.copy())
    return np.asarray(forces),np.asarray(moments),rotations,result

def allocation_header():
    return ['任务时间_秒','求解模式码_0解析1精确QP2软QP','虚拟合力残差_牛','虚拟力矩残差_牛米','最大不等式越界','名义预测推力利用率','L1预算利用率','分配求解耗时_秒','后级请求推力最大利用率','实际总推力裁剪次数','原生内环模型启用_无量纲','内环请求预测最大误差_牛']

def allocation_row(t,result,raw,applied,limits):
    return [t,result['code'],float(np.linalg.norm(result['residual'][:3])),float(np.linalg.norm(result['residual'][3:])),result['violation'],result['nominal_ratio'],result['l1_budget_ratio'],result['seconds'],float(np.max(np.asarray(raw)/limits)),int(np.count_nonzero(abs(raw-applied)>1e-10)),int(result.get('inner_model_enabled',False)),result.get('inner_prediction_error',float('nan'))]
