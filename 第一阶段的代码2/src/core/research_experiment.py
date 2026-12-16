"""Explicit physical parameter modifications for reproducible experiments."""
import copy
import numpy as np
from constrained_allocation import wrench_matrix,skew

def modify_parameters(p,u,spec):
 scale=float(spec.get('质量比例',1.));iscale=float(spec.get('惯量附加比例',1.));extra=float(spec.get('配重质量_千克',0.));where=np.asarray(spec.get('配重位置_米',[0,0,0]),float)
 if min(scale,iscale)<=0 or extra<0 or where.shape!=(3,) or not np.isfinite(np.r_[scale,iscale,extra,where]).all():raise ValueError('Invalid physical parameter change')
 p.vehicle_geometry=copy.deepcopy(p.vehicle_geometry);p.mass*=scale;p.I=p.I*scale*iscale
 shift=extra*where/(p.mass+extra)
 parallel=lambda v:np.dot(v,v)*np.eye(3)-np.outer(v,v)
 p.I=p.I+p.mass*parallel(shift)+extra*parallel(where-shift);p.mass+=extra;p.invI=np.linalg.inv(p.I)
 p.rho_vec_list=p.rho_vec_list-shift[:,None];p.rho_vec_asym_mat=np.hstack([skew(v) for v in p.rho_vec_list.T]);p.P=wrench_matrix(np.eye(3),p.rho_vec_list);p.pseudo_inv_P=np.linalg.pinv(p.P)
 p.vehicle_geometry['几何中心相对质心_米']=(np.asarray(p.vehicle_geometry.get('几何中心相对质心_米',[0,0,0]))-shift).tolist();p.vehicle_geometry['吊点相对质心_米']=p.rho_vec_list.T.tolist()
 lengths=np.asarray(spec.get('绳长_米',p.cable_length),float)
 if lengths.shape!=np.asarray(p.cable_length).shape or np.any(lengths<=0) or not np.isfinite(lengths).all():raise ValueError('Invalid cable lengths')
 p.cable_length=lengths.copy()
 for i,a in enumerate(u):a.l=float(lengths[i])
 return {'质量_千克':p.mass,'惯量_千克平方米':p.I.tolist(),'吊点相对质心_米':p.rho_vec_list.T.tolist(),'绳长_米':lengths.tolist(),'质心平移_米':shift.tolist()}

def apply_experiment(pp,pu,cp,cu,spec):
 truth=spec.get('真实对象',{});estimate=truth if spec.get('参数已知',True) else spec.get('控制器估计',{})
 return {'真实生效参数':modify_parameters(pp,pu,truth),'估计生效参数':modify_parameters(cp,cu,estimate)}

def make_actuators(spec,p,u,initial_force):
 if not spec.get('启用',False):
  if '可用推力比例' in spec:raise ValueError('推力折减需要启用执行器')
  return None
 # Plant only. Keep nominal controller, gravity, inertia and torque budgets unchanged.
 ratios=np.asarray(spec.get('可用推力比例',[1.]*len(u)),float)
 if ratios.shape!=(len(u),) or not np.all(np.isfinite(ratios)&(ratios>0)&(ratios<=1)):
  raise ValueError('可用推力比例须逐机指定，范围为 (0,1]')
 limits=ratios*np.array([a.maxF for a in u])
 from actuator_dynamics import AggregateActuators
 # Sensitivity torque budgets derived from assumed angular acceleration, not flight data.
 acceleration=float(spec.get('假设角加速度预算_弧度每二次方秒',3.))
 moments=[np.diag(a.I)*acceleration for a in u]
 return AggregateActuators(limits,moments,tau=spec.get('时间常数_秒',.05),force_rate=spec.get('推力变化率_牛每秒',3000.),moment_rate=spec.get('力矩变化率_牛米每秒',1000.),initial_force=initial_force)


def configure_bandwidth(u,settings):
 if not settings:return
 wn=float(settings['姿态自然频率_弧度每秒']);zeta=float(settings.get('阻尼比',1.));rope=float(settings.get('绳向自然频率_弧度每秒',2.))
 if not np.isfinite([wn,zeta,rope]).all() or min(wn,zeta,rope)<=0:raise ValueError('Invalid bandwidth')
 for a in u:
  a.Kpe=a.I*wn**2;a.Kde=a.I*(2*zeta*wn);a.Kxi=np.eye(3)*rope**2;a.Kw=np.eye(3)*2*zeta*rope


def configure_outer_bandwidth(p,settings):
 if '载荷位置频率_弧度每秒' not in settings:return
 wn=float(settings['载荷位置频率_弧度每秒']);wa=float(settings.get('载荷姿态频率_弧度每秒',wn));zeta=float(settings.get('阻尼比',1.))
 if not np.isfinite([wn,wa,zeta]).all() or min(wn,wa,zeta)<=0:raise ValueError('Invalid outer bandwidth')
 p.Kp=np.eye(3)*wn**2;p.Kd=np.eye(3)*2*zeta*wn;p.Kpe=p.I*wa**2;p.Kde=p.I*2*zeta*wa
