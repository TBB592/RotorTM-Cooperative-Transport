"""Load/cable nonlinear MPC candidate. No true plant parameters are read here."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import time
import numpy as np
import casadi as ca
from coupled_prediction import CoupledPrediction,rotation


class CoupledNMPC:
    def __init__(self,p,u,horizon=5,dt=.2,jit=False,curvature="exact",expand=False,offset_compensation=False,warm_start=False,observer_tau=1.,observer_limit=3.):
        self.p,self.u,self.N,self.dt=p,u,int(horizon),float(dt)
        safety=getattr(p,'control_constraints',{})
        self.tilt_limit=float(safety.get('载荷倾角限制_度',20.))
        self.distance_limit=float(safety.get('中心距离下限_米',.35))
        self.cone=float(safety.get('合力锥半角_度',60.))
        self.force_rate=float(safety.get('合力变化率上限_牛每秒',2.))
        self.force_scale=float(safety.get('力代价归一尺度',1.))
        if not (0<self.tilt_limit<90 and 0<self.cone<90 and self.distance_limit>0 and self.force_rate>0 and self.force_scale>0):raise ValueError('控制约束无效')
        from disturbance_observer import ForceBiasObserver
        self.observer=ForceBiasObserver(tau=observer_tau,limit=observer_limit);self.offset_compensation=bool(offset_compensation);self.warm_start=bool(warm_start)
        self.disturbance=np.zeros(3);self.last_applied=None;self.previous_observation=None;self.last_dual=None;self.bias_records=[]
        self.jit=bool(jit);self.curvature=curvature;self.expand=bool(expand)
        if curvature not in ["exact","gauss-newton","limited-memory"]:raise ValueError("未知曲率近似")
        if self.N<2 or self.dt<=0:raise ValueError('无效预测时域')
        self.model=CoupledPrediction(p,u,self.dt);m=self.model
        vertical=np.vstack([np.ones(len(u)),p.rho_vec_list[1],-p.rho_vec_list[0]])
        self.shares=np.linalg.lstsq(vertical,[p.mass*p.grav,0,0],rcond=None)[0]
        if np.any(self.shares<=0):raise ValueError('标称悬停正拉力不可行')
        self.hover=np.asarray([[0,0,q.mass*p.grav+self.shares[i]] for i,q in enumerate(u)]).ravel()
        self.limits=np.asarray([q.maxF for q in u]);self.solve_times=[];self.failures=0;self.last=None
        op=ca.Opti();X=op.variable(m.nx,self.N+1);U=op.variable(m.nu,self.N)
        bias=op.parameter(3);self.bias_parameter=bias
        initial=op.parameter(m.nx);refs=op.parameter(9,self.N+1);previous=op.parameter(m.nu)
        op.subject_to(X[:,0]==initial);cost=0
        for k in range(self.N+1):
            x=X[:,k];r=refs[:,k];g=ca.DM([0,0,p.grav]);ag=r[6:9]+g
            xi_ref=-ag/ca.norm_2(ag);terminal=4 if k==self.N else 1
            cost+=terminal*(200*ca.sumsqr(x[:3]-r[:3])+20*ca.sumsqr(x[3:6]-r[3:6]))
            cost+=20*ca.sumsqr(x[7:10])+ca.sumsqr(x[10:13])
            for i in range(len(u)):
                xi=x[13+6*i:16+6*i];d=x[16+6*i:19+6*i]
                cost+=.5*ca.sumsqr(xi-xi_ref)+.05*ca.sumsqr(d)
            if k==self.N:
                _,tensions,positions,_=m.disturbed_f(x,U[:,-1],bias)
                op.subject_to(tensions>=.05)
                op.subject_to(rotation(x[6:10])[2,2]>=np.cos(np.radians(self.tilt_limit)))
                for i in range(len(u)):
                    for j in range(i):op.subject_to(ca.sumsqr(positions[:,i]-positions[:,j])>=self.distance_limit**2)
                continue
            f=U[:,k];dx,tensions,positions,_=m.disturbed_f(x,f,bias)
            op.subject_to(X[:,k+1]==m.disturbed_transition(x,f,bias))
            op.subject_to(tensions>=.05)
            if k>0:op.subject_to(rotation(x[6:10])[2,2]>=np.cos(np.radians(self.tilt_limit)))
            for i,q in enumerate(u):
                force=f[3*i:3*i+3]
                op.subject_to(ca.sumsqr(force)<=q.maxF**2)
                op.subject_to(force[2]>=.1)
                op.subject_to(force[0]**2+force[1]**2<=np.tan(np.radians(self.cone))**2*force[2]**2) # 60 degree force cone.
                fref=(q.mass+self.shares[i]/p.grav)*ag
                cost+=.02*ca.sumsqr((force-fref)/self.force_scale)
                if k>0:
                    for j in range(i):op.subject_to(ca.sumsqr(positions[:,i]-positions[:,j])>=self.distance_limit**2)
            last_force=previous if k==0 else U[:,k-1]
            cost+=1.*ca.sumsqr((f-last_force)/self.force_scale)
            for i in range(len(u)):
                op.subject_to(ca.sumsqr(f[3*i:3*i+3]-last_force[3*i:3*i+3])<=(self.force_rate*self.dt)**2)
        op.minimize(cost)
        # Gauss-Newton curvature of the least-squares objective, omitting
        # nonlinear-constraint curvature. This is NOT an exact Lagrangian Hessian.
        sigma=ca.MX.sym('objective_multiplier');multipliers=ca.MX.sym('constraint_multipliers',op.g.numel())
        H=ca.hessian(cost,op.x)[0]
        hessian=ca.Function('nlp_hess_l',[op.x,op.p,sigma,multipliers],
            [ca.triu(sigma*H+1e-8*ca.DM.eye(op.x.numel()))])
        options={'expand':self.expand,'print_time':False,'jit':bool(jit),'compiler':'shell','jit_options':{'flags':['-O0'],'directory':'/tmp/'}}
        if curvature=='gauss-newton':options['hess_lag']=hessian
        ipopt={'print_level':0,'sb':'yes','max_iter':80,'tol':1e-6,'acceptable_tol':1e-5}
        if curvature=='limited-memory':ipopt['hessian_approximation']='limited-memory'
        if self.warm_start:ipopt.update(warm_start_init_point='yes',warm_start_bound_push=1e-6,warm_start_mult_bound_push=1e-6,mu_init=1e-3)
        op.solver('ipopt',options,ipopt)
        self.op,self.X,self.U,self.initial,self.refs,self.previous=op,X,U,initial,refs,previous

    def configuration(self):
        return {'扰动增广':self.offset_compensation,'扰动估计时间常数_秒':self.observer.tau,'扰动力各轴限幅_牛':self.observer.limit,'滚动原始对偶热启动':self.warm_start,'执行接口':'100Hz各机轨迹跟踪＋原SO3姿态；不是低频直接姿态',
                '预测状态维数':self.model.nx,'控制输入维数':self.model.nu,'状态':'载荷/绳索；理想姿态内环预测',
                '预测步_秒':self.dt,'节点数':self.N,'求解频率_赫兹':1/self.dt,
                '初始状态约束口径':'已测得初始位置/姿态不作可控不等式；未来节点仍全部检查；当前估计越界单独记录，不构成安全保证','张力下限_牛':.05,'载荷倾角限制_度':self.tilt_limit,'中心距离下限_米':self.distance_limit,
                '期望合力锥半角_度':self.cone,'每机相邻规划节点合力增量除以步长的上限_牛每秒':self.force_rate,'力代价归一尺度':self.force_scale,
                '权重':{'位置':200.,'速度':20.,'末端位置速度倍数':4.,'姿态':20.,'角速度':1.,'绳向':.5,'绳向导数':.05,'输入前馈偏差':.02,'输入变化':1.},
                'Hessian':('IPOPT L-BFGS limited-memory' if self.curvature=='limited-memory' else '精确Lagrangian Hessian' if self.curvature=='exact' else '仅目标Hessian，不含约束曲率；并非完整Gauss-Newton'),'符号展开':self.expand,'JIT':self.jit,'编译优化':'-O0',
                '求解器':'CasADi3.6.7/IPOPT','最大迭代次数':80,'收敛容差':1e-6}

    def reset(self,p,u):
        # Reuse compiled functions only for identical nominal predictor parameters.
        for key in ['mass','grav','I','rho_vec_list','cable_length']:
            if not np.array_equal(np.asarray(getattr(p,key)),np.asarray(getattr(self.p,key))):
                raise ValueError('预测参数已改变，必须重新建立NMPC')
        if len(u)!=len(self.u) or any(a.mass!=b.mass or a.maxF!=b.maxF for a,b in zip(u,self.u)):
            raise ValueError('无人机预测参数已改变，必须重新建立NMPC')
        self.last=None;self.solve_times=[];self.failures=0
        self.disturbance=np.zeros(3);self.observer.value=np.zeros(3);self.last_applied=None;self.previous_observation=None;self.last_dual=None;self.bias_records=[]
        if hasattr(self,'last_failure'):del self.last_failure

    def observe(self,feedback,t,timebase=None):
        if not self.offset_compensation:return
        x=self.model.pack(feedback);stamp=float(t if timebase is None else timebase)
        if self.previous_observation is not None and self.last_applied is not None:
            old,when=self.previous_observation;h=float(stamp-when)
            if 1e-6<h<.101:
                predicted=self.model.evaluate(old,self.last_applied,disturbance=self.disturbance)['derivative'][3:6]
                measured=(x[3:6]-old[3:6])/h
                G=np.asarray(self.model.force_sensitivity(old,self.last_applied))
                self.disturbance=self.observer.update(measured-predicted,G,h)
                self.bias_records.append([float(t),*self.disturbance,*measured,*predicted])
        self.previous_observation=(x.copy(),stamp)

    def applied(self,feedback,forces):
        if not self.offset_compensation:return
        from rotor_tm_utils import utilslib
        self.last_applied=np.concatenate([float(forces[i])*utilslib.QuatToRot(feedback[13*(i+1)+6:13*(i+1)+10])[:,2] for i in range(len(self.u))])

    def command(self,feedback,mission,t):
        x=self.model.pack(feedback)
        reference=np.column_stack([np.r_[mission.sample(t+k*self.dt)[:3]] for k in range(self.N+1)])
        # sample tuple contains p,v,a,jerk; concatenate its first three vectors.
        return self.solve_state(x,reference,t)

    def solve_state(self,x,reference,t):
        x=np.asarray(x,float);reference=np.asarray(reference,float);op=self.op
        if x.shape!=(self.model.nx,) or reference.shape!=(9,self.N+1) or not np.isfinite(x).all() or not np.isfinite(reference).all():
            raise ValueError('NMPC初始状态/参考无效')
        op.set_value(self.initial,x);op.set_value(self.refs,reference);op.set_value(self.bias_parameter,self.disturbance)
        previous=self.hover if self.last is None else self.last['forces'].ravel()
        op.set_value(self.previous,previous)
        if self.last is None:
            guess=np.tile(self.hover[:,None],(1,self.N));states=[x]
            for k in range(self.N):states.append(self.model.step(states[-1],guess[:,k],disturbance=self.disturbance))
            op.set_initial(self.X,np.column_stack(states));op.set_initial(self.U,guess)
        else:
            old=self.last
            guess=np.column_stack([old['inputs'][:,1:],old['inputs'][:,-1]])
            if self.warm_start:
                states=[x]
                for k in range(self.N):states.append(self.model.step(states[-1],guess[:,k],disturbance=self.disturbance))
                op.set_initial(self.X,np.column_stack(states))
                if self.last_dual is not None:op.set_initial(op.lam_g,self.last_dual)
            else:op.set_initial(self.X,np.column_stack([x,old['states'][:,2:],old['states'][:,-1]]))
            op.set_initial(self.U,guess)
        start=time.perf_counter()
        try:
            sol=op.solve();states=sol.value(self.X);inputs=sol.value(self.U)
            gv=np.asarray(sol.value(op.g)).ravel();lo=np.asarray(sol.value(op.lbg)).ravel();hi=np.asarray(sol.value(op.ubg)).ravel()
            violation=float(max(0,np.max(lo-gv),np.max(gv-hi)))
            if not np.isfinite(states).all() or not np.isfinite(inputs).all() or violation>1e-4:raise RuntimeError('NMPC解未通过独立有限值/约束检查')
        except Exception as exc:
            self.failures+=1
            self.last_failure={'任务时间_秒':float(t),'预测初始状态':x.tolist(),
                '参考位置速度加速度':reference.tolist(),'异常':repr(exc)}
            stats=op.stats();self.last_failure['求解状态']=stats.get('return_status')
            self.last_failure['最后优化残差']={k:float(v[-1]) for k,v in stats.get('iterations',{}).items() if len(v)}
            raise
        finally:
            self.solve_times.append(time.perf_counter()-start)
        self.last_dual=np.asarray(sol.value(op.lam_g)).copy()
        evaluated=self.model.evaluate(x,inputs[:,0],disturbance=self.disturbance)
        initial_positions=evaluated['uav_positions']
        initial_gap=min(float(np.linalg.norm(initial_positions[i]-initial_positions[j])) for i in range(len(self.u)) for j in range(i))
        result={'initial_estimated_separation':initial_gap,'forces':inputs[:,0].reshape(-1,3),'states':states,'inputs':inputs,
                'tensions':evaluated['tensions'],'violation':violation,
                'seconds':self.solve_times[-1],'iterations':int(sol.stats()['iter_count']),
                'objective':float(sol.value(op.f)),'force_error':float(np.linalg.norm(inputs[:,0]-self.hover)),
                'solver_timing':{k:v for k,v in sol.stats().items() if k.startswith('t_wall_')}}
        self.last=result
        return result
