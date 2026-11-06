"""Load/cable nonlinear MPC candidate. No true plant parameters are read here."""
import time
import numpy as np
import casadi as ca
from coupled_prediction import CoupledPrediction,rotation


class CoupledNMPC:
    def __init__(self,p,u,horizon=5,dt=.2,jit=False,curvature="exact"):
        self.p,self.u,self.N,self.dt=p,u,int(horizon),float(dt)
        self.jit=bool(jit);self.curvature=curvature
        if curvature not in ["exact","gauss-newton"]:raise ValueError("未知曲率近似")
        if self.N<2 or self.dt<=0:raise ValueError('无效预测时域')
        self.model=CoupledPrediction(p,u,self.dt);m=self.model
        vertical=np.vstack([np.ones(len(u)),p.rho_vec_list[1],-p.rho_vec_list[0]])
        self.shares=np.linalg.lstsq(vertical,[p.mass*p.grav,0,0],rcond=None)[0]
        if np.any(self.shares<=0):raise ValueError('标称悬停正拉力不可行')
        self.hover=np.asarray([[0,0,q.mass*p.grav+self.shares[i]] for i,q in enumerate(u)]).ravel()
        self.limits=np.asarray([q.maxF for q in u]);self.solve_times=[];self.failures=0;self.last=None
        op=ca.Opti();X=op.variable(m.nx,self.N+1);U=op.variable(m.nu,self.N)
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
                _,tensions,positions,_=m.f(x,U[:,-1])
                op.subject_to(tensions>=.05)
                op.subject_to(rotation(x[6:10])[2,2]>=np.cos(np.radians(20.)))
                for i in range(len(u)):
                    for j in range(i):op.subject_to(ca.sumsqr(positions[:,i]-positions[:,j])>=.35**2)
                continue
            f=U[:,k];dx,tensions,positions,_=m.f(x,f)
            op.subject_to(X[:,k+1]==m.transition(x,f))
            op.subject_to(tensions>=.05)
            op.subject_to(rotation(x[6:10])[2,2]>=np.cos(np.radians(20.)))
            for i,q in enumerate(u):
                force=f[3*i:3*i+3]
                op.subject_to(ca.sumsqr(force)<=q.maxF**2)
                op.subject_to(force[2]>=.1)
                op.subject_to(force[0]**2+force[1]**2<=3*force[2]**2) # 60 degree force cone.
                fref=(q.mass+self.shares[i]/p.grav)*ag
                cost+=.02*ca.sumsqr(force-fref)
                for j in range(i):op.subject_to(ca.sumsqr(positions[:,i]-positions[:,j])>=.35**2)
            last_force=previous if k==0 else U[:,k-1]
            cost+=1.*ca.sumsqr(f-last_force)
            for i in range(len(u)):
                op.subject_to(ca.sumsqr(f[3*i:3*i+3]-last_force[3*i:3*i+3])<=(2.*self.dt)**2)
        op.minimize(cost)
        # Gauss-Newton curvature of the least-squares objective, omitting
        # nonlinear-constraint curvature. This is NOT an exact Lagrangian Hessian.
        sigma=ca.MX.sym('objective_multiplier');multipliers=ca.MX.sym('constraint_multipliers',op.g.numel())
        H=ca.hessian(cost,op.x)[0]
        hessian=ca.Function('nlp_hess_l',[op.x,op.p,sigma,multipliers],
            [ca.triu(sigma*H+1e-8*ca.DM.eye(op.x.numel()))])
        options={'expand':False,'print_time':False,'jit':bool(jit),'compiler':'shell','jit_options':{'flags':['-O0'],'directory':'/tmp/'}}
        if curvature=='gauss-newton':options['hess_lag']=hessian
        op.solver('ipopt',options,
            {'print_level':0,'sb':'yes','max_iter':80,'tol':1e-6,'acceptable_tol':1e-5})
        self.op,self.X,self.U,self.initial,self.refs,self.previous=op,X,U,initial,refs,previous

    def configuration(self):
        return {'执行接口':'100Hz各机轨迹跟踪＋原SO3姿态；不是低频直接姿态',
                '预测状态维数':self.model.nx,'控制输入维数':self.model.nu,'状态':'载荷/绳索；理想姿态内环预测',
                '预测步_秒':self.dt,'节点数':self.N,'求解频率_赫兹':1/self.dt,
                '张力下限_牛':.05,'载荷倾角限制_度':20.,'中心距离下限_米':.35,
                '期望合力锥半角_度':60.,'每机相邻规划节点合力增量除以步长的上限_牛每秒':2.,
                '权重':{'位置':200.,'速度':20.,'末端位置速度倍数':4.,'姿态':20.,'角速度':1.,'绳向':.5,'绳向导数':.05,'输入前馈偏差':.02,'输入变化':1.},
                'Hessian':'精确Lagrangian Hessian' if self.curvature=='exact' else '仅目标Gauss-Newton近似，不含约束曲率','JIT':self.jit,'编译优化':'-O0',
                '求解器':'CasADi3.6.7/IPOPT','最大迭代次数':80,'收敛容差':1e-6}

    def reset(self,p,u):
        # Reuse compiled functions only for identical nominal predictor parameters.
        for key in ['mass','grav','I','rho_vec_list','cable_length']:
            if not np.array_equal(np.asarray(getattr(p,key)),np.asarray(getattr(self.p,key))):
                raise ValueError('预测参数已改变，必须重新建立NMPC')
        if len(u)!=len(self.u) or any(a.mass!=b.mass or a.maxF!=b.maxF for a,b in zip(u,self.u)):
            raise ValueError('无人机预测参数已改变，必须重新建立NMPC')
        self.last=None;self.solve_times=[];self.failures=0
        if hasattr(self,'last_failure'):del self.last_failure

    def command(self,feedback,mission,t):
        x=self.model.pack(feedback)
        reference=np.column_stack([np.r_[mission.sample(t+k*self.dt)[:3]] for k in range(self.N+1)])
        # sample tuple contains p,v,a,jerk; concatenate its first three vectors.
        return self.solve_state(x,reference,t)

    def solve_state(self,x,reference,t):
        x=np.asarray(x,float);reference=np.asarray(reference,float);op=self.op
        if x.shape!=(self.model.nx,) or reference.shape!=(9,self.N+1) or not np.isfinite(x).all() or not np.isfinite(reference).all():
            raise ValueError('NMPC初始状态/参考无效')
        op.set_value(self.initial,x);op.set_value(self.refs,reference)
        previous=self.hover if self.last is None else self.last['forces'].ravel()
        op.set_value(self.previous,previous)
        if self.last is None:
            guess=np.tile(self.hover[:,None],(1,self.N));states=[x]
            for k in range(self.N):states.append(self.model.step(states[-1],guess[:,k]))
            op.set_initial(self.X,np.column_stack(states));op.set_initial(self.U,guess)
        else:
            old=self.last
            op.set_initial(self.X,np.column_stack([x,old['states'][:,2:],old['states'][:,-1]]))
            op.set_initial(self.U,np.column_stack([old['inputs'][:,1:],old['inputs'][:,-1]]))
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
        evaluated=self.model.evaluate(x,inputs[:,0])
        result={'forces':inputs[:,0].reshape(-1,3),'states':states,'inputs':inputs,
                'tensions':evaluated['tensions'],'violation':violation,
                'seconds':self.solve_times[-1],'iterations':int(sol.stats()['iter_count']),
                'objective':float(sol.value(op.f)),'force_error':float(np.linalg.norm(inputs[:,0]-self.hover)),
                'solver_timing':{k:v for k,v in sol.stats().items() if k.startswith('t_wall_')}}
        self.last=result
        return result
