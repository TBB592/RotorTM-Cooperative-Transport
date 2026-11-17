"""Convex virtual cable-force allocation, external to untouched RotorTM.

The polyhedral nominal-thrust bound is NOT the true mid-level force bound or
an individual-motor constraint. Soft tracking reports infeasible wrench demands.
"""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import itertools,time
import numpy as np
from scipy.optimize import minimize,linprog

def skew(v):
    x,y,z=np.asarray(v).reshape(3)
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])

def wrench_matrix(R,rho):
    R,rho=np.asarray(R,float),np.asarray(rho,float)
    if R.shape!=(3,3) or rho.ndim!=2 or rho.shape[0]!=3:raise ValueError('无效构型')
    return np.vstack([np.tile(np.eye(3),(1,rho.shape[1])),np.hstack([skew(R@r) for r in rho.T])])

class CableAllocator:
    def __init__(self,cone_degrees=35.,min_vertical=.05,budget_ratio=.95):
        if not np.isfinite([cone_degrees,min_vertical,budget_ratio]).all() or not 0<cone_degrees<85 or min_vertical<=0 or not 0<budget_ratio<=1:raise ValueError('无效分配设置')
        self.cone_degrees,self.min_vertical,self.budget_ratio=cone_degrees,min_vertical,budget_ratio
    def solve(self,A,w,bias,limits):
        tic=time.perf_counter();A,w,bias,limits=map(lambda x:np.asarray(x,float),(A,w,bias,limits))
        n=len(limits)
        if A.shape!=(6,3*n) or w.shape!=(6,) or bias.shape!=(n,3) or not np.isfinite(np.r_[A.ravel(),w,bias.ravel(),limits]).all() or np.any(limits<=0):raise ValueError('分配数据无效')
        self.last_problem={'世界坐标分配矩阵':A.copy(),'请求合力和力矩_牛及牛米':w.copy(),
                           '名义无人机惯性与重力项_牛':bias.copy(),'物理总推力上限_牛':limits.copy()}
        B=[];b=[];slope=np.tan(np.radians(self.cone_degrees))/np.sqrt(2)
        for i in range(n):
            def add(v,rhs):
                row=np.zeros(3*n);row[3*i:3*i+3]=v;B.append(row);b.append(rhs)
            add([0,0,-1],-self.min_vertical)
            for axis in [0,1]:
                for sign in [-1,1]:
                    row=np.zeros(3);row[axis]=sign;row[2]=-slope;add(row,0)
            # L1-ball is a conservative inner approximation of the Euclidean ball.
            for signs in itertools.product([-1.,1.],repeat=3):
                signs=np.array(signs);add(signs,self.budget_ratio*limits[i]-signs@bias[i])
        B,b=np.asarray(B),np.asarray(b)
        mu0=np.linalg.pinv(A)@w
        inequality={'type':'ineq','fun':lambda x:b-B@x,'jac':lambda x:-B}
        code=0;iterations=0
        if np.max(B@mu0-b)<=1e-9 and np.linalg.norm(A@mu0-w)<1e-8:
            x=mu0
        else:
            # First establish feasibility; never keep an old solution unchecked.
            bounds=[(None,None)]*(3*n)
            exact=linprog(np.zeros(3*n),A_ub=B,b_ub=b,A_eq=A,b_eq=w,bounds=bounds,method='highs')
            if exact.success:
                eq={'type':'eq','fun':lambda x:A@x-w,'jac':lambda x:A}
                sol=minimize(lambda x:(.5*x@x,x),exact.x,jac=True,method='SLSQP',constraints=[inequality,eq],options={'maxiter':100,'ftol':1e-10})
                x=sol.x;code=1;iterations=sol.nit
                if not sol.success or np.linalg.norm(A@x-w)>1e-6:raise RuntimeError('精确分配QP未收敛：'+str(sol.message))
            else:
                feasible=linprog(np.zeros(3*n),A_ub=B,b_ub=b,bounds=bounds,method='highs')
                if not feasible.success:raise ValueError('虚拟绳力/名义推力预算本身不可行；拒绝输出未验证指令')
                ell=max(float(np.linalg.norm(A[3:])/np.sqrt(2*n)),.05)
                scale=np.diag([1.]*3+[1/ell]*3);C=scale@A;d=scale@w
                def objective(x):
                    e=C@x-d
                    return .5*(e@e+1e-6*(x@x)),C.T@e+1e-6*x
                sol=minimize(objective,feasible.x,jac=True,method='SLSQP',constraints=[inequality],options={'maxiter':200,'ftol':1e-10})
                x=sol.x;code=2;iterations=sol.nit
                if not sol.success:raise RuntimeError('软跟踪分配QP未收敛：'+str(sol.message))
        violation=max(0.,float(np.max(B@x-b)))
        if not np.isfinite(x).all() or violation>1e-6:raise RuntimeError('分配解违反边界，拒绝施加')
        mu=x.reshape(n,3);predicted=mu+bias;achieved=A@x
        return {'mu':mu,'requested':w,'achieved':achieved,'residual':achieved-w,'code':code,'iterations':iterations,
                'violation':violation,'seconds':time.perf_counter()-tic,
                'nominal_ratio':float(np.max(np.linalg.norm(predicted,axis=1)/limits)),
                'l1_budget_ratio':float(np.max(np.sum(abs(predicted),axis=1)/(self.budget_ratio*limits)))}
