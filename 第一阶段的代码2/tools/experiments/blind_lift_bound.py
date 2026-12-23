"""Offline necessary condition for robust no-clipping D tracking. No wind inputs."""
import sys
import numpy as np
from scipy.optimize import linprog
from scipy import sparse
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from blind_grade_trial import OUT
from plan_grade_report import save

def evaluate(height,h,w,offset,capacity,drag=7.7175):
    # Check certificate independently of the optimizer. Piecewise-linear w.
    z=np.asarray(height,float)
    if not (len(z)==len(w) and w[0]==w[-1]==0 and min(w)>=0 and max(w)>0
            and h>0 and min(np.diff(z))>=-1.e-9 and np.isfinite(z+w).all()):
        raise ValueError('无效上升段或权函数')
    a=np.diff(np.r_[0.,np.diff(w)/h,0.])
    v=np.diff(z)/h
    g=drag/240.*np.minimum(w[:-1],w[1:])
    b=a-np.diff(np.r_[0.,2*g*v,0.])
    duration=sum(w)*h
    need=a@z+h*(g@(v*v))
    raw=need-(capacity/240.-9.81)*duration
    penalty=offset*sum(abs(a))*.5
    gap=raw-penalty
    return dict(高度误差下界米=max(0.,gap/sum(abs(b))),半米下净缺口牛=240*(gap-.5*sum(abs(b)))/duration,
                质心高度差代价米每二次方秒=penalty/duration,加速度及阻力需求米每二次方秒=need/duration)

def certificate(z,h,offset,drag=7.7175):
    # LP picks a test function only. Recompute the final bound with evaluate.
    n=len(z)
    D=sparse.diags([-1.,1.],[0,1],shape=(n-1,n),format='csr')
    K=-(D.T@D)/h
    L=sparse.eye(n,format='csr')
    U=sparse.eye(n-1,format='csr')
    v=np.diff(z)/h
    c=drag/240.
    B=D.T@sparse.diags(2*c*v)
    A=sparse.bmat([[-L[:-1],U,None,None],[-L[1:],U,None,None],
                   [K,None,-L,None],[-K,None,-L,None],
                   [K,B,None,-L],[-K,-B,None,-L]],format='csr')
    obj=np.r_[-K@z,-c*h*v**2,np.full(n,offset*.5),np.full(n,.5)]
    eq=np.r_[np.full(n,h),np.zeros(3*n-1)]
    bounds=[(0.,None)]*len(obj)
    bounds[0]=bounds[n-1]=(0.,0.)
    result=linprog(obj,A,np.zeros(A.shape[0]),eq[None,:],[1.],bounds,method='highs',
                   options={'primal_feasibility_tolerance':1.e-8})
    if not result.success:raise RuntimeError(result.message)
    w=np.maximum(result.x[:n],0.)
    w[[0,-1]]=0.
    return w

def main():
    from plan_force_balance import model_for_d
    route,_=model_for_d()
    rows=[]
    loss=(4.5-np.sqrt(3.)*1.4)**2/10.
    for h in (.2,.1,.05):
        t=np.linspace(114.,180.,round(66/h)+1)
        z=route.path(t)[:,2]
        offset=65./240.*(15.-loss+1.5*(1.-np.sqrt(15./16.)))
        w=certificate(z,h,offset)
        np.savetxt(OUT/f'检验权重{h}.csv',np.c_[t,z,w],delimiter=',',comments='',
                   header='任务秒,参考高度米,权重每秒',encoding='utf-8-sig')
        for g in (85,90,100):
            d=evaluate(z,h,w,offset,3*931.95*g/100.)
            rows.append(dict(箱倾上界度=np.degrees(np.arcsin(.25)),步长秒=h,能力百分比=g,假设高度差范围米=offset,**d))
            if g==85:print(rows[-1],flush=True)
        # Quantify sensitivity to relaxing tilt. No presumption that all box
        # orientations below the hard 45 degree limit satisfy the stronger test.
        rows.append(dict(箱倾上界度=45.,步长秒=h,能力百分比=85,假设高度差范围米=65/240*(15-loss+1.5*(1-2**-.5)),
            **evaluate(z,h,w,65/240*(15-loss+1.5*(1-2**-.5)),3*931.95*.85,7.7175/(4*2**-.5))))
    save(OUT/'固定进度爬升条件.csv',rows)

if __name__=='__main__':main()
