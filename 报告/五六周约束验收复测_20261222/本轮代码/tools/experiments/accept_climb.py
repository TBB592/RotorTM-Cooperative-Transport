"""Nominal climb feasibility screen, separate from full nonlinear verdicts."""
import numpy as np
import sys
if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from accept_trial import ROOT,DATA,OUT
from plan_allocation_evidence import table,meta,save
from plan_grade_report import frozen

def necessary(z,h,thrust,offset_range,drag=7.7175):
    """Triangular kernel test. z is a uniform reference with an even interval count.
    For a non-descending box with tilt <= asin(1/4), no net upward non-box aerodynamics and constant
    effective vertical drag coefficient or higher. Offset bounds apply to COM minus box.
    """
    z=np.array(z,dtype=float)
    n=len(z)-1
    if (n<2 or n%2 or h<=0 or min(offset_range,drag,thrust)<0 or not np.isfinite(z).all()
            or not np.isfinite([h,thrust,offset_range,drag]).all()):
        raise ValueError('无效窗口')
    k=n//2
    v=np.diff(z)/h
    if v.min()<-1.e-7:raise ValueError('只筛查上升段')
    # Jensen on each interval: integral(w*v^2) >= h*min(w)*(dz/h)^2.
    # Apply x^2 >= 2*x*v_ref - v_ref^2 to the actual endpoint secant.
    # This works for continuous trajectories without linear interpolation.
    t=np.arange(n+1)*h
    triangle=np.minimum(t,n*h-t)
    weight=h*np.minimum(triangle[:-1],triangle[1:])
    refdrag=drag/240.*(weight@(v*v))
    coeff=-np.diff(np.r_[0.,2.*drag/240.*weight*v/h,0.])
    coeff[[0,n]]+=1.
    coeff[k]-=2.
    demand=z[0]+z[-1]-2*z[k]+refdrag
    # The COM-height offset can lower the second difference by at most twice its range.
    gap=demand-(thrust/240.-9.81)*(k*h)**2-2*offset_range
    return float(gap/sum(abs(coeff))),float(gap),float(refdrag)

def screen(route,step):
    # Uniform grid; no wind data, no future measurements and no flight history.
    t=np.arange(round(route.duration/step)+1)*step
    height=route.path(t)[:,2]
    rows=[]
    for duration in range(8,31,2):
        for mid in range(duration,int(route.duration)-duration+1):
            z=height[round((mid-duration)/step):round((mid+duration)/step)+1]
            if np.min(np.diff(z)/step)<-1.e-7:continue
            # Fixed nominal formation vs varying upward cables (<=60 deg from vertical).
            for offset,label in [(0.,'等高差'),(65./240.*(15.*.5+1.5*(1.-np.sqrt(15./16.))),'绳倾至60度'),
                                 (65./240.*(15.+1.5*(1.-np.sqrt(15./16.))),'绳向仅要求向上')]:
                for g in (85,90,95,100):
                    limit=3*931.95*g/100
                    err,gap,cost=necessary(z,step,limit,offset)
                    rows.append(dict(步长秒=step,队形假设=label,能力百分比=g,起始秒=mid-duration,
                        中点秒=mid,结束秒=mid+duration,质心高度差允许变化米=offset,
                        阻力项米=cost,缺口米=gap,所需误差带下界米=max(0.,err),触发风险=err>.5))
    return rows

def trace():
    rows=[]
    for p,tag in [(frozen(7241),'正常'),(next((DATA/'D/7241_保守八五_85_0').glob('第*')),'保守八五')]:
        x=table(p,'中文采样数据')
        air=table(p,'分部气动')[40:40+len(x)]
        np.testing.assert_allclose(x[:,0],air[:,0],atol=1.e-6)
        external=air[:,43:64].reshape(-1,7,3).sum(axis=1)[:,2]
        axis=1.-2.*(x[:,25::18]**2+x[:,26::18]**2)
        U=x[:,31::18]
        net=(U*axis).sum(axis=1)
        vel=(45*x[:,14]+65*x[:,23::18].sum(axis=1))/240
        current=240*np.gradient(vel,.05)
        demand=240*np.gradient(x[:,17],.05)
        gap=net+external-2354.4
        for k in np.flatnonzero((x[:,0]>=110.)&(x[:,0]<=141.)&(x[:,0]<x[-1,0])):
            rows.append(dict(条件=tag,秒=x[k,0],高度误差米=x[k,3]-x[k,6],实际总推力牛=U[k].sum(),
                倾斜损失牛=U[k].sum()-net[k],气动竖直牛=external[k],质心竖向净力牛=gap[k],
                质心速度差分等效牛=current[k],参考同加速需求牛=demand[k],
                载荷风速模=np.linalg.norm(air[k,1:4])))
    save(OUT/'爬升收支.csv',rows)

if __name__=='__main__':
    from plan_force_balance import model_for_d
    r,_=model_for_d()
    result=[]
    for h in (.1,.05,.025):
        rows=screen(r,h)
        for label in ('等高差','绳倾至60度','绳向仅要求向上'):
            for grade in (85,90,95,100):
                result.append(max((row for row in rows if row['队形假设']==label and row['能力百分比']==grade),
                                  key=lambda row:row['缺口米']))
    save(OUT/'爬升可行性近似筛查.csv',result)
    trace()
