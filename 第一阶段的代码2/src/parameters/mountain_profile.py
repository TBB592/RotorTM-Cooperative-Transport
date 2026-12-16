"""Independent reader and consistency checks for the symmetric heavy case."""
from types import SimpleNamespace
from pathlib import Path
import hashlib
import json
import numpy as np
import yaml


def independent_parameters(path):
    path=Path(path)
    spec=json.loads(path.read_text(encoding="utf8"))
    def read(filename):
        return yaml.safe_load((path.parent/filename).read_text(encoding="utf8"))
    geo=spec["几何"]
    mech=read(spec["文件"]["mechanism"])
    if mech["mechanism_type"]!="Cable" or mech["num_of_robots"]!=spec["构型"]["n"] or mech["robot_list"]!=["heavy_proxy"]*3:
        raise ValueError("本对照要求三架同型重载机和吊索")
    def body(filename,dimensions):
        data=read(filename)
        mass=float(data["mass"])
        inertia=np.array([[data["inertia"]["I"+i+j] for j in "xyz"] for i in "xyz"])
        d=np.array(dimensions,float)**2
        if (not np.isfinite(mass) or mass<=0 or min(dimensions)<=0 or
            not np.allclose(inertia,np.diag(mass*(sum(d)-d)/12),rtol=1e-7)):
            raise ValueError("当前均匀箱体惯量与质量或外形不符")
        return SimpleNamespace(mass=mass,I=inertia,grav=9.81)
    p=body(spec["文件"]["payload"],geo["箱体尺寸_米"])
    p.vehicle_geometry=geo
    p.control_constraints=spec["控制约束"]
    p.nquad=3
    p.rho_vec_list=np.array([[row[k] for row in mech["rho"]] for k in "xyz"],float)
    p.cable_length=np.array(mech["cable_length"],float)
    if (p.cable_length.shape!=(3,) or not np.isfinite(p.cable_length).all() or min(p.cable_length)<=0
        or not np.allclose(p.rho_vec_list.T,geo["吊点相对质心_米"],rtol=0,atol=1e-9)
        or not np.allclose(p.rho_vec_list.mean(axis=1)[:2],0)
        or np.any(abs(p.rho_vec_list.T)>np.array(geo["箱体尺寸_米"])/2)
        or np.any(geo["几何中心相对质心_米"])):
        raise ValueError("绳长、对称吊点或几何中心不符合重载基准")
    aircraft=[]
    for name in mech["robot_list"]:
        u=body(name+".yaml",geo["无人机展开尺寸_米"])
        u.maxF=float(spec["能力接口"]["每机最大总推力_牛"])
        if not np.isfinite(u.maxF) or u.maxF<=(u.mass+p.mass/3)*u.grav:
            raise ValueError("研究预算不能支持悬停")
        gains=read(name+"_control_gains.yaml")
        for key,field in zip(("pos","vel","rot","ang"),("Kp","Kd","Kpe","Kde")):
            setattr(u,field,np.diag([gains[key][k] for k in "xyz"]))
        aircraft.append(u)
    return p,aircraft


def flight_sensor(spec,policy,seed):
    from mountain_feedback import MountainFeedback
    sensor=MountainFeedback("local_imu_delay",seed=seed,dt=.01,delay=spec["通信时延_秒"],
                            position_std=spec["位置标准差_米"],velocity_std=spec["速度标准差_米每秒"],
                            attitude_std_deg=spec["姿态标准差_度"],
                            angular_rate_std=spec["角速度标准差_弧度每秒"])
    policy.filter.delay=sensor.delay
    # Keep a finite nominal covariance even for noise-off ablations.
    policy.filter.R=np.diag([max(sensor.position_std,1.e-6)**2]*3+[max(sensor.velocity_std,1.e-6)**2]*3)
    return sensor


def configure_case(experiment,true_profile,profile,pp,pu,cp,cu,policy):
    if "重载基准" not in experiment:return None
    if policy.name!="spread_integral" or policy.filter is None or not policy.filter.local_imu:
        raise ValueError("山地统一实验需要 spread_integral 和 local_imu_delay")
    if any(experiment.get(k) for k in ("真实对象","控制器估计")):
        raise ValueError("基准参数变更需另建对照")
    if not experiment.get("执行器",{}).get("启用") or "箱体阻力系数" not in experiment:
        raise ValueError("山地统一实验需要执行器、箱体气动和非理想反馈")
    check_baseline(profile,experiment,cp,cu)
    w=experiment.get("编队位置反馈权重")
    if w is not None and not 0<=w<=1:raise ValueError("编队权重超界")
    policy.structure=w
    if experiment.get('冲量补偿'):
        if w is None:raise ValueError('冲量补偿要求编队位置反馈')
        from impulse_compensation import ImpulseCompensation
        policy.impulse=ImpulseCompensation(cp,cu,experiment['冲量补偿'],experiment['通信时延_秒'])
    tau=experiment.get("积分遗忘时间_秒")
    if tau is not None:
        if not np.isfinite(tau) or tau<=0:raise ValueError("积分遗忘时间无效")
        policy.integral_decay=float(np.exp(-.01/tau))
    return check_baseline(true_profile,experiment,pp,pu)


def check_baseline(path,cfg,p,u):
    base=Path(__file__).resolve().parents[2]/"参数设置"
    locked=base/cfg["重载基准"]
    if Path(path).resolve()!=locked.resolve():
        raise ValueError("山地统一实验拒绝混用其他平台，请另建显式对照")
    expected,team=independent_parameters(locked)
    def summary(load,craft):
        return dict(载荷质量_千克=load.mass,载荷惯量=load.I.tolist(),吊点_米=load.rho_vec_list.T.tolist(),
                    绳长_米=np.asarray(load.cable_length).tolist(),机重_千克=[a.mass for a in craft],
                    机体惯量=[a.I.tolist() for a in craft],单机预算_牛=[a.maxF for a in craft],重力=load.grav)
    got=summary(p,u)
    for key,value in summary(expected,team).items():
        if not np.allclose(got[key],value,rtol=0,atol=1e-8):
            raise ValueError("两种参数读取结果不符 "+key)
    files=[locked,*sorted(locked.parent.glob("*.yaml")),base/"运输任务"/"山地圆柱运输任务.json"]
    got["输入SHA256"]={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in files}
    return got
