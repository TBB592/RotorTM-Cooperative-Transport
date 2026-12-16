"""One-second open-loop consistency windows, driven by recorded applied wrenches."""
import argparse
import json
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from large_ground_cycle import PROFILE, DT, build_xml
from large_mountain_ground_cycle import face_drag
from mountain_profile import independent_parameters, check_baseline
from mountain_mission import MountainEnvironment


def independent_air(env, spec, p, poses, rates, t, density):
    """MuJoCo side, independent force evaluation for straight taut spans."""
    cfg=spec["全系统气动"]
    rot=Rotation.from_quat(poses[:,[4,5,6,3]]).as_matrix()
    def wind(pos):
        v,m=env.wrench(pos,t,velocity_field=True)
        return np.array(cfg["背景风世界系_米每秒"])+v*cfg["风廊风速倍率"],m
    X=poses[0,:3]
    v,m=wind(X)
    forces=np.zeros((4,3))
    forces[0]=face_drag(rot[0],p.vehicle_geometry["箱体尺寸_米"],
                        v-rates[0,:3],density,spec["箱体阻力系数"])
    torque=m.copy() if cfg["风廊风速倍率"] and cfg["风廊附加力矩"] else np.zeros(3)
    for k in range(1,4):
        relative=wind(poses[k,:3])[0]-rates[k,:3]
        area=sum(abs(np.dot(relative,rot[k,:,i]))*cfg["机体系等效阻力面积_平方米"][i] for i in range(3))
        forces[k]=density/2*area*relative
        anchor=p.rho_vec_list[:,k-1]
        start=X+rot[0]@anchor
        span=poses[k,:3]-start
        length=np.linalg.norm(span)
        e=span/length
        start_rate=rates[0,:3]+rot[0]@np.cross(rates[0,3:],anchor)
        air=wind(start+span/2)[0]-(start_rate+rates[k,:3])/2
        normal=np.cross(e,np.cross(air,e))
        half=density*.25*cfg["绳直径_米"]*cfg["绳横流阻力系数"]*length*np.linalg.norm(normal)*normal
        forces[0]+=half
        forces[k]+=half
        torque+=np.cross(anchor,rot[0].T@half)
    return forces,torque


def compare(folder, starts=(0,17,40,80,83,85,87,115,140)):
    folder=Path(folder)
    cfg=json.loads((folder/'初始参数与来源.json').read_text(encoding='utf8'))
    spec=cfg['研究实验配置']
    p,craft=independent_parameters(PROFILE)
    if check_baseline(PROFILE,spec,p,craft)!=cfg['统一基准']:
        raise ValueError("物理参数与记录版本不符")
    env=MountainEnvironment(cfg['任务']['环境'])
    density=env.config['廊道扰动']['随机阵风']['空气密度_千克每立方米']
    geo=p.vehicle_geometry
    sides=np.asarray(geo['箱体尺寸_米'])
    xml=build_xml(p,craft,sides,np.asarray(geo['无人机展开尺寸_米']),np.zeros((3,3)),False)
    model=mj.MjModel.from_xml_string(xml)
    def flag(v):
        return {'True':1.,'False':0.}[v] if v in ('True','False') else float(v)
    native=np.loadtxt(folder/'原生物理状态.csv',delimiter=',',skiprows=1,encoding='utf-8-sig',
                      converters={i:flag for i in (54,55,56)})
    applied=np.loadtxt(folder/'执行器请求与实际.csv',delimiter=',',skiprows=1)
    if not np.isfinite(native).all() or not np.isfinite(applied).all():
        raise ValueError("输入非有限")
    if not np.allclose(np.diff(applied[:,0]),.01,rtol=0,atol=1.e-7):
        raise ValueError("执行器时钟不连续")
    log=[]
    for start in starts:
        # Initialize once at window entry. Never overwrite a propagated state.
        index=int(np.argmin(abs(native[:,0]-start)))
        window=native[index:index+21]
        if len(window)!=21 or not np.allclose(window[:,0],start+np.arange(21)*.05,atol=1e-7,rtol=0):
            raise ValueError("缺少完整状态窗口 "+str(start))
        j=int(np.argmin(abs(applied[:,0]-window[0,1])))
        cmd=applied[j:j+100]
        if len(cmd)!=100 or not np.allclose(cmd[::5,0],window[:-1,1],atol=1.e-7,rtol=0):
            raise ValueError("控制与物理时钟未对齐")
        if not np.allclose(np.c_[cmd[::5,7:10],cmd[::5,28:37]],window[:-1,57:69],atol=1e-7,rtol=0):
            raise ValueError("原生实际输入与执行器记录不符")
        if "全系统气动" in spec and np.any(window[:,54:57]):
            raise ValueError("独立气动核查只支持张紧窗口")
        data=mj.MjData(model)
        x=window[0,2:54].reshape(4,13)
        data.qpos[:]=np.c_[x[:,:3],x[:,6:10]].ravel()
        data.qvel[:]=np.c_[x[:,3:6],x[:,10:13]].ravel()
        for k,row in enumerate(cmd):
            poses=data.qpos.reshape(4,7)
            if "全系统气动" in spec:
                forces,moment=independent_air(env,spec,p,poses,data.qvel.reshape(4,6),start+k*.01,density)
            else:
                forces=np.zeros((4,3))
                flow,moment=env.wrench(poses[0,:3],start+k*.01,velocity_field=True)
                R=Rotation.from_quat(poses[0,[4,5,6,3]]).as_matrix()
                forces[0]=face_drag(R,sides,flow-data.qvel[:3],density,spec['箱体阻力系数'])
            data.xfrc_applied[1,:3]=forces[0]
            for _ in range(round(.01/DT)):
                rot=Rotation.from_quat(poses[:,[4,5,6,3]]).as_matrix()
                data.xfrc_applied[1,3:]=rot[0]@moment
                data.xfrc_applied[2:,:3]=rot[1:,:,2]*row[7:10,None]+forces[1:]
                data.xfrc_applied[2:,3:]=np.einsum('nij,nj->ni',rot[1:],row[28:37].reshape(3,3))
                mj.mj_step(model,data)
            if (k+1)%5==0:
                ref=window[(k+1)//5,2:54].reshape(4,13)
                distance=np.linalg.norm(poses[:,:3]-ref[:,:3],axis=1)
                q1,q2=poses[0,3:7],ref[0,6:10]
                angle=np.degrees(2*np.arccos(np.clip(abs(q1@q2)/(np.linalg.norm(q1)*np.linalg.norm(q2)),0,1)))
                log.append([start,(k+1)*.01,*distance,angle,*poses[0,:3],*ref[0,:3]])
    data=np.array(log)
    if not np.isfinite(data).all():raise ValueError("交叉检查出现非有限结果")
    np.savetxt(folder/'同输入开环.csv',data,delimiter=',',encoding='utf-8-sig',comments='',
               header='起点秒,窗内秒,箱体位置差米,无人机1位置差米,无人机2位置差米,无人机3位置差米,箱体姿态差度,MuJoCo箱体X米,Y米,Z米,RotorTM箱体X米,Y米,Z米')
    result=dict(窗口起点秒=starts,每窗秒=1,箱体位置差峰值米=float(data[:,2].max()),
                机体位置差峰值米=float(data[:,3:6].max()),箱体姿态差峰值度=float(data[:,6].max()),
                说明='窗口内不接控制器，不重置状态，按执行器实际输出驱动。仅检验短时一致性，未验证实物精度。')
    (folder/'同输入开环.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    return result


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("folder",type=Path)
    print(compare(parser.parse_args().folder))
