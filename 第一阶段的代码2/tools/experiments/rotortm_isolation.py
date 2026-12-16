"""Eight airborne tests, no contact, gust or feedback from the plant truth."""
import csv
import json
import sys
from itertools import product
from pathlib import Path
from hashlib import sha256
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from synchronous_transport import UpstreamPlant, ControlPolicy, load_parameters, SOURCE
from basic_transport import BasicMission
from research_experiment import make_actuators, configure_bandwidth, configure_outer_bandwidth
from mountain_profile import configure_case,flight_sensor
from force_measurements import SimulatedLoadCells
from data_paths import new_run_directory
from scipy.spatial.transform import Rotation


def trial(folder,settings,noise,delay,actuation):
    tag="N%d_D%d_A%d"%(noise,delay,actuation)
    directory=folder/tag
    directory.mkdir()
    spec=json.loads(json.dumps(settings))
    path=ROOT/'参数设置'/spec["重载基准"]
    p,u=load_parameters(path)
    cp,cu=load_parameters(path)
    configure_bandwidth(cu,spec['控制带宽'])
    configure_outer_bandwidth(cp,spec['控制带宽'])
    plant=UpstreamPlant(p,u)
    control=ControlPolicy("spread_integral",cp,cu,delayed=True,local_imu=True)
    control.integral.gain=spec["控制带宽"]["积分增益_每三次方秒"]
    control.filter.attitude_prediction=spec["延迟姿态预测"]
    baseline=configure_case(spec,path,path,p,u,cp,cu,control)
    if not noise:
        spec["位置标准差_米"]=spec["速度标准差_米每秒"]=0.
    if not delay:spec["通信时延_秒"]=0.
    spec["执行器"]["启用"]=actuation
    # Same nominal estimator gains for all eight rows, change only sensor input.
    sensor=flight_sensor(spec,control,6100)
    control.filter.R=np.diag([settings["位置标准差_米"]**2]*3+[settings["速度标准差_米每秒"]**2]*3)
    motors=make_actuators(spec["执行器"],p,u,plant.model.uav_F)
    limits=np.array([v.maxF for v in u])
    mission=BasicMission(distance=2.,leg=5.,hold=4.,polynomial_order=7)
    params=dict(工况=tag,平台=baseline,任务=mission.summary(),传感器=sensor.configuration(),
                执行器=spec["执行器"],物理步秒=.005,控制步秒=.01,控制带宽=spec["控制带宽"],
                控制器="spread_integral",外部气动力="本试验全部关闭",随机种子=6100,
                原生动力学哈希=sha256((SOURCE/"rotor_tm_sim/src/rotor_tm_sim/simulation_base.py").read_bytes()).hexdigest())
    (directory/"参数.json").write_text(json.dumps(params,ensure_ascii=False,indent=2),encoding='utf8')
    cells=SimulatedLoadCells(noise=0.)
    rows=[]
    failure=None
    for k in range(1401):
        time=k*.01
        state=plant.state.reshape(4,13)
        packet=sensor.sample(k,state)
        control.filter.delay=packet.time-packet.source_time
        raw,torque=control.command(packet.feedback.ravel(),mission,time,k)
        f=np.clip(raw,0,limits)
        if motors is not None:f,torque=motors.step(raw,torque,.01,time)
        control.previous_saturation=bool(np.any(abs(f-raw)>1e-9)) if motors is None else motors.saturated
        control.notify_applied(f)
        rot=Rotation.from_quat(state[:,[7,8,9,6]]).as_matrix()
        tilts=np.degrees(np.arccos(np.clip(rot[:,2,2],-1,1)))
        direction=state[1:,:3]-state[0,:3]-(rot[0]@p.rho_vec_list).T
        direction/=np.linalg.norm(direction,axis=1)[:,None]
        force=cells.sample(plant,time)
        tension=np.sum(direction*force.forces,axis=1)
        ref=mission.sample(time)[0]
        err=np.linalg.norm(state[0,:3]-ref)
        distance=min(np.linalg.norm(state[i,:3]-state[j,:3]) for i,j in ((1,2),(1,3),(2,3)))
        rows.append([time,err,tilts[0],*tension,*f,*ref,*state[0,:6],*packet.feedback[0,:6],packet.source_time,distance,max(tilts[1:])])
        if (not np.isfinite(rows[-1]).all() or min(tension)<=.5 or not force.valid.all() or
            distance<=4.5 or max(tilts[1:])>30 or tilts[0]>45 or np.any(abs(np.clip(raw,0,limits)-raw)>1.e-9)
            or (motors is not None and motors.saturated)):
            failure="张力、间距、倾角、限幅或数值检查失败"
            break
        plant.model.uav_F=f
        plant.model.uav_M=torque.T
        if k<1400:
            plant.step(time,.005)
            plant.step(time+.005,.005)
    a=np.array(rows)
    names="秒,位置误差米,倾角度,绳1牛,绳2牛,绳3牛,推力1牛,推力2牛,推力3牛,参考X,参考Y,参考Z,真值X,真值Y,真值Z,真值VX,真值VY,真值VZ,测量X,测量Y,测量Z,测量VX,测量VY,测量VZ,测量来源秒,最小机距米,最大机体倾角度"
    np.savetxt(directory/"原始记录.csv",a,delimiter=",",header=names,comments="",encoding="utf-8-sig")
    if motors:motors.save(directory/"执行器.csv")
    return [tag,len(a),failure or "",np.sqrt(np.mean(a[:,1]**2)),max(a[:,1]),max(a[:,2]),a[:,3:6].min(),a[:,25].min()]


def main():
    settings=json.loads((ROOT/"参数设置/山地统一实验.json").read_text(encoding="utf8"))
    out=new_run_directory(ROOT.parent/"数据","RotorTM空中分项",publish=False)
    print(out,flush=True)
    (out/"基准.json").write_text(json.dumps(settings,ensure_ascii=False,indent=2),encoding="utf8")
    (out/"实验脚本.py").write_bytes(Path(__file__).read_bytes())
    ok=True
    with (out/"分离对照.csv").open("w",encoding="utf-8-sig",newline="") as stream:
        w=csv.writer(stream)
        w.writerow("工况,样本数,异常,位置RMSE米,最大误差米,倾角峰值度,最小张力牛,最小机距米".split(","))
        for case in product((False,True),repeat=3):
            row=trial(out,settings,*case)
            print(*row,flush=True)
            w.writerow(row)
            stream.flush()
            if row[2]:ok=False
    return 0 if ok else 2


if __name__=="__main__":
    raise SystemExit(main())
