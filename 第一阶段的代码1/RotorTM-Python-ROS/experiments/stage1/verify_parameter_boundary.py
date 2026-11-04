from pathlib import Path
import sys,json,csv,time,hashlib
import numpy as np,yaml
root=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(root.parent),str(root/'rotor_tm_utils/src/rotor_tm_utils'),str(root/'rotor_tm_sim/src/rotor_tm_sim'),str(root/'experiments/stage1')]
from data_paths import new_run_directory
from transport_parameters import load_transport_parameters
from model_factory import model
from ground_takeoff import initialize_ground,TakeoffController

def main():
    case=sys.argv[1];out=Path(sys.argv[2])/case;out.mkdir(parents=True,exist_ok=True)
    config=root/'rotor_tm_config/config';base=config/'load_params/triangular_payload.yaml'
    physical=yaml.safe_load(base.read_text());nominal=yaml.safe_load(base.read_text())
    if case=='真实载荷增重20%':physical['mass']*=1.2;physical['inertia']={k:v*1.2 for k,v in physical['inertia'].items()}
    if case=='标称载荷增重20%':nominal['mass']*=1.2;nominal['inertia']={k:v*1.2 for k,v in nominal['inertia'].items()}
    pp=out/'真实载荷配置.yaml';npth=out/'控制器标称载荷配置.yaml'
    pp.write_text(yaml.safe_dump(physical));npth.write_text(yaml.safe_dump(nominal))
    nominal=load_transport_parameters(npth,config/'attach_mechanism/cable/3_robots_triangular_payload_1m.yaml',config/'uav_params',config/'rope_params/hybrid_cables.yaml')
    plant=model(payload_path=pp);initialize_ground(plant);controller=TakeoffController(plant,nominal=nominal)
    (out/'参数快照.json').write_text(json.dumps({'工况':case,'真实刚体质量_千克':plant.body_masses.tolist(),'控制器标称参数':nominal.snapshot(),'参数入口':controller.parameter_source,'参数性质':'用户设定的仿真对象参数与独立标称参数，不是实测'},ensure_ascii=False,indent=2),encoding='utf-8')
    rows=[];qualified=None;since=None;start=time.perf_counter()
    for k in range(1800):
        t=k*.01;state=plant.state.copy();F,M=controller.commands(t)
        if not np.array_equal(state,plant.state):raise RuntimeError('Controller wrote physical state')
        b=plant.geometry()[0];T=plant.diagnostics()['top_tension'];q=b[0,6:10]
        rows.append([t,*b[:,:6].ravel(),*F,*T,float(np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1))))])
        plant.step(.01,F,M)
        if controller.ready(t+.01):
            if since is None:since=t+.01
            if qualified is None and t+.01-since>=controller.parameters.handover_dwell:qualified=t+.01
        else:since=None
    b=plant.geometry()[0];a=np.array(rows)
    summary={'工况':case,'仿真时长_秒':18.,'计算墙钟耗时_秒':time.perf_counter()-start,'实际载荷本体质量_千克':physical['mass'],'控制器标称载荷本体质量_千克':yaml.safe_load(npth.read_text())['mass'],'真实载荷含端点质量_千克':float(plant.body_masses[0]),'标称载荷含端点质量_千克':float(controller.nominal_masses[0]),'稳定起飞条件首次连续满足_仿真秒':qualified,'末载荷位置_米':b[0,:3].tolist(),'末载荷速度_米每秒':b[0,3:6].tolist(),'最大载荷倾角_度':float(a[:,-1].max()),'最大单机推力_牛':float(a[:,25:28].max()),'控制器未改写状态':True,'结论范围':'本轮验证参数分离及起飞响应，不代表空中运输全程或未知质心问题解决'}
    with (out/'中文采样数据.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['仿真时间_秒']+[label+'_'+v for label in ['载荷','无人机1','无人机2','无人机3'] for v in ['X_米','Y_米','Z_米','VX_米每秒','VY_米每秒','VZ_米每秒']]+['推力1_牛','推力2_牛','推力3_牛','拉力1_牛','拉力2_牛','拉力3_牛','载荷倾角_度']);w.writerows(rows)
    (out/'结果摘要.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(summary,ensure_ascii=False),flush=True)
if __name__=='__main__':main()