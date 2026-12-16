"""Mountain research case. All forces in N, velocities in world m/s."""
import numpy as np
from scipy.spatial.transform import Rotation


def box_drag(relative, rotation, sides, density, cd):
    # A_proj * |relative| = sum(face area * normal component of flow).
    a,b,c = sides
    projected = np.abs(rotation.T @ relative) @ [b*c, a*c, a*b]
    return 0.5*density*cd*projected*relative


def payload_wrench(env, state, t, geometry):
    flow, moment = env.wrench(state[:3], t, velocity_field=True)
    rotation = Rotation.from_quat(state[[7,8,9,6]]).as_matrix()
    offset = np.array(geometry['几何中心相对质心_米'])
    velocity = state[3:6] + rotation @ np.cross(state[10:13], offset)
    density = env.config['廊道扰动']['随机阵风']['空气密度_千克每立方米']
    force = box_drag(flow-velocity, rotation, geometry['箱体尺寸_米'], density, env.drag_coefficient)
    return force, moment + np.cross(offset, rotation.T @ force), flow


def set_drag(env, cfg):
    cd = float(cfg['箱体阻力系数'])
    wind = env.config['廊道扰动']['随机阵风']
    density = float(wind['空气密度_千克每立方米'])
    if not np.isfinite([cd,density]).all() or min(cd,density)<=0 or '风速范围_米每秒' not in wind:
        raise ValueError('山地阻力需要有效阻力系数、密度和风速')
    env.drag_coefficient = cd
    env.speed_limits = cfg.get('单机速度包络_米每秒',dict(水平=20.,上升=5.,下降=3.))
    if any(not np.isfinite(env.speed_limits[k]) or env.speed_limits[k]<=0 for k in ('水平','上升','下降')):
        raise ValueError('单机速度包络需为有限正数')
    env.config['廊道扰动']['性质'] = '全航段按箱体相对风速和投影面积计算，旧等效面积不参与。风廊内叠加横风风速与独立机体系扰动力矩。'

    if "全系统气动" in cfg:
        env.air = AirLoads(env, cfg["全系统气动"])


def projected_drag(relative, rotations, cda, density):
    """World velocities and effective body-axis areas. One row per airframe."""
    normal = np.abs(np.einsum("nji,nj->ni", rotations, relative))
    return .5*density*(normal @ cda)[:,None]*relative


def line_drag(relative, segment, density, diameter, cd):
    """Straight span midpoint rule. Ignore flow along the line."""
    length = np.linalg.norm(segment,axis=1)
    q = segment/np.maximum(length[:,None],1e-12)
    crossflow = relative - q*np.sum(q*relative,axis=1)[:,None]
    return (.5*density*cd*diameter*length*np.linalg.norm(crossflow,axis=1))[:,None]*crossflow


class AirLoads:
    """Evaluate at the control clock and hold physical forces for one cycle."""
    def __init__(self, env, settings):
        self.env = env
        self.cda = np.asarray(settings["机体系等效阻力面积_平方米"],float)
        self.background = np.asarray(settings["背景风世界系_米每秒"],float)
        self.cd = float(settings["绳横流阻力系数"])
        self.d = float(settings["绳直径_米"])
        self.gain = float(settings["风廊风速倍率"])
        self.zone_moment = bool(settings["风廊附加力矩"])
        zone = env.config["廊道扰动"]
        self.density = float(zone["随机阵风"]["空气密度_千克每立方米"])
        if (self.cda.shape!=(3,) or self.background.shape!=(3,) or
                not np.isfinite(np.r_[self.cda,self.background,self.cd,self.d,self.gain]).all()
                or min(self.cda)<=0 or min(self.cd,self.d)<=0 or self.gain<0):
            raise ValueError("机体等效面积、背景风、绳径、系数或风廊倍率无效")
        zone["性质"]="各物体独立采样相对气流，风速范围为倍率前输入，旧等效面积不参与"
        zone["全系统气动"]=settings
        self.rows=[]

    def flow(self, point, t):
        if not self.gain:
            return self.background, np.zeros(3)
        wind,moment=self.env.wrench(point,t,velocity_field=True)
        return self.background+self.gain*wind, moment if self.zone_moment else np.zeros(3)

    def evaluate(self, x, t, p, slack):
        parts=x.reshape(-1,13)
        rot=Rotation.from_quat(parts[:,[7,8,9,6]]).as_matrix()
        robots=parts[1:]
        R=rot[0]
        geo=p.vehicle_geometry
        offset=np.asarray(geo["几何中心相对质心_米"])
        center=x[:3]+R@offset
        velocity=x[3:6]+R@np.cross(x[10:13],offset)
        wind,moment=self.flow(center,t)
        box=box_drag(wind-velocity,R,geo["箱体尺寸_米"],self.density,self.env.drag_coefficient)
        rho=p.rho_vec_list.T
        anchors=x[:3]+rho@R.T
        va=x[3:6]+np.cross(x[10:13],rho)@R.T
        mid=(anchors+robots[:,:3])*.5
        vm=(va+robots[:,3:6])*.5
        wa=np.array([self.flow(pos,t)[0] for pos in robots[:,:3]])
        wl=np.array([self.flow(pos,t)[0] for pos in mid])
        bodies=projected_drag(wa-robots[:,3:6],rot[1:],self.cda,self.density)
        lines=line_drag(wl-vm,robots[:,:3]-anchors,self.density,self.d,self.cd)
        lines[np.asarray(slack,bool)]=0.
        # Equal endpoint shares conserve net force, moment and midpoint work.
        force=box+.5*lines.sum(axis=0)
        torque=moment+np.cross(offset,R.T@box)+.5*np.cross(rho,lines@R).sum(axis=0)
        self.box,self.bodies,self.lines,self.wind=box,bodies,lines,wind
        self.winds=np.vstack([wind,wa,wl])
        self.velocities=np.vstack([velocity,robots[:,3:6],vm])
        self.forces=np.vstack([box,bodies,lines])
        self.moment=moment
        return force,torque,bodies+.5*lines

    def record(self,t):
        self.rows.append([t,*self.winds.ravel(),*self.velocities.ravel(),
                          *self.forces.ravel(),*self.moment])

    def save(self,out):
        import csv
        names=["箱体"]+[f"机体{i+1}" for i in range(len(self.bodies))]+[f"绳{i+1}" for i in range(len(self.lines))]
        header=["任务时间_秒"]+[obj+k+a+unit for k,unit in (("风速","_米每秒"),("速度","_米每秒"),("气动力","_牛"))
              for obj in names for a in "XYZ"]+["附加力矩"+a+"_牛米" for a in "XYZ"]
        with (out/"分部气动.csv").open("w",encoding="utf-8-sig",newline="") as stream:
            w=csv.writer(stream)
            w.writerow(header)
            w.writerows(self.rows)
