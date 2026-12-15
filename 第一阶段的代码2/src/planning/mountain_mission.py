"""Known cylindrical obstacles and analytic hill, external to native dynamics."""
import numpy as np
from scipy.interpolate import make_interp_spline,PPoly
from math import comb
from corridor_environment import CorridorEnvironment,payload_geometry_center,plan_3d

def segment_hits_cylinder(a,b,c,padding=0.):
 a,b=np.asarray(a,float),np.asarray(b,float);cx,cy,r,z0,z1=c;d=b-a;r+=padding;z0-=padding;z1+=padding
 lo,hi=0.,1.
 if abs(d[2])<1e-12:
  if not z0<=a[2]<=z1:return False
 else:
  x,y=sorted([(z0-a[2])/d[2],(z1-a[2])/d[2]]);lo,hi=max(lo,x),min(hi,y)
  if lo>hi:return False
 o=a[:2]-[cx,cy];den=d[:2]@d[:2]
 u=np.clip(-o@d[:2]/den,lo,hi) if den>1e-20 else lo
 return np.linalg.norm(o+u*d[:2])<=r

def height(points,s):
 p=np.asarray(points);c=np.asarray(s['中心XY_米']);scale=np.asarray(s['尺度XY_米'])
 h=s['底高_米']+s['山高_米']*np.exp(-np.sum(((p[...,:2]-c)/scale)**2,axis=-1))
 # Capping a Lipschitz surface preserves its slope bound and creates a real flat summit.
 return np.minimum(h,s['平台高度_米']) if '平台高度_米' in s else h

def terrain_slope(s):return s['山高_米']*np.sqrt(2/np.e)*np.linalg.norm(1/np.asarray(s['尺度XY_米']))

def terrain_clear(a,b,s,clearance):
 a,b=np.asarray(a,float),np.asarray(b,float);d=b-a;N=max(1,int(np.ceil(np.linalg.norm(d)/.5)));p=a+np.linspace(0,1,N+1)[:,None]*d
 # Certified between samples using a global Lipschitz bound on z-h(x,y).
 margin=(abs(d[2])+terrain_slope(s)*np.linalg.norm(d[:2]))/(2*N)
 return bool(np.min(p[:,2]-height(p,s))>=clearance+margin)


def random_cylinders(settings,terrain):
 """Reproducible static layout; rejection never silently reduces count."""
 n=int(settings['数量']);bounds=np.asarray(settings['区域XY_米'],float);rr=np.asarray(settings['半径范围_米'],float);hh=np.asarray(settings['高度范围_米'],float);spacing=float(settings['最小中心距离_米'])
 if n<1 or bounds.shape!=(2,2) or not np.all(np.isfinite(np.r_[bounds.ravel(),rr,hh,spacing])) or np.any(bounds[1]<=bounds[0]) or rr[0]<=0 or rr[1]<rr[0] or hh[0]<=0 or hh[1]<hh[0] or spacing<0:raise ValueError('无效随机圆柱设置')
 rng=np.random.default_rng(int(settings['随机种子']));out=[]
 for _ in range(10000):
  xy=rng.uniform(bounds[0],bounds[1]);r=float(rng.uniform(*rr));h=float(rng.uniform(*hh))
  if any(np.linalg.norm(xy-np.asarray(c[:2]))<max(spacing,r+c[2]) for c in out):continue
  z=float(height(xy,terrain));out.append([float(xy[0]),float(xy[1]),r,z,z+h])
  if len(out)==n:return out
 raise ValueError('随机圆柱无法满足指定数量和间距；请扩大区域或减少数量，不静默删除障碍')

def derivative_bound(spline,order):
 # Convert each polynomial interval to Bernstein form, then subdivide its
 # vector convex hull. Every returned value remains a continuous upper bound.
 pp=[PPoly.from_spline((spline.t,spline.c[:,j],spline.k)).derivative(order) for j in range(3)]
 best=0.
 for k,(a,b) in enumerate(zip(pp[0].x[:-1],pp[0].x[1:])):
  if b<=a or a<0 or b>1:continue
  degree=pp[0].c.shape[0]-1;power=np.column_stack([v.c[:,k][::-1] for v in pp])*(b-a)**np.arange(degree+1)[:,None]
  control=np.array([sum(power[i]*comb(j,i)/comb(degree,i) for i in range(j+1)) for j in range(degree+1)])
  pending=[control]
  for _ in range(5):
   pieces=[]
   for c in pending:
    left=[c[0]];right=[c[-1]]
    for j in range(degree):
     c=(c[:-1]+c[1:])/2;left.append(c[0]);right.append(c[-1])
    pieces.extend([np.asarray(left),np.asarray(right[::-1])])
   pending=pieces
  best=max(best,max(float(np.linalg.norm(c,axis=1).max()) for c in pending))
 return best

class SmoothPathMission:
 def __init__(self,path,speed,acceleration,jerk,hold=5.):
  self.path=np.asarray(path,float);self.limits=(speed,acceleration,jerk);self.hold=hold
  dist=np.linalg.norm(np.diff(self.path,axis=0),axis=1)
  if min(self.limits)<=0 or hold<0 or np.any(dist<=0):raise ValueError('无效轨迹限制或重复路径点')
  knots=np.r_[0,np.cumsum(dist)];knots/=knots[-1];zero=np.zeros(3)
  self.spline=make_interp_spline(knots,self.path,k=5,bc_type=([(1,zero),(2,zero)],[(1,zero),(2,zero)]))
  # The knots do not change during flight. Build the derivative splines once.
  self.curves=(self.spline, *(self.spline.derivative(k) for k in (1,2,3)))
  # Derivative B-spline convex hull bounds continuous derivative norms.
  self.bounds=[derivative_bound(self.spline,k) for k in [1,2,3]]
  self.motion_duration=max(self.bounds[0]/speed,np.sqrt(self.bounds[1]/acceleration),np.cbrt(self.bounds[2]/jerk));self.duration=self.motion_duration+hold
 def sample(self,t):
  if t<=0:return self.path[0].copy(),np.zeros(3),np.zeros(3),self.curves[3](0)/self.motion_duration**3
  if t>=self.motion_duration:return self.path[-1].copy(),np.zeros(3),np.zeros(3),np.zeros(3)
  u=t/self.motion_duration
  return tuple(np.asarray(curve(u)/self.motion_duration**k) for k,curve in enumerate(self.curves))
 def summary(self):return {'类型':'山地圆柱绕障连续运输','路径点_米':self.path.tolist(),'运动时间_秒':self.motion_duration,'总任务时间_秒':self.duration,'参考速度加速度jerk上限':list(self.limits),'连续导数控制点保守上界':self.bounds,'参考方法':'五次插值B样条，内部点不停站，端点速度/加速度零；统一时间缩放，不是时间最优解'}


class StopWaypointMission:
 """C2 quintic straight segments: conservative fallback, not time optimal."""
 def __init__(self,path,speed,acceleration,jerk,hold=5.):
  self.path=np.asarray(path,float);self.parts=[SmoothPathMission([a,b],speed,acceleration,jerk,0) for a,b in zip(self.path[:-1],self.path[1:])]
  self.ends=np.cumsum([p.motion_duration for p in self.parts]);self.motion_duration=float(self.ends[-1]);self.duration=self.motion_duration+hold;self.limits=(speed,acceleration,jerk)
 def sample(self,t):
  if t>=self.motion_duration:return self.path[-1].copy(),np.zeros(3),np.zeros(3),np.zeros(3)
  i=min(int(np.searchsorted(self.ends,max(0,t),side='right')),len(self.parts)-1);start=0 if i==0 else self.ends[i-1]
  return self.parts[i].sample(t-start)
 def summary(self):return {'类型':'山地圆柱绕障连续运输','路径点_米':self.path.tolist(),'运动时间_秒':self.motion_duration,'总任务时间_秒':self.duration,'参考速度加速度jerk上限':list(self.limits),'内部停靠次数':len(self.parts)-1,'参考方法':'A*折线分段五次平滑起停，位置速度加速度连续；转折处停靠，非时间最优'}

class MountainEnvironment(CorridorEnvironment):
 def __init__(self,config):
  super().__init__(config);self.cylinders=config['圆柱障碍_米'];self.terrain=config['山地']
 def clear(self,a,b,radius,terrain_margin=None):
  if any(segment_hits_cylinder(a,b,c,radius) for c in self.cylinders):return False
  return terrain_clear(a,b,self.terrain,self.config['地形规划净空_米'] if terrain_margin is None else terrain_margin)
 def collision(self,x,p,uav_radius,box_radius):
  hits=super().collision(x,p,uav_radius,box_radius)
  from scipy.spatial.transform import Rotation
  rot=Rotation.from_quat(np.r_[x[7:10],x[6]]).as_matrix();anchors=x[:3]+(rot@p.rho_vec_list).T
  robots=[x[13*(i+1):13*(i+1)+3] for i in range(p.nquad)]
  points=[(payload_geometry_center(x[:3],rot,p),box_radius,'箱体')]+[(r,uav_radius,'无人机%d'%(i+1)) for i,r in enumerate(robots)]
  for point,r,label in points:
   if any(segment_hits_cylinder(point,point,c,r) for c in self.cylinders):hits.append(label+'圆柱包络碰撞')
   if point[2]-height(point,self.terrain)<r*np.sqrt(1+terrain_slope(self.terrain)**2):hits.append(label+'地形包络越界')
  for i,r in enumerate(robots):
   if any(segment_hits_cylinder(anchors[i],r,c,.02) for c in self.cylinders) or not terrain_clear(anchors[i],r,self.terrain,.02):hits.append('绳索%d环境越界'%(i+1))
  return hits

class MountainAPFFailure(ValueError):
    """Keep the incomplete path available to callers for failure diagnosis."""

    def __init__(self, result):
        self.partial_path = result.path.copy()
        self.iterations = result.iterations
        tail = result.path[-1].tolist() if len(result.path) else None
        super().__init__(f'山脚人工势场{result.reason}，迭代{result.iterations}次，末点XY={tail}')


def mountain_foot_apf(a, b, environment, bounds, radius, settings, grid):
    """Generate the flat mountain-foot detour and retain checked waypoints."""
    from artificial_potential import plan_apf

    a, b = np.asarray(a, float), np.asarray(b, float)
    if abs(a[2] - b[2]) > 1e-9 or not bounds[2] <= a[2] <= bounds[5]:
        raise ValueError('山脚人工势场需要同高且位于山脚高度限制内的起终点')
    altitude = a[2]
    step = float(settings.get('步长_米', grid))
    influence = float(settings.get('作用距离_米', 12.))
    spacing = float(settings.get('样条参考点间距_米', 24.))
    if not np.isfinite(spacing) or spacing <= 0:
        raise ValueError('人工势场样条参考点间距须为有限正数')
    # Same additional planning margin as the legacy mountain search.
    planning_radius = radius + 1.
    relevant = [c[:3] for c in environment.cylinders
                if c[3] - planning_radius <= altitude <= c[4] + planning_radius]
    result = plan_apf(
        a[:2], b[:2], relevant, envelope=planning_radius,
        bounds=[bounds[:2], bounds[3:5]], step=step, influence=influence,
        extra_clear=lambda u, v: environment.clear(np.r_[u, altitude], np.r_[v, altitude], planning_radius),
    )
    if not result.reached:
        raise MountainAPFFailure(result)
    arc = np.r_[0., np.linalg.norm(np.diff(result.path, axis=0), axis=1).cumsum()]
    if len(arc) < 2 or arc[-1] <= 0.:
        raise ValueError('山脚人工势场起终点重合')
    # Reduce unnecessary interpolation knots, keeping the original checked APF
    # polyline when no reduced candidate has valid connecting chords.
    full_path = np.c_[result.path, np.full(len(arc), altitude)]
    path = full_path
    for factor in (1., .5, .25):
        ticks = np.linspace(0., arc[-1], int(np.ceil(arc[-1]/(spacing*factor)))+1)
        proposed = np.stack([np.interp(ticks, arc, full_path[:,i]) for i in range(3)], axis=1)
        if all(environment.clear(u, v, radius) for u, v in zip(proposed[:-1], proposed[1:])):
            path = proposed
            break
    record = {
        '起点_米': a.tolist(), '终点_米': b.tolist(),
        '迭代次数': result.iterations, '势场离散点数': len(result.path),
        '样条参考点数': len(path), '步长_米': step, '作用距离_米': influence,
        '样条参考点目标间距_米': spacing, '规划膨胀半径_米': planning_radius,
        '横向坐标范围_米': [float(path[:,1].min()), float(path[:,1].max())],
    }
    return path, record


def make_mountain_mission(config):
 import copy
 config=copy.deepcopy(config)
 if '随机圆柱布局' in config:config['圆柱障碍_米']=random_cylinders(config['随机圆柱布局'],config['山地'])
 env=MountainEnvironment(config);path=[np.asarray(config['必经点_米'][0],float)]
 planner=config.get('山脚绕障规划','A*')
 if planner not in ('APF','A*'):raise ValueError('山脚绕障规划必须为APF或A*')
 apf_records=[]
 radius=config['编队保守球半径_米']
 for a,b in zip(config['必经点_米'][:-1],config['必经点_米'][1:]):
  bounds=list(config['地图范围_米'])
  mountain_foot=max(a[0],b[0])<=config.get('绕柱阶段终点X_米',-np.inf)
  if mountain_foot:
   bounds[5]=min(bounds[5],config['山脚飞行高度上限_米'])
   if '山脚固定高度_米' in config:bounds[2]=bounds[5]=float(config['山脚固定高度_米'])
  if planner=='APF' and mountain_foot:
   part,record=mountain_foot_apf(a,b,env,bounds,radius,config.get('人工势场',{}),config['栅格_米'])
   apf_records.append(record)
  elif env.clear(a,b,radius+1.):
   part=[np.asarray(a,float),np.asarray(b,float)]
  elif planner=='APF':
   raise ValueError(f'山脚人工势场以外的爬升/进近段未通过净空检查：{a} → {b}')
  else:
   part=plan_3d(a,b,[],radius+1.,config['栅格_米'],bounds,
                extra_clear=lambda x,y:env.clear(x,y,radius+1.))
  path.extend(part[1:])
 if planner=='APF' and not apf_records:raise ValueError('未配置可使用人工势场的山脚段')
 mission=SmoothPathMission(path,config['速度上限_米每秒'],config['加速度上限_米每二次方秒'],config['jerk上限_米每三次方秒'],config.get('终点保持_秒',8))
 N=max(10,int(np.ceil(mission.bounds[0]/.25)));delta=mission.bounds[0]/(2*N)
 safe=all(env.clear(point,point,config['编队保守球半径_米']+delta,config['地形规划净空_米']+np.sqrt(1+terrain_slope(env.terrain)**2)*delta) for point in mission.spline(np.linspace(0,1,N+1)))
 method='样条采样加连续位移上界'
 if not safe:
  if not config.get('平滑失效时分段停靠',False):raise ValueError('平滑轨迹未通过带连续位移余量的环境检查，不输出穿障碍路线')
  if not all(env.clear(a,b,config['编队保守球半径_米']) for a,b in zip(path[:-1],path[1:])):raise ValueError('分段路径未通过几何检查')
  mission=StopWaypointMission(path,config['速度上限_米每秒'],config['加速度上限_米每二次方秒'],config['jerk上限_米每三次方秒'],config.get('终点保持_秒',8));N=len(path)-1;delta=0.;method='逐直线段圆柱连续相交检查与地形Lipschitz界，转折点停靠'
 descent=config.get('山顶下降')
 if descent is not None:
  approach=mission
  start=path[-1];end=start.copy();end[2]=config['山顶交付区']['地面高度_米']+descent['终点中心离地_米']
  if end[2]>=start[2] or not env.clear(start,end,config['编队保守球半径_米']):
   raise ValueError('山顶下降终点不低于进近点或未通过净空检查')
  vertical=SmoothPathMission([start,end],descent['速度上限_米每秒'],.5,.5,config.get('终点保持_秒',8))
  class SummitDelivery:
   motion_duration=approach.motion_duration+vertical.motion_duration
   duration=approach.motion_duration+vertical.duration
   def sample(self,t):
    return approach.sample(t) if t<approach.motion_duration else vertical.sample(t-approach.motion_duration)
   def summary(self):
    result=approach.summary();result.update(下降开始_秒=approach.motion_duration,下降终点_米=end.tolist(),运动时间_秒=self.motion_duration,总任务时间_秒=self.duration)
    result['路径点_米'].append(end.tolist());return result
  mission=SummitDelivery()
 departure=config.get('起始爬升')
 if departure is not None:
  transport=mission
  target=path[0];start=target.copy();start[2]-=departure['爬升高度_米']
  if start[2]>=target[2] or not env.clear(start,target,config['编队保守球半径_米']):
   raise ValueError('起始爬升段未通过净空检查')
  climb=SmoothPathMission([start,target],departure['速度上限_米每秒'],.5,.5,0.)
  class FullFlight:
   motion_duration=climb.motion_duration+transport.motion_duration
   duration=climb.motion_duration+transport.duration
   initial_position=start.copy()
   def sample(self,t):
    if t<=0:return start.copy(),np.zeros(3),np.zeros(3),np.zeros(3)
    return climb.sample(t) if t<climb.motion_duration else transport.sample(t-climb.motion_duration)
   def summary(self):
    result=transport.summary();result['路径点_米'].insert(0,start.tolist())
    if '下降开始_秒' in result:result['下降开始_秒']+=climb.motion_duration
    result.update(起始爬升结束_秒=climb.motion_duration,运动时间_秒=self.motion_duration,总任务时间_秒=self.duration,起始状态='低位张紧悬停')
    return result
  mission=FullFlight()
 if '参考穿越距离_米' in config.get('廊道扰动',{}):
  from wind_course import configure_wind_course
  configure_wind_course(env.config,mission)
 old=mission.summary
 def summary():
  result=old();result.update(环境=config,轨迹几何检查方法=method,连续轨迹几何检查点数=N+1,点间位移上界_米=delta,边界='研究地形/已知圆柱，连续轨迹保守检查，实际逐部件监督；无真实接触/风场/在线感知。终点为空中交付悬停。')
  result['山脚绕障算法']=planner
  if planner=='APF':
   result['人工势场分段记录']=apf_records
   if isinstance(result.get('参考方法'),str):
    result['参考方法']=result['参考方法'].replace('A*折线','人工势场折线')
  return result
 mission.summary=summary
 return mission,env
