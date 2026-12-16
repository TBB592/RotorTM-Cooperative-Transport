"""Known AABB map and spatial test wrench, not a CFD or contact dynamics model."""
import heapq
import numpy as np

def segment_hits_box(a,b,box,padding=0.):
 a,b=np.asarray(a,float),np.asarray(b,float);lo,hi=np.asarray(box,float)
 lo,hi=lo-padding,hi+padding;d=b-a;t0,t1=0.,1.
 for i in range(3):
  if abs(d[i])<1e-12:
   if a[i]<lo[i] or a[i]>hi[i]:return False
  else:
   u,v=sorted([(lo[i]-a[i])/d[i],(hi[i]-a[i])/d[i]])
   t0,t1=max(t0,u),min(t1,v)
   if t0>t1:return False
 return True

def payload_geometry_center(center_of_mass, rotation, parameters):
 geometry=getattr(parameters,'vehicle_geometry',{})
 offset=np.asarray(geometry.get('几何中心相对质心_米',[0.,0.,0.]),float)
 if offset.shape!=(3,) or not np.isfinite(offset).all():
  raise ValueError('箱体几何中心偏置应为有限的三维向量')
 return center_of_mass+rotation@offset


def minimum_center_distance(uav_radius, constraints):
 radius = float(uav_radius)
 configured = float(constraints.get('中心距离下限_米', 0.))
 if not np.isfinite([radius, configured]).all() or min(radius, configured) < 0:
  raise ValueError('保守球半径和机间中心距离下限必须为非负有限值')
 return max(2 * radius, configured)


def plan_3d(start,goal,obstacles,envelope,resolution,bounds,extra_clear=None):
 start,goal=np.asarray(start,float),np.asarray(goal,float);low,high=np.asarray(bounds,float).reshape(2,3)
 if resolution<=0 or envelope<0 or not np.isfinite(np.r_[start,goal,low,high,envelope,resolution]).all():raise ValueError('规划参数无效')
 if np.any(high<low) or any(np.any(p<low) or np.any(p>high) for p in [start,goal]):raise ValueError('起终点超出地图')
 def clear(a,b):return not any(segment_hits_box(a,b,o,envelope) for o in obstacles) and (extra_clear is None or extra_clear(a,b))
 if not clear(start,start) or not clear(goal,goal):raise ValueError('运输编队包络不能通过起终点')
 def idx(p):return tuple(np.rint((p-low)/resolution).astype(int))
 def pos(k):return low+np.asarray(k)*resolution
 limit=np.floor((high-low)/resolution).astype(int)
 def connected_index(p):
  nearest=np.asarray(idx(p));candidates=[]
  for d in [(i,j,k) for i in [-1,0,1] for j in [-1,0,1] for k in [-1,0,1]]:
   k=tuple(nearest+d)
   if min(k)>=0 and np.all(np.asarray(k)<=limit) and clear(p,pos(k)):candidates.append((np.linalg.norm(pos(k)-p),k))
  if not candidates:raise ValueError('端点相邻栅格均不可行')
  return min(candidates)[1]
 first,last=connected_index(start),connected_index(goal)
 costs={first:0.};parent={};q=[(np.linalg.norm(start-goal),0.,first)]
 moves=[(i,j,k) for i in [-1,0,1] for j in [-1,0,1] for k in [-1,0,1] if (i or j or k) and all(delta==0 or limit[axis]>0 for axis,delta in enumerate((i,j,k)))]
 while q:
  _,g,k=heapq.heappop(q)
  if g>costs[k]+1e-10:continue
  if k==last:break
  for delta in moves:
   n=tuple(np.asarray(k)+delta)
   if min(n)<0 or np.any(np.asarray(n)>limit) or not clear(pos(k),pos(n)):continue
   ng=g+np.linalg.norm(delta)*resolution
   if ng>=costs.get(n,float('inf')):continue
   costs[n]=ng;parent[n]=k;heapq.heappush(q,(ng+np.linalg.norm(pos(n)-goal),ng,n))
 if last not in costs:raise ValueError('三维地图无可行路线')
 keys=[last]
 while keys[-1]!=first:keys.append(parent[keys[-1]])
 path=[start]+[pos(k) for k in keys[::-1]]+[goal]
 out=[path[0]];i=0
 while i<len(path)-1:
  j=len(path)-1
  while j>i+1 and not clear(path[i],path[j]):j-=1
  if np.linalg.norm(path[j]-out[-1])>1e-10:out.append(path[j])
  i=j
 return np.asarray(out)

class CorridorEnvironment:
 def __init__(self,config):self.config=config;self.obstacles=config['障碍包围盒_米'];self.records=[]
 def wrench(self,position,t,*,velocity_field=False):
  s=self.config.get('廊道扰动',{});lo,hi=np.asarray(s.get('区域_米',[[0,0,0],[0,0,0]]),float);p=np.asarray(position)
  edge=float(np.min(np.r_[p-lo,hi-p]));u=np.clip(edge/s.get('过渡距离_米',1.),0.,1.);gate=u*u*(3-2*u)
  gust=s.get('随机阵风')
  if gust is not None:
   if gate==0:return np.zeros(3),np.zeros(3)
   interval=float(gust['更新间隔_秒'])
   if interval<=0:raise ValueError('阵风更新间隔必须为正')
   k=int(max(0.,t)//interval);f=max(0.,t)/interval-k
   def load(index):
    random=np.random.default_rng([int(gust['种子']),index])
    if '风速范围_米每秒' in gust:
     speed=random.uniform(*gust['风速范围_米每秒'])
     magnitude=speed if velocity_field else .5*gust['空气密度_千克每立方米']*gust['等效阻力面积_平方米']*speed**2
    else:
     if velocity_field:raise ValueError('阻力模型需要风速输入')
     magnitude=random.uniform(*gust['力幅值范围_牛'])
    angle=np.deg2rad(random.uniform(55.,125.))
    return magnitude*np.array([np.cos(angle),np.sin(angle),0.])
   blend=f*f*(3-2*f)
   return gate*((1-blend)*load(k)+blend*load(k+1)),gate*np.asarray(s.get('外力矩机体系_牛米',[0,0,0]))
  # Repeatable smooth test load, triggered by actual position, never passed to controller.
  return gate*(1+.2*np.sin(2*np.pi*.3*t))*np.asarray(s.get('外力世界系_牛',[0,0,0])),gate*np.asarray(s.get('外力矩机体系_牛米',[0,0,0]))
 def apply(self,plant,t):
  from native_wrench import physical_to_native_wrench
  plant.model.air_force=None
  if hasattr(self,'air'):
   f,m,plant.model.air_force=self.air.evaluate(plant.state,t,plant.model.pl_params,plant.model.cable_is_slack)
  elif hasattr(self,'drag_coefficient'):
   from mountain_physics import payload_wrench
   f,m,_=payload_wrench(self,plant.state[:13],t,plant.model.pl_params.vehicle_geometry)
  else:
   f,m=self.wrench(plant.state[:3],t)
  plant.model.physical_payload_wrench=(f.copy(),m.copy())
  plant.model.ext_force,plant.model.ext_torque=physical_to_native_wrench(plant,f,m,air=plant.model.air_force)
  return f,m
 def collision(self,x,p,uav_radius,box_radius):
  from scipy.spatial.transform import Rotation
  rot=Rotation.from_quat(np.r_[x[7:10],x[6]]).as_matrix();anchors=x[:3]+(rot@p.rho_vec_list).T
  robots=np.asarray([x[13*(i+1):13*(i+1)+3] for i in range(p.nquad)])
  hits=[]
  limits=getattr(p,'control_constraints',{})
  for i in range(p.nquad+1):
   q=x[13*i+6:13*i+10];q=q/np.linalg.norm(q)
   tilt=np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1)))
   bound=limits.get('载荷倾角限制_度',35.) if i==0 else limits.get('合力锥半角_度',25.)
   if tilt>bound:hits.append('载荷实际倾角超限' if i==0 else '无人机%d实际倾角超限'%i)
  center=payload_geometry_center(x[:3],rot,p)
  for k,o in enumerate(self.obstacles):
   if segment_hits_box(center,center,o,box_radius):hits.append('箱体保守球包络/障碍%d'%k)
   for i in range(p.nquad):
    if segment_hits_box(robots[i],robots[i],o,uav_radius):hits.append('无人机%d/障碍%d'%(i+1,k))
    if segment_hits_box(anchors[i],robots[i],o,.02):hits.append('绳索%d/障碍%d'%(i+1,k))
  # Apply the same geometry and configured clearance as offline acceptance.
  minimum = minimum_center_distance(uav_radius, limits)
  for i in range(p.nquad):
   for j in range(i):
    distance = np.linalg.norm(robots[i] - robots[j])
    if distance <= 2 * uav_radius:
     hits.append('无人机包络相交%d/%d' % (i+1, j+1))
    elif distance <= minimum:
     hits.append('无人机中心距离低于配置净空%d/%d' % (i+1, j+1))
  return hits

def make_mission(config):
 from route_planning import WaypointMission
 waypoints=config['必经点_米'];path=[np.asarray(waypoints[0],float)]
 for a,b in zip(waypoints[:-1],waypoints[1:]):
  part=plan_3d(a,b,config['障碍包围盒_米'],config['编队保守球半径_米'],config['栅格_米'],config['地图范围_米'])
  path.extend(part[1:])
 mission=WaypointMission(path,config['速度上限_米每秒'],config['加速度上限_米每二次方秒'],config['jerk上限_米每三次方秒'],config.get('终点保持_秒',5))
 old=mission.summary
 def summary():
  result=old();result.update(类型='三维廊道升降绕障运输',运动时间_秒=mission.motion_duration,环境=config,边界='已知静态AABB地图；三维A*连续线段检查；逐段停车；保守编队包络，非在线感知、非接触碰撞或CFD')
  return result
 mission.summary=summary
 return mission,CorridorEnvironment(config)
