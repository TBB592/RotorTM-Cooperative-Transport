"""Known-map 2-D A* and stop-at-waypoint timing. Not a perception system."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import heapq
import numpy as np


def segment_clear(a,b,obstacles,envelope):
    a,b=np.asarray(a,float)[:2],np.asarray(b,float)[:2]
    d=b-a;den=float(d@d)
    for x,y,r in obstacles:
        c=np.array([x,y]);s=np.clip((c-a)@d/den,0,1) if den>0 else 0
        if np.linalg.norm(a+s*d-c)<=r+envelope:return False
    return True


def plan_route(start,goal,obstacles,envelope=1.,resolution=.25,bounds=(-2.,-2.,10.,8.)):
    start,goal=np.asarray(start,float),np.asarray(goal,float)
    low=np.array(bounds[:2]);high=np.array(bounds[2:])
    if resolution<=0 or envelope<0 or not np.isfinite(np.r_[start,goal,low,high,resolution,envelope]).all():
        raise ValueError('无效规划参数')
    if np.any(start<low) or np.any(start>high) or np.any(goal<low) or np.any(goal>high):raise ValueError('起终点超出地图')
    if not segment_clear(start,start,obstacles,envelope) or not segment_clear(goal,goal,obstacles,envelope):raise ValueError('起终点位于膨胀障碍内')
    def idx(p):return tuple(np.rint((p-low)/resolution).astype(int))
    def point(i):return low+np.asarray(i)*resolution
    first,last=idx(start),idx(goal);queue=[(float(np.linalg.norm(start-goal)),0.,first)]
    cost={first:0.};parent={};limit=np.floor((high-low)/resolution).astype(int)
    while queue:
        _,g,current=heapq.heappop(queue)
        if g>cost[current]+1e-12:continue
        if current==last:break
        for dx,dy in [(x,y) for x in [-1,0,1] for y in [-1,0,1] if x or y]:
            nxt=(current[0]+dx,current[1]+dy)
            if min(nxt)<0 or np.any(np.asarray(nxt)>limit):continue
            a,b=point(current),point(nxt)
            if not segment_clear(a,b,obstacles,envelope):continue
            ng=g+float(np.linalg.norm(b-a))
            if ng>=cost.get(nxt,float('inf')):continue
            cost[nxt]=ng;parent[nxt]=current
            heapq.heappush(queue,(ng+float(np.linalg.norm(b-goal)),ng,nxt))
    if last not in cost:raise ValueError('未找到可行地图路径，不输出穿越障碍的路线')
    ids=[last]
    while ids[-1]!=first:ids.append(parent[ids[-1]])
    path=[point(i) for i in ids[::-1]];path[0]=start;path[-1]=goal
    # Line-of-sight reduction, with continuous segment-circle clearance checks.
    reduced=[path[0]];i=0
    while i<len(path)-1:
        j=len(path)-1
        while j>i+1 and not segment_clear(path[i],path[j],obstacles,envelope):j-=1
        if not segment_clear(path[i],path[j],obstacles,envelope):raise ValueError('端点离散化连接不可行')
        reduced.append(path[j]);i=j
    return np.asarray(reduced)


class WaypointMission:
    def __init__(self,path,speed=1.,acceleration=.5,jerk=.25,hold=5.):
        path=np.asarray(path,float)
        if path.ndim!=2 or path.shape[0]<2 or path.shape[1] not in [2,3]:raise ValueError('路径须包含至少两个二维或三维点')
        if path.shape[1]==2:path=np.column_stack([path,np.zeros(len(path))])
        distances=np.linalg.norm(np.diff(path,axis=0),axis=1)
        if min(speed,acceleration,jerk)<=0 or hold<0 or min(distances)<=0:raise ValueError('无效轨迹限制或重复点')
        self.path=path;self.hold=hold
        self.times=np.maximum.reduce([distances*1.875/speed,np.sqrt(distances*10/np.sqrt(3)/acceleration),np.cbrt(distances*60/jerk)])
        self.motion_duration=float(self.times.sum());self.duration=self.motion_duration+hold
        self.limits=(speed,acceleration,jerk)
    def sample(self,t):
        if t<=0:return self.path[0].copy(),np.zeros(3),np.zeros(3),np.zeros(3)
        if t>=self.motion_duration:return self.path[-1].copy(),np.zeros(3),np.zeros(3),np.zeros(3)
        ends=np.cumsum(self.times);k=int(np.searchsorted(ends,t,side='right'))
        T=self.times[k];u=(t-(ends[k-1] if k else 0))/T;d=self.path[k+1]-self.path[k]
        return (self.path[k]+d*(10*u**3-15*u**4+6*u**5),d*(30*u*u-60*u**3+30*u**4)/T,
                d*(60*u-180*u*u+120*u**3)/T**2,d*(60-360*u+360*u*u)/T**3)
    def summary(self):
        return {'类型':'已知地图A*路径—逐段静止启停—终点保持','路径点_米':self.path.tolist(),'各段时间_秒':self.times.tolist(),
                '总任务时间_秒':self.duration,'参考速度加速度jerk上限':self.limits,
                '边界':'仅二维已知圆柱障碍与假设包络；每段停车避免曲线抄近路；不是在线感知或全几何动力学安全证明'}


if __name__=='__main__':
    import json
    from pathlib import Path
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    root=PROJECT_ROOT
    out=group_path(root.parent/'数据','路径规划验证');out.mkdir(parents=True,exist_ok=True)
    obstacles=[(4.,3.,1.)];envelope=1.
    path=plan_route((0,0),(8,6),obstacles,envelope)
    mission=WaypointMission(path)
    result={'障碍_中心XY及半径_米':obstacles,'假设系统水平包络_米':envelope,'栅格分辨率_米':.25,
            '路线':mission.summary(),'地图性质':'项目已知静态测试地图，未宣称实地测绘','包络限制':'1m为研究假设，需要实际机体、绳角及跟踪误差包络验证'}
    (out/'路径规划参数与结果.md').write_text('# 基础路径规划验证\n\n```json\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n```\n',encoding='utf-8')
    fig,ax=plt.subplots()
    for x,y,r in obstacles:
        ax.add_patch(plt.Circle((x,y),r,color='gray',alpha=.8))
        ax.add_patch(plt.Circle((x,y),r+envelope,color='orange',fill=False,linestyle='--'))
    ax.plot(path[:,0],path[:,1],'o-',label='A* + collision-checked shortcut')
    ax.plot([0,8],[0,6],'r:',label='Blocked direct line')
    ax.set(xlabel='X (m)',ylabel='Y (m)',aspect='equal');ax.grid();ax.legend()
    fig.savefig(out/'规划路线与障碍包络.png',dpi=160,bbox_inches='tight');plt.close(fig)
    (root/'参数设置/运输任务/已知障碍规划任务.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(out)
