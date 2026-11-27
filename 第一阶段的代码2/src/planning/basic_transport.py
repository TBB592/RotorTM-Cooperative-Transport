"""Small roundtrip for isolated hover/start/stop verification, airborne start."""
import numpy as np
class BasicMission:
 def __init__(self,distance=1.,leg=4.,hold=4.,hover=False,polynomial_order=5):
  self.distance=float(distance);self.leg=float(leg);self.hold=float(hold);self.hover=hover;self.duration=2*self.leg+self.hold;self.motion_duration=2*self.leg
  if polynomial_order not in (5,7):raise ValueError('Reference polynomial order must be 5 or 7')
  self.polynomial_order=polynomial_order
  if self.leg<=0 or self.hold<3:raise ValueError('Invalid basic task timing')
 def sample(self,t):
  if self.hover or t<=0 or t>=2*self.leg:return tuple(np.zeros(3) for _ in range(4))
  back=t>=self.leg;v=(t-self.leg)/self.leg if back else t/self.leg;T=self.leg
  if self.polynomial_order==7:
   # Unique degree-seven rest-to-rest segment with zero endpoint jerk.
   # Only the reference changes; the native physical state is never assigned.
   s=35*v**4-84*v**5+70*v**6-20*v**7
   d=(140*v**3-420*v**4+420*v**5-140*v**6)/T
   dd=(420*v*v-1680*v**3+2100*v**4-840*v**5)/T**2
   ddd=(840*v-5040*v*v+8400*v**3-4200*v**4)/T**3
  else:
   s=10*v**3-15*v**4+6*v**5;d=(30*v*v-60*v**3+30*v**4)/T;dd=(60*v-180*v*v+120*v**3)/T**2;ddd=(60-360*v+360*v*v)/T**3
  out=np.array([s,d,dd,ddd])*self.distance
  if back:out=np.array([self.distance-out[0],-out[1],-out[2],-out[3]])
  return tuple(np.array([a,0.,0.]) for a in out)
 def summary(self):
  return {'类型':'基础悬停' if self.hover else '基础直线往返起停','时间缩放阶数':self.polynomial_order,'单程距离_米':self.distance,'单程时间_秒':self.leg,'运动时间_秒':self.motion_duration,'终点保持_秒':self.hold,'总任务时间_秒':self.duration,'边界':'从空中平衡初态开始，不含接触与地面起飞'}
