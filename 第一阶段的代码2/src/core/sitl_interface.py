"""PX4 v1.15.4 interface conventions; no geodetic calibration is implied.
For this bridge ONLY, align project X with north, Y with west, Z up (NWU).
Native thrust-positive body is FLU; PX4 body is FRD.
"""
import numpy as np
C=np.diag([1.,-1.,-1.])
def world_to_ned(v):return C@np.asarray(v,float)
def attitude_to_ned_frd(R):return C@np.asarray(R,float)@C
def normalized_thrust(force,budget):
 if not np.isfinite([force,budget]).all() or budget<=0 or not 0<=force<=budget:raise ValueError('Thrust outside calibrated proxy range')
 return float(force/budget)
class ActuatorWatchdog:
 def __init__(self,timeout=.1):self.timeout=timeout;self.stamp=None;self.arrival=None;self.controls=None
 def accept(self,arrival,stamp,controls):
  a=np.asarray(controls,float)
  if not np.isfinite(np.r_[arrival,stamp,a]).all() or np.any(a<0) or np.any(a>1):raise ValueError('Invalid motor command')
  if self.stamp is not None and (stamp<=self.stamp or arrival<self.arrival):return False
  self.stamp=float(stamp);self.arrival=float(arrival);self.controls=a.copy();return True
 def value(self,clock):
  if self.arrival is None or not 0<=clock-self.arrival<=self.timeout:return None
  return self.controls.copy()

def simulator_endpoint(port):
 if not 1024<=int(port)<=65535:raise ValueError('Invalid simulator port')
 return f'tcpin:127.0.0.1:{int(port)}'

def offboard_endpoint(instance):
 if not 0<=int(instance)<=20:raise ValueError('Invalid PX4 instance')
 return f'udpout:127.0.0.1:{14580+int(instance)}'

class MavlinkHilBridge:
 def __init__(self,port=4560,timeout=.1):
  from pymavlink import mavutil
  self.link=mavutil.mavlink_connection(simulator_endpoint(port),source_system=200,source_component=51);self.watchdog=ActuatorWatchdog(timeout);self.counts={};self.instance=port-4560;self.target_system=self.instance+1;self.offboard=mavutil.mavlink_connection(offboard_endpoint(self.instance),source_system=200,source_component=191)
 def receive(self,wallclock):
  while True:
   msg=self.link.recv_match(blocking=False)
   if msg is None:break
   kind=msg.get_type();self.counts[kind]=self.counts.get(kind,0)+1
   if kind=='HEARTBEAT':self.target_system=msg.get_srcSystem()
   if kind=='HIL_ACTUATOR_CONTROLS':self.watchdog.accept(wallclock,msg.time_usec,msg.controls[:8])
  while True:
   msg=self.offboard.recv_match(blocking=False)
   if msg is None:break
   kind='OFFBOARD_'+msg.get_type();self.counts[kind]=self.counts.get(kind,0)+1
  return self.watchdog.value(wallclock)
 def send_state(self,micros,state,acceleration):
  from scipy.spatial.transform import Rotation
  x=np.asarray(state);Rw=Rotation.from_quat(x[6:10][[1,2,3,0]]).as_matrix();R=attitude_to_ned_frd(Rw);q=Rotation.from_matrix(R).as_quat()[[3,0,1,2]]
  p=world_to_ned(x[:3]);v=world_to_ned(x[3:6]);omega=C@x[10:13];specific=C@Rw.T@(np.asarray(acceleration)+[0,0,9.81]);mag=R.T@np.array([.215,0.,.427])
  lat=int((47.397742+p[0]/111320)*1e7);lon=int((8.545594+p[1]/(111320*np.cos(np.radians(47.397742))))*1e7);alt=int((488.-p[2])*1000);speed=int(np.linalg.norm(v)*100)
  self.link.mav.hil_sensor_send(int(micros),*specific,*omega,*mag,1013.25,0.,488.-p[2],20.,4095)
  self.link.mav.hil_gps_send(int(micros),3,lat,lon,alt,100,100,speed,*[int(a*100) for a in v],0,12)
  self.link.mav.hil_state_quaternion_send(int(micros),q,*omega,lat,lon,alt,*[int(a*100) for a in v],0,0,*[int(a/9.81*1000) for a in specific])
 def attitude_target(self,millis,R,force,budget):
  from scipy.spatial.transform import Rotation
  q=Rotation.from_matrix(attitude_to_ned_frd(R)).as_quat()[[3,0,1,2]]
  self.offboard.mav.set_attitude_target_send(int(millis),self.target_system,1,7,q,0.,0.,0.,normalized_thrust(force,budget))

 def offboard_heartbeat(self):
  self.offboard.mav.heartbeat_send(6,8,0,0,4)
 def request_offboard(self):
  self.offboard.mav.command_long_send(self.target_system,1,176,0,1.,6.,0.,0.,0.,0.,0.)
 def request_attitude_stream(self):
  self.offboard.mav.command_long_send(self.target_system,1,511,0,83.,20000.,0.,0.,0.,0.,0.)
