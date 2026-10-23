"""ROS adapter for the massive elastic cable model; keeps RotorTM topics."""
import time,threading
from pathlib import Path
from collections import deque
import numpy as np
import yaml
import rospy
from nav_msgs.msg import Odometry,Path as RosPath
from geometry_msgs.msg import PoseStamped,Point,Wrench,WrenchStamped,TransformStamped
from visualization_msgs.msg import Marker,MarkerArray
from std_msgs.msg import Float64MultiArray,ColorRGBA,String
from rotor_tm_msgs.msg import FMCommand
from cable_geometry import cable_marker_segments
from ground_takeoff import initialize_ground,TakeoffController,TakeoffParameters
from rotor_tm_msgs.msg import PositionCommand
from std_srvs.srv import Trigger,TriggerResponse
from flexible_cables import CableParameters,FlexibleTransport,rotations

class FlexibleSimulation:
    def __init__(self,payload,uavs,config_path):
        rospy.init_node('simulation')
        if payload.mechanism_type!='Cable' or payload.payload_type!='Rigid Body':
            raise ValueError('Flexible model currently supports rigid payloads with cables')
        config=yaml.safe_load(Path(config_path).read_text())
        material=config['material'];numerics=config['numerics']
        params=CableParameters(segments=numerics['segments'],linear_density=material['linear_density_kg_per_m'],
            axial_rigidity=material['axial_rigidity_N'],axial_viscosity=material['axial_viscosity_N_s'],
            drag_per_length=material['linear_drag_N_s_per_m2'],max_substep=numerics['max_substep_s'])
        self.model=FlexibleTransport(payload,uavs,params,config['initial_payload_position_m'])
        self.ground_start=rospy.get_param('~ground_start',False)
        if self.ground_start:initialize_ground(self.model)
        self.takeoff_parameters=TakeoffParameters(**config.get('takeoff',{}))
        self._ready_since=None
        self.phase='ground' if self.ground_start else 'airborne'
        self.takeoff=None;self.takeoff_start=None;self.external_reference=False
        self.phase_pub=rospy.Publisher('/simulation/phase',String,queue_size=1,latch=True)
        self.reference_pub=rospy.Publisher('/payload/des_traj',PositionCommand,queue_size=1)
        self.reference_sub=rospy.Subscriber('/payload/des_traj',PositionCommand,self.reference_received,queue_size=1)
        self.takeoff_service=rospy.Service('/simulation/takeoff',Trigger,self.start_takeoff)
        self.payload=payload;self.uavs=uavs;self.n=len(uavs)
        self.lock=threading.Lock();self.external=np.zeros(3);self.external_torque=np.zeros(3);self.external_last=0
        info=self.model.diagnostics()
        self.thrusts=self.model.body_masses[1:]*payload.grav+info['top_tension']
        self.moments=np.zeros((self.n,3));self.dt=.01
        self.publishers={}
        for topic,msg in [('system/applied_thrust',Float64MultiArray),('system/support_forces',Float64MultiArray),('system/marker',MarkerArray),('payload/odom',Odometry),('payload/odom_ground_truth',Odometry),('payload/path',RosPath),('rope/endpoint_tensions',Float64MultiArray),('rope/max_strain',Float64MultiArray),('rope/slack_segments',Float64MultiArray)]:
            self.publishers[topic]=rospy.Publisher(topic,msg,queue_size=1)
        self.subscribers=[]
        for i,name in enumerate(payload.uav_in_team):
            self.publishers[name+'/cable_force']=rospy.Publisher(name+'/cable_force',WrenchStamped,queue_size=1)
            for suffix in ['odom','attach']: self.publishers[name+'/'+suffix]=rospy.Publisher(name+'/'+suffix,Odometry,queue_size=1)
            self.subscribers.append(rospy.Subscriber('/controller_%d/%s/fm_cmd'%(i+1,name),FMCommand,self.command,i,queue_size=1,tcp_nodelay=True))
        self.subscribers.append(rospy.Subscriber('/payload/ext_wrench',Wrench,self.external_command,queue_size=1))
        import tf2_ros
        self.tf_broadcaster=tf2_ros.StaticTransformBroadcaster()
        transform=TransformStamped();transform.header.stamp=rospy.Time.now();transform.header.frame_id='world';transform.child_frame_id='simulator';transform.transform.rotation.w=1
        self.tf_broadcaster.sendTransform(transform)
        self.trace=deque(maxlen=5000);self.tick=0;self.simulation_time=rospy.get_time()
        self.width=config.get('visual_diameter_m',.004)
        rospy.logwarn('Flexible cable material values are EXAMPLE parameters, not measured rope properties.')
        rate=rospy.Rate(100)
        while not rospy.is_shutdown():
            with self.lock:
                thrusts=self.thrusts.copy();moments=self.moments.copy()
                ext=self.external.copy() if time.monotonic()-self.external_last<.5 else np.zeros(3)
                ext_torque=self.external_torque.copy() if time.monotonic()-self.external_last<.5 else np.zeros(3)
            if self.phase=='ground':
                thrusts=np.zeros(self.n);moments=np.zeros((self.n,3))
            elif self.takeoff is not None and self.phase!='airborne':
                elapsed=self.simulation_time-self.takeoff_start
                thrusts,moments=self.takeoff.commands(elapsed)
                if self.takeoff.ready(elapsed):
                    if self._ready_since is None:self._ready_since=self.simulation_time
                else:self._ready_since=None
                if self._ready_since is not None and self.simulation_time-self._ready_since>=self.takeoff.parameters.handover_dwell:
                    self.phase='airborne'
                    rospy.loginfo('Takeoff actual-state criteria held; handing over to cooperative controller.')
                elif elapsed>max(45.,self.takeoff.total_duration*3):self.phase='takeoff_timeout_hold'
                else:self.phase=self.takeoff.phase_name(elapsed)
            thrusts=np.clip(thrusts,0,[u.maxF for u in self.uavs])
            self.applied_thrust=thrusts.copy()
            self.model.step(self.dt,thrusts,moments,ext,ext_torque)
            self.simulation_time+=self.dt
            self.publish(rospy.Time.from_sec(self.simulation_time))
            rate.sleep()

    def reference_received(self,message):
        if self.phase=='airborne' and message._connection_header.get('callerid')!=rospy.get_name():
            self.external_reference=True

    def start_takeoff(self,request):
        with self.lock:
            if self.phase!='ground':return TriggerResponse(False,'Restart scene to reset; current phase: '+self.phase)
            self.takeoff=TakeoffController(self.model,parameters=self.takeoff_parameters)
            self.takeoff.max_thrust=np.array([u.maxF for u in self.uavs])
            self.takeoff_start=self.simulation_time;self.phase='rope_tensioning'
        return TriggerResponse(True,'Ground takeoff started')

    def command(self,message,index):
        with self.lock:
            self.thrusts[index]=max(0,float(message.thrust))
            self.moments[index]=[message.moments.x,message.moments.y,message.moments.z]

    def external_command(self,message):
        with self.lock:
            self.external[:]=[message.force.x,message.force.y,message.force.z]
            self.external_torque[:]=[message.torque.x,message.torque.y,message.torque.z]
            self.external_last=time.monotonic()

    @staticmethod
    def odometry(body,stamp):
        m=Odometry();m.header.stamp=stamp;m.header.frame_id='simulator'
        p=m.pose.pose.position;p.x,p.y,p.z=map(float,body[:3])
        q=m.pose.pose.orientation;q.w,q.x,q.y,q.z=map(float,body[6:10])
        v=m.twist.twist.linear;v.x,v.y,v.z=map(float,body[3:6])
        w=m.twist.twist.angular;w.x,w.y,w.z=map(float,body[10:13])
        return m

    @staticmethod
    def mesh(body,stamp,resource,scale,identifier,color):
        m=Marker();m.header.frame_id='simulator';m.header.stamp=stamp;m.id=identifier;m.type=Marker.MESH_RESOURCE;m.action=Marker.ADD
        m.pose=FlexibleSimulation.odometry(body,stamp).pose.pose
        m.scale.x=m.scale.y=m.scale.z=scale
        m.color.r,m.color.g,m.color.b=color;m.color.a=1;m.mesh_resource=resource
        return m

    def publish(self,stamp):
        bodies=self.model.state[:self.model.body_size].reshape(self.n+1,13)
        self.phase_pub.publish(String(data=self.phase))
        if self.ground_start and (self.phase!='airborne' or not self.external_reference):
            reference=PositionCommand();reference.header.stamp=stamp;reference.header.frame_id='simulator'
            reference.position.z=1.;reference.quaternion.w=1.
            self.reference_pub.publish(reference)
        applied=getattr(self,'applied_thrust',np.zeros(self.n))
        self.publishers['system/applied_thrust'].publish(Float64MultiArray(data=list(map(float,applied))))
        payload_message=self.odometry(bodies[0],stamp)
        self.publishers['payload/odom'].publish(payload_message)
        self.publishers['payload/odom_ground_truth'].publish(payload_message)
        info=self.model.diagnostics();markers=MarkerArray()
        support=np.zeros(self.n+1)
        if self.model.ground_heights is not None:
            delta=info['points'][:,-1]-info['points'][:,0]
            direction=delta/np.maximum(np.linalg.norm(delta,axis=1,keepdims=True),1e-12)
            upward=np.r_[np.sum(info['bottom_tension']*direction[:,2]),
                         applied*rotations(bodies[1:,6:10])[:,2,2]-info['top_tension']*direction[:,2]]
            contact=bodies[:,2]<=self.model.ground_heights+1e-7
            support[contact]=np.maximum(0,self.model.body_masses*self.model.gravity-upward)[contact]
        self.publishers['system/support_forces'].publish(Float64MultiArray(data=list(map(float,support))))
        for i,name in enumerate(self.payload.uav_in_team):
            self.publishers[name+'/odom'].publish(self.odometry(bodies[i+1],stamp))
            sensor=WrenchStamped();sensor.header.stamp=stamp;sensor.header.frame_id='simulator'
            delta=info['points'][i,0]-info['points'][i,-1]
            force=info['top_tension'][i]*delta/max(np.linalg.norm(delta),1e-12)
            sensor.wrench.force.x,sensor.wrench.force.y,sensor.wrench.force.z=map(float,force)
            self.publishers[name+'/cable_force'].publish(sensor)
            attachment=bodies[0].copy();attachment[:3]=info['points'][i,0]
            r=rotations(bodies[:1,6:10])[0]
            attachment[3:6]+=r@np.cross(bodies[0,10:13],self.model.rho[i])
            self.publishers[name+'/attach'].publish(self.odometry(attachment,stamp))
            markers.markers.append(self.mesh(bodies[i+1],stamp,self.uavs[i].mesh_path,.5,i,(0,.15,.85)))
        cable=Marker();cable.header.stamp=stamp;cable.header.frame_id='simulator';cable.id=self.n+1
        cable.type=Marker.LINE_LIST;cable.action=Marker.ADD;cable.pose.orientation.w=1;cable.scale.x=self.width;cable.color.a=1
        cable.color.r=.45;cable.color.g=.24;cable.color.b=.08
        tensions=info['segment_tensions']
        any_unresolved=False
        for i in range(self.n):
            segments,resolved=cable_marker_segments(info['points'][i],tensions[i])
            any_unresolved|=not resolved
            color=ColorRGBA(.5,.5,.5,.6) if not resolved else ColorRGBA(.45,.24,.08,1)
            for segment in segments:
                for point in segment:
                    cable.points.append(Point(*map(float,point)));cable.colors.append(color)
        label=Marker();label.header=cable.header;label.id=self.n+3;label.type=Marker.TEXT_VIEW_FACING
        label.pose.position.x,label.pose.position.y,label.pose.position.z=map(float,bodies[0,:3]+[0,0,.3])
        label.pose.orientation.w=1.;label.scale.z=.08;label.color=ColorRGBA(.25,.25,.25,1.)
        label.text='SLACK: shape not simulated' if any_unresolved else 'TAUT: elastic-link model'
        markers.markers.append(label)
        markers.markers.append(cable)
        markers.markers.append(self.mesh(bodies[0],stamp,self.payload.mesh_path,1,self.n+2,(.3,.36,.4)))
        self.publishers['system/marker'].publish(markers)
        if self.tick%5==0:
            pose=PoseStamped();pose.header=payload_message.header;pose.pose=payload_message.pose.pose;self.trace.append(pose)
            path=RosPath();path.header=payload_message.header;path.poses=list(self.trace);self.publishers['payload/path'].publish(path)
        self.tick+=1
        for topic,values in [('rope/endpoint_tensions',np.r_[info['bottom_tension'],info['top_tension']]),('rope/max_strain',info['max_strain']),('rope/slack_segments',info['slack_segments'])]:
            self.publishers[topic].publish(Float64MultiArray(data=list(map(float,values))))
