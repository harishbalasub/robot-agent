"""Measured stationary camera sweep. No ROS imports until the driver is created."""
import math,time,threading

OFFSETS=((0,20),(30,20),(-30,20)) # positive pan means left, positive tilt means up

def targets(initial,tilt_sign=1):
    if set(initial)!=set(range(1,6)):raise ValueError('All five measured arm joints are required')
    result=[]
    for pan,tilt in OFFSETS:
        p=dict(initial);p[1]=round(initial[1]+pan/.24);p[4]=round(initial[4]+tilt_sign*tilt/.24)
        if any(not 20<=v<=980 for v in p.values()):raise ValueError('Camera sweep exceeds servo limits; choose another starting arm pose')
        result.append(p)
    return result

class ArmScanDriver:
    def __init__(self,node,tf,stationary,feedback_node=None):
        from ros_robot_controller_msgs.srv import GetBusServoState
        from servo_controller_msgs.msg import ServosPosition
        from sensor_msgs.msg import JointState
        self.node=node;self.tf=tf;self.stationary=stationary;self.initial=None;self.plan=None;self.index=0;self.joints=None;self.joint_time=0.;self.settled_after=0.
        # The supplied feedback node is spun independently of camera processing.
        self.feedback_node=feedback_node
        self.client=(feedback_node or node).create_client(GetBusServoState,'/ros_robot_controller/bus_servo/get_state')
        self.publisher=node.create_publisher(ServosPosition,'/servo_controller',1)
        (feedback_node or node).create_subscription(JointState,'/joint_states',self.joint_message,10)
    def joint_message(self,msg):self.joints=dict(zip(msg.name,msg.position));self.joint_time=time.monotonic()
    def read(self):
        import rclpy
        from ros_robot_controller_msgs.srv import GetBusServoState
        from ros_robot_controller_msgs.msg import GetBusServoCmd
        if not self.client.service_is_ready():raise ValueError('Measured arm feedback service unavailable')
        req=GetBusServoState.Request()
        for sid in range(1,6):
            q=GetBusServoCmd();q.id=sid;q.get_position=1;req.cmd.append(q)
        started=time.monotonic();future=self.client.call_async(req)
        if self.feedback_node is not None:
            # Never spin the camera node (or a node owned by another executor)
            # here. One outstanding request can tolerate a short response delay
            # without queuing duplicate reads on the hardware serial service.
            completed=threading.Event();future.add_done_callback(lambda _:completed.set())
            completed.wait(3.)
        else:rclpy.spin_until_future_complete(self.node,future,timeout_sec=3.)
        self.feedback_seconds=time.monotonic()-started
        if not future.done():
            self.client.remove_pending_request(future);future.cancel()
            raise ValueError('Measured arm feedback timed out after %.2fs'%self.feedback_seconds)
        if future.result() is None:raise ValueError('Measured arm feedback returned no result')
        res=future.result()
        if not res.success or len(res.state)!=5 or any(len(s.position)!=1 for s in res.state):raise ValueError('Incomplete measured arm feedback')
        return {i+1:int(s.position[0]) for i,s in enumerate(res.state)}
    def check_tf_joints(self,actual):
        if not self.joints or time.monotonic()-self.joint_time>1.:raise ValueError('Fresh camera joint transforms unavailable')
        for i,pulse in actual.items():
            angle=math.radians((500-pulse)*.24)
            if abs(self.joints.get('joint'+str(i),float('inf'))-angle)>math.radians(3):raise ValueError('Camera transform disagrees with measured joint '+str(i))
    def begin(self,camera_frame,elevation_degrees=None):
        import numpy as np,rclpy
        from rgbd_search_observer import quaternion_matrix
        if self.initial is not None:raise ValueError('Restore the previous arm scan before starting another')
        self.stationary();actual=self.read();self.check_tf_joints(actual)
        # Use actual camera optical direction and wrist axis to establish tilt sign.
        cam=self.tf.lookup_transform('base_link',camera_frame,rclpy.time.Time()).transform
        wrist=self.tf.lookup_transform('base_link','link4',rclpy.time.Time()).transform
        forward=quaternion_matrix(cam.rotation)@np.array([0.,0.,1.]);axis=quaternion_matrix(wrist.rotation)@np.array([0.,1.,0.])
        elevation=lambda v:math.degrees(math.atan2(v[2],math.hypot(v[0],v[1])))
        self.camera_frame=camera_frame;self.requested_elevation=elevation_degrees
        if elevation_degrees is not None:
            if type(elevation_degrees) not in (float,int) or not math.isfinite(elevation_degrees) or not 0<=elevation_degrees<=75:raise ValueError('Invalid absolute camera elevation')
            # Search calibrated wrist rotation, not an assumed servo/horizon offset.
            options=[]
            for pulse in range(20,981):
                a=math.radians(-(pulse-actual[4])*.24)
                v=forward*math.cos(a)+np.cross(axis,forward)*math.sin(a)+axis*np.dot(axis,forward)*(1-math.cos(a))
                if v[0]<=0:continue  # Do not flip the camera behind the chassis.
                error=abs(elevation(v)-elevation_degrees)
                if error<=1:options.append((abs(pulse-actual[4]),error,pulse))
            if not options:raise ValueError('Requested camera elevation is unreachable from current arm pose')
            target=dict(actual);target[4]=min(options)[2]
            if self.publisher.get_subscription_count()==0:raise ValueError('No arm controller subscriber')
            self.initial=actual;self.plan=[target];self.index=0
            return {'initial_pulses':actual,'camera_elevation_degrees':elevation_degrees,'reference':'above base_link horizon','target_pulses':target}
        candidates=[]
        for sign in (1,-1):
            a=math.radians(-sign*20);v=forward*math.cos(a)+np.cross(axis,forward)*math.sin(a)+axis*np.dot(axis,forward)*(1-math.cos(a))
            candidates.append((abs(elevation(v)-elevation(forward)-20),sign))
        error,sign=min(candidates)
        if error>2:raise ValueError('Current wrist orientation cannot produce a calibrated 20 degree upward camera tilt')
        plan=targets(actual,sign)
        if self.publisher.get_subscription_count()==0:raise ValueError('No arm controller subscriber')
        self.initial=actual;self.plan=plan;self.index=0
        return {'initial_pulses':actual,'offsets_degrees':OFFSETS,'tilt_pulse_sign':sign}
    def move(self,restore=False):
        import rclpy
        from servo_controller.bus_servo_control import set_servo_position
        if self.initial is None:raise ValueError('No active camera-arm scan')
        self.stationary()
        if not restore and self.index>=len(self.plan):raise ValueError('Arm scan already captured all three views')
        target=self.initial if restore else self.plan[self.index]
        before=self.read()
        # Only pan and wrist pitch move; the other arm joints must remain unchanged.
        if any(abs(before[i]-self.initial[i])>10 for i in (2,3,5)):raise ValueError('Another controller moved the arm; stop scan')
        duration=1.5
        set_servo_position(self.publisher,duration,tuple((i,target[i]) for i in (1,4)))
        deadline=time.monotonic()+duration+.3
        try:
            while time.monotonic()<deadline:
                rclpy.spin_once(self.node,timeout_sec=.02);self.stationary()
        except Exception:
            # Hold measured position, never blindly return on cancellation.
            self.hold()
            raise
        actual=self.read()
        if any(abs(actual[i]-target[i])>10 for i in range(1,6)):raise ValueError('Arm did not reach its measured scan pose; capture blocked')
        self.check_tf_joints(actual)
        if not restore and getattr(self,'requested_elevation',None) is not None:
            import numpy as np
            from rgbd_search_observer import quaternion_matrix
            cam=self.tf.lookup_transform('base_link',self.camera_frame,rclpy.time.Time()).transform
            v=quaternion_matrix(cam.rotation)@np.array([0.,0.,1.])
            measured=math.degrees(math.atan2(v[2],math.hypot(v[0],v[1])))
            if abs(measured-self.requested_elevation)>3:raise ValueError('Measured camera elevation does not match requested horizon angle')
        self.settled_after=self.node.get_clock().now().nanoseconds/1e9
        if restore:self.initial=None;self.plan=None
        else:self.index+=1
        return {'settled':True,'restored':restore,'measured_pulses':actual,'settled_after':self.settled_after}
    def hold(self):
        from servo_controller.bus_servo_control import set_servo_position
        if self.initial is None:return
        actual=self.read()
        set_servo_position(self.publisher,.1,tuple((i,actual[i]) for i in (1,4)))
    def verify_capture(self,image_stamp):
        if self.initial is None:return
        self.stationary();actual=self.read();self.check_tf_joints(actual)
        expected=self.plan[self.index-1] if self.index else self.initial
        if any(abs(actual[i]-expected[i])>10 for i in range(1,6)):raise ValueError('Arm moved during camera verification')
        if image_stamp<=self.settled_after:raise ValueError('Waiting for a camera frame captured after arm settling')
