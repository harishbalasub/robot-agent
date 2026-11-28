"""Supervised stationary pickup/place. Never moves at import or during preview."""
import math,time,uuid,json,subprocess,sys
from pathlib import Path
try:
    from .pickup_plan import TREE,in_reach,approach_goal,validate_approach
except ImportError:
    from pickup_plan import TREE,in_reach,approach_goal,validate_approach

def checked_pulses(values):
    if len(values)!=5 or any(type(v) not in (int,float) or not math.isfinite(v) or not 20<=v<=980 for v in values):raise ValueError('No bounded five-joint IK solution')
    return {i+1:round(v) for i,v in enumerate(values)}

def require_base(reference,current):
    if not current or math.hypot(current['x']-reference['x'],current['y']-reference['y'])>.02 or abs(math.atan2(math.sin(current['yaw']-reference['yaw']),math.cos(current['yaw']-reference['yaw'])))>math.radians(3):raise ValueError('Base pose changed; saved grasp/place pose is invalid')

class Manipulation:
    def __init__(self,node,arm,observer,pose,guard):
        self.node=node;self.arm=arm;self.observer=observer;self.pose=pose;self.guard=guard;self.state={'status':'IDLE'};self.plan=None;self.locked=False;self.expected=None;self.solver=None
        self.marker=Path('/tmp/agent-ui-manipulation-lock.json')
        if self.marker.exists():self.locked=True;self.state={'status':'NEEDS_HELP','error':'Previous manipulation was interrupted; inspect held object and arm before operator recovery. Saved motion is not resumed.'}
    def close(self):
        if self.solver and self.solver.poll() is None:
            self.solver.terminate()
            try:self.solver.wait(timeout=3)
            except subprocess.TimeoutExpired:self.solver.kill()
    def call(self,typ,path,request):
        import rclpy
        c=self.node.create_client(typ,path)
        try:
            if not c.wait_for_service(timeout_sec=1):
                if path.startswith('/kinematics/'):
                    if self.solver is None or self.solver.poll() is not None:
                        self.solver=subprocess.Popen([sys.executable,'-c','from kinematics.search_kinematics_solutions_node import main; main()'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
                    if not c.wait_for_service(timeout_sec=8):raise ValueError(path+' unavailable after starting pose solver')
                else:raise ValueError(path+' unavailable')
            f=c.call_async(request);rclpy.spin_until_future_complete(self.node,f,timeout_sec=3)
            if not f.done() or f.result() is None:raise ValueError(path+' timed out')
            return f.result()
        finally:self.node.destroy_client(c)
    def target(self):
        import numpy as np,cv2
        from kinematics_msgs.srv import SetJointValue
        from kinematics.kinematics_control import set_joint_value_target
        from sdk import common
        self.guard();actual=self.arm.read();self.arm.check_tf_joints(actual)
        scene=self.observer.snapshot(self.pose(),'pickup');f=self.observer.snapshots[scene['id']]
        hsv=cv2.cvtColor(f['image'],cv2.COLOR_BGR2HSV)
        red=(((hsv[:,:,0]<=12)|(hsv[:,:,0]>=168))&(hsv[:,:,1]>=100)&(hsv[:,:,2]>=55)).astype('uint8')
        count,labels,stats,_=cv2.connectedComponentsWithStats(red,8)
        candidates=[i for i in range(1,count) if stats[i,cv2.CC_STAT_AREA]>=80]
        if len(candidates)!=1:raise ValueError('Need exactly one clearly visible red object; move other red objects out of view')
        pixels=np.floor(f['uv']).astype(int);mask=labels[pixels[:,1],pixels[:,0]]==candidates[0]
        uv=f['uv'][mask];depth=f['depth'][mask]
        if len(depth)<20:raise ValueError('Insufficient registered depth on the red object')
        keep=np.abs(depth-np.median(depth))<.02;uv=uv[keep];depth=depth[keep]
        if len(depth)<20:raise ValueError('Red object depth is inconsistent')
        camera=f['camera'][mask][keep]
        spread=np.percentile(camera,95,axis=0)-np.percentile(camera,5,axis=0)
        if max(spread)>.10 or max(spread)<.015:raise ValueError('Red object size is not consistent with the supported small cube')
        fk=self.call(SetJointValue,'/kinematics/set_joint_value_target',set_joint_value_target([actual[i] for i in range(1,6)]))
        if not fk.success or not fk.solution:raise ValueError('Measured-joint forward kinematics unavailable')
        p=fk.pose;endpoint=common.xyz_quat_to_mat([p.position.x,p.position.y,p.position.z],[p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z])
        # Vendor hand-eye geometry used by the supervised pickup trials. Registered
        # point-cloud depth replaces the old unregistered pixel depth +45 mm offset.
        hand=np.array([[0,0,1,-.101],[-1,0,0,0],[0,-1,0,.037],[0,0,0,1]])
        target=(endpoint@hand@np.r_[np.median(camera,axis=0),1])[:3]
        return target,actual,scene
    def preview(self):
        from kinematics_msgs.srv import SetRobotPose
        from kinematics.kinematics_control import set_pose_target
        if self.locked or self.state.get('status')=='BASE_NAVIGATING':raise ValueError('Finish or stop the current pickup operation before another preview')
        if self.arm.initial is not None:raise ValueError('Restore camera arm first')
        returning=self.state.get('status')=='BASE_ARRIVED'
        self.state={'status':'LOCATING','behavior_tree':TREE};self.plan=None
        target,actual,scene=self.target();poses={}
        self.state.update(target_arm_m=target.tolist(),image=scene['jpeg'])
        suggestion=approach_goal(target,scene['pose'])
        if suggestion is not None:
            self.plan={'target':target.tolist(),'base':dict(scene['pose']),'created':time.monotonic(),'initial':actual}
            self.expected=actual
            self.state.update(status='BASE_APPROACH_REVIEW',token=uuid.uuid4().hex,target_arm_m=target.tolist(),suggested_goal=suggestion,image=scene['jpeg'],note='Review the orange map target and route. Confirm before base movement; fresh RGB-D and grasp validation follow arrival.')
            return self.state
        for name,dz in [('above',.08),('grasp',0),('lift',.10)]:
            point=target.copy();point[2]+=dz
            sol=self.call(SetRobotPose,'/kinematics/set_pose_target',set_pose_target(point,80,[-180,180],1))
            poses[name]=checked_pulses(list(sol.pulse))
        self.plan={'target':target.tolist(),'poses':poses,'initial':actual,'base':dict(scene['pose']),'created':time.monotonic()};self.expected=actual
        self.state={'behavior_tree':TREE,'approach_branch':'COMPLETED' if returning else 'SKIPPED_ALREADY_IN_REACH','status':'PICK_PREVIEW','token':uuid.uuid4().hex,'target_arm_m':target.tolist(),'poses':poses,'expires_seconds':30,'note':'Red-color + registered RGB-D candidate; confirm it is the cube. IK is not collision checking. Check the entire arm path. No base motion.','image':scene['jpeg']}
        return self.state
    def authorize_navigation(self,token,goal):
        if self.state.get('status')!='BASE_APPROACH_REVIEW' or token!=self.state.get('token'):raise ValueError('Current pickup approach must be reviewed')
        if time.monotonic()-self.plan['created']>60:raise ValueError('Pickup approach observation expired; request a fresh preview')
        self.guard();require_base(self.plan['base'],self.pose());self.verify();validate_approach(self.plan['base'],goal)
        target,_,_=self.target()
        if math.dist(target,self.plan['target'])>.015:raise ValueError('Cube moved; request a fresh pickup preview')
    def track_navigation(self,navigation):
        if self.state.get('status')!='BASE_NAVIGATING':return
        if navigation.get('action_id')!=self.state.get('navigation_action_id'):
            self.state.update(status='NEEDS_HELP',error='Pickup navigation was replaced; pickup stopped');return
        status=navigation.get('status')
        if status=='ARRIVED':self.state.update(status='BASE_ARRIVED')
        elif status in ('CANCELLED','NAVIGATION_FAILED','DISCONNECTED','ERROR'):self.state.update(status='REPOSITION_REQUIRED',error=navigation.get('reason') or 'Pickup navigation did not arrive')
    def verify(self):
        actual=self.arm.read()
        if self.expected and any(abs(actual[i]-self.expected[i])>20 for i in actual):raise ValueError('Arm position differs from expected; no further motion')
        return actual
    def move(self,positions,duration=5,verify=True):
        import rclpy
        from servo_controller.bus_servo_control import set_servo_position
        self.guard();require_base(self.plan['base'],self.pose());self.verify()
        if not self.arm.publisher.get_subscription_count():raise ValueError('No servo controller subscriber')
        set_servo_position(self.arm.publisher,duration,tuple(positions.items()))
        end=time.monotonic()+duration+.4
        while time.monotonic()<end:rclpy.spin_once(self.node,timeout_sec=.02);self.guard()
        if 1 in positions:self.expected=dict(positions)
        if verify:
            self.verify()
            if 10 in positions:
                from ros_robot_controller_msgs.srv import GetBusServoState
                from ros_robot_controller_msgs.msg import GetBusServoCmd
                req=GetBusServoState.Request();cmd=GetBusServoCmd();cmd.id=10;cmd.get_position=1;req.cmd.append(cmd)
                feedback=self.call(GetBusServoState,'/ros_robot_controller/bus_servo/get_state',req)
                if not feedback.success or len(feedback.state)!=1 or len(feedback.state[0].position)!=1 or abs(feedback.state[0].position[0]-positions[10])>20:raise ValueError('Gripper opening did not reach measured position')
    def verify_grasp_alignment(self,previous_stamp):
        """Visual alignment evidence, not a claim of finger contact or grasp success."""
        self.verify()
        target,_,scene=self.target()
        if scene.get('image_stamp',0)<=previous_stamp:
            raise ValueError('Automatic grasp check needs a new RGB-D frame after arm approach')
        error=math.dist(target,self.plan['target'])
        evidence={'method':'RGBD_GRASP_ALIGNMENT_AND_MEASURED_ARM_POSE',
                  'image_stamp':scene['image_stamp'],'target_arm_m':list(target),
                  'position_error_m':error,'maximum_error_m':.015,'verified':error<=.015}
        self.state.update(grasp_alignment=evidence,image=scene['jpeg'])
        if error>.015:
            raise ValueError('Automatic grasp alignment failed: cube moved away from the planned grasp point')
        return evidence

    def step(self,request):
        action=request.get('action')
        if action=='preview':
            try:return self.preview()
            except Exception as error:
                if not self.locked and self.state.get('status')!='BASE_NAVIGATING':self.state.update(status='NEEDS_HELP',error=str(error))
                raise
        if request.get('token')!=self.state.get('token') or request.get('confirmed') is not True:raise ValueError('Confirm the current manipulation preview')
        status=self.state['status'];allowed={'approach':'PICK_PREVIEW','close_lift':'AT_GRASP','confirm_held':'AWAITING_HOLD_CONFIRMATION','place_preview':'HOLDING','lower':'PLACE_PREVIEW','release':'AT_PLACE','confirm_placed':'AWAITING_PLACE_CONFIRMATION','restore':'PLACED'}
        if allowed.get(action)!=status and not (action=='place_preview' and status=='PLACE_PREVIEW'):raise ValueError('Action is not available at this stage')
        self.guard();require_base(self.plan['base'],self.pose());self.verify()
        if action=='approach':
            if time.monotonic()-self.plan['created']>30:raise ValueError('Pickup preview expired; request a fresh preview')
            target,_,approach_scene=self.target()
            if not in_reach(target) or math.dist(target,self.plan['target'])>.015:raise ValueError('Cube moved since preview; request a fresh preview')
        if action=='lower' and time.monotonic()-self.plan.get('place_created',0)>30:raise ValueError('Place preview expired; inspect the surface again before a new placement preview')
        self.locked=True;self.marker.write_text(json.dumps({'status':status,'time':time.time()}))
        try:
            if action=='approach':
                self.move({10:150},.8);self.move(self.plan['poses']['above']);self.move(self.plan['poses']['grasp'])
                self.state.update(status='VERIFYING_GRASP_ALIGNMENT')
                self.verify_grasp_alignment(approach_scene.get('image_stamp',0))
                self.move({10:560},1,False);self.move(self.plan['poses']['lift']);status='AWAITING_HOLD_CONFIRMATION'
            elif action=='close_lift':
                self.verify_grasp_alignment(0)
                self.move({10:560},1,False);self.move(self.plan['poses']['lift']);status='AWAITING_HOLD_CONFIRMATION'
            elif action=='confirm_held':status='HOLDING'
            elif action=='place_preview':self.plan['place_created']=time.monotonic();status='PLACE_PREVIEW'
            elif action=='lower':self.move(self.plan['poses']['grasp']);status='AT_PLACE'
            elif action=='release':self.move({10:150},1);self.move(self.plan['poses']['lift']);status='AWAITING_PLACE_CONFIRMATION'
            elif action=='confirm_placed':status='PLACED'
            elif action=='restore':self.move(self.plan['initial']);status='IDLE';self.locked=False;self.marker.unlink(missing_ok=True)
            self.state.update(status=status,token=uuid.uuid4().hex)
            return self.state
        except Exception as error:
            self.state.update(status='NEEDS_HELP',error=str(error),token=uuid.uuid4().hex)
            # Hold measured arm joints without opening a possibly loaded gripper.
            try:
                from servo_controller.bus_servo_control import set_servo_position
                set_servo_position(self.arm.publisher,.1,tuple(self.arm.read().items()))
            except Exception:pass
            raise
