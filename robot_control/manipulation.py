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
        if len(depth)<20:raise ValueError('Red cube is visible, but the depth camera returned '+str(len(depth))+' usable depth points on it (20 required). No further arm movement will be commanded. Move the cube slightly farther from the camera and prepare again; do not run a grasp using the previous coordinates.')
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
    def preview(self,grasp_offset_z=0.):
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
        for name,dz in [('above',.08),('grasp',grasp_offset_z),('lift',.10)]:
            point=target.copy();point[2]+=dz
            sol=self.call(SetRobotPose,'/kinematics/set_pose_target',set_pose_target(point,80,[-180,180],1))
            poses[name]=checked_pulses(list(sol.pulse))
        self.plan={'target':target.tolist(),'poses':poses,'grasp_offset_z_m':grasp_offset_z,'initial':actual,'base':dict(scene['pose']),'created':time.monotonic()};self.expected=actual
        self.state={'behavior_tree':TREE,'approach_branch':'COMPLETED' if returning else 'SKIPPED_ALREADY_IN_REACH','status':'PICK_PREVIEW','token':uuid.uuid4().hex,'target_arm_m':target.tolist(),'poses':poses,'grasp_offset_z_m':grasp_offset_z,'expires_seconds':30,'note':'Red-color + registered RGB-D candidate; confirm it is the cube. IK is not collision checking. Check the entire arm path. No base motion.','image':scene['jpeg']}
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
        if self.expected and any(abs(actual[i]-self.expected[i])>20 for i in actual):
            errors={i:{'expected':self.expected[i],'actual':actual[i]} for i in actual if abs(actual[i]-self.expected[i])>20}
            self.state['joint_tracking_error']=errors
            raise ValueError('Arm did not reach the commanded position: '+json.dumps(errors)+'; no further motion')
        return actual
    def move(self,positions,duration=5,verify=True):
        import rclpy
        from servo_controller.bus_servo_control import set_servo_position
        self.guard()
        if self.state.get('status')!='RETURNING_TO_INIT':require_base(self.plan['base'],self.pose())
        self.verify()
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
    def lock_target_at_init(self):
        """Lock distinct, consistent RGB-D frames before the camera leaves init."""
        import rclpy
        initial={1:500,2:725,3:50,4:150,5:500}
        actual=self.arm.read()
        if any(abs(actual[i]-initial[i])>20 for i in initial):
            raise ValueError('Locked pickup must start with the arm at init')
        samples=[];stamps=[];deadline=time.monotonic()+10
        while len(samples)<3 and time.monotonic()<deadline:
            self.guard();require_base(self.plan['base'],self.pose());self.verify()
            try:target,_,scene=self.target()
            except ValueError as error:
                if 'synchronized RGB' not in str(error):raise
                rclpy.spin_once(self.node,timeout_sec=.1)
                continue
            stamp=scene.get('image_stamp',0)
            if stamp>0 and (not stamps or stamp>stamps[-1]):
                if not in_reach(target) or math.dist(target,self.plan['target'])>.01:
                    raise ValueError('Cube position changed; prepare a fresh pickup')
                if samples and math.dist(target,samples[0])>.005:
                    raise ValueError('Cube measurements are not stable enough to lock')
                samples.append(list(target));stamps.append(stamp)
            rclpy.spin_once(self.node,timeout_sec=.1)
        if len(samples)!=3:raise ValueError('Need three distinct RGB-D frames to lock cube')
        self.plan['target_lock']={'method':'INIT_RGBD_LOCK_AND_JOINT_FEEDBACK','samples':samples,
            'image_stamps':stamps,'created':time.monotonic(),'target_arm_m':self.plan['target']}
        self.state['target_lock']=dict(self.plan['target_lock'])
        self.state['behavior_tree']=TREE.replace('  OPEN_AND_APPROACH','  LOCK_TARGET_AT_INIT (three consistent RGB-D frames)\n  OPEN_AND_APPROACH').replace('VERIFY_GRASP_ALIGNMENT (fresh RGB-D + measured arm pose; stop if unverified)','VERIFY_LOCK_AND_ARM_POSE (stationary base; bounded lock age; measured joints)')

    def verify_grasp_alignment(self,previous_stamp):
        """Visual alignment evidence, not a claim of finger contact or grasp success."""
        self.verify()
        if self.plan.get('target_lock'):
            self.guard();require_base(self.plan['base'],self.pose())
            if time.monotonic()-self.plan['target_lock']['created']>30:
                raise ValueError('Locked target expired before closure')
            evidence={**self.plan['target_lock'],'verified':True,'object_alignment_observed_at_grasp':False}
            self.state['grasp_alignment']=evidence
            return evidence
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

    def return_to_init(self):
        from kinematics.forward_kinematics import ForwardKinematics
        from kinematics.transform import pulse2angle
        from ros_robot_controller_msgs.srv import GetBusServoState
        from ros_robot_controller_msgs.msg import GetBusServoCmd
        self.guard()
        actual=self.arm.read()
        req=GetBusServoState.Request();cmd=GetBusServoCmd();cmd.id=10;cmd.get_position=1;req.cmd.append(cmd)
        feedback=self.call(GetBusServoState,'/ros_robot_controller/bus_servo/get_state',req)
        if not feedback.success or len(feedback.state)!=1 or len(feedback.state[0].position)!=1 or abs(feedback.state[0].position[0]-150)>20:
            raise ValueError('Return to init requires an already open, empty gripper; no automatic release is performed')
        initial=[500,725,50,150,500]
        p=[actual[i] for i in range(1,6)]
        fk=ForwardKinematics(debug=False)
        waypoints=[] if max(abs(a-b) for a,b in zip(p,initial))<=20 else [
            [p[0],max(p[1],350),p[2],p[3],p[4]],
            [p[0],max(p[1],500),p[2],p[3],p[4]],
            [p[0],max(p[1],500),318,150,p[4]],
            [500,max(p[1],650),318,150,500],
            [500,725,318,150,500],[500,725,180,150,500],initial]
        # This bounded recovery is the measured, staged forward-clearance path.
        # Reject unfamiliar poses rather than folding directly through the chassis.
        if waypoints and (abs(p[0]-500)>100 or abs(p[4]-500)>100 or not 100<=p[1]<=750 or not 20<=p[2]<=550 or not 100<=p[3]<=450):
            raise ValueError('Arm pose is outside the supported staged init recovery')
        previous=p
        floor=min(.14,fk.get_fk(pulse2angle(p))[0][2]-.002)
        for target in waypoints:
            checked_pulses(target)
            for i in range(21):
                q=[a+(b-a)*i/20 for a,b in zip(previous,target)]
                xyz=fk.get_fk(pulse2angle(q))[0]
                if xyz[2]<floor or xyz[0]<.04:raise ValueError('Init recovery trajectory does not clear the chassis')
            previous=target
        self.expected=actual
        self.plan={'base':dict(self.pose())}
        self.locked=True
        self.marker.write_text(json.dumps({'status':'RETURNING_TO_INIT','time':time.time()}))
        self.state={'status':'RETURNING_TO_INIT','behavior_tree':'RETURN_ARM_TO_INIT: verify stationary base and open gripper → read actual joints → validate staged path → raise → fold above chassis → verify init → clear interrupted pickup','token':uuid.uuid4().hex}
        try:
            previous=p
            for target in waypoints:
                count=max(1,math.ceil(max(abs(a-b) for a,b in zip(previous,target))/75))
                for index in range(1,count+1):
                    step=[round(a+(b-a)*index/count) for a,b in zip(previous,target)]
                    self.state['recovery_target']=step
                    self.move(dict(enumerate(step,1)),3)
                previous=target
            measured=self.arm.read()
            if any(abs(measured[i]-initial[i-1])>20 for i in measured):raise ValueError('Init position was not reached')
            self.marker.unlink(missing_ok=True);self.locked=False;self.plan=None;self.expected=measured
            self.state.update(status='IDLE',note='Arm init verified by motor feedback; gripper left open',actual_joints=measured)
            return self.state
        except Exception as error:
            self.state.update(status='NEEDS_HELP',error=str(error))
            try:
                from servo_controller.bus_servo_control import set_servo_position
                set_servo_position(self.arm.publisher,.2,tuple(self.arm.read().items()))
            except Exception:pass
            raise

    def wave_move(self,target):
        """Fixed greeting pose: no RGB-D, TF, map pose, IK or grasp alignment."""
        import rclpy
        from servo_controller.bus_servo_control import set_servo_position
        self.guard()
        if not self.arm.publisher.get_subscription_count():raise ValueError('No servo controller subscriber')
        set_servo_position(self.arm.publisher,3,tuple(target.items()))
        end=time.monotonic()+3.8
        while time.monotonic()<end:rclpy.spin_once(self.node,timeout_sec=.02);self.guard()
        actual=self.arm.read()
        if any(abs(actual[i]-target[i])>20 for i in target):raise ValueError('Greeting arm did not reach pose; measured '+str(actual))
        return actual

    def wave_pose(self,action,request):
        """Greeting motion only; preserve gripper, and never infer held-object absence."""
        if request.get('confirmed') is not True:raise ValueError('Confirm empty gripper and greeting clearance')
        initial={1:500,2:725,3:50,4:150,5:500}
        raised={1:500,2:650,3:300,4:300,5:500}
        self.guard()
        if self.arm.initial is not None:raise ValueError('Restore camera scan before greeting')
        if action=='wave_raise':
            if self.locked or self.state.get('status') not in ('IDLE','PICK_PREVIEW','NEEDS_HELP'):
                raise ValueError('Finish the existing arm operation before greeting')
            actual=self.arm.read()
            if any(abs(actual[i]-initial[i])>10 for i in initial):raise ValueError('Wave and speak must start at verified init')
            self.expected=actual;self.plan={'kind':'WAVE_AND_SPEAK'}
            self.locked=True;self.marker.write_text(json.dumps({'status':'WAVE_RAISING','time':time.time()}))
            self.state={'status':'WAVE_RAISING','behavior_tree':'WAVE_AND_SPEAK: verify init → raise arm → speak → return init','token':uuid.uuid4().hex}
            target=raised
        else:
            if self.state.get('status')!='WAVE_RAISED' or request.get('token')!=self.state.get('token'):
                raise ValueError('No matching raised greeting to return')
            target=initial
        try:
            actual=self.wave_move(target)
            self.expected=actual
            self.state.update(status='WAVE_RAISED' if action=='wave_raise' else 'IDLE',actual_joints=actual,token=uuid.uuid4().hex)
            if action=='wave_return':self.locked=False;self.marker.unlink(missing_ok=True);self.plan=None
            return self.state
        except Exception as error:
            self.state.update(status='NEEDS_HELP',error=str(error))
            try:
                from servo_controller.bus_servo_control import set_servo_position
                set_servo_position(self.arm.publisher,.2,tuple(self.arm.read().items()))
            except Exception:pass
            raise

    def step(self,request):
        action=request.get('action')
        if action in ('wave_raise','wave_return'):return self.wave_pose(action,request)
        review_trial=action=='approach_locked_review'
        locked_trial=action in ('approach_locked','approach_locked_review')
        if locked_trial:action='approach'
        if action=='return_init':
            if request.get('confirmed') is not True:raise ValueError('Return to init must be explicitly requested')
            return self.return_to_init()
        if action in ('preview','preview_lower10'):
            try:return self.preview(-.01 if action=='preview_lower10' else 0.)
            except Exception as error:
                if not self.locked and self.state.get('status')!='BASE_NAVIGATING':self.state.update(status='NEEDS_HELP',error=str(error))
                raise
        if request.get('token')!=self.state.get('token') or request.get('confirmed') is not True:raise ValueError('Confirm the current manipulation preview')
        status=self.state['status'];allowed={'approach':'PICK_PREVIEW','close_lift':'AT_GRASP','confirm_held':'AWAITING_HOLD_CONFIRMATION','place_preview':'HOLDING','lower':'PLACE_PREVIEW','release':'AT_PLACE','confirm_placed':'AWAITING_PLACE_CONFIRMATION','restore':'PLACED'}
        if allowed.get(action)!=status and not (action=='place_preview' and status=='PLACE_PREVIEW'):raise ValueError('Action is not available at this stage')
        self.guard();require_base(self.plan['base'],self.pose());self.verify()
        if action=='approach':
            if time.monotonic()-self.plan['created']>30:raise ValueError('Pickup preview expired; request a fresh preview')
            approach_scene={}
            if not locked_trial:
                target,_,approach_scene=self.target()
                if not in_reach(target) or math.dist(target,self.plan['target'])>.015:raise ValueError('Cube moved since preview; request a fresh preview')
        if action=='lower' and time.monotonic()-self.plan.get('place_created',0)>30:raise ValueError('Place preview expired; inspect the surface again before a new placement preview')
        if locked_trial:self.lock_target_at_init()
        self.locked=True;self.marker.write_text(json.dumps({'status':status,'time':time.time()}))
        try:
            if action=='approach':
                self.move({10:150},.8);self.move(self.plan['poses']['above']);self.move(self.plan['poses']['grasp'])
                self.state.update(status='VERIFYING_GRASP_ALIGNMENT')
                self.verify_grasp_alignment(approach_scene.get('image_stamp',0))
                if review_trial:status='AT_GRASP'
                else:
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
