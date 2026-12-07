"""Onboard ROS2 map/planning adapter. Only an explicit navigate request enables motion.

Launched over SSH with contract/config JSON arguments; no persistent installation.
All managed Nav2 velocities go through this process's bounded, heartbeat-gated relay.
"""
import argparse,base64,hashlib,json,math,os,queue,select,signal,subprocess,sys,tempfile,threading,time
from uuid import uuid4

_output_lock=threading.Lock()
def emit(**data):
    with _output_lock:print(json.dumps(data,allow_nan=False),flush=True)

def acknowledge_heartbeat(request,manipulation_heartbeat,navigation_heartbeat,reply,clock=time.monotonic):
    # A blocking arm operation must never hold browser HTTP connections open
    # waiting for heartbeat responses from the main command queue.
    if request.get('command')!='heartbeat':return False
    now=clock()
    manipulation_heartbeat[0]=now
    navigation_heartbeat[0]=now
    reply(request.get('id'),{'status':'OK'})
    return True
def require_search_sensing(state, health, room_mapping=False):
    if not state.get('obstacle_avoidance_enabled'):
        raise ValueError('Native obstacle avoidance is required')
    if not room_mapping and not health.get('ready'):
        raise ValueError('Search requires live RGB-D sensing and native obstacle avoidance')

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def main():
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--contract',required=True);p.add_argument('--modules',required=True);args=p.parse_args()
    cfg=json.loads(base64.b64decode(args.config));scope={};exec(base64.b64decode(args.contract),scope)
    import types
    for name,source in json.loads(base64.b64decode(args.modules)).items():
        module=types.ModuleType(name);sys.modules[name]=module;exec(source,module.__dict__)
    import cv2,numpy as np,yaml,rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
    from rclpy.duration import Duration
    from nav_msgs.msg import OccupancyGrid,Path,Odometry
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import PoseStamped,Twist,PoseWithCovarianceStamped,Polygon,PolygonStamped,Point32
    from nav2_msgs.action import ComputePathToPose,NavigateToPose,FollowPath
    from lifecycle_msgs.srv import GetState
    from interfaces.srv import SetPose2D
    from action_msgs.srv import CancelGoal
    from action_msgs.msg import GoalStatusArray
    from tf2_ros import Buffer,TransformListener
    native=cfg.get('navigation_backend')=='NATIVE_TEB'
    rclpy.init();node=Node('agent_ui_navigation');tf=Buffer()
    # Keep TF reception independent of image processing, command handling and
    # the main loop's single-callback spin. Never spin one node in two executors.
    from rclpy.executors import SingleThreadedExecutor
    # Dynamic TF needs the newest sample, not reliable retransmission of old
    # samples alongside camera traffic. Keep /tf_static's default transient-local
    # reliable QoS so latched camera/base transforms are still available.
    tf_node=Node('agent_ui_navigation_tf');listener=TransformListener(tf,tf_node,qos=qos_profile_sensor_data)
    tf_executor=SingleThreadedExecutor();tf_executor.add_node(tf_node)
    tf_thread=threading.Thread(target=tf_executor.spin,daemon=True);tf_thread.start()
    from rgbd_search_observer import RGBDSearchObserver
    from search_geometry import side_path_valid
    cfg['search_sensors'].setdefault('obstacle_cloud_topic','/agent_ui/search/depth_points')
    observer=RGBDSearchObserver(node,tf,cfg['search_sensors']);search_mode={'enabled':False,'constraint':None,'room_mapping':False}
    from arm_scan import ArmScanDriver
    def arm_stationary():
        with messages.mutex:
            if eof.is_set() or any(r.get('command')=='cancel' for r in messages.queue):raise ValueError('Arm scan interrupted by stop or disconnected gateway')
        if state['active'] or nav_pending[0] or time.monotonic()-last_odom[0]>1.5 or max(abs(v) for v in state['velocity'])>.02:
            raise ValueError('Camera arm scan requires fresh stationary base feedback')
    # Isolate both DDS delivery and callback processing from RGB-D traffic.
    # A separate executor alone still stalled service replies in camera-load tests.
    from rclpy.context import Context
    arm_context=Context();rclpy.init(context=arm_context)
    arm_node=Node('agent_ui_arm_feedback',context=arm_context)
    arm=ArmScanDriver(node,tf,arm_stationary,feedback_node=arm_node)
    arm_executor=SingleThreadedExecutor(context=arm_context);arm_executor.add_node(arm_node)
    arm_thread=threading.Thread(target=arm_executor.spin,daemon=True);arm_thread.start()
    manipulation_heartbeat=[0.]
    def manipulation_guard():
        arm_stationary()
        if time.monotonic()-manipulation_heartbeat[0]>3:raise ValueError('Manipulation browser heartbeat lost')
    from manipulation import Manipulation
    manipulation=Manipulation(node,arm,observer,lambda:pose(),manipulation_guard)
    messages=queue.Queue();eof=threading.Event();children=[];temporary=None;log=None
    state={'navigation_supervision':'NATIVE_NAV2' if native else 'APP','navigation_backend':cfg.get('navigation_backend','LEGACY_NAV2'),'obstacle_avoidance_enabled':False,'obstacle_sources':[],'footprint_profile':cfg.get('default_footprint_profile','EXTENDED'),'footprint_verified':False,'footprint':cfg['footprint'],'map':None,'pose':None,'scan':None,'velocity':[0.,0.,0.],'status':'CONNECTED','search_motion_profile':cfg.get('search_motion_profile','LEGACY_NAV2'),'mode':'observe','owned_stack':False,'path':None,'path_poses':None,'preview':None,'active':False,'reason':None,'feedback':None}
    grid=[None];costmap=[None];last_costmap=[0.];last_map=[0.];last_scan=[0.];last_odom=[0.];last_heartbeat=[0.];active_handle=[None];nav_pending=[False];cancel_pending=[False];preview_future=[None];last_output=[0.];mapping_started=[0.]
    def event(kind,**data):emit(event={'type':kind,'time':time.time(),**data})
    def reply(identifier,result=None,error=None):emit(id=identifier,result=result,error=error)
    def read():
        for line in sys.stdin:
            try:
                request=json.loads(line)
                if acknowledge_heartbeat(request,manipulation_heartbeat,last_heartbeat,reply):continue
                messages.put(request)
            except ValueError:pass
        eof.set()
    threading.Thread(target=read,daemon=True).start()
    cmd=node.create_publisher(Twist,cfg['hardware_command_topic'],1)
    initial=node.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
    footprint_publishers={name:node.create_publisher(Polygon,'/'+name+'/footprint',10) for name in ('global_costmap','local_costmap')}
    footprint_ack={name:False for name in footprint_publishers}
    def footprint_message(name,m):
        points=m.polygon.points
        if len(points)!=4:return
        expected=cfg['footprint'];padding=.01
        actual=[math.hypot(points[(i+1)%4].x-points[i].x,points[(i+1)%4].y-points[i].y) for i in range(4)]
        edges=[math.hypot(expected[(i+1)%4][0]-expected[i][0],expected[(i+1)%4][1]-expected[i][1])+2*padding for i in range(4)]
        footprint_ack[name]=all(abs(a-b)<.012 for a,b in zip(actual,edges));state['footprint_verified']=all(footprint_ack.values())
    for name in footprint_publishers:node.create_subscription(PolygonStamped,'/'+name+'/published_footprint',lambda m,k=name:footprint_message(k,m),10)
    def set_footprint_profile(request):
        if state['active'] or nav_pending[0]:raise ValueError('Stop before changing the robot footprint')
        if native and children:raise ValueError('Disconnect navigation, reconnect and apply the arm profile before starting native navigation')
        if request.get('arm_pose_confirmed') is not True:raise ValueError('Confirm the actual arm pose before changing its footprint')
        profile=cfg.get('footprint_profiles',{}).get(request.get('profile'))
        if not profile:raise ValueError('Unknown footprint profile')
        cfg['footprint']=profile['footprint'];state.update(footprint=cfg['footprint'],footprint_profile=request['profile'],footprint_verified=False,preview=None,path=None,path_poses=None)
        for key in footprint_ack:footprint_ack[key]=False
        polygon=Polygon();polygon.points=[Point32(x=float(x),y=float(y),z=0.) for x,y in cfg['footprint']]
        for publisher in footprint_publishers.values():publisher.publish(polygon)
        costmap[0]=None;last_costmap[0]=0.
        event('FOOTPRINT_PROFILE_REQUESTED',profile=request['profile'],footprint=cfg['footprint'],motion=False)
        return {'status':'FOOTPRINT_PENDING_VERIFICATION','profile':request['profile'],'motion_commanded':False}
    def zero():
        state['commanded_velocity']=[0.,0.,0.];cmd.publish(Twist())
    def map_message(m):
        if m.header.frame_id!=cfg['map_frame'] or m.info.width*m.info.height>1_000_000 or m.info.resolution<=0:return
        data=np.asarray(m.data,dtype=np.int8);identifier=hashlib.sha256(data.tobytes()+str((m.info.width,m.info.height,m.info.resolution,m.info.origin)).encode()).hexdigest()[:20]
        last_map[0]=time.monotonic();state['map_updates']=state.get('map_updates',0)+1;grid[0]=data.tolist()
        if state['map'] and state['map']['id']==identifier:return
        pixels=np.full(data.shape,180,dtype=np.uint8);pixels[data==0]=250;pixels[data>=50]=30;pixels[(data>0)&(data<50)]=210
        ok,png=cv2.imencode('.png',np.flipud(pixels.reshape(m.info.height,m.info.width)))
        state['map']={'id':identifier,'frame':m.header.frame_id,'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,'origin':[m.info.origin.position.x,m.info.origin.position.y,yaw(m.info.origin.orientation)]}
        if state['preview']:
            if scope['path_is_free'](state['path'],state['map'],grid[0],max(math.hypot(*p) for p in cfg['footprint'])):state['preview']['map_id']=identifier
            else:state.update(preview=None,path=None,status='PREVIEW_INVALIDATED',reason='Path became occupied or unknown; preview again')
        if ok:emit(map={**state['map'],'png':base64.b64encode(png).decode()})
    def costmap_message(m):
        if m.header.frame_id!=cfg['map_frame'] or m.info.width*m.info.height>1_000_000 or m.info.resolution<=0:return
        metadata={'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,'origin':[m.info.origin.position.x,m.info.origin.position.y,yaw(m.info.origin.orientation)]}
        # OccupancyGrid costmap conversion: 100 is lethal; 1..99 are inflation costs.
        # Check the body against lethal cells; Nav2 retains its inflation/controller checks.
        costmap[0]=(metadata,scope['costmap_obstacles'](m.data));last_costmap[0]=time.monotonic();state['costmap_updates']=state.get('costmap_updates',0)+1
    node.create_subscription(OccupancyGrid,'/global_costmap/costmap',costmap_message,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
    def check_search_route(poses,rotation_only=False):
        if not state.get('footprint_verified'):return {'valid':False,'reason':'Waiting for both Nav2 costmaps to acknowledge the configured footprint'}
        if not costmap[0] or time.monotonic()-last_costmap[0]>3:return {'valid':False,'reason':'Fresh Nav2 global costmap is required'}
        metadata,data=costmap[0]
        return {**scope['nav2_route_check'](poses,metadata,data,cfg['footprint'],rotation_only,cfg.get('search_motion_profile','LEGACY_NAV2')),'source':'Nav2 global costmap','costmap_age_seconds':round(time.monotonic()-last_costmap[0],3)}
    def scan(m):
        points=[]
        try:transform=tf.lookup_transform(cfg['map_frame'],m.header.frame_id,rclpy.time.Time())
        except Exception:return
        last_scan[0]=time.monotonic();q=transform.transform.rotation;a=yaw(q);p=transform.transform.translation
        for i,r in enumerate(m.ranges):
            if i%3 or not math.isfinite(r) or not m.range_min<r<min(m.range_max,10):continue
            t=m.angle_min+i*m.angle_increment+a;points.append([p.x+r*math.cos(t),p.y+r*math.sin(t)])
        state['scan']=points[:800]
    def odom(m):last_odom[0]=time.monotonic();state['velocity']=[m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.angular.z]
    node.create_subscription(OccupancyGrid,cfg['map_topic'],map_message,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
    node.create_subscription(LaserScan,cfg['scan_topic'],scan,qos_profile_sensor_data)
    node.create_subscription(Odometry,cfg['odom_topic'],odom,qos_profile_sensor_data)
    def path_message(m):
        if state['active'] and not state.get('rotation_only',False) and m.header.frame_id==cfg['map_frame']:
            state['path']=[[p.pose.position.x,p.pose.position.y] for p in m.poses][::max(1,len(m.poses)//1500)]
            c=search_mode['constraint']
            if not native and search_mode['enabled'] and c and not side_path_valid(state['path'],c['obstacle'],c['anchor'],c['side']):cancel('Search path changed onto the wrong side of the reference obstacle')
    node.create_subscription(Path,'/plan',path_message,10)
    planner=ActionClient(node,ComputePathToPose,'/compute_path_to_pose');navigator=ActionClient(node,NavigateToPose,'/navigate_to_pose');follower=ActionClient(node,FollowPath,'/follow_path')
    lifecycle={'planner_server':False,'bt_navigator':False,'controller_server':False};lifecycle_clients={n:node.create_client(GetState,'/'+n+'/get_state') for n in lifecycle};last_lifecycle=[0.]
    def refresh_lifecycle():
        for name,client in lifecycle_clients.items():
            if not client.service_is_ready():lifecycle[name]=False;continue
            def result(f,n=name):
                try:lifecycle[n]=f.result().current_state.id==3
                except Exception:lifecycle[n]=False
            client.call_async(GetState.Request()).add_done_callback(result)
    def pose():
        try:
            t=tf.lookup_transform(cfg['map_frame'],cfg['base_frame'],rclpy.time.Time());age=(node.get_clock().now().nanoseconds-(t.header.stamp.sec*10**9+t.header.stamp.nanosec))/1e9
            if not -.2<age<1.5:
                state['pose_diagnostic']={'reason':'transform timestamp outside freshness window','age_seconds':age};return None
            state['pose_diagnostic']={'reason':'OK','age_seconds':age}
            return {'x':t.transform.translation.x,'y':t.transform.translation.y,'yaw':yaw(t.transform.rotation),'age_seconds':max(0.,age)}
        except Exception as error:
            state['pose_diagnostic']={'reason':str(error),'type':type(error).__name__};return None
    def ready():
        current=pose()
        if not state['map'] or grid[0] is None:raise ValueError('No room map; start mapping or connect an existing map')
        if current is None:raise ValueError('Robot localization is missing or stale')
        if time.monotonic()-last_scan[0]>1.5:raise ValueError('LiDAR observations are stale')
        if time.monotonic()-last_odom[0]>1.5:raise ValueError('Odometry is stale')
        return current
    def stamped(target):
        msg=PoseStamped();msg.header.frame_id=cfg['map_frame'];msg.header.stamp=node.get_clock().now().to_msg();msg.pose.position.x=target['x'];msg.pose.position.y=target['y'];msg.pose.orientation.z=math.sin(target['yaw']/2);msg.pose.orientation.w=math.cos(target['yaw']/2);return msg
    native_client=node.create_client(SetPose2D,'/navigation_controller/set_pose')
    native_cancel=node.create_client(CancelGoal,'/navigate_to_pose/_action/cancel_goal')
    native_action={'uuid':None,'seen':set(),'target':None,'local_id':None,'request':None}
    def finish_cancel(future=None):
        if future is not None:
            try:
                response=future.result()
                if not response.goals_canceling:state['reason']='Cancellation not acknowledged; zero velocity remains enforced'
            except Exception:state['reason']='Cancellation response unavailable; zero velocity remains enforced'
    def cancel(reason):
        state.update(active=False,status='STOPPING',reason=reason);cancel_pending[0]=True;zero()
        if arm.initial is not None:
            try:arm.hold()
            except Exception as error:event('ARM_HOLD_UNVERIFIED',reason=str(error))
        if native and (native_action['target'] is not None or nav_pending[0]):
            if native_cancel.service_is_ready():
                request=CancelGoal.Request()
                if native_action['uuid'] is not None:request.goal_info.goal_id.uuid=list(native_action['uuid'])
                native_cancel.call_async(request).add_done_callback(finish_cancel)
        elif active_handle[0]:active_handle[0].cancel_goal_async().add_done_callback(finish_cancel)
        event('STOP_REQUESTED',reason=reason)
    update_gap=[None]
    update_stable=[None]
    def motion_updates_ready():
        reason=('Localization transform unavailable' if pose() is None else
                'LiDAR updates delayed' if time.monotonic()-last_scan[0]>1.5 else
                'Odometry updates delayed' if time.monotonic()-last_odom[0]>1.5 else
                'RGB-D updates delayed' if search_mode['enabled'] and not search_mode['room_mapping'] and not observer.health().get('motion_ready',False) else None)
        if reason:
            update_stable[0]=None
            zero()
            if update_gap[0] is None:
                update_gap[0]=time.monotonic();event('NAVIGATION_PAUSED_FOR_UPDATES',reason=reason)
            state['update_pause']={'reason':reason,'elapsed_seconds':round(time.monotonic()-update_gap[0],2)}
            if time.monotonic()-update_gap[0]>=10:cancel(reason+' for at least 10 seconds')
            return False
        if update_gap[0] is not None:
            if update_stable[0] is None:update_stable[0]=time.monotonic()
            if time.monotonic()-update_stable[0]<2:
                zero()
                state['update_pause']={'reason':'Waiting for two seconds of stable sensor and localization updates','elapsed_seconds':round(time.monotonic()-update_gap[0],2)}
                if time.monotonic()-update_gap[0]>=10:cancel('Localization and sensor updates did not stabilize for at least 10 seconds')
                return False
            event('NAVIGATION_UPDATES_RECOVERED')
        update_gap[0]=None;state['update_pause']=None
        update_stable[0]=None
        return True
    def relay(m):
        if not state['active'] or cancel_pending[0]:return
        if time.monotonic()-last_heartbeat[0]>cfg['heartbeat_timeout_seconds']:
            cancel('UI heartbeat lost');return
        if not native and not motion_updates_ready():return
        if not all(math.isfinite(v) for v in [m.linear.x,m.linear.y,m.angular.z]):
            cancel('Invalid controller velocity');return
        if cfg.get('allow_strafing',True) is False and abs(m.linear.y)>.001:
            cancel('Controller requested lateral motion while strafing is disabled');return
        try:x,y,w=scope['gated_velocity'](m.linear.x,m.linear.y,m.angular.z,cfg['max_linear_speed_m_s'],cfg['max_angular_speed_rad_s'],search=search_mode['enabled'],rotation_only=state.get('rotation_only',False),forward_only=cfg.get('search_motion_profile','LEGACY_NAV2')=='FORWARD_ONLY')
        except ValueError as error:cancel(str(error));return
        state['commanded_velocity']=[x,y,w]
        v=Twist();v.linear.x=x;v.linear.y=y;v.angular.z=w;cmd.publish(v)
    node.create_subscription(Twist,cfg['navigation_command_topic'],relay,1)
    def native_status(message):
        for status in message.status_list:
            key=bytes(status.goal_info.goal_id.uuid)
            stamp=status.goal_info.stamp.sec*10**9+status.goal_info.stamp.nanosec
            if native_action.get('submitted_stamp') is not None and stamp<native_action['submitted_stamp']:
                native_action['seen'].add(key);continue
            if native_action['target'] is None:
                native_action['seen'].add(key);continue
            if native_action['uuid'] is None:
                if key in native_action['seen']:continue
                native_action['uuid']=key
            if key!=native_action['uuid']:continue
            if status.status in (1,2,3):
                if cancel_pending[0]:
                    if native_cancel.service_is_ready():
                        request=CancelGoal.Request();request.goal_info.goal_id.uuid=list(key);native_cancel.call_async(request)
                else:state.update(active=True,status='NAVIGATING');nav_pending[0]=False
            elif status.status in (4,5,6):
                target=native_action['target'];position=pose()
                arrived=status.status==4
                origin=state.get('reason') if cancel_pending[0] else None
                state.update(active=False,status='ARRIVED' if status.status==4 and arrived else 'CANCELLED' if status.status==5 else 'NAVIGATION_FAILED',reason=None if status.status==4 and arrived else origin or 'Native navigation did not produce verified arrival')
                zero();nav_pending[0]=False;cancel_pending[0]=False;native_action['target']=None;native_action['seen'].add(key)
                event('NATIVE_NAVIGATION_RESULT',action_id=state['action_id'],status=state['status'],goal=target,pose=position,reason=state['reason'],native_action_status=status.status)
    if native:node.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',native_status,10)
    def start_native_stack():
        nonlocal temporary,log
        if children:raise ValueError('Native navigation is already started')
        names={n for n,ns in node.get_node_names_and_namespaces()}
        if names & {'slam_toolbox','planner_server','controller_server','bt_navigator','amcl','map_server','navigation_controller'}:raise ValueError('Another navigation stack exists; stop it before starting native navigation')
        from native_stack import prepare_native_stack
        temporary=tempfile.TemporaryDirectory(prefix='agent-native-nav-');folder=temporary.name
        if cfg.get('mapping_mode')!='LIVE_SLAM':
            bundle=cfg['native_map_bundle'];open(folder+'/room.yaml','w').write(bundle['yaml'].replace('native_room.pgm','room.pgm'));open(folder+'/room.pgm','wb').write(base64.b64decode(bundle['image']))
        launch=prepare_native_stack(folder,cfg,yaml);log=open(folder+'/stack.log','w+')
        child=subprocess.Popen(['ros2','launch',str(launch)],env=dict(os.environ,need_compile='False'),stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True);children.append(child)
        state.update(mode='native_live_slam' if cfg.get('mapping_mode')=='LIVE_SLAM' else 'native_localization',owned_stack=True,status='STARTING_MAPPING',reason=None,depth_obstacles_enabled=cfg.get('native_depth_obstacles',False),obstacle_avoidance_enabled=True,obstacle_sources=['LiDAR','RGB-D'] if cfg.get('native_depth_obstacles',False) else ['LiDAR'],trajectory_checker='Native rotation shim + TEB',search_motion_profile='NATIVE_TEB',bt_path=folder+'/native.launch.py',native_map_file=cfg.get('native_map_file'),allow_strafing=False)
        mapping_started[0]=time.monotonic();event('NATIVE_NAVIGATION_STARTED',motion=False)
    def start_stack():
        nonlocal temporary,log
        if native:return start_native_stack()
        if children:raise ValueError('The UI mapping stack is already started')
        names={n for n,ns in node.get_node_names_and_namespaces()}
        if names & {'slam_toolbox','planner_server','controller_server','bt_navigator','amcl','map_server'}:raise ValueError('A mapping/navigation stack already exists; connect to it without starting another')
        temporary=tempfile.TemporaryDirectory(prefix='agent-ui-nav-');folder=temporary.name
        with open('/home/ubuntu/ros2_ws/src/navigation/config/nav2_params.yaml') as f:parameters=yaml.safe_load(f)
        with open('/home/ubuntu/ros2_ws/src/navigation/config/nav2_controller_dwb.yaml') as f:parameters.update(yaml.safe_load(f))
        with open('/home/ubuntu/ros2_ws/src/slam/config/slam.yaml') as f:slam=yaml.safe_load(f)
        parameters['slam_toolbox']=slam.get('slam_toolbox',slam.get('/**'))
        sp=parameters['slam_toolbox']['ros__parameters'];sp.update(map_frame=cfg['map_frame'],odom_frame='odom',base_frame=cfg['base_frame'],scan_topic=cfg['scan_topic'],use_sim_time=False,mode='mapping',map_update_interval=1.0,transform_publish_period=.05,minimum_time_interval=.2,minimum_travel_distance=.05,minimum_travel_heading=.05)
        for name in ['local_costmap','global_costmap']:
            cp=parameters[name][name]['ros__parameters'];cp['robot_base_frame']=cfg['base_frame'];cp['footprint']=json.dumps(cfg['footprint']);cp['footprint_padding']=.01;cp['always_send_full_costmap']=True;cp['publish_frequency']=2.0;cp['track_unknown_space']=(name=='global_costmap');cp['inflation_layer']['inflation_radius']=.65
            if 'static_layer' in cp:cp['static_layer']['footprint_clearing_enabled']=True
            layer=cp['voxel_layer'] if 'voxel_layer' in cp else cp['obstacle_layer']
            layer['observation_sources']='scan depth'
            layer['depth']={'topic':cfg['search_sensors'].get('obstacle_cloud_topic',cfg['search_sensors']['depth_cloud_topic']),'data_type':'PointCloud2','marking':True,'clearing':True,'min_obstacle_height':.05,'max_obstacle_height':1.2,'obstacle_max_range':3.0,'obstacle_min_range':.12,'raytrace_max_range':3.5,'raytrace_min_range':.12}
        state['depth_obstacles_enabled']=True;state['obstacle_avoidance_enabled']=True;state['obstacle_sources']=['LiDAR','RGB-D']
        controller=parameters['controller_server']['ros__parameters'];controller.update(controller_frequency=10.,min_y_velocity_threshold=.001);controller['progress_checker'].update(required_movement_radius=.05,movement_time_allowance=float(cfg.get('progress_timeout_seconds',60.)));controller['general_goal_checker'].update(xy_goal_tolerance=cfg.get('position_tolerance_m',.05),yaw_goal_tolerance=math.radians(cfg.get('heading_tolerance_deg',5)))
        plugin=controller['FollowPath'];plugin.update(min_vel_x=-.04,min_vel_y=-.04,max_vel_x=.08,max_vel_y=.08,max_vel_theta=.3,min_speed_xy=0.,max_speed_xy=.08,min_speed_theta=0.,acc_lim_x=.2,acc_lim_y=.2,acc_lim_theta=.5,decel_lim_x=-.2,decel_lim_y=-.2,decel_lim_theta=-.5)
        plugin.update(xy_goal_tolerance=cfg.get('position_tolerance_m',.05),trans_stopped_velocity=.02)
        if cfg.get('allow_strafing',True) is False:
            # DWB must plan feasible turning trajectories, rather than having
            # its lateral command silently stripped after collision checking.
            plugin.update(min_vel_x=0.,min_vel_y=0.,max_vel_y=0.,vy_samples=1)
        plugin['critics']=['ObstacleFootprint' if c=='BaseObstacle' else c for c in plugin['critics']];plugin['ObstacleFootprint.scale']=.02
        if 'ObstacleFootprint' not in plugin['critics']:plugin['critics'].append('ObstacleFootprint')
        if cfg.get('search_motion_profile','LEGACY_NAV2')=='FORWARD_ONLY':
            search_plugin=dict(plugin);search_plugin['critics']=list(plugin['critics']);search_plugin.update({'PathAlign.scale':32.,'GoalAlign.scale':0.,'Twirling.scale':1.,'vtheta_samples':21,'vx_samples':15,'vy_samples':1,'min_vel_x':0.,'max_vel_x':.03,'min_vel_y':0.,'max_vel_y':0.,'max_speed_xy':.03,'max_vel_theta':.2,'acc_lim_x':.08,'decel_lim_x':-.08,'acc_lim_y':0.,'decel_lim_y':0.,'acc_lim_theta':.3,'decel_lim_theta':-.3})
            search_plugin['critics'].append('Twirling');controller['SearchFollowPath']=search_plugin
            controller['controller_plugins']=list(controller['controller_plugins'])+['SearchFollowPath']
        state['trajectory_checker']='DWB ObstacleFootprint'
        state['progress_timeout_seconds']=controller['progress_checker']['movement_time_allowance']
        state['allow_strafing']=cfg.get('allow_strafing',True)
        bt=parameters['bt_navigator']['ros__parameters'];bt.update(global_frame=cfg['map_frame'],robot_base_frame=cfg['base_frame'],odom_topic=cfg['odom_topic'])
        xml='<root main_tree_to_execute="MainTree"><BehaviorTree ID="MainTree"><PipelineSequence><RateController hz="1.0"><ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"/></RateController><FollowPath path="{path}" controller_id="FollowPath"/></PipelineSequence></BehaviorTree></root>'
        btpath=folder+'/navigate.xml';open(btpath,'w').write(xml);bt['default_nav_to_pose_bt_xml']=btpath;state['bt_path']=btpath
        through=folder+'/through.xml';open(through,'w').write(xml.replace('ComputePathToPose goal="{goal}"','ComputePathThroughPoses goals="{goals}"'));bt['default_nav_through_poses_bt_xml']=through
        filename=folder+'/params.yaml';open(filename,'w').write(yaml.safe_dump(parameters));log=open(folder+'/stack.log','w+')
        for package,executable,name in [('slam_toolbox','sync_slam_toolbox_node','slam_toolbox'),('nav2_planner','planner_server','planner_server'),('nav2_controller','controller_server','controller_server'),('nav2_bt_navigator','bt_navigator','bt_navigator')]:
            command=['ros2','run',package,executable,'--ros-args','--params-file',filename,'-r','__node:='+name]
            if name=='controller_server':command+=['-r','cmd_vel:='+cfg['navigation_command_topic']]
            children.append(subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True))
        command=['ros2','run','nav2_lifecycle_manager','lifecycle_manager','--ros-args','-r','__node:=agent_ui_lifecycle','-p','autostart:=true','-p','node_names:=[planner_server,controller_server,bt_navigator]']
        children.append(subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True));state.update(mode='live_mapping',owned_stack=True,status='STARTING_MAPPING',reason=None)
        mapping_started[0]=time.monotonic();event('MAPPING_STARTED',motion=False)
    def plan(identifier,request):
        if state['active'] or nav_pending[0]:raise ValueError('Stop navigation before previewing another target')
        current=ready();target=scope['goal'](request['goal']);scope['require_free_goal'](target,state['map'],grid[0])
        if math.hypot(target['x']-current['x'],target['y']-current['y'])>cfg['max_goal_distance_m']:raise ValueError('Select a target within five metres for the initial navigation integration')
        if not planner.server_is_ready() or not lifecycle['planner_server']:raise ValueError('Nav2 planner is not ready')
        if preview_future[0] is not None:raise ValueError('A path request is already pending')
        action=ComputePathToPose.Goal();action.goal=stamped(target);action.planner_id='GridBased';action.use_start=False;map_id=state['map']['id'];start_time=time.monotonic();state['preview']=None;state['path']=None
        future=planner.send_goal_async(action);preview_future[0]=future
        def accepted(f):
            try:
                handle=f.result()
                if not handle.accepted:raise ValueError('Planner rejected the path request')
                def result(r):
                    preview_future[0]=None
                    try:
                        response=r.result();points=response.result.path.poses
                        if response.status!=4 or not points:raise ValueError('No safe path found; choose another free-space target')
                        if not state['map']:raise ValueError('Map disappeared during planning')
                        if state['map']['id']!=map_id and not scope['path_is_free']([[p.pose.position.x,p.pose.position.y] for p in points],state['map'],grid[0],max(math.hypot(*p) for p in cfg['footprint'])):raise ValueError('Map changed and route is no longer free; preview again')
                        if time.monotonic()-start_time>20:raise ValueError('Planning response expired; preview again')
                        if any(p.header.frame_id not in ('',cfg['map_frame']) for p in points):raise ValueError('Planner returned an unexpected coordinate frame')
                        state['path_poses']=[current]+[{'x':p.pose.position.x,'y':p.pose.position.y,'yaw':yaw(p.pose.orientation)} for p in points]+[target];state['path']=[[p.pose.position.x,p.pose.position.y] for p in points];state['preview']={'token':uuid4().hex,'goal':target,'start':current,'map_id':state['map']['id'],'created':time.monotonic()};state.update(status='PATH_READY',reason=None);reply(identifier,{'preview':state['preview'],'path':state['path'],'path_poses':state['path_poses']});event('PATH_PREVIEWED',motion=False,goal=target)
                    except Exception as error:state.update(status='PLAN_FAILED',reason=str(error));reply(identifier,error=str(error))
                handle.get_result_async().add_done_callback(result)
            except Exception as error:preview_future[0]=None;reply(identifier,error=str(error))
        future.add_done_callback(accepted)
    def navigate(identifier,request):
        if arm.initial is not None:
            if not getattr(arm,'room_hold',False) or not search_mode['enabled']:raise ValueError('Restore the camera arm before navigating')
            measured=arm.read();target=arm.plan[0]
            if any(abs(measured[i]-target[i])>10 for i in range(1,6)):raise ValueError('Held room-mapping camera pose changed')
        if request.get('ready_confirmed') is not True:raise ValueError('Check the room and robot readiness before navigating')
        if not state['owned_stack']:raise ValueError('Navigation requires the UI-managed stack and its velocity gate')
        if state['active'] or nav_pending[0] or active_handle[0] is not None or cancel_pending[0]:raise ValueError('Wait for navigation cancellation to settle before starting another action')
        current=ready()
        if not state.get('footprint_verified'):raise ValueError('Wait for both navigation costmaps to acknowledge the robot footprint')
        if search_mode['enabled']:require_search_sensing(state,observer.health(),search_mode['room_mapping'])
        scope['require_preview'](state['preview'],request.get('preview_token'),state['map']['id'],current,time.monotonic(),cfg['preview_timeout_seconds'])
        if not navigator.server_is_ready() or not lifecycle['bt_navigator'] or not lifecycle['controller_server']:raise ValueError('Nav2 navigator is not ready')
        if search_mode['enabled'] and (state['preview'].get('rotation_only',False) or cfg.get('search_motion_profile','LEGACY_NAV2')=='FORWARD_ONLY'):
            checked=check_search_route(state['path_poses'],state['preview'].get('rotation_only',False))
            if not checked['valid']:raise ValueError('Search footprint clearance failed: '+json.dumps(checked))
        state['rotation_only']=state['preview'].get('rotation_only',False)
        target=dict(state['preview']['goal']);scope['require_free_goal'](target,state['map'],grid[0])
        action_id=uuid4().hex
        pickup_precision=request.get('_pickup_precision',False)
        if native and not pickup_precision:
            if not native_client.service_is_ready():raise ValueError('Native set_pose interface is not ready')
            from native_stack import native_pose_request
            native_action.update(uuid=None,target=target,local_id=action_id,request=None,submitted_stamp=node.get_clock().now().nanoseconds)
            values=native_pose_request(target);request=SetPose2D.Request()
            for name,value in values.items():setattr(request.data,name,value)
            nav_pending[0]=True;cancel_pending[0]=False;last_heartbeat[0]=time.monotonic()
            state.update(status='NAVIGATION_REQUESTED',reason=None,action_id=action_id,route_mode='NATIVE_SET_POSE',feedback=None);state['preview']=None
            future=native_client.call_async(request);native_action['request']=future
            def submitted(f):
                try:
                    result=f.result()
                    if not result.success:raise ValueError(result.message)
                    reply(identifier,{'status':'NAVIGATION_REQUESTED','goal':target,'action_id':action_id,'route_mode':'NATIVE_SET_POSE'})
                    event('NATIVE_GOAL_SUBMITTED',action_id=action_id,goal=target,yaw_degrees=values['yaw'])
                except Exception as error:
                    zero();nav_pending[0]=False;native_action['target']=None;state.update(active=False,status='NAVIGATION_FAILED',reason=str(error));reply(identifier,error=str(error))
            future.add_done_callback(submitted);return
        if search_mode['enabled'] and cfg.get('search_motion_profile','LEGACY_NAV2')=='FORWARD_ONLY':
            if not follower.server_is_ready():raise ValueError('Nav2 path follower is not ready')
            action=FollowPath.Goal();action.controller_id='SearchFollowPath';action.goal_checker_id='general_goal_checker'
            path=Path();path.header.frame_id=cfg['map_frame'];path.header.stamp=node.get_clock().now().to_msg()
            path.poses=[stamped(pose) for pose in scope['search_route_poses'](state['path_poses'],state['rotation_only'])];action.path=path;client=follower
            route_mode='VALIDATED_PATH_FOLLOWER'
        else:
            action=NavigateToPose.Goal();action.pose=stamped(target);action.behavior_tree=(os.path.join(os.path.dirname(state['bt_path']),'pickup.xml') if pickup_precision else state['bt_path']);client=navigator;route_mode='PICKUP_PRECISION_NAV2' if pickup_precision else 'NAVIGATE_TO_POSE'
        nav_pending[0]=True;cancel_pending[0]=False;last_heartbeat[0]=time.monotonic();state.update(status='NAVIGATION_REQUESTED',reason=None,action_id=action_id,route_mode=route_mode,feedback=None);state['preview']=None
        def feedback(message):
            if state.get('action_id')==action_id:state['feedback']={'distance_remaining_m':getattr(message.feedback,'distance_remaining',getattr(message.feedback,'distance_to_goal',None)),'recoveries':getattr(message.feedback,'number_of_recoveries',0),'action_id':action_id}
        def accepted(f):
            nav_pending[0]=False
            try:
                handle=f.result()
                if not handle.accepted:raise ValueError('Nav2 rejected navigation')
                active_handle[0]=handle
                cancelled=cancel_pending[0] or time.monotonic()-last_heartbeat[0]>cfg['heartbeat_timeout_seconds']
                if cancelled:
                    cancel('Navigation cancelled before acceptance');reply(identifier,error='Navigation cancelled before acceptance')
                else:
                    state.update(active=True,status='NAVIGATING');reply(identifier,{'status':'NAVIGATING','goal':target,'action_id':action_id,'route_mode':route_mode});event('NAVIGATION_STARTED',goal=target,action_id=action_id,route_mode=route_mode)
                def result(r):
                    if state.get('action_id')!=action_id:return
                    state['active']=False;active_handle[0]=None;zero();cancel_pending[0]=False
                    try:
                        response=r.result();position=pose();arrived=position and math.hypot(position['x']-target['x'],position['y']-target['y'])<=(.025 if pickup_precision else cfg.get('position_tolerance_m',.05)) and abs(math.atan2(math.sin(position['yaw']-target['yaw']),math.cos(position['yaw']-target['yaw'])))<=math.radians(cfg.get('heading_tolerance_deg',5))
                        state['status']='ARRIVED' if response.status==4 and arrived else 'CANCELLED' if response.status==5 else 'NAVIGATION_FAILED';state['reason']=None if state['status']=='ARRIVED' else 'Nav2 action '+('cancelled' if response.status==5 else 'failed')+'; measured destination not reached (action status '+str(response.status)+')';event('NAVIGATION_RESULT',status=state['status'],goal=target,pose=position)
                    except Exception as error:state.update(status='NAVIGATION_FAILED',reason=str(error))
                handle.get_result_async().add_done_callback(result)
            except Exception as error:zero();state.update(active=False,status='NAVIGATION_FAILED',reason=str(error));reply(identifier,error=str(error))
        client.send_goal_async(action,feedback_callback=feedback).add_done_callback(accepted)
    last_zero=[0.]
    try:
        while rclpy.ok() and not eof.is_set():
            rclpy.spin_once(node,timeout_sec=.03);now=time.monotonic()
            if now-last_lifecycle[0]>2:refresh_lifecycle();last_lifecycle[0]=now
            if not cancel_pending[0] and (state['active'] or nav_pending[0]) and now-last_heartbeat[0]>cfg['heartbeat_timeout_seconds']:cancel('UI heartbeat lost')
            if state['active'] and not native:motion_updates_ready()
            else:update_gap[0]=None
            if native and native_action['target'] is not None:
                current_pose=pose();target=native_action['target']
                if current_pose:state['feedback']={'distance_remaining_m':math.hypot(current_pose['x']-target['x'],current_pose['y']-target['y']),'action_id':state.get('action_id'),'recoveries':0}
            if cancel_pending[0] and now-last_zero[0]>.1:
                zero();last_zero[0]=now
                if state['status']=='STOPPING' and active_handle[0] is None and (not native or native_action['target'] is None) and now-last_odom[0]<1.5 and not state['active'] and not nav_pending[0] and max(abs(v) for v in state['velocity'])<.03:state['status']='STOPPED';cancel_pending[0]=False
            constraint=search_mode['constraint'];current=pose()
            if not native and state['active'] and search_mode['enabled'] and constraint and current and not side_path_valid([[current['x'],current['y']]],constraint['obstacle'],constraint['anchor'],constraint['side']):cancel('Robot left the authorized side of the reference obstacle')
            for _ in range(min(messages.qsize(),20)):
                request=messages.get();identifier=request.get('id');command=request.get('command')
                try:
                    if manipulation.locked and command not in ('manipulation','heartbeat','cancel','start_mapping'):raise ValueError('Finish pickup/place and restore the arm before navigation, mapping changes or scanning')
                    if command=='pickup_navigate':
                        if search_mode['enabled'] or not state.get('preview'):raise ValueError('Stop search and preview the pickup route first')
                        manipulation_heartbeat[0]=time.monotonic()
                        manipulation.authorize_navigation(request['token'],state['preview']['goal'])
                        pickup_goal=dict(state['preview']['goal'])
                        if not native:raise ValueError('Pickup precision approach requires the native Nav2 stack')
                        navigate(identifier,request)
                        manipulation.state.update(status='BASE_NAVIGATING',navigation_action_id=state['action_id'],confirmed_goal=pickup_goal)
                        manipulation.plan=None
                    elif command=='manipulation':
                        if search_mode['enabled'] or arm.initial is not None:raise ValueError('Stop search and restore camera scan before manipulation')
                        manipulation_heartbeat[0]=time.monotonic()
                        result=manipulation.step(request);event('MANIPULATION_STAGE',action=request['action'],status=result['status'],target_arm_m=result.get('target_arm_m'));reply(identifier,result)
                    elif command=='arm_scan_begin':
                        if not search_mode['enabled']:raise ValueError('Arm scanning requires an active search')
                        rgb=observer.messages.get('rgb')
                        if not rgb:raise ValueError('Robot camera unavailable')
                        arm.room_hold=False
                        reply(identifier,arm.begin(rgb[0].header.frame_id,request.get('elevation_degrees')))
                    elif command=='arm_scan_next':reply(identifier,arm.move())
                    elif command=='room_arm_hold':
                        arm_stationary()
                        if not search_mode['enabled'] or arm.initial is None or len(arm.plan)!=1 or arm.index!=1:raise ValueError('Room camera pose must be verified before transit')
                        arm.room_hold=True;reply(identifier,{'held':True})
                    elif command=='arm_scan_restore':
                        result=arm.move(restore=True);arm.room_hold=False;reply(identifier,result)
                    elif command=='mapping_snapshot':
                        ready()
                        if not grid[0] or not state['map']:raise ValueError('Live map unavailable')
                        reply(identifier,{'map':state['map'],'data':grid[0],'footprint_radius':max(math.hypot(*p) for p in cfg['footprint'])})
                    elif command=='scene_snapshot':
                        if state['active'] or nav_pending[0]:raise ValueError('Stop before observing the search scene')
                        current=ready();scene=observer.snapshot(current,state['map']['id']);arm.verify_capture(scene['image_stamp']);reply(identifier,scene)
                    elif command=='room_rgb_snapshot':
                        arm_stationary();scene=observer.rgb_snapshot(ready(),state['map']['id'])
                        arm.verify_capture(scene['image_stamp']);reply(identifier,scene)
                    elif command=='ground_inventory':
                        arm_stationary();records=observer.inventory(request['observation_id'],request['objects'],ready());
                        for record in records:arm.verify_capture(record['image_stamp'])
                        reply(identifier,{'objects':records})
                    elif command=='ground_target':
                        if state['active'] or nav_pending[0]:raise ValueError('Stop before target verification')
                        evidence=observer.ground(request['observation_id'],request['bbox'],ready(),None,None);arm.verify_capture(evidence['image_stamp']);reply(identifier,evidence)
                    elif command=='preview_rotation':
                        if state['active'] or nav_pending[0]:raise ValueError('Stop before previewing a scan turn')
                        current=ready();target=scope['goal'](request['goal'])
                        target=scope['require_scan_goal'](current,target)
                        state['path_poses']=[current,target];state['path']=[[current['x'],current['y']],[target['x'],target['y']]]
                        state['preview']={'token':uuid4().hex,'goal':target,'start':current,'map_id':state['map']['id'],'created':time.monotonic(),'rotation_only':True}
                        state.update(status='PATH_READY',reason=None)
                        reply(identifier,{'preview':state['preview'],'path':state['path'],'path_poses':state['path_poses']})
                    elif command=='search_path_check':
                        current=ready()
                        scope['require_preview'](state['preview'],request.get('preview_token'),state['map']['id'],current,time.monotonic(),cfg['preview_timeout_seconds'])
                        poses=state.get('path_poses')
                        if not poses or len(poses)>10000:raise ValueError('Preview a bounded route before checking search clearance')
                        # Bind validation to the server-owned route; caller cannot substitute a path.
                        checked=check_search_route(poses,state['preview'].get('rotation_only',False))
                        if checked['valid']:state['preview']['search_clearance_map_id']=state['map']['id']
                        reply(identifier,{**checked,'map_id':state['map']['id']})
                    elif command=='search_mode':
                        if state['active'] or nav_pending[0]:raise ValueError('Stop before changing search constraints')
                        enabled=request['enabled'] is True
                        room_mapping=enabled and request.get('room_mapping') is True
                        if room_mapping and not native:raise ValueError('Room mapping requires native navigation')
                        if enabled:require_search_sensing(state,observer.health(),room_mapping)
                        search_mode.update(enabled=enabled,constraint=request.get('constraint'),room_mapping=room_mapping);reply(identifier,{'enabled':enabled,'room_mapping':room_mapping})
                    elif command=='footprint_profile':reply(identifier,set_footprint_profile(request))
                    elif command=='start_mapping':
                        if children:raise ValueError('Navigation already started; disconnect and reconnect to change obstacle mode')
                        enabled=request.get('depth_obstacles',False)
                        if type(enabled) is not bool:raise ValueError('3D obstacles must be enabled or disabled')
                        cfg['native_depth_obstacles']=enabled
                        start_stack();reply(identifier,{'status':state['status']})
                    elif command=='preview':plan(identifier,request)
                    elif command=='navigate':navigate(identifier,request)
                    elif command=='cancel':
                        cancel('Stop requested by user')
                        if manipulation.locked:manipulation.state.update(status='NEEDS_HELP',error='Manipulation stopped; inspect arm and any held object before recovery')
                        elif manipulation.state.get('status') in ('BASE_NAVIGATING','BASE_ARRIVED','BASE_APPROACH_REVIEW','PICK_PREVIEW'):manipulation.state={'status':'IDLE'}
                        reply(identifier,{'status':'STOPPING'})
                    elif command=='heartbeat':last_heartbeat[0]=now;reply(identifier,{'status':'OK'})
                    elif command=='initial_pose':
                        if state['active'] or nav_pending[0]:raise ValueError('Stop navigation before changing localization')
                        if state['mode']=='live_mapping':raise ValueError('Live SLAM determines the robot pose; initial pose is for a loaded map')
                        target=scope['goal'](request['goal']);message=PoseWithCovarianceStamped();message.header=stamped(target).header;message.pose.pose=stamped(target).pose;message.pose.covariance[0]=.25;message.pose.covariance[7]=.25;message.pose.covariance[35]=.068;initial.publish(message);state['preview']=None;reply(identifier,{'status':'INITIAL_POSE_SENT'})
                    else:raise ValueError('Unknown navigation command')
                except Exception as error:reply(identifier,error=str(error))
            if now-last_output[0]>.5:
                if state['preview'] and now-state['preview']['created']>cfg['preview_timeout_seconds']:
                    state.update(preview=None,path=None,status='PREVIEW_EXPIRED',reason='Preview the path again')
                state['map_age_seconds']=round(now-last_map[0],3) if last_map[0] else None
                state['costmap_age_seconds']=round(now-last_costmap[0],3) if last_costmap[0] else None
                manipulation.track_navigation(state)
                state['manipulation']={k:v for k,v in manipulation.state.items() if k!='image'};state['manipulation_locked']=manipulation.locked;state['arm_scan_active']=arm.initial is not None;state['rgbd']=observer.health();state['search_mode']=search_mode['enabled']
                state['arm_feedback_seconds']=getattr(arm,'feedback_seconds',None)
                state['pose']=pose();state['scan_age_seconds']=round(now-last_scan[0],2) if last_scan[0] else None;state['odom_age_seconds']=round(now-last_odom[0],2) if last_odom[0] else None;state['planner_available']=planner.server_is_ready() and lifecycle['planner_server'];state['navigator_available']=navigator.server_is_ready() and follower.server_is_ready() and lifecycle['bt_navigator'] and lifecycle['controller_server'] and (not native or native_client.service_is_ready());state['lifecycle']=dict(lifecycle);state['navigation_pending']=nav_pending[0];state['cancel_pending']=cancel_pending[0];state['preview_age_seconds']=round(now-state['preview']['created'],2) if state['preview'] else None
                if state['status'] in ('STARTING_MAPPING','MAP_START_FAILED') and state['pose'] and state['map'] and state['planner_available'] and (not native or state['navigator_available']):state.update(status='MAP_READY',reason=None)
                elif state['status']=='STARTING_MAPPING' and now-mapping_started[0]>(60 if native else 30):
                    state.update(status='MAP_START_FAILED',reason='Mapping startup timed out: '+('no map received; SLAM may be stalled' if not state['map'] else 'map received but localization or planner unavailable')+'. Disconnect map, reconnect, then Start room mapping. Robot drivers are not restarted.')
                dead=[p.returncode for p in children if p.poll() is not None]
                if dead:state['reason']='A managed navigation process exited; reconnect after checking the stack';state['status']='STACK_ERROR'
                emit(state=state);last_output[0]=now
    finally:
        manipulation.close()
        if arm.initial is not None:
            try:arm.hold()
            except Exception:pass
        if state['active'] or nav_pending[0] or active_handle[0]:
            cancel('Navigation connection closed')
            deadline=time.monotonic()+2
            while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05);zero()
        for child in children:
            try:os.killpg(child.pid,signal.SIGTERM)
            except ProcessLookupError:pass
        for child in children:
            try:child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                try:os.killpg(child.pid,signal.SIGKILL)
                except ProcessLookupError:pass
        if log:log.close()
        if temporary:temporary.cleanup()
        arm_executor.shutdown();arm_thread.join();arm_executor.remove_node(arm_node);arm_node.destroy_node()
        if arm_context.ok():rclpy.shutdown(context=arm_context)
        tf_executor.shutdown();tf_thread.join();tf_executor.remove_node(tf_node)
        listener.unregister();tf_node.destroy_node()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':
    try:main()
    except (BrokenPipeError,KeyboardInterrupt):pass
    except Exception as error:emit(error=type(error).__name__+': '+str(error)[:300]);sys.exit(1)
