"""Prepare the manufacturer's TEB stack without editing its installed files."""
import json,math
from pathlib import Path

def native_pose_request(goal):
    return {'x':float(goal['x']),'y':float(goal['y']),'roll':0.,'pitch':0.,'yaw':math.degrees(goal['yaw'])}

def configure_depth_obstacles(params,cfg):
    """Opt-in layer; leave the vendor LiDAR and controller settings intact."""
    if not cfg.get('native_depth_obstacles',False):return
    topic=cfg['search_sensors'].get('obstacle_cloud_topic')
    if not topic:raise ValueError('3D obstacles require a configured depth point-cloud topic')
    for name in ('local_costmap','global_costmap'):
        cp=params[name][name]['ros__parameters']
        plugins=list(cp['plugins'])
        index=plugins.index('inflation_layer') if 'inflation_layer' in plugins else len(plugins)
        if 'depth_obstacle_layer' not in plugins:plugins.insert(index,'depth_obstacle_layer')
        cp['plugins']=plugins
        cp['depth_obstacle_layer']={
            'plugin':'nav2_costmap_2d::VoxelLayer','enabled':True,
            'publish_voxel_map':False,'footprint_clearing_enabled':True,
            'origin_z':0.0,'z_resolution':.1,'z_voxels':16,
            'max_obstacle_height':1.2,'mark_threshold':0,
            'observation_sources':'depth',
            'depth':{'topic':topic,'data_type':'PointCloud2',
                'marking':True,'clearing':True,'min_obstacle_height':.05,
                'max_obstacle_height':1.2,'obstacle_max_range':3.0,
                'obstacle_min_range':.12,'raytrace_max_range':3.5,
                'raytrace_min_range':.12,'expected_update_rate':1.0,
                'observation_persistence':.5}}

def prepare_native_stack(folder,cfg,yaml):
    root=Path(folder);source=Path('/home/ubuntu/ros2_ws/src/navigation')
    params=yaml.safe_load((source/'config/nav2_params.yaml').read_text())
    live=cfg.get('mapping_mode')=='LIVE_SLAM'
    if live:
        slam=yaml.safe_load(Path('/home/ubuntu/ros2_ws/src/slam/config/slam.yaml').read_text())
        sp=slam.get('slam_toolbox',slam.get('/**'))['ros__parameters']
        sp.update(map_frame=cfg['map_frame'],odom_frame='odom',base_frame=cfg['base_frame'],scan_topic=cfg['scan_topic'],use_sim_time=False,mode='mapping',map_update_interval=1.,transform_publish_period=.05,minimum_time_interval=.2,minimum_travel_distance=.05,minimum_travel_heading=.05)
        for key in ('map_file_name','map_start_pose','map_start_at_dock'):sp.pop(key,None)
        (root/'slam.yaml').write_text(yaml.safe_dump({'slam_toolbox':{'ros__parameters':sp}}))
    initial=cfg.get('native_initial_pose',{'x':0.,'y':0.,'yaw':0.})
    params['amcl']['ros__parameters'].update(set_initial_pose=True,initial_pose={'x':initial['x'],'y':initial['y'],'z':0.,'yaw':initial['yaw']})
    for name in ('local_costmap','global_costmap'):
        cp=params[name][name]['ros__parameters'];cp.update(footprint=json.dumps(cfg['footprint']),footprint_padding=.01,always_send_full_costmap=True)
        cp['inflation_layer']['inflation_radius']=.3
    configure_depth_obstacles(params,cfg)
    params['velocity_smoother']['ros__parameters'].update(max_velocity=[cfg['max_linear_speed_m_s'],0.,cfg['max_angular_speed_rad_s']],min_velocity=[0.,0.,-cfg['max_angular_speed_rad_s']])
    # Replan paths to the current target, but return controller failure to the
    # mission agent instead of hiding it inside Nav2 spin/backup retry cycles.
    xml='<root main_tree_to_execute="MainTree"><BehaviorTree ID="MainTree"><PipelineSequence><RateController hz="1.0"><ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"/></RateController><FollowPath path="{path}" controller_id="FollowPath" goal_checker_id="goal_checker"/></PipelineSequence></BehaviorTree></root>'
    (root/'navigate.xml').write_text(xml)
    (root/'pickup.xml').write_text(xml.replace('controller_id="FollowPath" goal_checker_id="goal_checker"','controller_id="PickupFollowPath" goal_checker_id="PickupGoalChecker"'))
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']=str(root/'navigate.xml')
    (root/'params.yaml').write_text(yaml.safe_dump(params))
    ctrl=yaml.safe_load((source/'config/nav2_controller_teb.yaml').read_text());c=ctrl['controller_server']['ros__parameters'];p=c['FollowPath']
    p.update(max_vel_x=cfg['max_linear_speed_m_s'],max_vel_x_backwards=.02,max_vel_y=0.,max_vel_theta=cfg['max_angular_speed_rad_s'],rotate_to_heading_angular_vel=cfg['max_angular_speed_rad_s'],penalty_epsilon=.01,weight_kinematics_forward_drive=100.)
    p['footprint_model']={'type':'circular','radius':max(math.hypot(*point) for point in cfg['footprint'])+.001}
    c['goal_checker'].update(xy_goal_tolerance=cfg.get('position_tolerance_m',.05),yaw_goal_tolerance=math.radians(cfg.get('heading_tolerance_deg',5)))
    c['progress_checker'].update(required_movement_radius=.05,movement_time_allowance=15.)
    import copy
    c['goal_checker_plugins']=['goal_checker','PickupGoalChecker']
    c['PickupGoalChecker']={**c['goal_checker'],'xy_goal_tolerance':.02,'yaw_goal_tolerance':math.radians(8)}
    c['controller_plugins']=['FollowPath','PickupFollowPath']
    c['controller_plugin_types']=[p['plugin'],p['plugin']]
    c['PickupFollowPath']=copy.deepcopy(p)
    c['PickupFollowPath'].update(max_vel_x=.04,xy_goal_tolerance=.02,yaw_goal_tolerance=math.radians(8))
    (root/'controller.yaml').write_text(yaml.safe_dump(ctrl))
    base=(source/'launch/include/navigation_base.launch.py').read_text()
    base=base.replace("os.path.join(navigation_package_path, 'config/nav2_controller_teb.yaml')",repr(str(root/'controller.yaml')))
    # The vendor launch rewrites this parameter after loading params.yaml.
    # Override that rewrite too; otherwise its one-shot Sequence silently wins.
    bt_override="'default_nav_to_pose_bt_xml': bt_xml_path"
    if bt_override not in base:raise ValueError('Native navigation tree override changed; refusing an unverified launch')
    base=base.replace(bt_override,"'default_nav_to_pose_bt_xml': "+repr(str(root/'navigate.xml')))
    old="('cmd_vel_smoothed', 'cmd_vel')"
    if old not in base:raise ValueError('Native velocity-smoother routing changed; refusing an ungated launch')
    base=base.replace(old,repr(('cmd_vel_smoothed',cfg['navigation_command_topic'])))
    (root/'native_base.launch.py').write_text(base)
    # Keep the manufacturer's set_pose API, replacing only its demo callback
    # that republishes an empty default goal after 36 seconds.
    bridge="""import rclpy
from std_msgs.msg import Bool
from nav2_simple_commander.robot_navigator import TaskResult
from large_models_examples.navigation_controller import NavigationController
from rclpy.executors import MultiThreadedExecutor

def goal_callback(self,msg):
 self.navigator.goToPose(msg)
 while not self.navigator.isTaskComplete():
  if not rclpy.ok():return
 if self.navigator.getResult()==TaskResult.SUCCEEDED:
  result=Bool();result.data=True;self.reach_pub.publish(result)
NavigationController.goal_callback=goal_callback
node=NavigationController('navigation_controller')
executor=MultiThreadedExecutor();executor.add_node(node)
try:executor.spin()
finally:node.destroy_node()
"""
    if live:
        bridge=bridge.replace("node=NavigationController('navigation_controller')", "from nav2_simple_commander.robot_navigator import BasicNavigator\noriginal_wait=BasicNavigator.waitUntilNav2Active\ndef wait_with_slam(self,navigator='bt_navigator',localizer='amcl'):\n return original_wait(self,navigator=navigator,localizer='bt_navigator')\nBasicNavigator.waitUntilNav2Active=wait_with_slam\nnode=NavigationController('navigation_controller')")
    (root/'native_bridge.py').write_text(bridge)
    args={'namespace':'','use_namespace':'false','params_file':str(root/'params.yaml'),'use_sim_time':'false','autostart':'true'}
    launch="""from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
 return LaunchDescription([
  Node(package='rclcpp_components',executable='component_container_isolated',name='nav2_container',parameters=[PARAMS],output='screen'),
  IncludeLaunchDescription(PythonLaunchDescriptionSource(LOCALIZATION),launch_arguments=LOCAL_ARGS.items()),
  IncludeLaunchDescription(PythonLaunchDescriptionSource(BASE),launch_arguments=NAV_ARGS.items()),
  ExecuteProcess(cmd=['python3',BRIDGE],output='screen')])
"""
    values={'PARAMS':str(root/'params.yaml'),'LOCALIZATION':str(source/'launch/include/localization.launch.py'),'LOCAL_ARGS':{**args,'map':str(root/'room.yaml')},'BASE':str(root/'native_base.launch.py'),'NAV_ARGS':{**args,'use_teb':'true'},'BRIDGE':str(root/'native_bridge.py')}
    if live:
        launch=launch.replace('IncludeLaunchDescription(PythonLaunchDescriptionSource(LOCALIZATION),launch_arguments=LOCAL_ARGS.items())',"Node(package='slam_toolbox',executable='async_slam_toolbox_node',name='slam_toolbox',parameters=["+repr(str(root/'slam.yaml'))+"],output='screen')")
    for key in sorted(values,key=len,reverse=True):launch=launch.replace(key,repr(values[key]))
    (root/'native.launch.py').write_text(launch)
    return root/'native.launch.py'
