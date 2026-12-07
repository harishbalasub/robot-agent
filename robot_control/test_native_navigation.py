import ast,math,pathlib,tempfile,unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import yaml
from robot_control.native_stack import native_pose_request,prepare_native_stack,configure_depth_obstacles
ROOT=pathlib.Path(__file__).resolve().parent
class NativeNavigation(unittest.TestCase):
 def test_depth_option_is_off_by_default_and_keeps_existing_parameters(self):
  import copy
  params={name:{name:{'ros__parameters':{'plugins':['static_layer','obstacle_layer','inflation_layer'],'obstacle_layer':{'observation_sources':'scan'}}}} for name in ('local_costmap','global_costmap')}
  original=copy.deepcopy(params)
  configure_depth_obstacles(params,{})
  self.assertEqual(params,original)
  configure_depth_obstacles(params,{'native_depth_obstacles':True,'search_sensors':{'obstacle_cloud_topic':'/depth'}})
  for name in params:
   cp=params[name][name]['ros__parameters']
   self.assertEqual(cp['obstacle_layer'],original[name][name]['ros__parameters']['obstacle_layer'])
   self.assertEqual(cp['plugins'],['static_layer','obstacle_layer','depth_obstacle_layer','inflation_layer'])
   depth=cp['depth_obstacle_layer'];self.assertEqual(depth['depth']['topic'],'/depth')
   self.assertGreaterEqual(depth['z_resolution']*depth['z_voxels'],depth['max_obstacle_height'])
   self.assertTrue(depth['depth']['marking']);self.assertTrue(depth['depth']['clearing'])
 def test_start_mapping_option_is_typed_and_backwards_compatible(self):
  from robot_control.navigation_gateway import validate
  self.assertEqual(validate('start_mapping',{}),{})
  for enabled in (True,False):self.assertEqual(validate('start_mapping',{'depth_obstacles':enabled}),{'depth_obstacles':enabled})
  for bad in ('true',1,None):
   with self.assertRaises(ValueError):validate('start_mapping',{'depth_obstacles':bad})

 def test_native_service_uses_degrees(self):
  self.assertEqual(native_pose_request({'x':.2,'y':-.1,'yaw':math.pi/2}),{'x':.2,'y':-.1,'roll':0.,'pitch':0.,'yaw':90.})
 def test_builder_preserves_native_teb_and_routes_smoothed_commands_to_gate(self):
  import json
  cfg=json.loads((ROOT/'navigation.json').read_text())
  with tempfile.TemporaryDirectory() as tmp:
   root=pathlib.Path(tmp);vendor=root/'vendor';(vendor/'config').mkdir(parents=True);(vendor/'launch/include').mkdir(parents=True)
   snapshots=ROOT.parent/'session_logs/native_navigation_trial_20261125'
   (vendor/'config/nav2_params.yaml').write_text((snapshots/'params.yaml').read_text())
   (vendor/'config/nav2_controller_teb.yaml').write_text((snapshots/'controller.yaml').read_text())
   (vendor/'launch/include/navigation_base.launch.py').write_text("controller_param=os.path.join(navigation_package_path, 'config/nav2_controller_teb.yaml')\nremappings=[('cmd_vel_smoothed', 'cmd_vel')]\nparam_substitutions={'default_nav_to_pose_bt_xml': bt_xml_path}\n")
   out=root/'out';out.mkdir();real_path=pathlib.Path
   (vendor/'slam.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':{'mode':'mapping','map_file_name':'old_map'}}}))
   def mapped(p):
    if str(p)=='/home/ubuntu/ros2_ws/src/slam/config/slam.yaml':return vendor/'slam.yaml'
    return vendor if str(p)=='/home/ubuntu/ros2_ws/src/navigation' else real_path(p)
   with patch('robot_control.native_stack.Path',side_effect=mapped):launch=prepare_native_stack(out,cfg,yaml)
   ast.parse(launch.read_text());ast.parse((out/'native_bridge.py').read_text())
   self.assertIn('async_slam_toolbox_node',launch.read_text());self.assertNotIn('localization.launch.py',launch.read_text())
   sp=yaml.safe_load((out/'slam.yaml').read_text())['slam_toolbox']['ros__parameters'];self.assertEqual(sp['mode'],'mapping');self.assertNotIn('map_file_name',sp)
   c=yaml.safe_load((out/'controller.yaml').read_text())['controller_server']['ros__parameters'];self.assertEqual(c['FollowPath']['primary_controller'],'teb_local_planner::TebLocalPlannerROS');self.assertEqual(c['FollowPath']['max_vel_x'],.08);self.assertEqual(c['FollowPath']['max_vel_y'],0.)
   self.assertLess(c['FollowPath']['penalty_epsilon'],c['FollowPath']['max_vel_x']);self.assertEqual(c['goal_checker']['xy_goal_tolerance'],.15)
   self.assertEqual(c['PickupGoalChecker']['xy_goal_tolerance'],.02);self.assertEqual(c['PickupFollowPath']['xy_goal_tolerance'],.02);self.assertEqual(c['PickupFollowPath']['max_vel_x'],.04)
   self.assertIn('goal_checker_id="goal_checker"',(out/'navigate.xml').read_text());self.assertIn('goal_checker_id="PickupGoalChecker"',(out/'pickup.xml').read_text())
   base=(out/'native_base.launch.py').read_text();self.assertIn('/agent_ui/navigation/cmd_vel',base);self.assertNotIn("('cmd_vel_smoothed', 'cmd_vel')",base)
   self.assertIn("'default_nav_to_pose_bt_xml': "+repr(str(out/'navigate.xml')),base);self.assertNotIn("'default_nav_to_pose_bt_xml': bt_xml_path",base)
   self.assertNotIn('36.0',(out/'native_bridge.py').read_text())
   import xml.etree.ElementTree as ET
   bt=ET.parse(out/'navigate.xml');self.assertIsNone(bt.find('.//RecoveryNode'));self.assertIsNotNone(bt.find('.//FollowPath'))
   self.assertEqual(c['progress_checker']['required_movement_radius'],.05);self.assertEqual(c['progress_checker']['movement_time_allowance'],15.)
   params=yaml.safe_load((out/'params.yaml').read_text());self.assertEqual(params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'],str(out/'navigate.xml'))
   old_controller=(out/'controller.yaml').read_text()
   with patch('robot_control.native_stack.Path',side_effect=mapped):prepare_native_stack(out,{**cfg,'native_depth_obstacles':True},yaml)
   enabled=yaml.safe_load((out/'params.yaml').read_text())
   self.assertEqual((out/'controller.yaml').read_text(),old_controller)
   for name in ('local_costmap','global_costmap'):
    cp=enabled[name][name]['ros__parameters'];before=params[name][name]['ros__parameters']
    self.assertIn('depth_obstacle_layer',cp['plugins']);self.assertNotIn('depth_obstacle_layer',before['plugins'])
    for key,value in before.items():
     if key!='plugins':self.assertEqual(cp[key],value)

 def status_handler(self):
  module=ast.parse((ROOT/'navigation_worker.py').read_text());f=next(n for n in ast.walk(module) if isinstance(n,ast.FunctionDef) and n.name=='native_status')
  target={'x':1.,'y':2.,'yaw':.5};state={'action_id':'ui-goal','status':'NAVIGATION_REQUESTED','reason':None}
  env={'native_action':{'target':target,'uuid':None,'seen':{b'old'},'submitted_stamp':10**9},'state':state,'pose':lambda:dict(target),'cfg':{},'math':math,'zero':Mock(),'nav_pending':[True],'cancel_pending':[False],'native_cancel':NS(service_is_ready=lambda:False),'event':Mock()}
  exec(compile(ast.Module(body=[f],type_ignores=[]),'native_status','exec'),env);return env
 def message(self,key,status,sec=2):return NS(status_list=[NS(goal_info=NS(goal_id=NS(uuid=key),stamp=NS(sec=sec,nanosec=0)),status=status)])
 def test_native_success_uses_current_action_result_without_app_pose_override(self):
  e=self.status_handler();e['native_status'](self.message(b'old',4));self.assertIsNone(e['native_action']['uuid'])
  e['native_status'](self.message(b'ancient',4,sec=0));self.assertIsNone(e['native_action']['uuid'])
  e['native_status'](self.message(b'new',2));self.assertTrue(e['state']['active'])
  e['native_status'](self.message(b'new',4));self.assertEqual(e['state']['status'],'ARRIVED');self.assertIsNone(e['native_action']['target']);e['zero'].assert_called_once()
  e=self.status_handler();e['pose']=lambda:{'x':0.,'y':0.,'yaw':0.};e['native_status'](self.message(b'new',4));self.assertEqual(e['state']['status'],'ARRIVED')
  e=self.status_handler();e['pose']=lambda:None;e['native_status'](self.message(b'new',4));self.assertEqual(e['state']['status'],'ARRIVED')
 def test_native_relay_does_not_gate_motion_on_app_sensor_or_pose_checks(self):
  f=next(n for n in ast.walk(ast.parse((ROOT/'navigation_worker.py').read_text())) if isinstance(n,ast.FunctionDef) and n.name=='relay')
  gate=Mock(side_effect=AssertionError('App sensor gate must not run for native navigation'))
  env={'native':True,'state':{'active':True},'cancel_pending':[False],'time':NS(monotonic=lambda:1.),'last_heartbeat':[1.],'cfg':{'heartbeat_timeout_seconds':3,'max_linear_speed_m_s':.08,'max_angular_speed_rad_s':.3},'motion_updates_ready':gate,'math':math,'cancel':Mock(),'scope':{'gated_velocity':lambda *a,**k:a[:3]},'search_mode':{'enabled':True},'Twist':lambda:NS(linear=NS(),angular=NS()),'cmd':NS(publish=Mock())}
  exec(compile(ast.Module(body=[f],type_ignores=[]),'relay','exec'),env)
  env['relay'](NS(linear=NS(x=.04,y=0.),angular=NS(z=.1)))
  gate.assert_not_called();env['cmd'].publish.assert_called_once();env['cancel'].assert_not_called()
 def test_native_cancel_preserves_original_stop_reason(self):
  e=self.status_handler();e['cancel_pending'][0]=True;e['state']['reason']='Stop requested by user';e['native_status'](self.message(b'new',5));self.assertEqual(e['state']['status'],'CANCELLED');self.assertEqual(e['state']['reason'],'Stop requested by user');self.assertFalse(e['cancel_pending'][0])
if __name__=='__main__':unittest.main()
