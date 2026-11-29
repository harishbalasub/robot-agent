import unittest,time,tempfile
from pathlib import Path
from unittest.mock import Mock
from .manipulation import Manipulation,checked_pulses,require_base
from .navigation_gateway import validate
class ManipulationTests(unittest.TestCase):
 def driver(self,status='PICK_PREVIEW'):
  d=Manipulation.__new__(Manipulation);d.state={'status':status,'token':'reviewed'};d.locked=False
  poses={n:{i:500 for i in range(1,6)} for n in ['above','grasp','lift']}
  d.plan={'target':[.25,0,.02],'poses':poses,'initial':poses['above'],'base':{'x':0,'y':0,'yaw':0},'created':time.monotonic()}
  d.pose=Mock(return_value=dict(d.plan['base']));d.guard=Mock();d.verify=Mock();d.move=Mock();d.target=Mock(return_value=([.25,0,.02],{},{}));d.arm=Mock();d.marker=Mock();d.verify_grasp_alignment=Mock()
  return d
 def step(self,d,action):return d.step({'action':action,'token':d.state['token'],'confirmed':True})
 def test_pick_automatically_checks_alignment_then_closes_and_lifts(self):
  d=self.driver();self.step(d,'approach');self.assertEqual(d.state['status'],'AWAITING_HOLD_CONFIRMATION');self.assertEqual(d.move.call_count,5)
  d.verify_grasp_alignment.assert_called_once()
  with self.assertRaises(ValueError):self.step(d,'place_preview')
  self.step(d,'confirm_held');self.step(d,'place_preview');self.step(d,'lower');self.assertEqual(d.state['status'],'AT_PLACE')
  self.step(d,'release');self.assertEqual(d.state['status'],'AWAITING_PLACE_CONFIRMATION');self.step(d,'confirm_placed');self.step(d,'restore');self.assertFalse(d.locked)
 def test_stale_preview_and_changed_target_never_move(self):
  d=self.driver();d.plan['created']-=31
  with self.assertRaises(ValueError):self.step(d,'approach')
  d.plan['created']=time.monotonic();d.target.return_value=([.29,0,.02],{},{})
  with self.assertRaises(ValueError):self.step(d,'approach')
  d.move.assert_not_called()
 def test_changed_base_blocks_place(self):
  d=self.driver('HOLDING');d.pose.return_value['x']=.1
  with self.assertRaises(ValueError):self.step(d,'place_preview')
  d.move.assert_not_called()
 def test_failed_approach_never_closes_gripper(self):
  d=self.driver();d.move.side_effect=[None,ValueError('shoulder did not track')]
  with self.assertRaises(ValueError):self.step(d,'approach')
  self.assertEqual(d.state['status'],'NEEDS_HELP');self.assertTrue(d.locked);self.assertEqual(d.move.call_count,2)
 def test_ui_locked_approach_locks_before_movement(self):
  d=self.driver();order=[]
  d.lock_target_at_init=Mock(side_effect=lambda:order.append('lock'))
  d.move.side_effect=lambda *args:order.append('move')
  self.step(d,'approach_locked')
  self.assertEqual(order[0],'lock');d.target.assert_not_called()
  self.assertEqual(d.state['status'],'AWAITING_HOLD_CONFIRMATION')
 def test_failed_initial_depth_lock_never_moves(self):
  d=self.driver();d.lock_target_at_init=Mock(side_effect=ValueError('Insufficient depth'))
  with self.assertRaisesRegex(ValueError,'Insufficient depth'):self.step(d,'approach_locked')
  d.move.assert_not_called()
 def test_tokens_and_confirmation(self):
  d=self.driver()
  for req in [{'action':'approach','token':'old','confirmed':True},{'action':'approach','token':'reviewed','confirmed':False}]:
   with self.assertRaises(ValueError):d.step(req)
  d.move.assert_not_called()
 def test_invalid_ik_or_api_rejected(self):
  for values in [[],[500]*4,[500]*4+[float('nan')],[500]*4+[999]]:
   with self.assertRaises(ValueError):checked_pulses(values)
  with self.assertRaises(ValueError):validate('manipulation',{'action':'execute_anything','token':'x','confirmed':True})

 def test_unverified_alignment_never_closes_or_lifts(self):
  d=self.driver();d.verify_grasp_alignment.side_effect=ValueError('Cube occluded')
  with self.assertRaisesRegex(ValueError,'occluded'):self.step(d,'approach')
  self.assertEqual(d.move.call_count,3)
  self.assertEqual(d.state['status'],'NEEDS_HELP')
 def test_alignment_requires_new_frame_and_near_target(self):
  d=self.driver();del d.verify_grasp_alignment
  d.target.return_value=([.25,0,.02],{},{'image_stamp':10,'jpeg':'frame'})
  with self.assertRaisesRegex(ValueError,'new RGB-D'):d.verify_grasp_alignment(10)
  d.target.return_value=([.30,0,.02],{},{'image_stamp':11,'jpeg':'frame'})
  with self.assertRaisesRegex(ValueError,'moved away'):d.verify_grasp_alignment(10)
  d.target.return_value=([.25,0,.02],{},{'image_stamp':12,'jpeg':'frame'})
  self.assertTrue(d.verify_grasp_alignment(10)['verified'])

 def test_return_init_available_after_interruption_without_old_token(self):
  d=self.driver('NEEDS_HELP');d.locked=True;d.return_to_init=Mock(return_value={'status':'IDLE'})
  self.assertEqual(d.step({'action':'return_init','token':'','confirmed':True})['status'],'IDLE')
  d.return_to_init.assert_called_once()
  validate('manipulation',{'action':'return_init','token':'','confirmed':True})
 def test_return_init_requires_explicit_request(self):
  d=self.driver('NEEDS_HELP');d.return_to_init=Mock()
  with self.assertRaises(ValueError):d.step({'action':'return_init','token':'','confirmed':False})
  d.return_to_init.assert_not_called()
 def test_init_recovery_uses_stationary_guard_not_saved_map_pose(self):
  import sys,types
  from unittest.mock import patch
  d=self.driver('RETURNING_TO_INIT');d.pose.return_value['x']=.2
  d.arm.publisher.get_subscription_count.return_value=1
  d.move=Manipulation.move.__get__(d)
  servo=types.ModuleType('servo_controller.bus_servo_control');servo.set_servo_position=Mock()
  ros=types.ModuleType('rclpy');ros.spin_once=Mock()
  with patch.dict(sys.modules,{'rclpy':ros,'servo_controller':types.ModuleType('servo_controller'),'servo_controller.bus_servo_control':servo}),patch('robot_control.manipulation.time.monotonic',side_effect=[0,1]):
   d.move({1:500,2:500,3:300,4:150,5:500},duration=0)
  d.guard.assert_called_once();servo.set_servo_position.assert_called_once()

 def test_locked_alignment_uses_joint_feedback_without_closeup_depth(self):
  d=self.driver();del d.verify_grasp_alignment
  d.plan['target_lock']={'created':time.monotonic(),'method':'INIT_RGBD_LOCK_AND_JOINT_FEEDBACK'}
  d.target.side_effect=ValueError('No close-up depth')
  self.assertTrue(d.verify_grasp_alignment(0)['verified']);d.target.assert_not_called()
  d.plan['target_lock']['created']-=31
  with self.assertRaisesRegex(ValueError,'expired'):d.verify_grasp_alignment(0)
  d.plan['target_lock']['created']=time.monotonic();d.pose.return_value['x']=.1
  with self.assertRaisesRegex(ValueError,'Base pose changed'):d.verify_grasp_alignment(0)

 def test_lock_rejects_moving_cube_before_motion(self):
  import sys,types
  from unittest.mock import patch
  d=self.driver();d.node=Mock();d.arm.read.return_value={1:500,2:725,3:50,4:150,5:500}
  d.target.side_effect=[([.25,0,.02],{}, {'image_stamp':1}),([.258,0,.02],{}, {'image_stamp':2})]
  ros=types.ModuleType('rclpy');ros.spin_once=Mock()
  with patch.dict(sys.modules,{'rclpy':ros}):
   with self.assertRaisesRegex(ValueError,'not stable'):d.lock_target_at_init()
  d.move.assert_not_called()

 def test_review_trial_stops_open_before_closure(self):
  d=self.driver();d.lock_target_at_init=Mock()
  self.step(d,'approach_locked_review')
  self.assertEqual(d.state['status'],'AT_GRASP');self.assertEqual(d.move.call_count,3)
  d.lock_target_at_init.assert_called_once()
  self.step(d,'close_lift');self.assertEqual(d.state['status'],'AWAITING_HOLD_CONFIRMATION')
