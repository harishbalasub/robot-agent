import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
from concurrent.futures import Future
from .arm_scan import targets,ArmScanDriver
from .search_gateway import SearchAdapter,RecognitionError
from .search_executor import SearchStopped
class ArmScanTests(unittest.TestCase):
 def feedback_driver(self,future):
  a=ArmScanDriver.__new__(ArmScanDriver);a.feedback_node=object();a.node=Mock();a.client=Mock()
  a.client.call_async.return_value=future
  return a
 def feedback_modules(self):
  return {'rclpy':Mock(),'ros_robot_controller_msgs.srv':SimpleNamespace(GetBusServoState=SimpleNamespace(Request=lambda:SimpleNamespace(cmd=[]))),
          'ros_robot_controller_msgs.msg':SimpleNamespace(GetBusServoCmd=SimpleNamespace)}
 def test_independent_feedback_does_not_spin_camera_node(self):
  import threading
  f=Future();a=self.feedback_driver(f);modules=self.feedback_modules()
  timer=threading.Timer(.02,lambda:f.set_result(SimpleNamespace(success=True,state=[SimpleNamespace(position=[500+i]) for i in range(5)])))
  timer.start()
  try:
   with patch.dict('sys.modules',modules):self.assertEqual(a.read(),{i+1:500+i for i in range(5)})
  finally:timer.join()
  modules['rclpy'].spin_until_future_complete.assert_not_called()
  self.assertEqual([q.id for q in a.client.call_async.call_args.args[0].cmd],[1,2,3,4,5])
 def test_feedback_timeout_removes_pending_request_without_duplicate_reads(self):
  f=Future();a=self.feedback_driver(f)
  with patch.dict('sys.modules',self.feedback_modules()),patch('robot_control.arm_scan.threading.Event') as event:
   event.return_value.wait.return_value=False
   with self.assertRaisesRegex(ValueError,'feedback timed out'):a.read()
  a.client.remove_pending_request.assert_called_once_with(f)
  a.client.call_async.assert_called_once();self.assertTrue(f.cancelled())
 def test_incomplete_feedback_still_rejected(self):
  f=Future();f.set_result(SimpleNamespace(success=True,state=[SimpleNamespace(position=[])]*5));a=self.feedback_driver(f)
  with patch.dict('sys.modules',self.feedback_modules()):
   with self.assertRaisesRegex(ValueError,'Incomplete'):a.read()
 def test_relative_sequence_and_joint_limits(self):
  initial={1:500,2:725,3:50,4:150,5:500};p=targets(initial)
  self.assertEqual([x[1] for x in p],[500,625,375]);self.assertEqual([x[4] for x in p],[233]*3)
  self.assertEqual(initial[4],150)
  for x in p:
   for j in (2,3,5):self.assertEqual(x[j],initial[j])
  with self.assertRaises(ValueError):targets({**initial,1:900})
  with self.assertRaises(ValueError):targets({**initial,4:40},-1)
 def adapter(self,results):
  owner=SimpleNamespace(navigation=Mock(),event=Mock());owner.navigation.call.return_value={}
  a=SearchAdapter(owner);a.check_safety=Mock();a.stop_and_verify=Mock();a.wait=Mock();a.observe=Mock(return_value={'id':'test-frame'});a.verify_target=Mock(side_effect=results)
  return a,owner
 def test_found_second_view_restores_before_return(self):
  found={'verified':True};a,o=self.adapter([None,found]);self.assertEqual(a.scan_camera_arm(bool),found)
  self.assertEqual([c.args[0] for c in o.navigation.call.call_args_list],['arm_scan_begin','arm_scan_next','arm_scan_next','arm_scan_restore'])
 def test_absence_scans_three_and_restores(self):
  a,o=self.adapter([None]*3);self.assertIsNone(a.scan_camera_arm(bool));self.assertEqual(a.observe.call_count,3)
  self.assertEqual(o.navigation.call.call_args_list[-1].args[0],'arm_scan_restore')
 def test_vision_failure_restores(self):
  a,o=self.adapter([ValueError('provider failure')])
  with self.assertRaises(ValueError):a.scan_camera_arm(bool)
  self.assertEqual(o.navigation.call.call_args_list[-1].args[0],'arm_scan_restore')
 def test_cancel_does_not_start_restore_motion(self):
  a,o=self.adapter([]);a.check_safety.side_effect=[None,SearchStopped('cancelled'),SearchStopped('cancelled')]
  with self.assertRaises(SearchStopped):a.scan_camera_arm(bool)
  self.assertNotIn('arm_scan_restore',[c.args[0] for c in o.navigation.call.call_args_list])
 def test_restore_failure_stops_navigation(self):
  a,o=self.adapter([None]*3)
  o.navigation.call.side_effect=lambda cmd,data: (_ for _ in ()).throw(ValueError('stuck')) if cmd=='arm_scan_restore' else {}
  with self.assertRaises(SearchStopped):a.scan_camera_arm(bool)

 def test_joint_transform_mismatch_blocks_capture(self):
  import time,math
  a=ArmScanDriver.__new__(ArmScanDriver);a.joint_time=time.monotonic();a.joints={'joint'+str(i):0. for i in range(1,6)}
  a.check_tf_joints({i:500 for i in range(1,6)})
  with self.assertRaises(ValueError):a.check_tf_joints({1:625,2:500,3:500,4:500,5:500})
  a.joint_time-=2
  with self.assertRaises(ValueError):a.check_tf_joints({i:500 for i in range(1,6)})
 def test_capture_requires_post_settle_image_and_measured_pose(self):
  a=ArmScanDriver.__new__(ArmScanDriver);a.initial={i:500 for i in range(1,6)};a.plan=targets(a.initial);a.index=1;a.settled_after=10.
  a.stationary=Mock();a.read=Mock(return_value=dict(a.plan[0]));a.check_tf_joints=Mock()
  with self.assertRaises(ValueError):a.verify_capture(9.)
  a.verify_capture(11.)
  a.read.return_value[1]+=30
  with self.assertRaises(ValueError):a.verify_capture(12.)
 def test_unverified_arm_move_never_blindly_restores(self):
  a,o=self.adapter([])
  o.navigation.call.side_effect=lambda cmd,data: (_ for _ in ()).throw(ValueError('feedback missing')) if cmd=='arm_scan_next' else {}
  with self.assertRaises(SearchStopped):a.scan_camera_arm(bool)
  self.assertNotIn('arm_scan_restore',[c.args[0] for c in o.navigation.call.call_args_list])

 def test_recognition_failure_continues_remaining_views(self):
  a,o=self.adapter([RecognitionError('invalid bounds'),RecognitionError('provider timeout'),None])
  self.assertIsNone(a.scan_camera_arm(bool));self.assertEqual(a.observe.call_count,3)
  self.assertEqual([c.args[0] for c in o.navigation.call.call_args_list],['arm_scan_begin','arm_scan_next','arm_scan_next','arm_scan_next','arm_scan_restore'])
