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
