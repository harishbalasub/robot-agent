import unittest,math,time
from unittest.mock import Mock
from .pickup_plan import approach_goal,validate_approach,in_reach
from .manipulation import Manipulation
class PickupPlanTests(unittest.TestCase):
 def test_reachable_skips_navigation(self):
  self.assertIsNone(approach_goal([.26,0,.02],{'x':1,'y':2,'yaw':0}))
 def test_measured_distance_transformed_into_map_frame(self):
  start={'x':1,'y':2,'yaw':math.pi/2};goal=approach_goal([.36,0,.02],start)
  self.assertAlmostEqual(goal['x'],1);self.assertAlmostEqual(goal['y'],2.1);validate_approach(start,goal)
 def test_unreachable_cases_do_not_invent_a_drive(self):
  for p in [[1.2,0,.02],[-.1,0,.02],[.36,0,.2]]:
   with self.assertRaises(ValueError):approach_goal(p,{'x':0,'y':0,'yaw':0})
 def test_override_bounded(self):
  start={'x':0,'y':0,'yaw':0}
  for goal in [{'x':.8,'y':0,'yaw':0},{'x':0,'y':0,'yaw':0}]:
   with self.assertRaises(ValueError):validate_approach(start,goal)
 def test_only_matching_successful_navigation_unlocks_reobservation(self):
  d=Manipulation.__new__(Manipulation);d.state={'status':'BASE_NAVIGATING','navigation_action_id':'this'}
  d.track_navigation({'action_id':'this','status':'NAVIGATION_REQUESTED'});self.assertEqual(d.state['status'],'BASE_NAVIGATING')
  d.track_navigation({'action_id':'this','status':'ARRIVED'});self.assertEqual(d.state['status'],'BASE_ARRIVED')
  d.state={'status':'BASE_NAVIGATING','navigation_action_id':'this'};d.track_navigation({'action_id':'other','status':'ARRIVED'});self.assertEqual(d.state['status'],'NEEDS_HELP')
 def test_failed_navigation_never_unlocks_arm(self):
  d=Manipulation.__new__(Manipulation);d.state={'status':'BASE_NAVIGATING','navigation_action_id':'this'}
  d.track_navigation({'action_id':'this','status':'NAVIGATION_FAILED'});self.assertEqual(d.state['status'],'REPOSITION_REQUIRED')
 def test_changed_cube_prevents_base_start(self):
  d=Manipulation.__new__(Manipulation);d.state={'status':'BASE_APPROACH_REVIEW','token':'t'};d.plan={'created':time.monotonic(),'base':{'x':0,'y':0,'yaw':0},'target':[.36,0,.02]};d.guard=Mock();d.verify=Mock();d.pose=Mock(return_value=d.plan['base']);d.target=Mock(return_value=([.40,0,.02],{},{}))
  with self.assertRaises(ValueError):d.authorize_navigation('t',{'x':.1,'y':0,'yaw':0})

 def test_off_center_and_human_override(self):
  start={'x':0,'y':0,'yaw':0}
  goal=approach_goal([.33,-.064,.04],start)
  self.assertAlmostEqual(goal['y'],-.064)
  validate_approach(start,goal)
  validate_approach(start,{'x':.2,'y':-.2,'yaw':1.57})
