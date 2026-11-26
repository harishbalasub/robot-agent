import math,unittest
from robot_control.navigation_contract import require_scan_goal,gated_velocity
from robot_control.navigation_gateway import validate
class ScanContract(unittest.TestCase):
 def test_rotation_gate_forbids_translation(self):
  self.assertEqual(gated_velocity(.08,-.06,.3,.08,.3,search=True,rotation_only=True),[0.,0.,.15])
  self.assertEqual(gated_velocity(-.08,.06,-.3,.08,.3,rotation_only=True),[0.,0.,-.15])
 def test_search_uses_same_configured_limits_as_manual_navigation(self):
  self.assertAlmostEqual(math.hypot(*gated_velocity(.1,.1,0,.08,.3,search=True)[:2]),.08)
  self.assertAlmostEqual(math.hypot(*gated_velocity(.1,.1,0,.08,.3)[:2]),.08)
 def test_scan_is_in_place_and_angle_bounded_across_wrap(self):
  start={'x':1,'y':2,'yaw':math.radians(175)}
  self.assertEqual(require_scan_goal(start,{'x':1,'y':2,'yaw':math.radians(-155)})['x'],1)
  self.assertEqual(require_scan_goal(start,{'x':1,'y':2,'yaw':math.radians(-140)})['x'],1)
  for target in [{'x':1.1,'y':2,'yaw':start['yaw']},{'x':1,'y':2,'yaw':0}]:
   with self.assertRaises(ValueError):require_scan_goal(start,target)
 def test_footprint_change_requires_explicit_pose_confirmation(self):
  self.assertEqual(validate('footprint_profile',{'profile':'COMPACT_FOLDED','arm_pose_confirmed':True})['profile'],'COMPACT_FOLDED')
  for req in [{'profile':'COMPACT_FOLDED','arm_pose_confirmed':False},{'profile':'TINY','arm_pose_confirmed':True}]:
   with self.assertRaises(ValueError):validate('footprint_profile',req)
if __name__=='__main__':unittest.main()
