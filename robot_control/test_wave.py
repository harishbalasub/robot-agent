import unittest
from unittest.mock import Mock,patch
from .manipulation import Manipulation
from .navigation_gateway import validate
class WaveTests(unittest.TestCase):
 def driver(self):
  d=Manipulation.__new__(Manipulation);d.state={'status':'IDLE'};d.locked=False;d.guard=Mock();d.marker=Mock();d.arm=Mock();d.arm.initial=None;d.pose=Mock(return_value={'x':0,'y':0,'yaw':0})
  d.arm.read.return_value={1:500,2:725,3:50,4:150,5:500}
  d.wave_move=Mock(side_effect=lambda target:dict(target));d.pose.side_effect=AssertionError('Greeting must not use map pose')
  return d
 def test_raise_return_preserves_gripper_and_requires_matching_token(self):
  d=self.driver();r=d.step({'action':'wave_raise','confirmed':True});self.assertEqual(r['status'],'WAVE_RAISED');self.assertTrue(d.locked)
  with self.assertRaises(ValueError):d.step({'action':'wave_return','confirmed':True,'token':'wrong'})
  d.step({'action':'wave_return','confirmed':True,'token':r['token']});self.assertEqual(d.state['status'],'IDLE');self.assertFalse(d.locked)
  self.assertTrue(all(10 not in c.args[0] for c in d.wave_move.call_args_list))
 def test_reject_non_init_and_existing_lock(self):
  for locked in [False,True]:
   d=self.driver();d.locked=locked;d.arm.read.return_value[2]=180
   with self.assertRaises(ValueError):d.step({'action':'wave_raise','confirmed':True})
   d.wave_move.assert_not_called()
 def test_failed_motion_keeps_lock_and_no_success(self):
  d=self.driver();d.wave_move.side_effect=ValueError('tracking failed')
  with self.assertRaisesRegex(ValueError,'tracking failed'):d.step({'action':'wave_raise','confirmed':True})
  self.assertEqual(d.state['status'],'NEEDS_HELP');self.assertTrue(d.locked)
 def test_routes_accept_only_confirmed_actions(self):
  for a in ['wave_raise','wave_return']:validate('manipulation',{'action':a,'token':'','confirmed':True})
if __name__=='__main__':unittest.main()
