"""Run the onboard freshness gate without ROS or hardware."""
import ast,pathlib,unittest
from types import SimpleNamespace
from unittest.mock import Mock
class UpdatePause(unittest.TestCase):
 def test_zero_during_gap_resume_before_deadline_cancel_after_deadline(self):
  tree=ast.parse(pathlib.Path(__file__).with_name('navigation_worker.py').read_text())
  function=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='motion_updates_ready')
  now=[0.];position=[None]
  env={'time':SimpleNamespace(monotonic=lambda:now[0]),'pose':lambda:position[0],'last_scan':[0.],'last_odom':[0.],'search_mode':{'enabled':False},'zero':Mock(),'update_gap':[None],'update_stable':[None],'state':{},'event':Mock(),'cancel':Mock()}
  exec(compile(ast.Module(body=[function],type_ignores=[]),'freshness_gate','exec'),env)
  gate=env['motion_updates_ready']
  self.assertFalse(gate());now[0]=3.;self.assertFalse(gate());env['cancel'].assert_not_called();self.assertEqual(env['zero'].call_count,2)
  position[0]={'x':0};now[0]=5.;env['last_scan'][0]=env['last_odom'][0]=now[0];self.assertFalse(gate())
  now[0]=7.;env['last_scan'][0]=env['last_odom'][0]=now[0];self.assertTrue(gate());self.assertIsNone(env['state']['update_pause'])
  position[0]=None;self.assertFalse(gate());now[0]=8.;position[0]={'x':0};env['last_scan'][0]=env['last_odom'][0]=now[0];self.assertFalse(gate())
  now[0]=8.5;position[0]=None;self.assertFalse(gate());now[0]=9.;position[0]={'x':0};env['last_scan'][0]=env['last_odom'][0]=now[0];self.assertFalse(gate())
  now[0]=20.0;position[0]=None;self.assertFalse(gate());env['cancel'].assert_called_once();self.assertIn('10 seconds',env['cancel'].call_args.args[0])
