import threading,time,unittest
from types import SimpleNamespace
from robot_control.search_gateway import SearchManager
from robot_control.search_executor import SearchExecutor
from robot_control.test_search import Scene,SPEC
class HumanViewpoint(unittest.TestCase):
 def manager(self):
  m=SearchManager(SimpleNamespace());m.job={'id':'mission','active':True,'spec':SPEC};m.started=m.heartbeat=time.monotonic();return m
 def test_wait_requires_fresh_explicit_confirmation_each_time(self):
  m=self.manager();answers=[]
  for target in [{'x':.4,'y':-.6,'yaw':1.2},{'x':.9,'y':-.7,'yaw':-.8}]:
   t=threading.Thread(target=lambda:answers.append(m.request_viewpoint({'pose':{'x':0,'y':0,'yaw':0}})));t.start()
   deadline=time.monotonic()+1
   while not m.job.get('viewpoint_request') and time.monotonic()<deadline:time.sleep(.005)
   request=m.job['viewpoint_request']['id'];self.assertTrue(t.is_alive());self.assertEqual(len(answers),0 if target['x']==.4 else 1)
   with self.assertRaises(ValueError):m.submit_viewpoint({'mission_id':'mission','request_id':'stale','goal':target})
   m.submit_viewpoint({'mission_id':'mission','request_id':request,'goal':target});t.join(1);self.assertFalse(t.is_alive());self.assertEqual(answers[-1],target)
   with self.assertRaises(ValueError):m.submit_viewpoint({'mission_id':'mission','request_id':request,'goal':target})
 def test_executor_uses_exact_human_coordinates_and_heading(self):
  scene=Scene();chosen={'x':.7,'y':-.8,'yaw':-1.1};calls=[]
  scene.select_viewpoint=lambda *args:(calls.append(args) or dict(chosen))
  scene.always_visible=True;e=SearchExecutor(SPEC,scene);result=e.run()
  self.assertEqual(result['status'],'SUCCEEDED');self.assertEqual(scene.moves,[chosen]);self.assertEqual(len(calls),1)
 def test_invalid_target_reprompts_without_scan_or_navigation(self):
  scene=Scene();choices=iter([{'x':9,'y':9,'yaw':0},{'x':.7,'y':-.8,'yaw':1.3}]);scene.select_viewpoint=lambda *args:next(choices);scene.always_visible=True
  original=scene.plan
  def plan(goal):
   if goal['x']==9:raise ValueError('Unknown space')
   return original(goal)
  scene.plan=plan;events=[];result=SearchExecutor(SPEC,scene,events.append).run()
  self.assertEqual(result['status'],'SUCCEEDED');self.assertEqual(len(scene.moves),1);self.assertEqual(scene.moves[0]['yaw'],1.3);self.assertIn('HUMAN_VIEWPOINT_REJECTED',[e['type'] for e in events]);self.assertNotIn('RELOCALIZATION_SCAN_STARTED',[e['type'] for e in events])
if __name__=='__main__':unittest.main()

class SuggestedViewpoint(unittest.TestCase):
 def test_suggestion_is_right_beyond_obstacle_and_never_navigates(self):
  from robot_control.search_gateway import SearchAdapter
  from unittest.mock import Mock
  owner=SimpleNamespace(navigation=Mock(),executor=SimpleNamespace(visited_goals=[],failed_goals=[]),job={'spec':{**SPEC,'preferred_side':'RIGHT'}},request_viewpoint=Mock(return_value={'x':.8,'y':-.7,'yaw':1.2}))
  a=SearchAdapter(owner);a.check_safety=Mock();a.plan=Mock(return_value={'path':[[0,0],[1.4,-.85]]})
  chosen=a.select_viewpoint({'pose':{'x':0,'y':0,'yaw':0}},{'bounds':[.8,1.,-.2,.2]},{'x':0,'y':0,'yaw':0})
  suggestion=owner.request_viewpoint.call_args.args[1]
  self.assertGreater(suggestion['goal']['x'],1.);self.assertLess(suggestion['goal']['y'],-.2);self.assertGreater(suggestion['goal']['yaw'],0)
  self.assertEqual(chosen,{'x':.8,'y':-.7,'yaw':1.2});owner.navigation.call.assert_not_called()
 def test_unreachable_suggestions_leave_manual_choice(self):
  from robot_control.search_gateway import SearchAdapter
  from unittest.mock import Mock
  owner=SimpleNamespace(navigation=Mock(),executor=None,job={'spec':SPEC},request_viewpoint=Mock())
  a=SearchAdapter(owner);a.check_safety=Mock();a.plan=Mock(side_effect=ValueError('No safe path'))
  a.select_viewpoint({'pose':{'x':0,'y':0,'yaw':0}},{'bounds':[.8,1.,-.2,.2]},{'x':0,'y':0,'yaw':0})
  self.assertIsNone(owner.request_viewpoint.call_args.args[1])
