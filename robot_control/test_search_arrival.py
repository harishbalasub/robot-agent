"""Regression for stale ARRIVED snapshots, wrong destination and cancellation races."""
import copy,unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
from .navigation_contract import verified_action_arrival
from .search_gateway import SearchAdapter
GOAL={'x':1.,'y':-.6,'yaw':1.57}
def arrived(action='current'):
 return {'action_id':action,'status':'ARRIVED','pose':{**GOAL,'age_seconds':.01},'connection_age_seconds':.01,'active':False,'navigation_pending':False,'cancel_pending':False}
class Arrival(unittest.TestCase):
 def test_long_turn_and_drive_can_finish_after_old_sixty_second_limit(self):
  now=[0.]
  adapter,nav,owner=self.adapter([])
  nav.config={'navigation_timeout_seconds':120.}
  nav.state.side_effect=lambda:arrived() if now[0]>=70 else {**arrived(),'status':'NAVIGATING','active':True,'pose':{'x':0,'y':0,'yaw':0,'age_seconds':.01}}
  def sleep(seconds):now[0]+=seconds
  with patch('robot_control.search_gateway.time.monotonic',side_effect=lambda:now[0]),patch('robot_control.search_gateway.time.sleep',side_effect=sleep):
   adapter.navigate(GOAL,{'preview':{'token':'token'}},{'bounds':[.3,.5,-.1,.1]},{'x':0,'y':0,'yaw':0},'RIGHT')
  self.assertGreaterEqual(now[0],70);self.assertNotIn('cancel',[c.args[0] for c in nav.call.call_args_list])
  self.assertEqual(owner.event.call_args.args[0]['type'],'NAVIGATION_ARRIVAL_VERIFIED')
 def test_follower_uses_transit_heading_then_destination_turn(self):
  from .navigation_contract import search_route_poses
  original=[{'x':0,'y':0,'yaw':.1},{'x':.5,'y':-.5,'yaw':-2.},{'x':1,'y':-.5,'yaw':1.5}]
  route=search_route_poses(original)
  self.assertAlmostEqual(route[1]['yaw'],-.7853981633974483);self.assertAlmostEqual(route[2]['yaw'],-.7853981633974483);self.assertEqual(route[3]['yaw'],0.);self.assertEqual(route[-1]['yaw'],1.5);self.assertEqual(route[-2]['x'],route[-1]['x'])
  self.assertEqual(search_route_poses(original,rotation_only=True),original);self.assertEqual(original[1]['yaw'],-2.)
 def test_search_gate_rejects_sideways_and_reverse_translation(self):
  from .navigation_contract import gated_velocity
  for x,y in [(0,.02),(-.02,0)]:
   with self.assertRaisesRegex(ValueError,'sideways or reverse'):gated_velocity(x,y,0,.08,.3,search=True,forward_only=True)
  self.assertEqual(gated_velocity(.02,0,0,.08,.3,search=True,forward_only=True),[.02,0.,0])
  self.assertEqual(gated_velocity(.02,.02,.1,.08,.3,search=True,rotation_only=True,forward_only=True),[0.,0.,.1])
 def test_only_current_action_at_measured_destination_can_arrive(self):
  self.assertTrue(verified_action_arrival(arrived(),GOAL,'current'))
  changes=[{'action_id':'previous'},{'active':True},{'navigation_pending':True},{'cancel_pending':True},{'status':'NAVIGATING'},{'connection_age_seconds':3},{'pose':{**GOAL,'x':0,'age_seconds':.01}},{'pose':{**GOAL,'yaw':-1.,'age_seconds':.01}},{'pose':{**GOAL,'age_seconds':2}}]
  for change in changes:
   with self.subTest(change=change):self.assertFalse(verified_action_arrival({**arrived(),**change},GOAL,'current'))
 def adapter(self,states):
  nav=SimpleNamespace(state=Mock(side_effect=states),call=Mock(side_effect=lambda command,data:{'action_id':'current'} if command=='navigate' else {}))
  owner=SimpleNamespace(navigation=nav,event=Mock());adapter=SearchAdapter(owner);adapter.check_safety=Mock();adapter.stop_and_verify=Mock()
  return adapter,nav,owner
 def test_stale_previous_arrival_does_not_complete_new_move(self):
  adapter,nav,owner=self.adapter([arrived('previous'),{**arrived(),'status':'NAVIGATING','active':True},arrived()])
  with patch('robot_control.search_gateway.time.sleep'):adapter.navigate(GOAL,{'preview':{'token':'token'}},{'bounds':[.3,.5,-.1,.1]},{'x':0,'y':0,'yaw':0},'RIGHT')
  self.assertEqual(nav.state.call_count,3);self.assertEqual(owner.event.call_args.args[0]['type'],'NAVIGATION_ARRIVAL_VERIFIED')
 def test_matching_status_but_wrong_pose_fails(self):
  adapter,nav,owner=self.adapter([{**arrived(),'pose':{'x':0,'y':0,'yaw':0,'age_seconds':.01}}])
  with self.assertRaisesRegex(ValueError,'measured destination'):adapter.navigate(GOAL,{'preview':{'token':'token'}},{'bounds':[.3,.5,-.1,.1]},{'x':0,'y':0,'yaw':0},'RIGHT')
  self.assertIn('cancel',[c.args[0] for c in nav.call.call_args_list]);self.assertFalse(any(c.args[0].get('type')=='NAVIGATION_ARRIVAL_VERIFIED' for c in owner.event.call_args_list))
 def test_nav2_route_is_not_cancelled_by_agent_side_geometry(self):
  s=arrived();s['path']=[[.4,0]]
  adapter,nav,owner=self.adapter([s])
  adapter.navigate(GOAL,{'preview':{'token':'token'}},{'bounds':[.3,.5,-.1,.1]},{'x':0,'y':0,'yaw':0},'RIGHT')
  self.assertNotIn('cancel',[c.args[0] for c in nav.call.call_args_list])
  mode=next(c.args[1] for c in nav.call.call_args_list if c.args[0]=='search_mode');self.assertNotIn('constraint',mode)
 def test_scan_ignores_unrelated_old_global_plan(self):
  s=arrived();s['path']=[[.4,0]]
  adapter,nav,owner=self.adapter([s])
  adapter.navigate(GOAL,{'preview':{'token':'token','rotation_only':True}},{'bounds':[.3,.5,-.1,.1]},{'x':0,'y':0,'yaw':0},'RIGHT')
  self.assertNotIn('cancel',[c.args[0] for c in nav.call.call_args_list])
 def test_zero_velocity_during_pending_cancel_is_not_a_verified_stop(self):
  pending={**arrived(),'status':'STOPPING','cancel_pending':True,'velocity':[0,0,0],'odom_age_seconds':.01}
  settled={**pending,'status':'STOPPED','cancel_pending':False}
  nav=SimpleNamespace(state=Mock(side_effect=[pending]*4+[settled]*3),call=Mock())
  adapter=SearchAdapter(SimpleNamespace(navigation=nav))
  with patch('robot_control.search_gateway.time.sleep'):adapter.stop_and_verify()
  self.assertEqual(nav.state.call_count,7)
 def test_event_history_does_not_mutate_with_future_visits(self):
  from .search_executor import SearchExecutor
  from .test_search import SPEC
  events=[];executor=SearchExecutor(SPEC,Mock(),events.append);executor.event('SEARCH_ITERATION',visited=executor.tried);executor.tried.append('later')
  self.assertEqual(events[0]['visited'],[])
