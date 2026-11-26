"""Actual manager/adapter/BT flow with a fake ROS transport, no hardware/LLM calls."""
import base64,copy,threading,time,unittest
from robot_control.search_gateway import SearchManager
from robot_control.search_geometry import flatten_tree,tree_description
from robot_control.test_search import SPEC,obstacle_points
class Transport:
 def __init__(self):
  self.pose={'x':0.,'y':0.,'yaw':0.};self.moves=[];self.turns=[];self.calls=[];self.preview=None;self.status='MAP_READY';self.capture=0;self.action_id=None
 def state(self):
  return {'pose':{**copy.deepcopy(self.pose),'age_seconds':.01},'velocity':[0.,0.,0.],'active':False,'navigation_pending':False,'status':self.status,'action_id':self.action_id,'connection_age_seconds':.01,'scan_age_seconds':.01,'odom_age_seconds':.01,'costmap_age_seconds':.01,'rgbd':{'ready':True,'motion_ready':True},'depth_obstacles_enabled':True,'footprint_verified':True,'planner_available':True,'navigator_available':True}
 def call(self,command,request):
  self.calls.append(command)
  if command in ('heartbeat','cancel','search_mode'):return {'status':'OK'}
  if command=='scene_snapshot':
   self.capture+=1;return {'id':'frame'+str(self.capture),'jpeg':base64.b64encode(b'\xff\xd8fixture').decode(),'image_stamp':float(self.capture),'pose':{**copy.deepcopy(self.pose),'age_seconds':.01},'map_id':'fixture','obstacle_points':obstacle_points({'x':0,'y':0,'yaw':0})}
  if command in ('preview','preview_rotation'):
   self.preview={'token':'test-preview','rotation_only':command=='preview_rotation','goal':request['goal']}
   g=request['goal'];return {'preview':copy.deepcopy(self.preview),'path':[[self.pose['x'],self.pose['y']],[0,g['y']],[g['x'],g['y']]]}
  if command=='search_path_check':
   return {'valid':True} if self.turns or self.preview['rotation_only'] else {'valid':False,'reason':'occupied','sample':1}
  if command=='navigate':
   if self.preview['rotation_only']:self.turns.append(copy.deepcopy(self.preview['goal']))
   else:self.moves.append(copy.deepcopy(self.preview['goal']))
   self.pose=copy.deepcopy(self.preview['goal']);self.status='ARRIVED';self.action_id='action-'+str(len(self.moves)+len(self.turns));return {'status':'NAVIGATION_REQUESTED','action_id':self.action_id}
  if command=='ground_target':return {'verified':True,'point':[1.5,0,.05],'observation_id':'verified','jpeg':base64.b64encode(b'\xff\xd8verified').decode()}
  raise AssertionError(command)
class SearchIntegration(unittest.TestCase):
 def test_real_adapter_reaches_selected_goal_before_target_verification(self):
  nav=Transport();manager=SearchManager(nav)
  manager.vision=lambda scene,guard:{'visible':bool(nav.moves),'bbox':[.2,.2,.4,.4] if nav.moves else [0,0,0,0],'confidence':.99 if nav.moves else 0,'ambiguity':''}
  proposal=flatten_tree(tree_description());rename={n['id']:'llm_'+n['id'] for n in proposal['nodes']};proposal['root']=rename[proposal['root']]
  for n in proposal['nodes']:n['id']=rename[n['id']];n['children']=[rename[c] for c in n['children']]
  prepared=manager.prepare({'spec':{**SPEC,'preferred_side':'RIGHT'},'tree':proposal,'source':'Find the red cube behind the obstacle; use the right side'})
  self.assertTrue(all(c['passed'] for c in prepared['validation']))
  started=manager.start({'mission_id':prepared['id'],'clearance_confirmed':True});lease={k:started[k] for k in ('mission_id','lease_token')}
  deadline=time.monotonic()+15
  while manager.state()['active'] and time.monotonic()<deadline:
   manager.keepalive(lease);request=manager.state().get('viewpoint_request')
   if request:
    self.assertEqual(nav.moves,[])
    manager.submit_viewpoint({'mission_id':prepared['id'],'request_id':request['id'],'goal':{'x':.7,'y':-.8,'yaw':1.1}})
   time.sleep(.05)
  result=manager.state();manager.close()
  self.assertEqual(result['status'],'SUCCEEDED',result.get('outcome'));self.assertEqual(len(nav.turns),0);self.assertEqual(len(nav.moves),1)
  self.assertNotIn('preview_rotation',nav.calls)
  self.assertLess(nav.calls.index('navigate'),nav.calls.index('ground_target'))
  selected=next(e['viewpoint']['goal'] for e in result['events'] if e['type']=='VIEWPOINT_SELECTED')
  dispatched=next(e['goal'] for e in result['events'] if e['type']=='NAVIGATION_DISPATCHED')
  self.assertEqual(selected,dispatched);self.assertEqual(selected,nav.moves[0]);self.assertEqual(result['node_states']['llm_navigate'],'SUCCESS')
  self.assertEqual(result['outcome']['iterations'],1);self.assertEqual(nav.capture,3)
if __name__=='__main__':unittest.main()
