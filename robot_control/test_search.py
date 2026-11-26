import copy,math,unittest
from robot_control.search_executor import SearchExecutor,SearchStopped
from robot_control.search_geometry import *
from robot_control.search_gateway import SearchManager,validate_vision
from robot_control.navigation_contract import footprint_path_free
SPEC={'mission_type':'FIND_OCCLUDED_OBJECT','target':'RED_CUBE','relation':'BEHIND','reference':'OBSTACLE_AHEAD','preferred_side':'AUTO','max_viewpoints':3,'timeout_seconds':180,'clarification':''}
def obstacle_points(anchor):return [world([.8+i*.025,-.2+j*.025],anchor) for i in range(9) for j in range(17)]
class Scene:
 def __init__(self,cube=True,block=None,anchor=None,stale=False,stop_failure=False):
  self.anchor=anchor or {'x':0.,'y':0.,'yaw':0.};self.pose=dict(self.anchor);self.cube=cube;self.block=block;self.moves=[];self.stops=0;self.stale=stale;self.stop_failure=stop_failure;self.calls=0;self.always_visible=False
 def check_safety(self):
  if self.stale and self.moves:raise SearchStopped('RGB-D became stale')
 def observe(self):self.calls+=1;return {'pose':dict(self.pose),'obstacle_points':obstacle_points(self.anchor),'id':str(self.calls)}
 def verify_target(self,scene):
  # Independent visibility predicate: a ray from the viewpoint to the cube must miss the box.
  here=local([self.pose['x'],self.pose['y']],self.anchor);target=[1.5,0]
  hit=False
  for i in range(101):
   x=here[0]+(target[0]-here[0])*i/100;y=here[1]+(target[1]-here[1])*i/100
   if .8<=x<=1.0 and -.2<=y<=.2:hit=True
  if self.cube and (not hit or self.always_visible):return {'verified':True,'point':world(target,self.anchor)+[.05],'image_stamp':self.calls,'method':'FIXTURE_RGBD_AND_SEMANTICS'}
  return None
 def plan(self,goal):
  p=local([goal['x'],goal['y']],self.anchor)
  if self.block=='ALL' or self.block=='LEFT' and p[1]>0:raise ValueError('No path in known free space')
  # Travel sideways while still before the obstacle, then forward along its side.
  p0=[self.pose['x'],self.pose['y']];side=world([0,p[1]],self.anchor)
  return {'path':[p0,side,[goal['x'],goal['y']]],'preview':{'token':'fixture'}}
 def navigate(self,goal,plan,obstacle,anchor,side):self.moves.append(goal);self.pose=dict(goal)
 def stop(self):self.stops+=1
 def stop_and_verify(self):
  self.stop()
  if self.stop_failure:raise ValueError('No fresh odometry')
class SearchTests(unittest.TestCase):
 def run_scene(self,scene,spec=None,tree=None):
  events=[];engine=SearchExecutor(spec or SPEC,scene,events.append,tree=tree);result=engine.run();return engine,result,events
 def test_occluded_target_found_after_viewpoint_and_verified_stop(self):
  scene=Scene();engine,result,events=self.run_scene(scene)
  self.assertEqual(result['status'],'SUCCEEDED');self.assertEqual(len(scene.moves),2);self.assertLess(math.hypot(scene.moves[0]['x'],scene.moves[0]['y']),.85);self.assertGreater(scene.stops,0);self.assertIsNotNone(engine.evidence)
  self.assertEqual(events[-1]['type'],'SEARCH_SUCCEEDED');self.assertTrue(any(e['type']=='REFERENCE_RESOLVED' for e in events))
 def test_blocked_left_uses_other_reachable_side(self):
  scene=Scene(block='LEFT');_,result,events=self.run_scene(scene)
  self.assertEqual(result['status'],'SUCCEEDED');self.assertLess(local([scene.pose['x'],scene.pose['y']],scene.anchor)[1],0)
  self.assertTrue(all(local([g['x'],g['y']],scene.anchor)[1]<0 for g in scene.moves))
 def test_all_routes_blocked_never_moves(self):
  scene=Scene(block='ALL');_,result,_=self.run_scene(scene)
  self.assertEqual(result['status'],'NEEDS_HELP');self.assertEqual(scene.moves,[])
 def test_not_found_exhausts_budget_and_does_not_claim_success(self):
  scene=Scene(cube=False);_,result,events=self.run_scene(scene,{**SPEC,'max_viewpoints':2})
  self.assertEqual(result['status'],'NEEDS_HELP');self.assertEqual(len(scene.moves),2);self.assertFalse(any(e['type']=='SEARCH_SUCCEEDED' for e in events))
 def test_even_visible_target_is_checked_after_selected_viewpoint(self):
  scene=Scene();scene.always_visible=True;_,result,_=self.run_scene(scene)
  self.assertEqual(result['status'],'SUCCEEDED');self.assertEqual(len(scene.moves),1)
 def test_behind_region_is_fixed_after_robot_heading_changes(self):
  scene=Scene(anchor={'x':2.,'y':3.,'yaw':math.pi/2});engine,result,_=self.run_scene(scene)
  self.assertEqual(result['status'],'SUCCEEDED');self.assertEqual(engine.anchor['yaw'],math.pi/2);self.assertTrue(target_in_region(result['evidence']['point'],engine.obstacle,engine.anchor))
 def test_stale_sensing_stops_instead_of_replanning(self):
  scene=Scene(stale=True);_,result,_=self.run_scene(scene)
  self.assertEqual(result['status'],'NEEDS_HELP');self.assertEqual(len(scene.moves),1);self.assertGreater(scene.stops,0)
 def test_stationary_feedback_required_for_success(self):
  scene=Scene(stop_failure=True);scene.always_visible=True;_,result,_=self.run_scene(scene)
  self.assertEqual(result['status'],'STOP_UNVERIFIED')
 def test_target_outside_claimed_behind_region_rejected(self):
  scene=Scene();scene.verify_target=lambda s:{'verified':True,'point':[.3,0,.05]};_,result,_=self.run_scene(scene,{**SPEC,'max_viewpoints':1})
  self.assertEqual(result['status'],'NEEDS_HELP')
 def test_llm_tree_ids_are_executed_and_invalid_graphs_rejected(self):
  tree=flatten_tree(tree_description());mapping={n['id']:'llm_'+n['id'] for n in tree['nodes']};tree['root']=mapping[tree['root']]
  for n in tree['nodes']:n['id']=mapping[n['id']];n['children']=[mapping[c] for c in n['children']]
  engine,result,events=self.run_scene(Scene(),tree=tree);self.assertEqual(result['status'],'SUCCEEDED');self.assertIn('llm_search',engine.nodes)
  bad=copy.deepcopy(tree);bad['nodes'][0]['children'][0]=bad['root']
  with self.assertRaises(ValueError):validate_tree(bad)
  bad=copy.deepcopy(tree);bad['nodes'][-2]['skill']='NAVIGATE'
  with self.assertRaises(ValueError):validate_tree(bad)
 def test_side_navigation_has_inward_ninety_degree_heading(self):
  from robot_control.search_geometry import viewpoints,angle_error
  anchor={'x':2,'y':3,'yaw':.4};points=viewpoints({'bounds':[.8,1,-.2,.2]},anchor)
  for p in points:
   expected=.4+(math.pi/2 if p['side']=='RIGHT' else -math.pi/2)
   self.assertLess(angle_error(p['goal']['yaw'],expected),1e-9)
  tree=validate_tree(flatten_tree(tree_description()))
  def skills(n):
   return [n]+[v for c in n.get('children',[]) for v in skills(c)]
  self.assertIn('heading',next(n for n in skills(tree) if n.get('skill')=='NAVIGATE')['parameters'])
 def test_adaptive_reveal_goals_pass_far_edge_and_look_into_hidden_region(self):
  from robot_control.search_geometry import viewpoints,local,angle_error
  anchor={'x':2,'y':3,'yaw':.4};obstacle={'bounds':[.8,1,-.2,.2]}
  goals=[c for c in viewpoints(obstacle,anchor,'RIGHT',adaptive=True) if c.get('phase')=='REVEAL']
  self.assertEqual(len(goals),2)
  for c in goals:
   x,y=local([c['goal']['x'],c['goal']['y']],anchor)
   self.assertGreater(x,1);self.assertLess(y,-.2)
   self.assertLess(angle_error(c['goal']['yaw'],anchor['yaw']+math.atan2(-y,1.5-x)),1e-8)
 def test_adaptive_staging_holds_heading_until_reveal(self):
  from robot_control.search_geometry import viewpoints,angle_error
  anchor={'x':2,'y':3,'yaw':.4}
  points=viewpoints({'bounds':[.8,1,-.2,.2]},anchor,'RIGHT',adaptive=True)
  stages=[p for p in points if p.get('phase')=='STAGING'];self.assertEqual(len(stages),9)
  self.assertTrue(all(angle_error(p['goal']['yaw'],anchor['yaw'])<1e-8 for p in stages))
 def test_limits_and_malformed_vision_rejected(self):
  for spec in [{**SPEC,'max_viewpoints':20},{**SPEC,'timeout_seconds':1000},{**SPEC,'target':'ANYTHING'}]:
   with self.assertRaises(ValueError):validate_spec(spec)
  for result in [{'visible':True,'bbox':[0,0,1,1],'confidence':float('nan'),'ambiguity':''},{'visible':True,'bbox':[1,1,0,0],'confidence':.9,'ambiguity':''}]:
   with self.assertRaises(ValueError):validate_vision(result)
 def test_offline_preflight_cannot_start_or_publish(self):
  class Offline:
   calls=[]
   def state(self):return {'status':'STALE','active':False}
   def call(self,*args):self.calls.append(args);raise AssertionError('No robot command permitted')
  nav=Offline();m=SearchManager(nav);state=m.prepare({'spec':SPEC,'source':'Find the red cube behind the obstacle','tree':flatten_tree(tree_description())})
  self.assertTrue(any(not v['passed'] for v in state['validation']))
  with self.assertRaises(ValueError):m.start({'mission_id':state['id'],'clearance_confirmed':True})
  self.assertEqual(nav.calls,[])
 def test_footprint_rejects_centerline_that_is_clear_but_body_collides(self):
  m={'origin':[0,0,0],'resolution':.1,'width':30,'height':30};data=[0]*900;data[12*30+15]=100
  self.assertFalse(footprint_path_free([[1,1],[2,1]],m,data,.3));self.assertTrue(footprint_path_free([[1,.5],[2,.5]],m,data,.3))
 def test_time_budget_and_cancel_do_not_move(self):
  scene=Scene();clock=iter([0,181]);engine=SearchExecutor(SPEC,scene,clock=lambda:next(clock));result=engine.run();self.assertEqual(result['status'],'NEEDS_HELP');self.assertEqual(scene.moves,[])
  engine=SearchExecutor(SPEC,scene);engine.cancelled=True;result=engine.run();self.assertEqual(result['status'],'CANCELLED');self.assertEqual(scene.moves,[])
 def test_ambiguous_obstacle_needs_help_without_navigation(self):
  scene=Scene();points=[[.8+i*.025,-.35+j*.025] for i in range(5) for j in range(5)]+[[.85+i*.025,.15+j*.025] for i in range(5) for j in range(5)]
  scene.observe=lambda:{'pose':scene.pose,'obstacle_points':points};_,result,_=self.run_scene(scene);self.assertEqual(result['status'],'NEEDS_HELP');self.assertEqual(scene.moves,[])
if __name__=='__main__':unittest.main()
