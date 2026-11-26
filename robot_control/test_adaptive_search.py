import math,unittest
from robot_control.test_search import Scene,SPEC
from robot_control.search_executor import SearchExecutor,SearchStopped
from robot_control.search_geometry import flatten_tree,tree_description,angle_error
class AdaptiveScene(Scene):
 def __init__(self,blocked_before_scan=False,scan_blocked=False,cube=True):
  super().__init__(cube=cube);self.rotations=[];self.blocked_before_scan=blocked_before_scan;self.scan_blocked=scan_blocked;self.waits=[]
 def plan(self,goal):
  if self.blocked_before_scan and not self.rotations:raise ValueError('New side region not yet observed')
  return super().plan(goal)
 def plan_rotation(self,goal):
  if self.scan_blocked:raise ValueError('Rotation sweep occupied')
  if angle_error(goal['yaw'],self.pose['yaw'])>math.radians(45.01):raise AssertionError('Turn exceeds 45 degrees')
  return {'preview':{'token':'rotation','rotation_only':True},'path':[[self.pose['x'],self.pose['y']],[goal['x'],goal['y']]]}
 def rotate(self,goal,plan,obstacle,anchor,side):
  if math.hypot(goal['x']-self.pose['x'],goal['y']-self.pose['y'])>1e-8:raise AssertionError('Scan translated')
  self.rotations.append(dict(goal));self.pose=dict(goal)
 def wait(self,seconds):self.waits.append(seconds)
 def map_update_count(self):return self.calls
 def wait_for_map_localization(self,baseline):
  if self.calls<=baseline:raise SearchStopped('Map did not update')
class AdaptiveSearch(unittest.TestCase):
 def run_scene(self,s,**changes):
  events=[];engine=SearchExecutor({**SPEC,**changes},s,events.append,tree=flatten_tree(tree_description()));result=engine.run();return engine,result,events
 def test_reported_overshoot_scene_selects_near_staging_first(self):
  import json
  from pathlib import Path
  record=json.loads((Path(__file__).parents[1]/'session_logs/native_overshoot_20261125/search_before_stop.json').read_text())
  ref=next(v for v in record['events'] if v['type']=='REFERENCE_RESOLVED')
  s=AdaptiveScene()
  s.anchor=dict(ref['anchor']);s.pose=dict(s.anchor)
  original=s.observe
  def observe():
   scene=original();b=ref['obstacle']['bounds']
   from robot_control.search_geometry import world
   scene['obstacle_points']=[world([b[0]+(b[1]-b[0])*i/8,b[2]+(b[3]-b[2])*j/16],s.anchor) for i in range(9) for j in range(17)]
   return scene
  s.observe=observe;e,r,events=self.run_scene(s,preferred_side='RIGHT')
  v=next(x['viewpoint'] for x in events if x['type']=='VIEWPOINT_SELECTED')
  from robot_control.search_geometry import local
  p=local([v['goal']['x'],v['goal']['y']],s.anchor)
  self.assertEqual(v['phase'],'STAGING');self.assertLess(math.hypot(*p),.6);self.assertLess(p[0],ref['obstacle']['bounds'][0]);self.assertLess(p[1],0)
  self.assertLess(angle_error(v['goal']['yaw'],s.anchor['yaw']),1e-8)
 def test_native_failure_keeps_explicit_scan_then_reselects(self):
  from robot_control.search_executor import NavigationReplan
  s=AdaptiveScene();original=s.navigate;attempts=[]
  def navigate(goal,*args):
   attempts.append(dict(goal))
   if len(attempts)==1:raise NavigationReplan('Native controller failed to make progress')
   original(goal,*args)
  s.navigate=navigate;e,r,events=self.run_scene(s,preferred_side='RIGHT')
  self.assertEqual(r['status'],'SUCCEEDED');self.assertEqual(len(s.rotations),4)
  self.assertNotEqual(attempts[0],attempts[1])
  self.assertGreaterEqual(math.hypot(attempts[0]['x']-attempts[1]['x'],attempts[0]['y']-attempts[1]['y']),.15)
  kinds=[x['type'] for x in events];self.assertIn('REPLAN_INTERRUPT',kinds);self.assertIn('RELOCALIZATION_SCAN_COMPLETED',kinds);self.assertIn('RELOCALIZATION_SCAN_STARTED',kinds)
  self.assertLess(kinds.index('REPLAN_INTERRUPT'),kinds.index('RELOCALIZATION_SCAN_STARTED'))
 def test_persistent_native_failure_keeps_bounded_scan_recovery(self):
  from robot_control.search_executor import NavigationReplan
  s=AdaptiveScene();attempts=[]
  def navigate(goal,*args):attempts.append(goal);raise NavigationReplan('No progress')
  s.navigate=navigate;e,r,events=self.run_scene(s,preferred_side='RIGHT')
  self.assertEqual(r['status'],'NEEDS_HELP');self.assertLessEqual(len(attempts),4);self.assertEqual(len(s.rotations),12);self.assertEqual(e.evidence,None)
 def test_failed_navigation_stops_after_three_consecutive_recoveries(self):
  s=AdaptiveScene();checks=[];attempts=[]
  def navigate(goal,*args):
   attempts.append(dict(goal));raise ValueError('Controller could not execute route')
  s.navigate=navigate;s.verify_target=lambda scene:checks.append(scene)
  e,r,events=self.run_scene(s)
  self.assertEqual(r['status'],'NEEDS_HELP');self.assertEqual(len(attempts),4);self.assertEqual(checks,[]);self.assertEqual(len(s.rotations),12)
  self.assertIn('Navigation to selected viewpoint failed',r['reason'])
 def test_target_checks_follow_arrival_at_the_selected_goal(self):
  s=AdaptiveScene();original=s.navigate;order=[]
  def navigate(goal,*args):
   order.append(('navigate',dict(goal)));original(goal,*args)
  original_verify=s.verify_target
  def verify(scene):
   self.assertTrue(s.moves);self.assertEqual(s.pose,s.moves[-1]);order.append(('verify',dict(s.pose)));return original_verify(scene)
  s.navigate=navigate;s.verify_target=verify
  e,r,events=self.run_scene(s)
  self.assertEqual(r['status'],'SUCCEEDED');self.assertEqual([x[0] for x in order],['navigate','verify','navigate','verify']);self.assertEqual(order[0][1],order[1][1]);self.assertEqual(order[2][1],order[3][1]);self.assertLess(math.hypot(order[0][1]['x'],order[0][1]['y']),.85);self.assertEqual(s.rotations,[])
 def test_absent_target_retries_only_after_reached_viewpoints(self):
  s=AdaptiveScene(cube=False);checks=[]
  def verify(scene):checks.append(dict(s.pose));return None
  s.verify_target=verify;e,r,events=self.run_scene(s,max_viewpoints=2)
  self.assertEqual(r['status'],'NEEDS_HELP');self.assertEqual(checks,s.moves);self.assertEqual(len(s.moves),2);self.assertEqual(s.rotations,[])
 def test_no_reachable_viewpoint_never_checks_target(self):
  s=AdaptiveScene();s.block='ALL';checks=[];s.verify_target=lambda scene:checks.append(scene)
  e,r,events=self.run_scene(s);self.assertEqual(r['status'],'NEEDS_HELP');self.assertEqual(checks,[]);self.assertEqual(s.moves,[]);self.assertEqual(len(s.rotations),12)
 def test_recovery_scans_relative_to_saved_heading_then_reselects(self):
  s=AdaptiveScene();s.anchor={'x':2.,'y':3.,'yaw':math.radians(170)};s.pose=dict(s.anchor)
  original=s.navigate;attempts=[]
  def navigate(goal,*args):
   attempts.append(dict(goal))
   if len(attempts)==1:raise ValueError('Controller failed')
   original(goal,*args)
  s.navigate=navigate;e,r,events=self.run_scene(s,preferred_side='RIGHT')
  self.assertEqual(r['status'],'SUCCEEDED');self.assertEqual(len(s.rotations),4)
  for g,offset in zip(s.rotations,[45,0,-45,0]):
   self.assertAlmostEqual(g['x'],2.);self.assertAlmostEqual(g['y'],3.)
   self.assertLess(angle_error(g['yaw'],s.anchor['yaw']+math.radians(offset)),1e-8)
  kinds=[v['type'] for v in events];self.assertLess(kinds.index('RELOCALIZATION_SCAN_COMPLETED'),len(kinds)-1-kinds[::-1].index('VIEWPOINT_SELECTED'))
  selected=[v['viewpoint'] for v in events if v['type']=='VIEWPOINT_SELECTED'];self.assertTrue(all(v['side']=='RIGHT' for v in selected));self.assertNotEqual(attempts[0],attempts[1])
 def test_unsafe_scan_stops_without_second_navigation(self):
  s=AdaptiveScene(scan_blocked=True);attempts=[]
  def navigate(goal,*args):attempts.append(goal);raise ValueError('Controller failed')
  s.navigate=navigate;e,r,events=self.run_scene(s)
  self.assertEqual(r['status'],'NEEDS_HELP');self.assertEqual(len(attempts),1);self.assertEqual(s.rotations,[])
 def test_scan_does_not_claim_recovery_without_map_updates(self):
  s=AdaptiveScene(blocked_before_scan=True)
  def failed(baseline):raise SearchStopped('Map did not update')
  s.wait_for_map_localization=failed;e,r,events=self.run_scene(s)
  self.assertEqual(r['status'],'NEEDS_HELP');self.assertEqual(s.moves,[]);self.assertFalse(any(v['type']=='RELOCALIZATION_SCAN_COMPLETED' for v in events))
 def test_arrival_resets_recovery_budget_for_later_search(self):
  s=AdaptiveScene();original=s.navigate;attempts=[];checks=[]
  def navigate(goal,*args):
   attempts.append(dict(goal))
   if len(attempts) in (1,3):raise ValueError('Temporary route failure')
   original(goal,*args)
  def verify(scene):
   checks.append(scene)
   return {'verified':True,'point':[1.5,0,.05]} if len(checks)==2 else None
  s.navigate=navigate;s.verify_target=verify;e,r,events=self.run_scene(s,preferred_side='RIGHT',max_viewpoints=2)
  self.assertEqual(r['status'],'SUCCEEDED');self.assertEqual(len(attempts),4);self.assertEqual(len(s.moves),2);self.assertEqual(e.recovery_scans,2);self.assertEqual(e.consecutive_recoveries,0)
  scans=[v['consecutive_recoveries'] for v in events if v['type']=='RELOCALIZATION_SCAN_STARTED'];self.assertEqual(scans,[1,1])
  self.assertEqual(len([v for v in events if v['type']=='RECOVERY_PROGRESS_RESET']),2)
if __name__=='__main__':unittest.main()
