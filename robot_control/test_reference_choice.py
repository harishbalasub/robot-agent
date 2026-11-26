import base64,copy,time,unittest
from unittest.mock import patch
from .search_geometry import obstacle_candidates,obstacle_from_points,selected_obstacle,flatten_tree,tree_description,world
from .search_gateway import SearchManager
from .test_search import SPEC
ANCHOR={'x':0.,'y':0.,'yaw':0.}
def points():return [[.8+i*.025,center+j*.025] for center in [-.30,.15] for i in range(7) for j in range(7)]
class Navigation:
 def __init__(self):self.pose=dict(ANCHOR);self.points=points();self.calls=[]
 def state(self):return {'connection_age_seconds':.01,'pose':dict(self.pose),'rgbd':{'ready':True},'footprint_verified':True,'depth_obstacles_enabled':True,'costmap_age_seconds':.01,'planner_available':True,'navigator_available':True,'active':False}
 def call(self,command,request):
  self.calls.append(command)
  if command!='scene_snapshot':raise AssertionError('Clarification attempted motion: '+command)
  return {'id':'snapshot','jpeg':base64.b64encode(b'\xff\xd8fixture').decode(),'pose':dict(self.pose),'obstacle_points':copy.deepcopy(self.points)}
class ReferenceChoice(unittest.TestCase):
 def manager(self):
  nav=Navigation();m=SearchManager(nav);m.prepare({'spec':SPEC,'tree':flatten_tree(tree_description()),'source':'Find cube behind obstacle'})
  options=m.reference_options({});return nav,m,options
 def test_ambiguity_remains_until_explicit_choice(self):
  self.assertEqual(len(obstacle_candidates(points(),ANCHOR)),2)
  with self.assertRaisesRegex(ValueError,'Multiple obstacles'):obstacle_from_points(points(),ANCHOR)
  nav,m,o=self.manager();self.assertFalse(o['motion_commanded']);self.assertTrue(m.state()['reference_required'])
  with self.assertRaisesRegex(ValueError,'Choose the reference'):m.start({'mission_id':m.job['id'],'clearance_confirmed':True})
  s=m.select_reference({'capture_id':o['capture_id'],'candidate_id':o['candidates'][1]['id']})
  self.assertEqual(s['status'],'PREPARED');self.assertFalse(s['reference_required'])
  self.assertGreater(selected_obstacle(points(),ANCHOR,s['reference_selection'])['bounds'][2],0)
  self.assertEqual(set(nav.calls),{'scene_snapshot'})
 def test_choices_expire_and_unknown_ids_are_rejected(self):
  nav,m,o=self.manager()
  with self.assertRaises(ValueError):m.select_reference({'capture_id':o['capture_id'],'candidate_id':'invented'})
  m.reference_choices['created']=time.monotonic()-121
  with self.assertRaisesRegex(ValueError,'expired'):m.select_reference({'capture_id':o['capture_id'],'candidate_id':o['candidates'][0]['id']})
 def test_robot_motion_requires_new_choices(self):
  nav,m,o=self.manager();nav.pose['x']=.1
  with self.assertRaisesRegex(ValueError,'Robot moved'):m.select_reference({'capture_id':o['capture_id'],'candidate_id':o['candidates'][0]['id']})
 def test_fresh_depth_must_still_match_selected_object(self):
  nav,m,o=self.manager();nav.points=[[x+.5,y] for x,y in nav.points]
  with self.assertRaisesRegex(ValueError,'changed'):m.select_reference({'capture_id':o['capture_id'],'candidate_id':o['candidates'][0]['id']})
 def test_choice_survives_retry_but_not_new_mission(self):
  nav,m,o=self.manager();m.select_reference({'capture_id':o['capture_id'],'candidate_id':o['candidates'][0]['id']})
  request={'spec':m.job['spec'],'tree':m.job['tree_proposal'],'source':m.job['source']};self.assertIn('reference_selection',m.prepare(request))
  request['source']='New mission';self.assertNotIn('reference_selection',m.prepare(request))
