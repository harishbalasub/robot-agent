import math,threading,unittest
from unittest.mock import Mock
from .object_approach import resolve_object,approach_goals
from .search_gateway import SearchManager

class ApproachTests(unittest.TestCase):
 def door(self):return {'object_id':'door1','label':'door','aliases':['wooden door'],'localized':True,'point':[2,0,1]}
 def test_unique_name_alias_and_id(self):
  for ref in ('Door','wooden door','door1'):self.assertEqual(resolve_object([self.door()],ref)['object_id'],'door1')
 def test_ambiguous_estimated_missing_rejected(self):
  for objects,ref in (([self.door(),{**self.door(),'object_id':'door2'}],'door'),([{**self.door(),'localized':False}],'door'),([],'door')):
   with self.assertRaises(ValueError):resolve_object(objects,ref)
 def test_standoff_faces_door_from_current_side(self):
  goals=list(approach_goals(self.door(),{'x':0,'y':0},.6))
  self.assertAlmostEqual(goals[0]['x'],1.4)
  for g in goals:
   self.assertAlmostEqual(math.hypot(g['x']-2,g['y']),.6)
   self.assertAlmostEqual(math.atan2(-g['y'],2-g['x']),g['yaw'])
 def manager(self):
  m=object.__new__(SearchManager);m.lock=threading.RLock();m.job={};m.preview_busy=False;m.navigation=Mock()
  m.navigation.state.return_value={'bt_path':'map','pose':{'x':0,'y':0,'yaw':0,'age_seconds':.1},'connection_age_seconds':.1}
  m.object_catalog=Mock(return_value={'map_session':'map','objects':[self.door()]})
  return m
 def test_preview_only_retries_blocked_pose_no_motion(self):
  m=self.manager();m.navigation.call.side_effect=[ValueError('Target is occupied; select free space'),{'preview':{'token':'a'},'path':[[0,0],[1.4,0]]}]
  result=m.preview_object({'object_ref':'door','distance_m':.6})
  self.assertFalse(result['motion_commanded']);self.assertEqual(result['map_session'],'map')
  self.assertEqual([c.args[0] for c in m.navigation.call.call_args_list],['preview','preview']);self.assertFalse(m.preview_busy)
 def test_wrong_session_and_stale_pose_never_preview(self):
  m=self.manager();m.object_catalog.return_value['map_session']='old'
  with self.assertRaises(ValueError):m.preview_object({'object_ref':'door','distance_m':.6})
  m.navigation.call.assert_not_called()
  m=self.manager();m.navigation.state.return_value['pose']['age_seconds']=9
  with self.assertRaises(ValueError):m.preview_object({'object_ref':'door','distance_m':.6})
  m.navigation.call.assert_not_called()
 def test_invalid_distance_and_active_mission_rejected(self):
  for value in (.1,3,float('nan'),True):
   with self.assertRaises(ValueError):list(approach_goals(self.door(),{'x':0,'y':0},value))
  m=self.manager();m.job={'active':True}
  with self.assertRaises(ValueError):m.preview_object({'object_ref':'door','distance_m':.6})
  m.navigation.call.assert_not_called()
