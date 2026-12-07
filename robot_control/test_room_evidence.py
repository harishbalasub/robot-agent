import tempfile,unittest,struct,zlib,threading
from pathlib import Path
from unittest.mock import Mock
from types import SimpleNamespace
from .room_evidence import filter_room_detections,map_png,add_landmark_regions
from .room_mapping import ObjectMemory,RoomMapper

class RoomEvidenceTests(unittest.TestCase):
 def record(self,label='chair',point=None,match='',score=0):
  return {'label':label,'appearance':'black seat','localized':point is not None,'point':point,'match_object_id':match,'match_confidence':score,'observed_from':{'x':0,'y':0,'yaw':0},'heading_degrees':0,'bbox':[.1,.1,.4,.4],'confidence':.95}
 def relation(self):
  return {'anchor_label':'TV','anchor_object_id':'','description':'On floor below TV','nearby':True,'confidence':.9}
 def test_depthless_object_uses_current_measured_landmark_not_fake_point(self):
  tv=self.record('TV',[1,0,1]);cube=self.record('dumbbells');cube['landmark_relation']=self.relation()
  add_landmark_regions([tv,cube],[])
  self.assertFalse(cube['localized']);self.assertIsNone(cube['point'])
  self.assertEqual(cube['estimated_region']['center'],[1,0]);self.assertNotIn('estimated_region',tv)
 def test_uncertain_ambiguous_and_unmeasured_anchors_do_not_create_regions(self):
  for anchors,nearby,confidence in (([self.record('TV')],True,.9),([self.record('TV',[1,0,1]),self.record('TV',[2,0,1])],True,.9),([self.record('TV',[1,0,1])],False,.9),([self.record('TV',[1,0,1])],True,.4)):
   target=self.record('dumbbells');target['landmark_relation']={**self.relation(),'nearby':nearby,'confidence':confidence}
   add_landmark_regions(anchors+[target],[]);self.assertNotIn('estimated_region',target)
 def test_historical_anchor_requires_visible_identity(self):
  known={**self.record('TV',[1,0,1]),'object_id':'tv1'}
  tv=self.record('TV',match='tv1',score=.95);target=self.record('dumbbells')
  target['landmark_relation']={**self.relation(),'anchor_object_id':'tv1'}
  add_landmark_regions([target],[known]);self.assertNotIn('estimated_region',target)
  add_landmark_regions([tv,target],[known]);self.assertIn('estimated_region',target)
 def test_bad_relation_rejected_and_good_relation_retained(self):
  base={'label':'dumbbells','bbox':[.1,.1,.4,.4],'confidence':.9,'appearance':'black','match_object_id':'','match_confidence':0,'landmark_relation':self.relation()}
  result=filter_room_detections({'objects':[base,{**base,'landmark_relation':{**self.relation(),'confidence':float('nan')}}]})
  self.assertEqual(result['objects'],[base]);self.assertEqual(len(result['rejected']),1)
 def test_estimates_persist_but_measured_position_wins(self):
  with tempfile.TemporaryDirectory() as d:
   m=ObjectMemory(Path(d)/'db');target=self.record('dumbbells');target['landmark_relation']=self.relation()
   add_landmark_regions([self.record('TV',[1,0,1]),target],[])
   initial=m.record('map','a',[target])[0];self.assertIn('estimated_region',initial)
   # A measured observation must never retain an inferred region.
   measured={**target,'localized':True,'point':[1,0,0]}
   objects=m.record('map','b',[measured]);self.assertNotIn('estimated_region',next(o for o in objects if o['localized']));m.close()
 def test_alias_match_preserves_id_and_all_observation_poses(self):
  with tempfile.TemporaryDirectory() as d:
   m=ObjectMemory(Path(d)/'db');a=m.record('map','first',[self.record(point=[1,0,0])])[0]
   records=[self.record('office chair',[1.4,0,0],a['object_id'],.96)]
   objects=m.record('map','second',records)
   self.assertEqual(len(objects),1);self.assertEqual(records[0]['object_id'],a['object_id'])
   self.assertEqual(objects[0]['observation_count'],2);self.assertEqual(len(objects[0]['evidence']),2)
   self.assertEqual(objects[0]['evidence'][1]['observed_from']['yaw'],0);m.close()
 def test_conflicting_geometry_and_same_image_instances_do_not_merge(self):
  with tempfile.TemporaryDirectory() as d:
   m=ObjectMemory(Path(d)/'db');a=m.record('map','a',[self.record(point=[1,0,0])])[0]
   objects=m.record('map','b',[self.record('chair',[3,0,0],a['object_id'],.99)])
   self.assertEqual(len(objects),2)
   objects=m.record('map','c',[self.record('seat',[1,0,0],a['object_id'],.99),self.record('seat',[1.1,0,0],a['object_id'],.99)])
   self.assertEqual(len(objects),3);m.close()
 def test_unknown_depth_match_preserves_measured_location(self):
  with tempfile.TemporaryDirectory() as d:
   m=ObjectMemory(Path(d)/'db');a=m.record('map','a',[self.record(point=[1,0,0])])[0]
   objects=m.record('map','b',[self.record('seat',None,a['object_id'],.98)])
   self.assertEqual(len(objects),1);self.assertEqual(objects[0]['point'],[1,0,0]);self.assertEqual(objects[0]['location_source_observation_id'],'a')
   bad=self.record('seat',None,a['object_id'],.98);bad['observed_from']['yaw']=3.14
   self.assertEqual(len(m.record('map','c',[bad])),2);m.close()
 def test_unlocalized_and_cross_map_matches_remain_separate(self):
  with tempfile.TemporaryDirectory() as d:
   m=ObjectMemory(Path(d)/'db');a=m.record('m','a',[self.record()])[0]
   self.assertEqual(len(m.record('m','b',[self.record(match=a['object_id'],score=.99)])),2)
   new=m.record('different','c',[self.record(point=[1,0,0],match=a['object_id'],score=.99)])[0]
   self.assertNotEqual(new['object_id'],a['object_id']);m.close()
 def test_room_schema_filters_invalid_identity_claims(self):
  base={'label':'chair','bbox':[.1,.1,.4,.4],'confidence':.9,'appearance':'black chair','match_object_id':'','match_confidence':0}
  result=filter_room_detections({'objects':[base,{**base,'match_confidence':float('nan')}]})
  self.assertEqual(result['objects'],[base]);self.assertEqual(len(result['rejected']),1)
 def test_map_png_contains_occupancy_and_heading_markers(self):
  snapshot={'map':{'width':20,'height':20,'resolution':.1,'origin':[0,0,0]},'data':[-1]*400}
  image=map_png(snapshot,{'x':1,'y':1,'yaw':0},[],[])
  self.assertTrue(image.startswith(b'\x89PNG'))
  offset=8;raw=b''
  while offset<len(image):
   size=struct.unpack('!I',image[offset:offset+4])[0];kind=image[offset+4:offset+8];body=image[offset+8:offset+8+size]
   if kind==b'IDAT':raw+=body
   offset+=size+12
  pixels=zlib.decompress(raw);self.assertIn(bytes([10,140,40]),pixels);self.assertIn(bytes([180]*3),pixels)
 def test_recognition_timeout_preserves_photo_capture_and_existing_objects(self):
  from .search_gateway import RecognitionError
  with tempfile.TemporaryDirectory() as d:
   m=object.__new__(RoomMapper);m.folder=Path(d);m.session='map';m.memory=ObjectMemory(Path(d)/'db')
   existing=m.memory.record('map','old',[self.record(point=[.5,.5,0])])
   m.guard=Mock();m.a=Mock();m.event=Mock()
   m.snapshot=Mock(return_value={'map':{'width':10,'height':10,'resolution':.1,'origin':[0,0,0]},'data':[0]*100})
   m.observe_inventory=Mock(return_value={'id':'slow','pose':{'x':.2,'y':.2,'yaw':0},'image_stamp':123,'map_id':'m'})
   m.inventory_records=Mock()
   m.o=SimpleNamespace(lock=threading.RLock(),job={'captures':[]},frames={'slow':b'jpeg'},map_frames={},vision=Mock(side_effect=RecognitionError('Vision response timed out for this capture')))
   m.capture(0,0)
   self.assertEqual((Path(d)/'slow.jpg').read_bytes(),b'jpeg')
   self.assertEqual(m.o.job['captures'][0]['recognition_status'],'INCOMPLETE')
   self.assertEqual(m.o.job['captures'][0]['objects'],[])
   self.assertEqual(m.o.job['objects'],existing);m.inventory_records.assert_not_called()
   self.assertTrue(any(c.args[0]=='ROOM_RECOGNITION_INCOMPLETE' for c in m.event.call_args_list));m.memory.close()

 def test_capture_passes_context_and_saves_consolidated_map_evidence(self):
  with tempfile.TemporaryDirectory() as d:
   m=object.__new__(RoomMapper);m.folder=Path(d);m.session='map';m.memory=ObjectMemory(Path(d)/'db')
   m.guard=Mock();m.a=Mock();m.event=Mock()
   snap={'map':{'width':10,'height':10,'resolution':.1,'origin':[0,0,0]},'data':[0]*100}
   m.snapshot=Mock(return_value=snap)
   scene={'id':'frame','pose':{'x':.2,'y':.2,'yaw':1.2},'image_stamp':123,'map_id':'m'}
   m.observe_inventory=Mock(return_value=scene);m.inventory_records=Mock(return_value=[self.record(point=[.5,.5,0])])
   m.o=SimpleNamespace(lock=threading.RLock(),job={'captures':[]},frames={'frame':b'jpeg'},map_frames={},vision=Mock(return_value={'objects':[{'label':'chair'}]}))
   m.capture(0,0)
   context=m.o.vision.call_args.args[0]['room_context'];self.assertEqual(context['capture_pose']['yaw'],1.2)
   self.assertEqual(m.o.job['objects'][0]['observed_from']['yaw'],1.2)
   self.assertTrue(m.o.job['captures'][0]['map_available']);self.assertTrue((Path(d)/'frame.context.map.png').exists());self.assertTrue((Path(d)/'frame.map.json').exists());m.memory.close()
