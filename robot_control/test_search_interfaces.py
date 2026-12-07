import base64,io,json,unittest
from unittest.mock import patch
import prototype_server as proxy
from robot_control.search_gateway import SearchManager,with_search_routes

class Interfaces(unittest.TestCase):
 def request(self,path,body,manager,origin=None):
  handler=object.__new__(with_search_routes(proxy.Handler,manager));handler.path=path
  data=json.dumps(body).encode();handler.headers={'Content-Length':str(len(data)),'Host':'localhost:8100'}
  if origin:handler.headers['Origin']=origin
  handler.rfile=io.BytesIO(data);replies=[];handler._json=lambda code,body:replies.append((code,body));handler.do_POST();return replies
 def test_cross_origin_cancel_and_conflicting_navigation_do_not_mutate(self):
  class Manager:
   calls=0
   def state(self):return {'active':True}
   def cancel(self):self.calls+=1
  m=Manager();self.assertEqual(self.request('/api/robot/navigation/cancel',{},m,'https://other.example')[0][0],403);self.assertEqual(m.calls,0)
  self.assertEqual(self.request('/api/robot/navigation/navigate',{},m)[0][0],409);self.assertEqual(m.calls,0)
  self.assertEqual(self.request('/api/robot/search/cancel',{},m,'https://other.example')[0][0],403);self.assertEqual(m.calls,0)
 def test_stale_vision_and_wrong_lease_rejected(self):
  m=SearchManager(None);m.job={'active':True,'id':'job','vision_request':{'id':'current'}};m.lease='secret'
  with self.assertRaises(ValueError):m.submit_vision({'mission_id':'job','request_id':'old','error':'late'})
  with self.assertRaises(ValueError):m.keepalive({'mission_id':'job','lease_token':'wrong'})
  self.assertEqual(m.keepalive({'mission_id':'job','lease_token':'secret'}),{'status':'OK'})
  with self.assertRaises(ValueError):m.keepalive({'mission_id':'job','lease_token':'secret','status':'RUNNING'})
  self.assertNotIn('lease_token',m.state())
 def test_viewpoint_preview_never_requests_movement(self):
  from robot_control.test_search import obstacle_points
  calls=[]
  class Navigation:
   def call(self,command,request):
    calls.append((command,request))
    if command=='scene_snapshot':return {'id':'fixture','jpeg':base64.b64encode(b'\xff\xd8fixture').decode(),'pose':{'x':0,'y':0,'yaw':0},'obstacle_points':obstacle_points({'x':0,'y':0,'yaw':0})}
    if command=='preview':return {'preview':{'token':'fixture-token'},'path':[[0,0],[.5,-.5]]}
    if command=='search_path_check':return {'valid':True,'source':'fixture costmap'}
    raise AssertionError('Preview attempted a motion command: '+command)
  m=SearchManager(Navigation());result=m.preview_viewpoints({'preferred_side':'RIGHT'})
  self.assertFalse(result['motion_commanded']);self.assertEqual(len(result['viewpoints']),11);self.assertEqual(sum(v.get('phase')=='REVEAL' for v in result['viewpoints']),2)
  self.assertEqual({c for c,_ in calls},{'scene_snapshot','preview'})
  self.assertTrue(all(r=={'preview_token':'fixture-token'} for c,r in calls if c=='search_path_check'))
 def test_transient_start_costmap_is_rechecked_without_motion(self):
  from robot_control.search_gateway import validated_navigation_preview
  calls=[];checks=[{'valid':False,'reason':'occupied','sample':0},{'valid':False,'reason':'occupied','sample':0},{'valid':True}]
  class Navigation:
   def call(self,command,request):
    calls.append(command)
    if command=='preview':return {'preview':{'token':'fixture'},'path':[[0,0],[.5,0]]}
    if command=='search_path_check':return checks.pop(0)
    raise AssertionError('No motion permitted')
  with patch('robot_control.search_gateway.time.sleep'):
   self.assertTrue(validated_navigation_preview(Navigation(),{'x':.5,'y':0,'yaw':0})['clearance']['valid'])
  self.assertEqual(calls.count('preview'),3)
 def test_persistent_collision_is_not_bypassed(self):
  from robot_control.search_gateway import validated_navigation_preview
  calls=[]
  class Navigation:
   def call(self,command,request):
    calls.append(command)
    if command=='preview':return {'preview':{'token':'fixture'},'path':[[0,0],[.5,0]]}
    if command=='search_path_check':return {'valid':False,'reason':'occupied','sample':0}
    raise AssertionError('No motion permitted')
  with patch('robot_control.search_gateway.time.sleep'):
   with self.assertRaises(ValueError):validated_navigation_preview(Navigation(),{'x':.5,'y':0,'yaw':0})
  self.assertEqual(calls.count('preview'),4)
 def test_preview_ownership_blocks_start_and_overlapping_preview(self):
  from robot_control.test_search import SPEC
  from robot_control.search_geometry import flatten_tree,tree_description
  class Navigation:
   def state(self):return {}
  m=SearchManager(Navigation());prepared=m.prepare({'spec':SPEC,'source':'fixture','tree':flatten_tree(tree_description())});m.preview_busy=True
  with self.assertRaisesRegex(ValueError,'preview'):m.start({'mission_id':prepared['id'],'clearance_confirmed':True})
  with self.assertRaises(ValueError):m.preview_viewpoints({'preferred_side':'RIGHT'})
  self.assertTrue(m.preview_busy)
 def test_inline_images_forwarded_for_both_providers(self):
  image={'mime_type':'image/jpeg','data':base64.b64encode(b'\xff\xd8\xffmock').decode()}
  for provider,response in [('openai',{'output_text':'{}'}),('gemini',{'candidates':[{'content':{'parts':[{'text':'{}'}]}}]})]:
   handler=object.__new__(proxy.Handler);handler.path='/api/llm';data=json.dumps({'provider':provider,'api_key':'mock','model':'mock','domain':'ground_robot_vision','prompt':'inspect image','schema':{'type':'object','properties':{},'additionalProperties':False},'images':[image]}).encode();handler.headers={'Content-Length':str(len(data))};handler.rfile=io.BytesIO(data);replies=[];handler._json=lambda c,b:replies.append(c)
   with patch.object(proxy,'post_json',return_value=response) as upstream:handler.do_POST()
   self.assertEqual(replies,[200]);payload=upstream.call_args.args[1]
   if provider=='openai':self.assertEqual(payload['input'][0]['content'][1]['image_url'],'data:image/jpeg;base64,'+image['data'])
   else:self.assertEqual(payload['contents'][0]['parts'][1]['inline_data'],image)
 def test_external_urls_and_mislabeled_images_rejected(self):
  for image in [{'url':'https://example.com/private.jpg'},{'mime_type':'image/jpeg','data':base64.b64encode(b'not an image').decode()}]:
   with self.assertRaises(ValueError):proxy.validated_image_inputs([image])
 def test_room_context_allows_five_bounded_inline_images(self):
  image={'mime_type':'image/jpeg','data':base64.b64encode(b'\xff\xd8\xffmock').decode()}
  self.assertEqual(len(proxy.validated_image_inputs([image]*5)),5)
  with self.assertRaises(ValueError):proxy.validated_image_inputs([image]*6)
if __name__=='__main__':unittest.main()
