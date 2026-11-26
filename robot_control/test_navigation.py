import math,unittest
from robot_control.navigation_contract import goal,map_cell,require_free_goal,require_preview,path_is_free
from robot_control.navigation_gateway import validate,NavigationManager,with_navigation_routes
class NavigationContracts(unittest.TestCase):
 def test_strict_goals_and_commands(self):
  for value in [{'x':True,'y':0,'yaw':0},{'x':float('nan'),'y':0,'yaw':0},{'x':0,'y':0}]:
   with self.assertRaises(ValueError):goal(value)
  for command,body in [('connect',{'host':'other'}),('preview',{'goal':{'x':0,'y':0,'yaw':0},'execute':True}),('navigate',{'preview_token':'a'*32,'ready_confirmed':False})]:
   with self.assertRaises(ValueError):validate(command,body)
  self.assertIsNone(NavigationManager().process)
 def test_rotated_map_and_occupancy(self):
  m={'origin':[10,20,math.pi/2],'resolution':1,'width':2,'height':2};target={'x':9.5,'y':20.5}
  self.assertEqual(map_cell(target,m),(0,0));require_free_goal(target,m,[0,0,0,0])
  for data in [[-1,0,0,0],[100,0,0,0]]:
   with self.assertRaises(ValueError):require_free_goal(target,m,data)
  with self.assertRaises(ValueError):require_free_goal({'x':50,'y':50},m,[0]*4)
 def test_path_rechecks_intermediate_cells(self):
  m={'origin':[0,0,0],'resolution':1,'width':3,'height':1}
  self.assertTrue(path_is_free([[.1,.1],[2.1,.1]],m,[0,0,0]))
  self.assertFalse(path_is_free([[.1,.1],[2.1,.1]],m,[0,100,0]))
  self.assertFalse(path_is_free([[.1,.1],[2.1,.1]],m,[0,-1,0]))
 def test_preview_rejects_changed_map_expiry_and_robot_motion(self):
  p={'token':'token','map_id':'map','created':10,'start':{'x':0,'y':0}}
  require_preview(p,'token','map',{'x':0,'y':0},20)
  for token,mapid,pose,now in [('bad','map',{'x':0,'y':0},20),('token','other',{'x':0,'y':0},20),('token','map',{'x':.2,'y':0},20),('token','map',{'x':0,'y':0},41)]:
   with self.assertRaises(ValueError):require_preview(p,token,mapid,pose,now)
 def test_http_rejects_cross_origin_and_arbitrary_commands(self):
  import json,threading,urllib.request,urllib.error
  from http.server import ThreadingHTTPServer
  from prototype_server import Handler
  manager=NavigationManager();server=ThreadingHTTPServer(('127.0.0.1',0),with_navigation_routes(Handler,manager));thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
  try:
   base='http://127.0.0.1:'+str(server.server_port)+'/api/robot/navigation/'
   for command,body,headers,status in [('connect',{}, {'Origin':'https://other.example'},403),('shell',{}, {},404),('connect',{'host':'other'}, {},400),('navigate',{'preview_token':'x'*32,'ready_confirmed':False},{},400)]:
    request=urllib.request.Request(base+command,json.dumps(body).encode(),headers)
    with self.assertRaises(urllib.error.HTTPError) as error:urllib.request.urlopen(request)
    self.assertEqual(error.exception.code,status)
   self.assertIsNone(manager.process)
  finally:server.shutdown();server.server_close();thread.join()
if __name__=='__main__':unittest.main()
