import math,unittest
from robot_control.navigation_contract import polygon_route_check,footprint_path_free,costmap_obstacles,nav2_route_check
class Footprint(unittest.TestCase):
 def setUp(self):
  self.map={'resolution':.05,'origin':[-2,-2,0],'width':100,'height':100};self.data=[0]*10000;self.body=[[-.25,-.25],[.45,-.25],[.45,.25],[-.25,.25]]
 def put(self,x,y,value):
  self.data[math.floor((y+2)/.05)*100+math.floor((x+2)/.05)]=value
 def poses(self,yaw=0):return [{'x':0,'y':0,'yaw':yaw},{'x':.5,'y':0,'yaw':yaw}]
 def test_costmap_inflation_is_not_a_second_physical_obstacle(self):
  self.assertEqual(costmap_obstacles([-1,0,50,99,100]),[-1,0,0,0,100])
 def test_rectangle_passes_where_circumscribed_circle_rejects(self):
  self.put(.1,.45,100);poses=self.poses()
  self.assertFalse(footprint_path_free([[0,0],[.5,0]],self.map,self.data,.565))
  self.assertTrue(polygon_route_check(poses,self.map,self.data,self.body)['valid'])
 def test_arm_collision_rejected(self):
  self.put(.8,0,100);self.assertEqual(polygon_route_check(self.poses(),self.map,self.data,self.body)['reason'],'occupied')
 def test_rotation_sweep_checked(self):
  self.put(.35,.3,100);poses=[{'x':0,'y':0,'yaw':0},{'x':0,'y':0,'yaw':math.pi/2}]
  self.assertEqual(polygon_route_check(poses,self.map,self.data,self.body)['reason'],'occupied')
 def test_unknown_initial_body_allowed_but_new_unknown_rejected(self):
  self.put(-.15,0,-1);self.assertTrue(polygon_route_check(self.poses(),self.map,self.data,self.body)['valid'])
  self.put(.75,0,-1);self.assertEqual(polygon_route_check(self.poses(),self.map,self.data,self.body)['reason'],'unknown')
 def test_normal_navigation_policy_keeps_centerline_known_and_reports_unknown_margin(self):
  self.put(.6,.2,-1)
  self.assertFalse(polygon_route_check(self.poses(),self.map,self.data,self.body)['valid'])
  result=polygon_route_check(self.poses(),self.map,self.data,self.body,allow_unknown_margin=True)
  self.assertTrue(result['valid']);self.assertGreater(result['unknown_margin_cells'],0)
  self.put(.3,0,-1)
  # Initial body can contain unknown space; unknown ahead on the centerline cannot.
  poses=self.poses()+[{'x':1.,'y':0,'yaw':0}];self.put(.7,0,-1)
  self.assertFalse(polygon_route_check(poses,self.map,self.data,self.body,allow_unknown_margin=True)['valid'])
 def test_margin_policy_never_ignores_observed_obstacles(self):
  self.put(.6,.2,100);self.assertFalse(polygon_route_check(self.poses(),self.map,self.data,self.body,allow_unknown_margin=True)['valid'])
 def test_global_waypoint_yaw_is_not_a_mandatory_controller_turn(self):
  poses=[{'x':0,'y':0,'yaw':0},{'x':.5,'y':0,'yaw':math.pi/2},{'x':1,'y':0,'yaw':0}];self.put(.5,.42,100)
  self.assertFalse(polygon_route_check(poses,self.map,self.data,self.body,allow_unknown_margin=True)['valid'])
  checked=nav2_route_check(poses,self.map,self.data,self.body)
  self.assertTrue(checked['valid']);self.assertEqual(checked['trajectory_checker'],'DWB ObstacleFootprint')
  self.assertFalse(nav2_route_check([poses[1],{**poses[1],'yaw':0}],self.map,self.data,self.body,rotation_only=True)['valid'])
 def test_nav2_route_policy_still_blocks_unknown_centres_and_goal_collisions(self):
  poses=[{'x':0,'y':0,'yaw':0},{'x':1,'y':0,'yaw':0}];self.put(.7,0,-1)
  self.assertFalse(nav2_route_check(poses,self.map,self.data,self.body)['valid'])
  self.data=[0]*10000;self.put(1,.1,100)
  self.assertFalse(nav2_route_check(poses,self.map,self.data,self.body)['valid'])
 def test_destination_turn_is_checked_even_when_endpoint_poses_are_clear(self):
  poses=[{'x':0,'y':0,'yaw':0},{'x':1,'y':0,'yaw':math.pi/2}];self.put(1.4,.3,100)
  self.assertTrue(polygon_route_check([poses[-1]],self.map,self.data,self.body,allow_unknown_margin=True)['valid'])
  self.assertFalse(nav2_route_check(poses,self.map,self.data,self.body,motion_profile='FORWARD_ONLY')['valid'])
 def test_midroute_body_collision_is_not_accepted_from_free_centres(self):
  poses=[{'x':0,'y':0,'yaw':0},{'x':1,'y':0,'yaw':0}];self.put(.5,.2,100)
  self.assertFalse(nav2_route_check(poses,self.map,self.data,self.body,motion_profile='FORWARD_ONLY')['valid'])
 def test_occupied_initial_body_never_exempt(self):
  self.put(-.15,0,100);self.assertFalse(polygon_route_check(self.poses(),self.map,self.data,self.body)['valid'])
if __name__=='__main__':unittest.main()
