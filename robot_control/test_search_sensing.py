"""Camera registration and evidence checks without ROS or robot motion."""
import copy,time,unittest
from types import SimpleNamespace as NS
import numpy as np
from robot_control.rgbd_search_observer import cloud_xyz,quaternion_matrix,RGBDSearchObserver

def message(points,stamp=10.,padding=0):
 a=np.asarray(points,dtype='<f4').reshape(2,-1,3);height,width=a.shape[:2]
 return NS(fields=[NS(name=k,datatype=7,offset=i*4) for i,k in enumerate('xyz')],is_bigendian=False,point_step=12,row_step=width*12+padding,height=height,width=width,data=b''.join(row.tobytes()+b'\0'*padding for row in a),header=NS(frame_id='optical',stamp=NS(sec=int(stamp),nanosec=int((stamp%1)*1e9))))
class SensingTests(unittest.TestCase):
 def observer(self):
  o=RGBDSearchObserver.__new__(RGBDSearchObserver);o.config={'map_frame':'map','base_frame':'base'};o.snapshots={};o.messages={};o.frame_transform_ready=lambda cloud:True
  image=np.zeros((100,100,3),np.uint8);image[40:61,40:61,2]=255
  o.bridge=NS(imgmsg_to_cv2=lambda m,encoding:image)
  # Optical z is forward; map x is forward and map z is up.
  o.transform=lambda p,target,source,stamp:p.copy() if target=='optical' else np.column_stack((p[:,2],-p[:,0],.1-p[:,1]))
  points=[[x,y,1.] for x in np.linspace(-.045,.045,20) for y in np.linspace(-.045,.045,20)]
  cloud=message(points);rgb=NS(header=copy.deepcopy(cloud.header));info=NS(header=copy.deepcopy(cloud.header),width=100,height=100,k=[100,0,50,0,100,50,0,0,1],d=[],distortion_model='plumb_bob')
  o.messages={k:(v,time.monotonic()) for k,v in [('rgb',rgb),('cloud',cloud),('info',info)]};return o
 def test_padded_cloud_and_endian(self):
  points=[[1,2,3],[4,5,6],[7,8,9],[10,11,12]];m=message(points,padding=8);np.testing.assert_allclose(cloud_xyz(m),points)
  m=message(points);m.data=np.asarray(points,dtype='>f4').tobytes();m.is_bigendian=True;np.testing.assert_allclose(cloud_xyz(m),points)
  m.fields[0].datatype=8
  with self.assertRaises(ValueError):cloud_xyz(m)
 def test_projection_and_independent_depth_confirmation(self):
  o=self.observer();pose={'x':0,'y':0,'yaw':0};scene=o.snapshot(pose,'map1');self.assertGreater(len(scene['obstacle_points']),4)
  for key in ('rgb','cloud'):o.messages[key][0].header.stamp.nanosec=300000000
  evidence=o.ground(scene['id'],[.4,.4,.6,.6],pose,None,None)
  self.assertTrue(evidence['verified']);np.testing.assert_allclose(evidence['point'],[1,0,.1],atol=.01)
  self.assertGreater(evidence['image_stamp'],evidence['first_image_stamp'])
 def test_missing_stale_unsynchronized_and_invalid_calibration_fail(self):
  pose={'x':0,'y':0,'yaw':0}
  for change in [lambda o:o.messages.pop('cloud'),lambda o:o.messages.__setitem__('rgb',(o.messages['rgb'][0],time.monotonic()-2)),lambda o:setattr(o.messages['cloud'][0].header.stamp,'sec',12),lambda o:setattr(o.messages['info'][0].header,'frame_id','wrong'),lambda o:setattr(o.messages['info'][0],'width',200)]:
   o=self.observer();change(o)
   with self.assertRaises(ValueError):o.snapshot(pose,'map1')
 def test_grounding_rejects_moved_robot_wrong_color_and_same_frame(self):
  pose={'x':0,'y':0,'yaw':0}
  for change in ['move','color','same_frame']:
   o=self.observer();scene=o.snapshot(pose,'map1');current=dict(pose)
   if change=='move':current['x']=.2
   if change=='color':o.snapshots[scene['id']]['image'][:]=0
   with self.assertRaises(ValueError):o.ground(scene['id'],[.4,.4,.6,.6],current,None,None)
 def test_buffer_pairs_delayed_cloud_with_earlier_rgb(self):
  from collections import deque
  o=self.observer();old_rgb=copy.deepcopy(o.messages['rgb'][0]);latest_rgb=copy.deepcopy(old_rgb);latest_rgb.header.stamp.sec=11
  o.messages['rgb']=(latest_rgb,time.monotonic());o.history={'rgb':deque([(old_rgb,time.monotonic()-.4),(latest_rgb,time.monotonic())]),'cloud':deque([o.messages['cloud']])}
  self.assertTrue(o.health()['ready']);rgb,cloud,delta=o.synchronized_pair();self.assertEqual(rgb.header.stamp.sec,10);self.assertEqual(delta,0)
  o.history['rgb']=deque([(old_rgb,time.monotonic()-2)])
  self.assertFalse(o.health()['ready'])
 def test_delayed_map_transform_uses_recent_matching_buffered_frame(self):
  from collections import deque
  o=self.observer();old_rgb=o.messages['rgb'][0];old_cloud=o.messages['cloud'][0]
  new_rgb=copy.deepcopy(old_rgb);new_cloud=copy.deepcopy(old_cloud)
  new_rgb.header.stamp.nanosec=300000000;new_cloud.header.stamp.nanosec=300000000
  o.history={'rgb':deque([(old_rgb,time.monotonic()-.3),(new_rgb,time.monotonic())]),'cloud':deque([(old_cloud,time.monotonic()-.3),(new_cloud,time.monotonic())])}
  o.frame_transform_ready=lambda cloud:cloud.header.stamp.nanosec==0
  rgb,cloud,delta=o.synchronized_pair(require_transform=True)
  self.assertIs(cloud,old_cloud);self.assertIs(rgb,old_rgb);self.assertTrue(o.health()['ready'])
  o.frame_transform_ready=lambda cloud:False
  self.assertFalse(o.health()['ready'])
 def test_motion_freshness_is_separate_from_stationary_frame_pairing(self):
  o=self.observer();o.messages['rgb'][0].header.stamp.sec=12
  health=o.health();self.assertFalse(health['ready']);self.assertTrue(health['motion_ready'])
  o.messages['cloud']=(o.messages['cloud'][0],time.monotonic()-1.6)
  self.assertFalse(o.health()['motion_ready'])
 def test_compact_obstacle_cloud_keeps_every_occupied_voxel(self):
  from robot_control.rgbd_search_observer import obstacle_cloud_xyz
  points=[[.1,.1,1],[.101,.101,1],[.2,.1,1],[float('nan'),0,1]]
  cloud=message(points,padding=8);result=obstacle_cloud_xyz(cloud)
  self.assertEqual(result.dtype,np.dtype('<f4'));self.assertEqual(len(result),2)
  self.assertEqual(set(map(tuple,np.floor(result/.025).astype(int))),set(map(tuple,np.floor(np.asarray(points[:3])/.025).astype(int))))
 def test_large_obstacle_cloud_does_not_apply_grounding_stride(self):
  from robot_control.rgbd_search_observer import obstacle_cloud_xyz
  points=np.tile([.1,.1,1.],(100002,1));points[-1]=[.4,.4,1.]
  result=obstacle_cloud_xyz(message(points))
  self.assertEqual(len(result),2);self.assertTrue(np.any(np.all(np.isclose(result,[.4,.4,1.]),axis=1)))
 def test_transform_rotation(self):
  np.testing.assert_allclose(quaternion_matrix(NS(x=0,y=0,z=0,w=1)),np.eye(3))
  with self.assertRaises(ValueError):quaternion_matrix(NS(x=0,y=0,z=0,w=0))
if __name__=='__main__':unittest.main()
