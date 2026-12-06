"""RGB/point-cloud projection with timestamped TF. No motion or ROS publishers."""
import base64,math,time,uuid
from collections import deque
import numpy as np
import cv2

def quaternion_matrix(q):
    x,y,z,w=q.x,q.y,q.z,q.w;n=x*x+y*y+z*z+w*w
    if n<.5:raise ValueError('Invalid camera transform quaternion')
    s=2/n
    return np.array([[1-s*(y*y+z*z),s*(x*y-z*w),s*(x*z+y*w)],[s*(x*y+z*w),1-s*(x*x+z*z),s*(y*z-x*w)],[s*(x*z-y*w),s*(y*z+x*w),1-s*(x*x+y*y)]])
def cloud_xyz(message):
    fields={f.name:f for f in message.fields}
    if any(k not in fields or fields[k].datatype!=7 for k in ('x','y','z')):raise ValueError('Point cloud requires float32 x/y/z fields')
    order='>' if message.is_bigendian else '<';dtype=np.dtype({'names':['x','y','z'],'formats':[order+'f4']*3,'offsets':[fields[k].offset for k in ('x','y','z')],'itemsize':message.point_step})
    a=np.ndarray((message.height,message.width),dtype=dtype,buffer=message.data,strides=(message.row_step,message.point_step))
    stride=max(1,math.ceil(message.width*message.height/100000));flat=a.reshape(-1)[::stride]
    points=np.column_stack([flat[k] for k in ('x','y','z')]).astype(float)
    return points[np.isfinite(points).all(axis=1)]
def obstacle_cloud_xyz(message,voxel=.025):
    """Keep every occupied 2.5 cm voxel, removing unused RGB/padding fields."""
    points=cloud_xyz(message)
    # cloud_xyz's generic grounding cap must not drop obstacle cells here.
    if message.width*message.height>100000:
        fields={f.name:f for f in message.fields};order='>' if message.is_bigendian else '<'
        dtype=np.dtype({'names':['x','y','z'],'formats':[order+'f4']*3,'offsets':[fields[k].offset for k in ('x','y','z')],'itemsize':message.point_step})
        a=np.ndarray((message.height,message.width),dtype=dtype,buffer=message.data,strides=(message.row_step,message.point_step))
        points=np.column_stack([a[k].reshape(-1) for k in ('x','y','z')]);points=points[np.isfinite(points).all(axis=1)]
    points=points[np.linalg.norm(points,axis=1)<=4.5]
    if not len(points):return np.empty((0,3),dtype='<f4')
    cells=np.floor(points/voxel).astype(np.int64);cells-=cells.min(axis=0)
    keys=np.ravel_multi_index(cells.T,tuple(cells.max(axis=0)+1))
    _,indices=np.unique(keys,return_index=True)
    return np.asarray(points[indices],dtype='<f4')

class RGBDSearchObserver:
    def __init__(self,node,tf,config):
        from sensor_msgs.msg import Image,CameraInfo,PointCloud2,PointField
        from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
        from cv_bridge import CvBridge
        self.node=node;self.tf=tf;self.config=config;self.bridge=CvBridge();self.messages={};self.snapshots={};self.history={k:deque(maxlen=90 if k=='rgb' else 8) for k in ('rgb','cloud')}
        self.obstacle_publisher=node.create_publisher(PointCloud2,config['obstacle_cloud_topic'],qos_profile_sensor_data) if config.get('obstacle_cloud_topic') else None
        self.cloud_type=PointCloud2;self.field_type=PointField
        for key,topic,typ in [('rgb',config['rgb_topic'],Image),('info',config['rgb_info_topic'],CameraInfo),('cloud',config['depth_cloud_topic'],PointCloud2)]:
            node.create_subscription(typ,topic,lambda message,k=key:self.receive(k,message),QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE) if key=='cloud' else qos_profile_sensor_data)
    def transform(self,points,target,source,stamp):
        import rclpy
        from rclpy.duration import Duration
        t=self.tf.lookup_transform(target,source,rclpy.time.Time.from_msg(stamp),timeout=Duration(seconds=.05)).transform
        return points@quaternion_matrix(t.rotation).T+np.array([t.translation.x,t.translation.y,t.translation.z])
    def receive(self,key,message):
        entry=(message,time.monotonic());self.messages[key]=entry
        if key in self.history:self.history[key].append(entry)
        if key=='cloud' and getattr(self,'obstacle_publisher',None):
            points=obstacle_cloud_xyz(message);out=self.cloud_type();out.header=message.header;out.height=1;out.width=len(points)
            out.fields=[self.field_type(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(('x','y','z'))]
            out.is_bigendian=False;out.point_step=12;out.row_step=12*len(points);out.is_dense=True;out.data=points.tobytes()
            self.obstacle_publisher.publish(out)
    def frame_transform_ready(self,cloud):
        import rclpy
        from rclpy.duration import Duration
        return self.tf.can_transform(self.config['map_frame'],cloud.header.frame_id,rclpy.time.Time.from_msg(cloud.header.stamp),timeout=Duration(seconds=0.))
    def synchronized_pair(self,require_transform=False):
        now=time.monotonic();history=getattr(self,'history',{})
        rgbs=list(history.get('rgb',[])) or ([self.messages['rgb']] if 'rgb' in self.messages else [])
        clouds=list(history.get('cloud',[])) or ([self.messages['cloud']] if 'cloud' in self.messages else [])
        stamp=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        for cloud,received in reversed(clouds):
            if now-received>=1:continue
            if require_transform and not self.frame_transform_ready(cloud):continue
            matches=[(abs(stamp(rgb)-stamp(cloud)),rgb) for rgb,arrival in rgbs if now-arrival<1]
            if matches:
                delta,rgb=min(matches,key=lambda p:p[0])
                if delta<=.12:return rgb,cloud,delta
        raise ValueError('No fresh synchronized RGB/depth pair; waiting for camera frames with matching timestamps')
    def health(self):
        now=time.monotonic();ages={k:round(now-v[1],3) for k,v in self.messages.items()}
        try:self.synchronized_pair(require_transform=True);paired=True
        except ValueError:paired=False
        return {'ready':paired and 'info' in ages,'motion_ready':all(k in ages and ages[k]<1.5 for k in ('rgb','cloud')) and 'info' in ages,'ages_seconds':ages,'synchronized_pair':paired,'mode':'RGB_POINTCLOUD_TF_PROJECTION'}
    def rgb_snapshot(self,pose,map_id):
        entry=self.messages.get('rgb')
        if not entry or time.monotonic()-entry[1]>1.5:raise ValueError('No fresh RGB image available')
        rgb=entry[0];stamp=rgb.header.stamp.sec+rgb.header.stamp.nanosec*1e-9
        image=self.bridge.imgmsg_to_cv2(rgb,'bgr8');h,w=image.shape[:2]
        ok,jpeg=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,82])
        if not ok:raise ValueError('Could not encode robot camera observation')
        return {'id':uuid.uuid4().hex,'jpeg':base64.b64encode(jpeg).decode(),'pose':dict(pose),
                'map_id':map_id,'image_stamp':stamp,'width':w,'height':h,'depth_available':False,
                'projection':'RGB_ONLY_UNLOCALIZED'}
    def snapshot(self,pose,map_id):
        if not self.health()['ready']:raise ValueError('No fresh synchronized RGB-D pair; check camera topics and timestamps')
        rgb,cloud,delta=self.synchronized_pair(require_transform=True);info=self.messages['info'][0]
        stamp=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if info.header.frame_id!=rgb.header.frame_id:raise ValueError('RGB camera calibration frame does not match image frame')
        image=self.bridge.imgmsg_to_cv2(rgb,'bgr8');h,w=image.shape[:2]
        if [info.width,info.height]!=[w,h]:raise ValueError('RGB calibration dimensions do not match image')
        k=np.array(info.k).reshape(3,3)
        if k[0,0]<=0 or k[1,1]<=0:raise ValueError('RGB camera intrinsics are invalid')
        if info.distortion_model not in ('','plumb_bob','rational_polynomial'):raise ValueError('Unsupported camera distortion model')
        points=cloud_xyz(cloud);points=points[np.linalg.norm(points,axis=1)<4]
        in_rgb=self.transform(points,rgb.header.frame_id,cloud.header.frame_id,cloud.header.stamp)
        in_map=self.transform(points,self.config['map_frame'],cloud.header.frame_id,cloud.header.stamp)
        in_base=self.transform(points,self.config['base_frame'],cloud.header.frame_id,cloud.header.stamp)
        valid=in_rgb[:,2]>.1;in_rgb=in_rgb[valid];in_map=in_map[valid];in_base=in_base[valid]
        uv,_=cv2.projectPoints(in_rgb,np.zeros(3),np.zeros(3),k,np.asarray(info.d) if len(info.d) else None);uv=uv.reshape(-1,2)
        valid=(uv[:,0]>=0)&(uv[:,0]<w)&(uv[:,1]>=0)&(uv[:,1]<h)
        uv=uv[valid];in_map=in_map[valid];in_base=in_base[valid];in_rgb=in_rgb[valid]
        if len(uv)<100:raise ValueError('Depth-to-RGB projection has too few valid points; check camera TF/calibration')
        obstacle=(in_base[:,2]>.05)&(in_base[:,2]<1.2)
        # Quantize only for the public obstacle geometry; full projection stays onboard.
        points_public=np.unique(np.round(in_map[obstacle,:2]/.025).astype(int),axis=0)*.025
        identifier=uuid.uuid4().hex;ok,jpeg=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,82])
        if not ok:raise ValueError('Could not encode robot camera observation')
        now=time.monotonic();self.snapshots={identifier:{'time':now,'image':image,'uv':uv,'map':in_map,'base':in_base,'depth':in_rgb[:,2],'camera':in_rgb,'pose':dict(pose),'stamp':stamp(rgb),'map_id':map_id}}
        return {'id':identifier,'jpeg':base64.b64encode(jpeg).decode(),'pose':pose,'map_id':map_id,'image_stamp':stamp(rgb),'rgb_depth_delta_seconds':delta,'width':w,'height':h,'obstacle_points':points_public.tolist(),'projection':'CALIBRATED_INTRINSICS_AND_TIMESTAMPED_TF'}
    def inventory(self,identifier,objects,pose):
        frozen=self.snapshots.get(identifier)
        if not frozen or time.monotonic()-frozen['time']>25:raise ValueError('Inventory observation expired')
        if math.hypot(pose['x']-frozen['pose']['x'],pose['y']-frozen['pose']['y'])>.05 or abs(math.atan2(math.sin(pose['yaw']-frozen['pose']['yaw']),math.cos(pose['yaw']-frozen['pose']['yaw'])))>.1:raise ValueError('Map pose shifted during capture; retry inventory')
        records=[];h,w=frozen['image'].shape[:2];uv=frozen['uv']
        for o in objects:
            r={**o,'observation_id':identifier,'image_stamp':frozen['stamp'],'frame':'map','localized':False}
            x0,y0,x1,y1=o['bbox'];dx=(x1-x0)*.2;dy=(y1-y0)*.2
            mask=(uv[:,0]>=(x0+dx)*w)&(uv[:,0]<=(x1-dx)*w)&(uv[:,1]>=(y0+dy)*h)&(uv[:,1]<=(y1-dy)*h)
            points=frozen['map'][mask];depth=frozen['depth'][mask]
            if o['confidence']<.8:r['reason']='Low visual confidence'
            elif len(points)<20:r['reason']='Insufficient depth in object interior'
            elif np.percentile(depth,90)-np.percentile(depth,10)>.25:r['reason']='Ambiguous object/background depth'
            else:
                near=points[np.abs(depth-np.median(depth))<.08]
                if len(near)>=20:r.update(localized=True,point=np.median(near,axis=0).tolist(),method='VLM_BOX_INTERIOR_RGBD_SURFACE_ESTIMATE',measured_points=len(near))
                else:r['reason']='Inconsistent object depth'
            records.append(r)
        return records
    def ground(self,identifier,bbox,pose,obstacle,anchor):
        frozen=self.snapshots.get(identifier)
        if not frozen or time.monotonic()-frozen['time']>25:raise ValueError('Visual observation expired; capture a new observation')
        if math.hypot(pose['x']-frozen['pose']['x'],pose['y']-frozen['pose']['y'])>.05 or abs(math.atan2(math.sin(pose['yaw']-frozen['pose']['yaw']),math.cos(pose['yaw']-frozen['pose']['yaw'])))>.1:raise ValueError('Robot moved during visual verification; observe again')
        if not isinstance(bbox,list) or len(bbox)!=4 or any(type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=1 for v in bbox):raise ValueError('Vision model must return normalized [xmin,ymin,xmax,ymax]')
        x0,y0,x1,y1=bbox
        if x0>=x1 or y0>=y1:raise ValueError('Empty visual bounding box')
        image=frozen['image'];h,w=image.shape[:2];uv=frozen['uv'];pixels=np.floor(uv).astype(int)
        hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV);red=(hsv[:,:,0]<=12)|(hsv[:,:,0]>=168);red&=(hsv[:,:,1]>=100)&(hsv[:,:,2]>=55)
        mask=(uv[:,0]>=x0*w)&(uv[:,0]<=x1*w)&(uv[:,1]>=y0*h)&(uv[:,1]<=y1*h)&red[pixels[:,1],pixels[:,0]]
        selected=frozen['map'][mask];depth=frozen['depth'][mask]
        if len(selected)<15:raise ValueError('Cube detection lacks enough red pixels with measured depth')
        median=np.median(depth);keep=np.abs(depth-median)<.08;selected=selected[keep]
        if len(selected)<15:raise ValueError('Cube depth is inconsistent')
        spread=np.percentile(selected,95,axis=0)-np.percentile(selected,5,axis=0)
        if max(spread)>.20 or max(spread)<.015:raise ValueError('Detected red object size is inconsistent with a small cube')
        point=np.median(selected,axis=0)
        # A second independent synchronized capture confirms the same measured red object now.
        current=self.snapshot(pose,frozen['map_id']);fresh=self.snapshots[current['id']]
        if current['image_stamp']<=frozen['stamp']+.1:raise ValueError('A newer independent camera observation is required')
        fresh_pixels=np.floor(fresh['uv']).astype(int);fresh_hsv=cv2.cvtColor(fresh['image'],cv2.COLOR_BGR2HSV)
        fresh_red=((fresh_hsv[:,:,0]<=12)|(fresh_hsv[:,:,0]>=168))&(fresh_hsv[:,:,1]>=100)&(fresh_hsv[:,:,2]>=55)
        candidates=fresh['map'][fresh_red[fresh_pixels[:,1],fresh_pixels[:,0]]]
        near=candidates[np.linalg.norm(candidates-point,axis=1)<.08]
        if len(near)<15:raise ValueError('Target was not confirmed in a fresh independent RGB-D observation')
        return {'verified':True,'point':np.median(near,axis=0).tolist(),'method':'VLM_SEMANTICS_PLUS_RED_RGBD_TWO_FRAMES','image_stamp':current['image_stamp'],'first_image_stamp':frozen['stamp'],'measured_points':len(near),'size_m':spread.tolist(),'observation_id':current['id'],'jpeg':current['jpeg']}
