"""Read-only camera subscriber/capture worker. JSON lines, no ROS publishers."""
import argparse,base64,json,select,sys,time

def emit(**data):
    print(json.dumps(data),flush=True)

def disconnected():
    return bool(select.select([sys.stdin],[],[],0)[0]) and sys.stdin.buffer.read(1)==b''

def frame(cv2,image,**metadata):
    h,w=image.shape[:2]
    if w>640:image=cv2.resize(image,(640,round(h*640/w)))
    ok,jpeg=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,75])
    if ok:emit(jpeg=base64.b64encode(jpeg).decode(),width=image.shape[1],height=image.shape[0],**metadata)

def main():
    p=argparse.ArgumentParser();p.add_argument('--usb');p.add_argument('--ros-topic');args=p.parse_args()
    import cv2
    if args.usb:
        cap=cv2.VideoCapture(args.usb,cv2.CAP_V4L2)
        try:
            if not cap.isOpened():raise RuntimeError('USB camera could not be opened')
            cap.set(cv2.CAP_PROP_FRAME_WIDTH,640);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,480);cap.set(cv2.CAP_PROP_FPS,10);cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
            while not disconnected():
                ok,image=cap.read()
                if not ok:raise RuntimeError('USB camera stopped returning frames')
                frame(cv2,image,source='usb_capture');time.sleep(.18)
        finally:cap.release()
    elif args.ros_topic:
        import rclpy
        from sensor_msgs.msg import Image
        from rclpy.qos import qos_profile_sensor_data
        from cv_bridge import CvBridge
        rclpy.init();node=rclpy.create_node('agent_ui_camera_observer');bridge=CvBridge();last=[0.,None]
        def receive(message):
            now=time.monotonic();stamp=message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
            if now-last[0]<.2 or stamp==last[1]:return
            try:
                image=bridge.imgmsg_to_cv2(message,'bgr8');last[:]=[now,stamp]
                frame(cv2,image,source='ros_image',stamp_ns=stamp,frame_id=message.header.frame_id)
            except Exception as error:emit(error=type(error).__name__+': '+str(error)[:160])
        node.create_subscription(Image,args.ros_topic,receive,qos_profile_sensor_data)
        try:
            while rclpy.ok() and not disconnected():rclpy.spin_once(node,timeout_sec=.2)
        finally:
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
    else:raise ValueError('Specify one camera source')

if __name__=='__main__':
    try:main()
    except (KeyboardInterrupt,BrokenPipeError):pass
    except Exception as error:emit(error=type(error).__name__+': '+str(error)[:160]);sys.exit(1)
