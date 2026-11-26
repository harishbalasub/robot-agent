import json,sys,threading,time,unittest,urllib.request,urllib.error
from pathlib import Path
from http.server import ThreadingHTTPServer
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from prototype_server import Handler
from robot_control.camera_gateway import CameraManager,with_camera_routes

class CameraContracts(unittest.TestCase):
    def setUp(self):
        self.manager=CameraManager({'robot':'test','freshness_seconds':3,'sources':{'robot':{'label':'test camera','kind':'usb','device':'/not/opened'}}})
    def test_no_capture_before_explicit_start_and_stale_frame_rejected(self):
        source=self.manager.sources['robot'];self.assertIsNone(source.process);self.assertEqual(self.manager.state()['cameras']['robot']['status'],'DISCONNECTED');self.assertFalse(self.manager.state()['motion_enabled'])
        source.thread=threading.current_thread();source.jpeg=b'\xff\xd8test';source.received=time.monotonic()
        self.assertEqual(self.manager.frame('robot'),b'\xff\xd8test')
        source.received-=4;self.assertEqual(self.manager.state()['cameras']['robot']['status'],'STALE');self.assertIsNone(self.manager.frame('robot'))
        source.error='Camera disconnected';self.assertEqual(self.manager.state()['cameras']['robot']['status'],'ERROR');self.assertIsNone(self.manager.frame('robot'))
    def test_camera_worker_has_no_publishers_or_motion_interface(self):
        text=(Path(__file__).parent/'camera_worker.py').read_text()
        self.assertIn('create_subscription',text);self.assertNotIn('create_publisher',text);self.assertNotIn('cmd_vel',text)
    def test_routes_reject_unknown_camera_and_cross_origin_start(self):
        server=ThreadingHTTPServer(('127.0.0.1',0),with_camera_routes(Handler,self.manager));thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start();base='http://127.0.0.1:'+str(server.server_port)
        try:
            self.assertFalse(json.load(urllib.request.urlopen(base+'/api/robot/cameras/state'))['motion_enabled'])
            for path,body,headers,status in [('frame/robot',None,{},503),('frame/other',None,{},404),('start',b'{}',{'Origin':'https://elsewhere.example'},403),('start',b'{"command":"move"}',{},400)]:
                request=urllib.request.Request(base+'/api/robot/cameras/'+path,body,headers)
                with self.assertRaises(urllib.error.HTTPError) as error:urllib.request.urlopen(request)
                self.assertEqual(error.exception.code,status)
            self.assertIsNone(self.manager.sources['robot'].process)
        finally:server.shutdown();server.server_close();thread.join()
if __name__=='__main__':unittest.main()
