"""Opt-in dual-camera gateway. Captures images only; no robot motion interface."""
import base64,json,shlex,subprocess,sys,threading,time
from pathlib import Path
from urllib.parse import urlsplit
from .usb_cameras import list_usb_cameras
ROOT=Path(__file__).resolve().parent

class CameraSource:
    def __init__(self,config):
        self.config=config;self.lock=threading.RLock();self.stop_event=threading.Event();self.process=None;self.thread=None
        self.jpeg=None;self.received=0.;self.metadata={};self.error=None
    def start(self):
        with self.lock:
            if self.thread and self.thread.is_alive():return
            self.stop_event.clear();self.jpeg=None;self.received=0.;self.metadata={};self.error=None
            self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def command(self):
        c=self.config
        if c['kind']=='usb':return [sys.executable,'-u',str(ROOT/'camera_worker.py'),'--usb',c['device']]
        if c['kind']=='ros_image_ssh':
            source=(ROOT/'camera_worker.py').read_text()
            command='source '+shlex.quote(c['ros_setup'])+' && exec /usr/bin/python3 -u -c '+shlex.quote(source)+' --ros-topic '+shlex.quote(c['topic'])
            return ['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','-o','StrictHostKeyChecking=yes',c['ssh_host'],'bash -lc '+shlex.quote(command)]
        raise ValueError('Unsupported camera provider')
    def run(self):
        try:
            process=subprocess.Popen(self.command(),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL)
            with self.lock:self.process=process
            if self.stop_event.is_set():process.terminate()
            while not self.stop_event.is_set():
                line=process.stdout.readline(2_000_000)
                if not line:break
                try:
                    message=json.loads(line)
                    if message.get('error'):
                        with self.lock:self.error=message['error']
                        continue
                    data=base64.b64decode(message['jpeg'],validate=True)
                    if not data.startswith(b'\xff\xd8') or len(data)>1_500_000:raise ValueError('Invalid camera JPEG')
                    with self.lock:
                        self.jpeg=data;self.received=time.monotonic();self.error=None;self.metadata={k:v for k,v in message.items() if k!='jpeg'}
                except (ValueError,KeyError,TypeError):continue
            if not self.stop_event.is_set():
                with self.lock:self.error=self.error or 'Camera connection ended; reconnect to retry'
        except Exception as error:
            with self.lock:self.error=type(error).__name__+': '+str(error)[:160]
        finally:
            with self.lock:process=self.process
            if process:
                if process.stdin and not process.stdin.closed:process.stdin.close()
                try:process.wait(timeout=2)
                except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=2)
                process.stdout.close()
    def stop(self):
        self.stop_event.set()
        with self.lock:process=self.process
        if process:
            try:
                if process.stdin and not process.stdin.closed:process.stdin.close()
                process.wait(timeout=1)
            except (subprocess.TimeoutExpired,OSError):process.terminate()
        if self.thread:self.thread.join(timeout=3)
    def state(self,limit):
        with self.lock:
            age=time.monotonic()-self.received if self.received else None
            status='DISCONNECTED' if self.stop_event.is_set() or self.thread is None else 'ERROR' if self.error else 'CONNECTING' if age is None else 'STALE' if age>limit else 'LIVE'
            return {'label':self.config['label'],'provider':self.config['kind'],'status':status,'age_seconds':round(age,2) if age is not None else None,'age_basis':'gateway_received_frame','error':self.error,'metadata':dict(self.metadata),'input':self.config.get('topic') or self.config.get('device')}

class CameraManager:
    def __init__(self,config=None):
        self.config=config or json.loads((ROOT/'cameras.json').read_text());self.sources={name:CameraSource(c) for name,c in self.config['sources'].items()};self.lock=threading.Lock()
    def state(self):return {'robot':self.config['robot'],'mode':'read_only_cameras','motion_enabled':False,'freshness_seconds':self.config['freshness_seconds'],'cameras':{n:s.state(self.config['freshness_seconds']) for n,s in self.sources.items()}}
    def devices(self):
        selected=self.sources['workspace'].config.get('device')
        devices=list_usb_cameras(selected)
        return {'devices':devices,'selected':selected,'default':devices[0]['device'] if devices else None}
    def select_workspace(self,device):
        with self.lock:
            match=next((d for d in self.devices()['devices'] if d['device']==device),None)
            if not match:raise ValueError('Choose an attached USB capture camera from the list')
            old=self.sources['workspace']
            running=bool(old.thread and old.thread.is_alive() and not old.stop_event.is_set())
            old.stop()
            self.sources['workspace']=CameraSource({'kind':'usb','device':device,'label':'External workspace · '+match['label']})
            if running:self.sources['workspace'].start()
        return self.state()
    def start(self):
        selected=self.devices()
        if selected['default'] and not any(d['device']==selected['selected'] for d in selected['devices']):self.select_workspace(selected['default'])
        with self.lock:
            for source in self.sources.values():source.start()
        return self.state()
    def close(self):
        with self.lock:
            for source in self.sources.values():source.stop()
    def frame(self,name):
        if name not in self.sources:raise ValueError('Unknown camera')
        source=self.sources[name]
        with source.lock:
            if source.state(self.config['freshness_seconds'])['status']!='LIVE':return None
            return source.jpeg

def with_camera_routes(base,manager):
    class CameraHandler(base):
        def do_GET(self):
            path=urlsplit(self.path).path
            if path=='/api/robot/cameras/devices':self._json(200,manager.devices());return
            if path=='/api/robot/cameras/state':self._json(200,manager.state());return
            if path.startswith('/api/robot/cameras/frame/'):
                name=path.rsplit('/',1)[-1]
                try:data=manager.frame(name)
                except ValueError as error:self._json(404,{'error':str(error)});return
                if not data:self._json(503,{'error':'No fresh frame from this camera'});return
                self.send_response(200);self.send_header('Content-Type','image/jpeg');self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data);return
            super().do_GET()
        def do_POST(self):
            path=urlsplit(self.path).path
            if not path.startswith('/api/robot/cameras/'):
                super().do_POST();return
            origin=self.headers.get('Origin')
            if origin and origin!='http://'+self.headers.get('Host',''):self._json(403,{'error':'Use the app served by this gateway'});return
            if path not in {'/api/robot/cameras/start','/api/robot/cameras/stop','/api/robot/cameras/select'}:self._json(404,{'error':'Unknown camera endpoint'});return
            try:
                n=int(self.headers.get('Content-Length','0'))
                if not 0<n<=1024:raise ValueError('Small JSON request required')
                request=json.loads(self.rfile.read(n))
                if path.endswith('/select'):
                    if not isinstance(request,dict) or set(request)!={'device'} or not isinstance(request['device'],str):raise ValueError('Supply a USB camera device')
                    self._json(200,manager.select_workspace(request['device']));return
                if request!={}:raise ValueError('Empty request required')
                if path.endswith('/start'):result=manager.start()
                else:manager.close();result=manager.state()
                self._json(200,result)
            except (ValueError,TypeError) as error:self._json(400,{'error':str(error)})
    return CameraHandler
