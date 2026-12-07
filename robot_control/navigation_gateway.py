"""Explicit, same-origin map and navigation API for the onboard adapter."""
import base64,json,shlex,subprocess,threading,time,uuid
from pathlib import Path
from urllib.parse import urlsplit
from .navigation_contract import goal
ROOT=Path(__file__).resolve().parent
class NavigationManager:
    def __init__(self,config=None):
        self.config=config or json.loads((ROOT/'navigation.json').read_text());self.lock=threading.RLock();self.write_lock=threading.Lock();self.process=None;self.pending={};self.snapshot={'status':'NOT_CONNECTED'};self.png=None;self.updated=0;self.events=[]
    def connect(self):
        with self.lock:
            if self.process and self.process.poll() is None:return self.state()
            runtime_config=dict(self.config)
            if self.config.get('navigation_backend')=='NATIVE_TEB' and self.config.get('mapping_mode')!='LIVE_SLAM':
                map_file=ROOT/self.config['native_map_file']
                runtime_config['native_map_bundle']={'yaml':map_file.read_text(),'image':base64.b64encode(map_file.with_suffix('.pgm').read_bytes()).decode()}
            cfg=base64.b64encode(json.dumps(runtime_config).encode()).decode();contract=base64.b64encode((ROOT/'navigation_contract.py').read_bytes()).decode()
            modules=base64.b64encode(json.dumps({n:(ROOT/(n+'.py')).read_text() for n in ['rgbd_search_observer','search_geometry','native_stack','arm_scan','pickup_plan','manipulation']}).encode()).decode()
            bootstrap="import sys,json; payload=json.loads(sys.stdin.readline()); sys.argv=['navigation_worker','--config',payload['config'],'--contract',payload['contract'],'--modules',payload['modules']]; exec(compile(payload['worker'],'navigation_worker.py','exec'),{'__name__':'__main__'})"
            command='source '+shlex.quote(self.config['ros_setup'])+' && source '+shlex.quote(self.config['workspace_setup'])+' && exec python3 -u -c '+shlex.quote(bootstrap)
            self.snapshot={'status':'CONNECTING'};self.png=None;self.updated=0;self.events=[]
            process=subprocess.Popen(['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','-o','StrictHostKeyChecking=yes',self.config['ssh_host'],'bash -lc '+shlex.quote(command)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL)
            self.process=process;threading.Thread(target=self.read,args=(process,),daemon=True).start()
            payload={'config':cfg,'contract':contract,'modules':modules,'worker':(ROOT/'navigation_worker.py').read_text()}
            process.stdin.write((json.dumps(payload)+'\n').encode());process.stdin.flush()
        return self.state()
    def read(self,process):
        try:
            for line in process.stdout:
                try:m=json.loads(line)
                except ValueError:continue
                with self.lock:
                    if self.process is not process:break
                    if 'state' in m:self.snapshot=m['state'];self.updated=time.monotonic()
                    if 'event' in m:
                        self.events.append(m['event']);self.events=self.events[-500:]
                    if 'map' in m:self.png=base64.b64decode(m['map']['png'])
                    if m.get('error') and 'id' not in m:self.snapshot={'status':'ERROR','reason':m['error']}
                    pending=self.pending.get(m.get('id'))
                    if pending:pending[1].update(m);pending[0].set()
        finally:
            with self.lock:
                if self.process is process:self.snapshot.update(status='DISCONNECTED',active=False,preview=None,pose=None,reason=self.snapshot.get('reason') or 'Robot connection ended')
                for event,result in self.pending.values():result.setdefault('error','Robot connection ended');event.set()
    def state(self):
        with self.lock:
            result=dict(self.snapshot);result['events']=list(self.events[-100:]);age=time.monotonic()-self.updated if self.updated else None;result['connection_age_seconds']=age
            if age is not None and age>3:result.update(status='STALE',pose=None,preview=None)
            return result
    def call(self,command,request):
        identifier=uuid.uuid4().hex;event=threading.Event();result={}
        with self.lock:
            if not self.process or self.process.poll() is not None:raise ValueError('Connect the robot map first')
            self.pending[identifier]=(event,result);process=self.process
        try:
            with self.write_lock:process.stdin.write((json.dumps({'id':identifier,'command':command,**request})+'\n').encode());process.stdin.flush()
            if not event.wait(60 if command in ('manipulation','pickup_navigate') else 25 if command=='preview' else 10):raise ValueError('Robot request timed out; reconnect if the connection is unavailable')
            if result.get('error'):raise ValueError(result['error'])
            return result.get('result',{})
        finally:
            with self.lock:self.pending.pop(identifier,None)
    def close(self):
        process=self.process
        if process:
            with self.write_lock:
                if not process.stdin.closed:process.stdin.close()
            try:process.wait(timeout=12)
            except subprocess.TimeoutExpired:process.terminate()

def validate(command,request):
    expected={'pickup_navigate':{'token','preview_token','ready_confirmed'},'manipulation':{'action','token','confirmed'},'arm_scan_restore':set(),'connect':set(),'disconnect':set(),'start_mapping':set(),'footprint_profile':{'profile','arm_pose_confirmed'},'preview':{'goal'},'navigate':{'preview_token','ready_confirmed'},'cancel':set(),'heartbeat':set(),'initial_pose':{'goal'}}
    if command not in expected:raise KeyError('Unknown navigation endpoint')
    if command=='start_mapping' and isinstance(request,dict) and set(request)=={'depth_obstacles'}:
        if type(request['depth_obstacles']) is not bool:raise ValueError('3D obstacles must be enabled or disabled')
        return request
    if not isinstance(request,dict) or set(request)!=expected[command]:raise ValueError('Unexpected navigation parameters')
    if command=='pickup_navigate' and (not isinstance(request['token'],str) or not isinstance(request['preview_token'],str) or request['ready_confirmed'] is not True):raise ValueError('Confirm the current pickup route')
    if command=='manipulation':
        if request['action'] not in ('wave_raise','wave_return','preview','approach','approach_locked','approach_locked_review','preview_lower10','close_lift','confirm_held','place_preview','lower','release','confirm_placed','restore','return_init') or not isinstance(request['token'],str) or request['confirmed'] is not True:raise ValueError('Invalid or unconfirmed manipulation action')
    if 'goal' in request:request={'goal':goal(request['goal'])}
    if command=='footprint_profile' and (request['profile'] not in ('COMPACT_FOLDED','EXTENDED') or request['arm_pose_confirmed'] is not True):raise ValueError('Choose a supported footprint and confirm the physical arm pose')
    if command=='navigate' and (request['ready_confirmed'] is not True or not isinstance(request['preview_token'],str) or len(request['preview_token'])!=32):raise ValueError('A current preview and readiness confirmation are required')
    return request

def with_navigation_routes(base,manager):
    class NavigationHandler(base):
        def do_GET(self):
            path=urlsplit(self.path).path
            if path=='/api/robot/navigation/state':self._json(200,manager.state());return
            if path=='/api/robot/navigation/map.png':
                with manager.lock:data=manager.png
                if not data:self._json(503,{'error':'No map received'});return
                self.send_response(200);self.send_header('Content-Type','image/png');self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data);return
            super().do_GET()
        def do_POST(self):
            path=urlsplit(self.path).path
            if not path.startswith('/api/robot/navigation/'):super().do_POST();return
            if self.headers.get('Origin') and self.headers['Origin']!='http://'+self.headers.get('Host',''):self._json(403,{'error':'Use the app served by this gateway'});return
            try:
                n=int(self.headers.get('Content-Length','0'))
                if not 0<n<=2048:raise ValueError('Small JSON request required')
                command=path.rsplit('/',1)[-1];request=validate(command,json.loads(self.rfile.read(n)));
                if command=='connect':result=manager.connect()
                elif command=='disconnect':manager.close();result=manager.state()
                else:result=manager.call(command,request)
                self._json(200,result)
            except KeyError as error:self._json(404,{'error':str(error)})
            except (ValueError,TypeError) as error:self._json(400,{'error':str(error)})
            except Exception as error:self._json(503,{'error':str(error)})
    return NavigationHandler
