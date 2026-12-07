#!/usr/bin/env python3
"""Serve v3, legacy LLM/save APIs, and the asynchronous ROS/Gazebo gateway."""
import argparse
import json
import os
import signal
import sys
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

ROOT=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(ROOT))
from prototype_server import Handler, save_session
from drone_sim.mission import Executor
from drone_sim.startup import check_port
from robot_control.camera_gateway import CameraManager,with_camera_routes
from robot_control.navigation_gateway import NavigationManager,with_navigation_routes
from robot_control.speech_gateway import SpeechManager,with_speech_routes
from robot_control.search_gateway import SearchManager,with_search_routes


def make_handler(executor):
    class GatewayHandler(Handler):
        def do_GET(self):
            path=urlsplit(self.path).path
            if path=='/api/sim/state':
                self._json(200,executor.state());return
            if path.startswith('/api/sim/camera/'):
                camera=path.rsplit('/',1)[-1]
                with executor.transport.lock: data=executor.transport.images.get(camera)
                if not data:self._json(404,{'error':'No image received from this camera'});return
                self.send_response(200);self.send_header('Content-Type','image/png');self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data);return
            if path=='/':
                self.send_response(302);self.send_header('Location','/accountable_drone_agent_ros2_v3.html');self.end_headers();return
            super().do_GET()

        def do_POST(self):
            path=urlsplit(self.path).path
            if not path.startswith('/api/sim/'):
                super().do_POST();return
            # No permissive CORS; commands must originate from the served app.
            origin=self.headers.get('Origin')
            if origin and origin!=f'http://{self.headers.get("Host")}':
                self._json(403,{'error':'Use the app served by this gateway'});return
            try:
                n=int(self.headers.get('Content-Length','0'))
                limit=10_000_000 if path in {'/api/sim/save','/api/sim/reset','/api/sim/scenario'} else 500000
                if not 0<n<=limit:raise ValueError('Request body exceeds endpoint size limit')
                req=json.loads(self.rfile.read(n))
                if path=='/api/sim/run': result=executor.start(req)
                elif path in {'/api/sim/reset','/api/sim/scenario'}:
                    if path.endswith('/scenario') and (type(req.get('scenario')) is not int or req['scenario'] not in {1,2,3,4}):raise ValueError('Scenario must be 1, 2, 3 or 4')
                    state=executor.state()
                    if state['active']:raise ValueError('Stop the mission before resetting Gazebo')
                    saved=None
                    if state['session']:
                        previous=state['session'];artifact={k:previous[k] for k in ['session_id','started_at','events','versions','interrupts','human_decisions','outcome']}
                        ui_events=req.get('ui_events',[])
                        if not isinstance(ui_events,list) or any(not isinstance(e,dict) or not str(e.get('message_type','')).startswith('CHAT_') for e in ui_events):raise ValueError('Invalid chat audit events')
                        artifact['events']=[*previous['events'],*ui_events];artifact['state']={'facts':state['facts'],'sensors':state['sensors'],'backend':state['transport']}
                        saved=str(save_session('session_logs/ros2_resets',artifact).relative_to(ROOT))
                    result=executor.reset_world(scenario=req['scenario']) if path.endswith('/scenario') else executor.reset_world();result['saved_session']=saved
                elif path=='/api/sim/stop': result=executor.cancel()
                elif path=='/api/sim/decision': executor.human(req.get('action'));result={'status':'DECISION_RECEIVED'}
                elif path=='/api/sim/save':
                    state=executor.state();session=state['session']
                    if not session:raise ValueError('No simulation session to save')
                    # Existing safe save utility filters credentials and bounds output to project.
                    artifact={k:session[k] for k in ['session_id','started_at','events','versions','interrupts','human_decisions','outcome']}
                    ui_events=req.get('ui_events',[])
                    if not isinstance(ui_events,list) or any(not isinstance(e,dict) or not str(e.get('message_type','')).startswith('CHAT_') for e in ui_events):raise ValueError('Invalid chat audit events')
                    artifact['events']=[*session['events'],*ui_events]
                    artifact['state']={'facts':state['facts'],'sensors':state['sensors'],'metrics':session['metrics'],'backend':state['transport']}
                    folder=save_session(req.get('directory','session_logs/ros2'),artifact)
                    result={'path':str(folder.relative_to(ROOT))}
                else:self._json(404,{'error':'unknown simulation endpoint'});return
                self._json(200,result)
            except (ValueError,TypeError,KeyError) as e:self._json(400,{'error':str(e)})
            except Exception as e:self._json(503,{'error':str(e)})
    return GatewayHandler


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--transport',choices=['ros2','gazebo'],default='ros2');parser.add_argument('--port',type=int,default=os.environ.get('DRONE_PORT','8100'));parser.add_argument('--config');parser.add_argument('--host',default=os.environ.get('DRONE_BIND_HOST','127.0.0.1'))
    args=parser.parse_args()
    try:check_port(args.host,args.port)
    except ValueError as error:raise SystemExit(str(error))
    try:
        if args.transport=='ros2':
            from drone_sim.transport import RosTransport
            transport=RosTransport()
        else:
            from drone_sim.transport import GazeboTransport
            transport=GazeboTransport()
    except ImportError as e:
        raise SystemExit(f'Missing simulator dependency: {e}. Source ROS 2 Humble and install the dependencies in ros2_sim/README.md. No simulated success or automatic transport fallback is used.')
    config=json.loads(Path(args.config).read_text()) if args.config else None
    executor=Executor(transport,config)
    cameras=CameraManager();navigation=NavigationManager();speech=SpeechManager();search=SearchManager(navigation,speech)
    try:server=ThreadingHTTPServer((args.host,args.port),with_search_routes(with_speech_routes(with_navigation_routes(with_camera_routes(make_handler(executor),cameras),navigation),speech),search))
    except OSError as error:
        executor.close()
        raise SystemExit(f'Gateway could not bind {args.host}:{args.port}: {error}. Stop the older gateway or set DRONE_PORT to a free port.') from None
    print(f'App: http://{args.host}:{args.port}/accountable_drone_agent_ros2_v3.html (transport={transport.kind})',flush=True)
    def stop_gateway(signum,frame):raise KeyboardInterrupt
    # rclpy installs its own handlers; shutdown must also stop the HTTP loop.
    signal.signal(signal.SIGTERM,stop_gateway);signal.signal(signal.SIGINT,stop_gateway)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close();search.close();speech.close();navigation.close();cameras.close();executor.close()

if __name__=='__main__':main()
