"""Bounded opt-in robot audio jobs, isolated from mapping and motion."""
import json,shlex,subprocess,threading,time,uuid
from pathlib import Path
from urllib.parse import urlsplit
ROOT=Path(__file__).resolve().parent

def speech_text(request,limit=500):
    if not isinstance(request,dict) or set(request)!={'text'} or not isinstance(request['text'],str):raise ValueError('Supply only a text string')
    text=' '.join(request['text'].split())
    if not 1<=len(text)<=limit or any(ord(c)<32 or 127<=ord(c)<160 for c in text):raise ValueError('Speech must contain 1–500 printable characters')
    return text
class SpeechManager:
    def __init__(self,config=None):
        self.config=config or json.loads((ROOT/'speech.json').read_text());self.lock=threading.RLock();self.process=None;self.job={'status':'IDLE'}
    def state(self):
        with self.lock:return dict(self.job)
    def start(self,request):
        text=speech_text(request,self.config['max_characters'])
        with self.lock:
            if self.process is not None or self.job['status'] in ('STARTING','PLAYING'):raise ValueError('Speech is already in progress; stop it before speaking again')
            identifier=uuid.uuid4().hex;self.job={'id':identifier,'status':'STARTING','characters':len(text),'device':self.config['audio_device']};threading.Thread(target=self.run,args=(identifier,text),daemon=True).start();return dict(self.job)
    def command(self):
        command='exec /usr/bin/python3 -u -c '+shlex.quote((ROOT/'speech_worker.py').read_text())
        return ['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','-o','StrictHostKeyChecking=yes',self.config['ssh_host'],'bash -lc '+shlex.quote(command)]
    def run(self,identifier,text):
        process=None
        try:
            with self.lock:
                if self.job.get('id')!=identifier or self.job['status']=='CANCELLED':return
                process=subprocess.Popen(self.command(),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE);self.process=process
                request={'text':text,'device':self.config['audio_device'],'voice':self.config['voice'],'rate':self.config['words_per_minute'],'timeout':self.config['timeout_seconds'],'sink':self.config.get('pulse_sink')}
                process.stdin.write((json.dumps(request)+'\n').encode());process.stdin.flush();self.job['status']='PLAYING'
            finished=threading.Event();output={}
            def read():output['data']=process.stdout.read();finished.set()
            thread=threading.Thread(target=read,daemon=True);thread.start()
            if not finished.wait(self.config['timeout_seconds']+15):raise RuntimeError('Robot speech connection timed out')
            process.wait(timeout=3)
            lines=output.get('data',b'').splitlines();result=json.loads(lines[-1]) if lines else {'status':'ERROR','error':'Robot audio connection ended without a playback result'}
            with self.lock:
                if self.job.get('id')==identifier and self.job['status']!='CANCELLED':self.job.update(result)
        except Exception as error:
            with self.lock:
                if self.job.get('id')==identifier and self.job['status']!='CANCELLED':self.job.update(status='ERROR',error=str(error)[:240])
        finally:
            if process:
                try:
                    if not process.stdin.closed:process.stdin.close()
                    process.wait(timeout=3)
                except (OSError,subprocess.TimeoutExpired):process.terminate()
                with self.lock:
                    if self.process is process:self.process=None
    def stop(self):
        with self.lock:
            if self.job['status'] in ('STARTING','PLAYING'):
                self.job['status']='CANCELLED'
                if self.process and not self.process.stdin.closed:self.process.stdin.close()
            return dict(self.job)
    def close(self):self.stop()

def with_speech_routes(base,manager):
    class SpeechHandler(base):
        def do_GET(self):
            if urlsplit(self.path).path=='/api/robot/speech/state':self._json(200,manager.state());return
            super().do_GET()
        def do_POST(self):
            path=urlsplit(self.path).path
            if not path.startswith('/api/robot/speech/'):super().do_POST();return
            if self.headers.get('Origin') and self.headers['Origin']!='http://'+self.headers.get('Host',''):self._json(403,{'error':'Use the app served by this gateway'});return
            if path not in ('/api/robot/speech/say','/api/robot/speech/stop'):self._json(404,{'error':'Unknown speech endpoint'});return
            try:
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<=4096:raise ValueError('Small JSON request required')
                request=json.loads(self.rfile.read(size))
                if path.endswith('/say'):result=manager.start(request)
                else:
                    if request!={}:raise ValueError('Stop takes an empty request')
                    result=manager.stop()
                self._json(200,result)
            except (TypeError,ValueError) as error:self._json(400,{'error':str(error)})
    return SpeechHandler
