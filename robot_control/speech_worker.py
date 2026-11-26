"""Onboard speech only. No ROS or motion interfaces; text arrives as JSON stdin."""
import json,os,subprocess,sys,threading,time

def main():
    request=json.loads(sys.stdin.readline());text=request['text']
    if not isinstance(text,str) or not 1<=len(text)<=500 or any(ord(c)<32 for c in text):raise ValueError('Speech requires 1–500 printable characters')
    ended=threading.Event()
    def watch():
        for _ in sys.stdin:pass
        ended.set()
    threading.Thread(target=watch,daemon=True).start()
    # Text is data on stdin, never shell syntax or command-line options.
    synthesis=subprocess.run(['/usr/bin/espeak-ng','--stdout','-v',request['voice'],'-s',str(request['rate']),'--stdin'],input=text.encode(),stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=10)
    if synthesis.returncode:raise RuntimeError('Speech synthesis failed: '+synthesis.stderr.decode(errors='replace')[:160])
    if ended.is_set():print(json.dumps({'status':'CANCELLED'}),flush=True);return
    audio_env=os.environ.copy()
    if request.get('sink'):audio_env['PULSE_SINK']=request['sink']
    player=subprocess.Popen(['/usr/bin/aplay','-q','-D',request['device']],stdin=subprocess.PIPE,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,env=audio_env)
    result={}
    def play():
        try:result['stderr']=player.communicate(synthesis.stdout)[1]
        except Exception as error:result['error']=str(error)
    thread=threading.Thread(target=play,daemon=True);thread.start();deadline=time.monotonic()+request['timeout']
    try:
        while thread.is_alive():
            if ended.wait(.05) or time.monotonic()>deadline:
                player.terminate();thread.join(2);print(json.dumps({'status':'CANCELLED' if ended.is_set() else 'ERROR','error':None if ended.is_set() else 'Audio playback timed out'}),flush=True);return
        if player.returncode or result.get('error'):raise RuntimeError('Audio playback failed: '+result.get('stderr',b'').decode(errors='replace')[:180])
        print(json.dumps({'status':'PLAYBACK_COMPLETED','device':request['device']}),flush=True)
    finally:
        if player.poll() is None:player.kill();player.wait()
if __name__=='__main__':
    try:main()
    except Exception as error:print(json.dumps({'status':'ERROR','error':str(error)[:240]}),flush=True);sys.exit(1)
