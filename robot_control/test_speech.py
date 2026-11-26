import json,threading,unittest,urllib.request,urllib.error
from http.server import ThreadingHTTPServer
from prototype_server import Handler
from robot_control.speech_gateway import speech_text,with_speech_routes,SpeechManager
class SpeechTests(unittest.TestCase):
 def test_bounded_text_not_shell_syntax(self):
  self.assertEqual(speech_text({'text':'Hello\n robot!'}),'Hello robot!')
  self.assertEqual(speech_text({'text':'$(touch /tmp/nope); `whoami`'}),'$(touch /tmp/nope); `whoami`')
  for req in [{}, {'text':''},{'text':'a'*501},{'text':4},{'text':'hi','device':'other'},{'text':'hi\x00'}]:
   with self.assertRaises(ValueError):speech_text(req)
  m=SpeechManager();self.assertIsNone(m.process);self.assertEqual(m.state()['status'],'IDLE')
 def test_routes_guard_origin_and_parameters(self):
  class Fake:
   def state(self):return {'status':'IDLE'}
   def start(self,req):return {'status':'STARTING','text':speech_text(req)}
   def stop(self):return {'status':'CANCELLED'}
  server=ThreadingHTTPServer(('127.0.0.1',0),with_speech_routes(Handler,Fake()));thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start();base='http://127.0.0.1:'+str(server.server_port)+'/api/robot/speech/'
  try:
   for path,body,headers,status in [('say',{'text':'hello'},{'Origin':'https://other.example'},403),('say',{'text':'hello','host':'other'}, {},400),('stop',{'text':'extra'}, {},400),('shell',{}, {},404)]:
    req=urllib.request.Request(base+path,json.dumps(body).encode(),headers)
    with self.assertRaises(urllib.error.HTTPError) as e:urllib.request.urlopen(req)
    self.assertEqual(e.exception.code,status)
   req=urllib.request.Request(base+'say',b'{"text":"Hello"}')
   self.assertEqual(json.load(urllib.request.urlopen(req))['status'],'STARTING')
  finally:server.shutdown();server.server_close();thread.join()
if __name__=='__main__':unittest.main()
