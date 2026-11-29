import unittest,queue,threading
from .navigation_worker import acknowledge_heartbeat

class HeartbeatTests(unittest.TestCase):
 def test_acknowledged_without_waiting_for_motion_queue(self):
  commands=queue.Queue();commands.put({'command':'manipulation'})
  manipulation=[0.];navigation=[0.];responses=[]
  for i in range(20):
   self.assertTrue(acknowledge_heartbeat({'id':str(i),'command':'heartbeat'},manipulation,navigation,lambda *args:responses.append(args),clock=lambda:i+.5))
  self.assertEqual(len(responses),20)
  self.assertEqual(commands.qsize(),1)
  self.assertEqual(manipulation,[19.5]);self.assertEqual(navigation,[19.5])
  self.assertEqual(responses[-1],('19',{'status':'OK'}))
 def test_other_commands_not_acknowledged_or_used_as_heartbeat(self):
  for command in ('cancel','manipulation','navigate'):
   manipulation=[0.];navigation=[0.]
   self.assertFalse(acknowledge_heartbeat({'command':command},manipulation,navigation,lambda *_:self.fail('Unexpected reply')))
   self.assertEqual(manipulation,[0.]);self.assertEqual(navigation,[0.])
