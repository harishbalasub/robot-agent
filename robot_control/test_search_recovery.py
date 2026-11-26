import threading,unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
from robot_control.search_gateway import SearchAdapter
from robot_control.search_executor import SearchStopped
class Recovery(unittest.TestCase):
 def update_gap_case(self,recover):
  now=[0.];events=[]
  def state():
   return {'connection_age_seconds':.1,'pose':{'x':0} if recover and now[0]>=3 else None,'rgbd':{'ready':True},'scan_age_seconds':.1,'odom_age_seconds':.1,'footprint_verified':True,'depth_obstacles_enabled':True}
  owner=SimpleNamespace(navigation=SimpleNamespace(state=state,call=Mock()),cancel_event=threading.Event(),heartbeat=0,started=0,job={'spec':{'timeout_seconds':180}},event=events.append)
  def sleep(seconds):now[0]+=seconds;owner.heartbeat=now[0]
  with patch('robot_control.search_gateway.time.monotonic',side_effect=lambda:now[0]),patch('robot_control.search_gateway.time.sleep',side_effect=sleep):
   if recover:SearchAdapter(owner).check_safety()
   else:
    with self.assertRaisesRegex(SearchStopped,'at least 10 seconds'):SearchAdapter(owner).check_safety()
  return now[0],events
 def test_transient_localization_loss_recovers(self):
  elapsed,events=self.update_gap_case(True);self.assertGreaterEqual(elapsed,3);self.assertEqual([e['type'] for e in events],['WAITING_FOR_ROBOT_UPDATES','ROBOT_UPDATES_RECOVERED'])
 def test_localization_loss_waits_ten_seconds(self):
  elapsed,events=self.update_gap_case(False);self.assertGreaterEqual(elapsed,10);self.assertLess(elapsed,10.2)
 def test_navigation_defers_snapshot_freshness_to_onboard_worker(self):
  nav=SimpleNamespace(state=Mock(side_effect=AssertionError('Do not gate Nav2 on SSH snapshots')))
  owner=SimpleNamespace(navigation=nav,cancel_event=threading.Event(),heartbeat=10,started=10,job={'spec':{'timeout_seconds':180}})
  with patch('robot_control.search_gateway.time.monotonic',return_value=10):
   SearchAdapter(owner).check_safety(navigation_monitor=True)
   owner.cancel_event.set()
   with self.assertRaisesRegex(SearchStopped,'cancelled'):SearchAdapter(owner).check_safety(navigation_monitor=True)
 def run_case(self,mode):
  now=[0.];events=[];calls=[]
  def state():
   moving=mode=='moving';ready=mode=='recover' and now[0]>=.2
   return {'connection_age_seconds':.1,'pose':{'x':0,'y':0,'yaw':0},'rgbd':{'ready':ready},'scan_age_seconds':.1,'odom_age_seconds':.1,'footprint_verified':True,'depth_obstacles_enabled':True,'active':moving,'velocity':[.05 if moving else 0,0,0]}
  owner=SimpleNamespace(navigation=SimpleNamespace(state=state,call=lambda *a:calls.append(a)),cancel_event=threading.Event(),heartbeat=0,started=0,job={'spec':{'timeout_seconds':180}},event=events.append)
  def sleep(seconds):now[0]+=seconds;owner.heartbeat=now[0]
  with patch('robot_control.search_gateway.time.monotonic',side_effect=lambda:now[0]),patch('robot_control.search_gateway.time.sleep',side_effect=sleep):
   if mode=='recover':SearchAdapter(owner).check_safety()
   else:
    with self.assertRaises(SearchStopped):SearchAdapter(owner).check_safety()
  self.assertEqual(calls,[]);return now[0],events
 def test_stationary_transient_recovers_without_motion(self):
  elapsed,events=self.run_case('recover');self.assertGreaterEqual(elapsed,.2);self.assertEqual([e['type'] for e in events],['WAITING_FOR_SENSING','SENSING_RECOVERED'])
 def test_moving_stale_sensing_fails_immediately(self):
  elapsed,events=self.run_case('moving');self.assertEqual(elapsed,0);self.assertEqual(events,[])
 def test_persistent_stationary_loss_is_bounded(self):
  elapsed,events=self.run_case('persistent');self.assertGreaterEqual(elapsed,10);self.assertLess(elapsed,10.2)
if __name__=='__main__':unittest.main()
