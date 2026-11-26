"""Stationary scan completion requires fresh map and localization, not just rotation."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
from robot_control.search_gateway import SearchAdapter
from robot_control.search_executor import SearchStopped
class Relocalization(unittest.TestCase):
 def run_wait(self,updates):
  now=[0.]
  nav=SimpleNamespace(state=lambda:{'map_updates':updates,'map_age_seconds':.1,'costmap_age_seconds':.1,'pose':{'age_seconds':.1},'connection_age_seconds':.1},call=Mock())
  adapter=SearchAdapter(SimpleNamespace(navigation=nav));adapter.check_safety=Mock()
  def sleep(seconds):now[0]+=seconds
  with patch('robot_control.search_gateway.time.monotonic',side_effect=lambda:now[0]),patch('robot_control.search_gateway.time.sleep',side_effect=sleep):
   if updates>1:adapter.wait_for_map_localization(1)
   else:
    with self.assertRaisesRegex(SearchStopped,'not confirmed'):adapter.wait_for_map_localization(1)
  return now[0]
 def test_new_map_and_stable_localization_required(self):self.assertGreaterEqual(self.run_wait(2),2)
 def test_old_map_cannot_claim_scan_recovery(self):self.assertGreaterEqual(self.run_wait(1),10)
