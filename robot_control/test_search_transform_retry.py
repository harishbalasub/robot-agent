"""Stationary timestamp retry must preserve exact-time grounding and stay bounded."""
import unittest
from unittest.mock import Mock,patch
from .search_gateway import SearchAdapter

class TransformRetry(unittest.TestCase):
 def adapter(self):
  owner=Mock();adapter=SearchAdapter(owner)
  adapter.check_safety=Mock();adapter.stop_and_verify=Mock();adapter.wait=Mock()
  return adapter,owner
 def test_transient_future_tf_retries_snapshot_without_motion(self):
  adapter,owner=self.adapter()
  owner.navigation.call.side_effect=[ValueError('Lookup would require extrapolation into the future.'),{'id':'frame','jpeg':'data'}]
  with patch('robot_control.search_gateway.time.sleep'):scene=adapter.observe()
  self.assertEqual(scene['id'],'frame')
  self.assertEqual([c.args[0] for c in owner.navigation.call.call_args_list],['scene_snapshot','scene_snapshot'])
  owner.event.assert_called_once();owner.frame.assert_called_once_with('frame','data')
 def test_other_transform_errors_are_not_hidden(self):
  adapter,owner=self.adapter();owner.navigation.call.side_effect=ValueError('Unknown camera frame')
  with self.assertRaisesRegex(ValueError,'Unknown camera'):adapter.observe()
  self.assertEqual(owner.navigation.call.call_count,1)
