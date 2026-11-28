import unittest
from .object_inventory import validate,filter_detections
class InventoryTests(unittest.TestCase):
 def test_generic_labels_and_empty_view(self):
  self.assertEqual(validate({'objects':[]}),{'objects':[]})
  self.assertEqual(validate({'objects':[{'label':'blue box','bbox':[.1,.2,.3,.4],'confidence':.9}]})['objects'][0]['label'],'blue box')
 def test_rejects_invalid_or_invented_coordinates(self):
  for o in [{'label':'box','bbox':[0,0,0,0],'confidence':1},{'label':'box','bbox':[0,0,1,1],'confidence':float('nan')},{'label':'box','bbox':[0,0,1,1],'confidence':1,'point':[1,2,3]}]:
   with self.assertRaises(ValueError):validate({'objects':[o]})
 def test_bounds_work_per_capture(self):
  with self.assertRaises(ValueError):validate({'objects':[{'label':'box','bbox':[0,0,1,1],'confidence':1}]*13})

 def test_bad_detection_does_not_discard_valid_sibling(self):
  good={'label':'red cube','bbox':[.1,.2,.3,.4],'confidence':.9}
  result=filter_detections({'objects':[{'label':'box','bbox':[0,0,0,0],'confidence':1},good]})
  self.assertEqual(result['objects'],[good]);self.assertEqual(result['rejected'][0]['index'],0)
