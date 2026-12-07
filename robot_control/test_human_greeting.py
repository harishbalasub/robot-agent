import unittest
from unittest.mock import Mock,patch
from .search_gateway import SearchManager

class HumanGreetingTests(unittest.TestCase):
    def manager(self):
        speech=Mock();speech.start.return_value={'id':'speech1'}
        manager=SearchManager(Mock(),speech);manager.job={'active':True}
        return manager,speech
    def claims(self,label='person',confidence=.9):
        return {'objects':[{'label':label,'confidence':confidence,'bbox':[.1,.1,.8,.8]}]}
    def test_one_greeting_per_image_and_cooldown_across_captures(self):
        m,s=self.manager();claims=self.claims();claims['objects']*=2
        with patch('robot_control.search_gateway.time.monotonic',side_effect=[100,110,161]):
            m.greet_visible_person(claims,'a');m.greet_visible_person(claims,'b');m.greet_visible_person(claims,'c')
        self.assertEqual(s.start.call_count,2);s.start.assert_called_with({'text':'Hello Human'})
        self.assertEqual([e['observation_id'] for e in m.job['events']],['a','c'])
    def test_nonperson_uncertain_and_cancelled_detections_do_not_speak(self):
        m,s=self.manager()
        for label in ['chair','person poster','human statue']:m.greet_visible_person(self.claims(label),'a')
        m.greet_visible_person(self.claims(confidence=.6),'b')
        m.cancel_event.set();m.greet_visible_person(self.claims(),'c');s.start.assert_not_called()
    def test_busy_speaker_does_not_fail_mapping(self):
        m,s=self.manager();s.start.side_effect=ValueError('Speech is already in progress')
        m.greet_visible_person(self.claims(),'a')
        self.assertEqual(m.job['events'][0]['type'],'HUMAN_GREETING_SKIPPED')
    def test_inactive_mission_does_not_speak(self):
        m,s=self.manager();m.job['active']=False;m.greet_visible_person(self.claims(),'a');s.start.assert_not_called()
