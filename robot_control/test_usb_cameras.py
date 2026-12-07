import unittest
from unittest.mock import Mock,patch
from .camera_gateway import CameraManager
from .usb_cameras import list_usb_cameras

class CameraSelectionTests(unittest.TestCase):
    def manager(self):
        return CameraManager({'robot':'test','freshness_seconds':3,'sources':{'workspace':{'kind':'usb','device':'/dev/old','label':'old'},'robot':{'kind':'usb','device':'/dev/robot','label':'robot'}}})
    @patch('robot_control.camera_gateway.list_usb_cameras')
    def test_switch_only_external_and_reject_arbitrary_path(self,devices):
        devices.return_value=[{'device':'/dev/video2','label':'Webcam','recommended':True}]
        manager=self.manager();old=manager.sources['workspace'];old.stop=Mock();old.thread=Mock();old.thread.is_alive.return_value=True
        robot=manager.sources['robot']
        with patch('robot_control.camera_gateway.CameraSource.start') as start:
            manager.select_workspace('/dev/video2');start.assert_called_once()
        old.stop.assert_called_once();self.assertIs(manager.sources['robot'],robot)
        self.assertEqual(manager.sources['workspace'].config['device'],'/dev/video2')
        with self.assertRaises(ValueError):manager.select_workspace('/etc/passwd')
    @patch('robot_control.camera_gateway.list_usb_cameras')
    def test_auto_default_and_disconnected_selection(self,devices):
        devices.return_value=[{'device':'/dev/video2','label':'Webcam','recommended':True}]
        manager=self.manager()
        with patch('robot_control.camera_gateway.CameraSource.start') as start:
            manager.select_workspace('/dev/video2');start.assert_not_called()
            manager.start();self.assertEqual(start.call_count,2)
        self.assertEqual(manager.devices()['selected'],'/dev/video2')
    @patch('robot_control.usb_cameras.Path.glob',return_value=[])
    def test_no_devices(self,_):self.assertEqual(list_usb_cameras(),[])
