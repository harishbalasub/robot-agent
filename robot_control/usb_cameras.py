"""Enumerate local USB V4L2 capture devices without starting capture."""
import fcntl
import os
import struct
from pathlib import Path


def list_usb_cameras(preferred=None):
    devices=[]
    aliases={}
    for p in sorted(Path('/dev/v4l/by-id').glob('usb-*-video-index0')):
        aliases[str(p.resolve())]=str(p)
    for entry in sorted(Path('/sys/class/video4linux').glob('video*')):
        if not any((p/'idVendor').exists() for p in (entry/'device').resolve().parents):
            continue
        device='/dev/'+entry.name
        try:
            with open(device,'rb',buffering=0) as handle:
                cap=bytearray(104);fcntl.ioctl(handle,0x80685600,cap)
            capabilities=struct.unpack_from('I',cap,84)[0]
            if capabilities & 0x80000000:capabilities=struct.unpack_from('I',cap,88)[0]
            if not capabilities & (1|0x1000):continue # capture, not metadata
            label=(entry/'name').read_text().strip()
        except OSError:
            continue
        path=aliases.get(device,device)
        score=100 if preferred and os.path.realpath(preferred)==device else 0
        score+=20 if any(w in label.lower() for w in ('webcam','logitech','c270','c920')) else 0
        score-=30 if any(w in label.lower() for w in ('depth','infrared','realsense')) else 0
        devices.append({'device':path,'label':label,'score':score})
    devices.sort(key=lambda d:(-d['score'],d['device']))
    for i,d in enumerate(devices):d['recommended']=i==0;d.pop('score')
    return devices
