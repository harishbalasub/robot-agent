"""Room identity claims and dependency-free SLAM evidence rendering."""
import copy,math,struct,zlib
from .object_inventory import SCHEMA,validate
ROOM_SCHEMA=copy.deepcopy(SCHEMA)
item=ROOM_SCHEMA['properties']['objects']['items']
item['required']+=['appearance','match_object_id','match_confidence']
item['properties'].update(appearance={'type':'string'},match_object_id={'type':'string'},match_confidence={'type':'number','minimum':0,'maximum':1})

def filter_room_detections(value):
    if not isinstance(value,dict) or set(value)!={'objects'} or not isinstance(value['objects'],list) or len(value['objects'])>12:raise ValueError('Invalid room inventory envelope')
    kept=[];rejected=[]
    for index,item in enumerate(value['objects']):
        try:
            if not isinstance(item,dict) or set(item)!={'label','bbox','confidence','appearance','match_object_id','match_confidence'}:raise ValueError('Invalid room identity fields')
            validate({'objects':[{k:item[k] for k in ('label','bbox','confidence')}]})
            if not isinstance(item['appearance'],str) or len(item['appearance'])>240:raise ValueError('Invalid appearance description')
            if not isinstance(item['match_object_id'],str) or len(item['match_object_id'])>64:raise ValueError('Invalid identity reference')
            score=item['match_confidence']
            if type(score) not in (int,float) or not math.isfinite(score) or not 0<=score<=1:raise ValueError('Invalid identity confidence')
            kept.append(item)
        except (ValueError,KeyError) as error:rejected.append({'index':index,'reason':str(error)})
    return {'objects':kept,'rejected':rejected}

def map_png(snapshot,pose,previous,objects):
    m=snapshot['map'];w,h=m['width'],m['height'];data=snapshot['data']
    scale=max(1,min(4,768//max(w,h)));width,height=w*scale,h*scale
    pixels=bytearray(width*height*3)
    for j in range(h):
        row=b''.join(bytes([180 if v<0 else 255 if v==0 else 20])*3*scale for v in data[j*w:(j+1)*w])
        for dy in range(scale):
            start=((h-1-j)*scale+dy)*width*3;pixels[start:start+width*3]=row
    def pixel(x,y):
        dx=x-m['origin'][0];dy=y-m['origin'][1];a=m['origin'][2]
        return round((math.cos(a)*dx+math.sin(a)*dy)/m['resolution']*scale),round((h-(-math.sin(a)*dx+math.cos(a)*dy)/m['resolution'])*scale)
    def dot(x,y,color,r=3):
        for yy in range(max(0,y-r),min(height,y+r+1)):
            for xx in range(max(0,x-r),min(width,x+r+1)):
                k=(yy*width+xx)*3;pixels[k:k+3]=bytes(color)
    def arrow(p,color):
        x,y=pixel(p['x'],p['y']);nx,ny=pixel(p['x']+.35*math.cos(p['yaw']),p['y']+.35*math.sin(p['yaw']))
        n=max(abs(nx-x),abs(ny-y),1)
        for i in range(n+1):dot(round(x+(nx-x)*i/n),round(y+(ny-y)*i/n),color,1)
        dot(x,y,color)
    for c in previous:
        if c.get('pose'):arrow(c['pose'],(30,140,200))
    for o in objects:
        if o.get('localized') and o.get('point'):dot(*pixel(*o['point'][:2]),(170,30,180))
    arrow(pose,(10,140,40))
    def chunk(kind,body):return struct.pack('!I',len(body))+kind+body+struct.pack('!I',zlib.crc32(kind+body)&0xffffffff)
    raw=b''.join(b'\0'+pixels[y*width*3:(y+1)*width*3] for y in range(height))
    return b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('!2I5B',width,height,8,2,0,0,0))+chunk(b'IDAT',zlib.compress(raw))+chunk(b'IEND',b'')
