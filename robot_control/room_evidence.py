"""Room identity claims and dependency-free SLAM evidence rendering."""
import copy,math,struct,zlib
from .object_inventory import SCHEMA,validate
ROOM_SCHEMA=copy.deepcopy(SCHEMA)
item=ROOM_SCHEMA['properties']['objects']['items']
item['required']+=['appearance','match_object_id','match_confidence']
item['properties'].update(appearance={'type':'string'},match_object_id={'type':'string'},match_confidence={'type':'number','minimum':0,'maximum':1})

# Qualitative proximity is kept separate from depth coordinates. No LLM XYZ.
RELATION={'type':'object','additionalProperties':False,'required':['anchor_label','anchor_object_id','description','nearby','confidence'],'properties':{
    'anchor_label':{'type':'string'},'anchor_object_id':{'type':'string'},
    'description':{'type':'string'},'nearby':{'type':'boolean'},
    'confidence':{'type':'number','minimum':0,'maximum':1}}}
item['required'].append('landmark_relation')
item['properties']['landmark_relation']=RELATION

def add_landmark_regions(records,known):
    """Heuristic vicinity, never a measured point or a navigation target."""
    def measured(o):
        p=o.get('point')
        return o.get('localized') and isinstance(p,list) and len(p)==3 and all(type(v) in (int,float) and math.isfinite(v) for v in p)
    for record in records:
        if measured(record):continue
        relation=record.get('landmark_relation') or {}
        if not relation.get('nearby') or relation.get('confidence',0)<.8 or record.get('confidence',0)<.8:continue
        visible=[o for o in records if o is not record and o.get('label','').casefold()==relation.get('anchor_label','').casefold()]
        if len(visible)!=1:continue
        anchors=[o for o in visible if measured(o)]
        if not anchors and relation.get('anchor_object_id'):
            # Historical coordinates require an identified landmark in this image.
            ref=visible[0]
            if ref.get('match_object_id')!=relation['anchor_object_id'] or ref.get('match_confidence',0)<.9:continue
            anchors=[o for o in known if o.get('object_id')==relation['anchor_object_id'] and measured(o)]
        if len(anchors)!=1:continue
        anchor=anchors[0]
        # A current-image anchor is preferable; historical anchors must be in view.
        observer=record.get('observed_from')
        if observer:
            angle=math.atan2(anchor['point'][1]-observer['y'],anchor['point'][0]-observer['x'])-observer['yaw']
            if abs(math.atan2(math.sin(angle),math.cos(angle)))>math.radians(80):continue
        record['estimated_region']={'center':anchor['point'][:2],'radius_m':2.0,
            'method':'LANDMARK_VICINITY_HEURISTIC','anchor_label':anchor['label'],
            'anchor_object_id':anchor.get('object_id'),'description':relation['description'],
            'observation_id':record.get('observation_id'),'confidence':relation['confidence'],
            'note':'Illustrative 2 m vicinity around landmark; not a measured distance or confidence bound'}

def filter_room_detections(value):
    if not isinstance(value,dict) or set(value)!={'objects'} or not isinstance(value['objects'],list) or len(value['objects'])>12:raise ValueError('Invalid room inventory envelope')
    kept=[];rejected=[]
    for index,item in enumerate(value['objects']):
        try:
            if not isinstance(item,dict) or set(item)-{'landmark_relation'}!={'label','bbox','confidence','appearance','match_object_id','match_confidence'}:raise ValueError('Invalid room identity fields')
            validate({'objects':[{k:item[k] for k in ('label','bbox','confidence')}]})
            if not isinstance(item['appearance'],str) or len(item['appearance'])>240:raise ValueError('Invalid appearance description')
            if not isinstance(item['match_object_id'],str) or len(item['match_object_id'])>64:raise ValueError('Invalid identity reference')
            score=item['match_confidence']
            if type(score) not in (int,float) or not math.isfinite(score) or not 0<=score<=1:raise ValueError('Invalid identity confidence')
            relation=item.get('landmark_relation')
            if relation is not None:
                if not isinstance(relation,dict) or set(relation)!=set(RELATION['required']):raise ValueError('Invalid landmark relation')
                if any(not isinstance(relation[k],str) or len(relation[k])>240 for k in ('anchor_label','anchor_object_id','description')):raise ValueError('Invalid landmark description')
                if type(relation['nearby']) is not bool or type(relation['confidence']) not in (int,float) or not math.isfinite(relation['confidence']) or not 0<=relation['confidence']<=1:raise ValueError('Invalid landmark confidence')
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
        elif o.get('estimated_region'):
            # Small screen-space diamond beside the measured anchor. It is a
            # qualitative badge, not an object coordinate or a metric boundary.
            x,y=pixel(*o['estimated_region']['center']);x+=8;y+=8
            for dx in range(-4,5):
                dy=4-abs(dx)
                dot(x+dx,y+dy,(210,130,0),0);dot(x+dx,y-dy,(210,130,0),0)
    arrow(pose,(10,140,40))
    def chunk(kind,body):return struct.pack('!I',len(body))+kind+body+struct.pack('!I',zlib.crc32(kind+body)&0xffffffff)
    raw=b''.join(b'\0'+pixels[y*width*3:(y+1)*width*3] for y in range(height))
    return b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('!2I5B',width,height,8,2,0,0,0))+chunk(b'IDAT',zlib.compress(raw))+chunk(b'IEND',b'')
