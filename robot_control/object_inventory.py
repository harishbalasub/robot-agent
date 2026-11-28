"""Bounded visual inventory claims; locations are supplied only by measured depth."""
import math
ITEM={'type':'object','additionalProperties':False,'required':['label','bbox','confidence'],'properties':{'label':{'type':'string'},'bbox':{'type':'array','description':'Exactly [xmin, ymin, xmax, ymax] as fractions of image width/height, each between 0 and 1. x is horizontal, y vertical. xmin < xmax and ymin < ymax. Never use pixels or a 0–1000 scale. Example: [0.10, 0.20, 0.40, 0.60].','items':{'type':'number','minimum':0,'maximum':1},'minItems':4,'maxItems':4},'confidence':{'type':'number','minimum':0,'maximum':1}}}
SCHEMA={'type':'object','additionalProperties':False,'required':['objects'],'properties':{'objects':{'type':'array','items':ITEM,'maxItems':12}}}
def validate(value):
    if not isinstance(value,dict) or set(value)!={'objects'} or not isinstance(value['objects'],list) or len(value['objects'])>12:raise ValueError('Invalid object inventory')
    for o in value['objects']:
        if not isinstance(o,dict) or set(o)!={'label','bbox','confidence'}:raise ValueError('Invalid object fields')
        if not isinstance(o['label'],str) or not 1<=len(o['label'])<=80:raise ValueError('Invalid object label')
        b=o['bbox'];c=o['confidence']
        if not isinstance(b,list) or len(b)!=4 or any(type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=1 for v in b) or b[0]>=b[2] or b[1]>=b[3]:raise ValueError('Invalid object bounds')
        if type(c) not in (int,float) or not math.isfinite(c) or not 0<=c<=1:raise ValueError('Invalid confidence')
    return value

def filter_detections(value):
    """Reject malformed claims individually without discarding usable siblings."""
    if not isinstance(value,dict) or set(value)!={'objects'} or not isinstance(value['objects'],list) or len(value['objects'])>12:
        raise ValueError('Invalid object inventory envelope')
    kept=[];rejected=[]
    for index,item in enumerate(value['objects']):
        try:validate({'objects':[item]});kept.append(item)
        except ValueError as error:rejected.append({'index':index,'reason':str(error),'label':str(item.get('label',''))[:80] if isinstance(item,dict) else '', 'bbox':item.get('bbox') if isinstance(item,dict) else None})
    return {'objects':kept,'rejected':rejected}
