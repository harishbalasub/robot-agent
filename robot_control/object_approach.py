"""Resolve measured map objects and generate candidate standoff poses."""
import math

def resolve_object(objects,reference):
    ref=reference.strip().casefold()
    matches=[o for o in objects if o.get('object_id','').casefold()==ref]
    if not matches:
        matches=[o for o in objects if ref in {str(v).casefold() for v in [o.get('label','')]+o.get('aliases',[])}]
    if len(matches)!=1:raise ValueError('Choose one detected object by its full object ID; reference is missing or ambiguous')
    obj=matches[0];point=obj.get('point')
    if not obj.get('localized') or not isinstance(point,list) or len(point)!=3 or any(type(v) not in (int,float) or not math.isfinite(v) for v in point):
        raise ValueError('Approach requires a measured object location; estimated markers cannot be navigation targets')
    return obj

def approach_goals(obj,pose,distance):
    if type(distance) not in (int,float) or not math.isfinite(distance) or not .3<=distance<=2:raise ValueError('Approach distance must be between 0.3 and 2 metres')
    x,y=obj['point'][:2];bearing=math.atan2(pose['y']-y,pose['x']-x)
    # Prefer the robot's side of the object; native planning checks reachability.
    for offset in (0,15,-15,30,-30,45,-45,60,-60,90,-90):
        a=bearing+math.radians(offset);gx=x+distance*math.cos(a);gy=y+distance*math.sin(a)
        yield {'x':gx,'y':gy,'yaw':math.atan2(y-gy,x-gx)}
