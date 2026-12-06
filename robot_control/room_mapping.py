"""Bounded room exploration and persistent, map-scoped object memory.

No language interpretation or ROS dependencies. Motion is delegated to the
existing navigation adapter; unknown map cells are never travel destinations.
"""
import random
import json, math, re, sqlite3, time, uuid
from pathlib import Path


def validate_parameters(p):
    if set(p) != {'camera_elevation_degrees', 'max_viewpoints'}:
        raise ValueError('Specify camera_elevation_degrees and max_viewpoints')
    angle, count = p['camera_elevation_degrees'], p['max_viewpoints']
    if type(angle) not in (int, float) or not math.isfinite(angle) or not 0 <= angle <= 75:
        raise ValueError('Camera elevation must be 0–75 degrees above the horizon')
    if type(count) is not int or not 1 <= count <= 20:
        raise ValueError('Viewpoint count must be an integer from 1 to 20 (includes start)')
    return dict(p)


def candidates(snapshot, visited, failed, spacing=1.0, traveled=()):
    """Known-free standoff poses overlooking frontiers, separated from all visits.

    Prefer 1m spacing; allow 0.75m frontier steps. Native Nav2 validates clearance.
    Sampling is bounded; absence means no candidate under these rules, not proof
    that the entire physical room is mapped.
    """
    m, grid = snapshot['map'], snapshot['data']
    w, h, r = m['width'], m['height'], m['resolution']
    ox, oy, yaw = m['origin']; c, s = math.cos(yaw), math.sin(yaw)
    radius = math.ceil((snapshot.get('footprint_radius', .26) + .08) / r)
    stride = max(1, round(.25 / r)); reach = max(radius + 1, round(1.5 / r))
    def world(i,j):
        x,y=(i+.5)*r,(j+.5)*r
        return ox+c*x-s*y,oy+s*x+c*y
    offsets=[(dx,dy) for dy in range(-radius,radius+1) for dx in range(-radius,radius+1) if dx*dx+dy*dy<=radius*radius]
    frontier=[]
    for j in range(1,h-1):
        for i in range(1,w-1):
            if grid[j*w+i]==0 and any(grid[(j+dy)*w+i+dx]<0 for dx,dy in ((1,0),(-1,0),(0,1),(0,-1))):frontier.append((i,j))
    # Bound frontier scoring without losing spatial distribution.
    frontier=frontier[::max(1,len(frontier)//2000)]
    result=[]
    for j in range(radius,h-radius,stride):
        for i in range(radius,w-radius,stride):
            if grid[j*w+i]!=0:continue
            x,y=world(i,j)
            separation=min(math.hypot(x-v['x'],y-v['y']) for v in visited)
            if separation<.75:continue
            if any(math.hypot(x-v['x'],y-v['y'])<.5 for v in failed):continue
            if any(math.hypot(x-v['x'],y-v['y'])<.5 for v in traveled):continue
            # Native planning validates footprint and route; do not reject
            # usable poses with a second oversized circular footprint here.
            near=[f for f in frontier if (f[0]-i)**2+(f[1]-j)**2<=reach*reach]
            if separation<spacing and not near:continue
            f=min(near,key=lambda f:(f[0]-i)**2+(f[1]-j)**2) if near else (i,j)
            fx,fy=world(*f);distance=math.hypot(x-visited[-1]['x'],y-visited[-1]['y'])
            result.append({'x':x,'y':y,'yaw':math.atan2(fy-y,fx-x),'score':len(near)/(1+distance),'preferred':separation>=spacing})
    result.sort(key=lambda p:(not p['preferred'],-p['score']))
    diverse=[]
    for p in result:
        if sum(q['preferred']==p['preferred'] for q in diverse)>=12:continue
        if all(math.hypot(p['x']-q['x'],p['y']-q['y'])>=.5 for q in diverse if q['preferred']==p['preferred']):diverse.append(p)
        if len(diverse)==24:break
    return [{k:p[k] for k in ('x','y','yaw')} for p in diverse]


def route_leg(plan,current,goal,max_distance=1.0):
    """Follow the planned polyline, never a straight shortcut through obstacles."""
    path=plan.get('path')
    if not isinstance(path,list) or not path:raise ValueError('Room navigation preview has no route')
    points=[(current['x'],current['y'])]+[tuple(p[:2]) for p in path]
    if any(len(p)!=2 or any(not math.isfinite(v) for v in p) for p in points):raise ValueError('Invalid room navigation route')
    distance=0.
    for (x,y),(nx,ny) in zip(points,points[1:]):
        length=math.hypot(nx-x,ny-y)
        if length and distance+length>max_distance+.05:
            remaining=max(0,max_distance-distance);fraction=remaining/length
            return {'x':x+fraction*(nx-x),'y':y+fraction*(ny-y),'yaw':math.atan2(ny-y,nx-x)},False
        distance+=length
    return dict(goal),True


class ObjectMemory:
    """Persistent observations and conservative same-label spatial association.

    Coordinates are valid only in the map session that produced them. Nearby
    same-label objects in the *same capture* keep separate identities.
    """
    def __init__(self,path):
        Path(path).parent.mkdir(parents=True,exist_ok=True)
        self.db=sqlite3.connect(path)
        self.db.executescript('''CREATE TABLE IF NOT EXISTS maps
          (session TEXT PRIMARY KEY, updated REAL, snapshot TEXT);
          CREATE TABLE IF NOT EXISTS objects
          (id TEXT PRIMARY KEY, session TEXT, label TEXT, point TEXT, last_seen REAL, record TEXT);
          CREATE TABLE IF NOT EXISTS observations
          (id INTEGER PRIMARY KEY, session TEXT, capture TEXT, object_id TEXT, time REAL, record TEXT);''')
    def save_map(self,session,snapshot):
        self.db.execute('INSERT OR REPLACE INTO maps VALUES (?,?,?)',(session,time.time(),json.dumps(snapshot)));self.db.commit()
    def record(self,session,capture,records):
        used=set()
        for rec in records:
            label=re.sub(r'[^a-z0-9 ]','',rec.get('label','').lower());label=' '.join(label.split())
            point=rec.get('point');valid=rec.get('localized') and isinstance(point,list) and len(point)==3 and all(type(v) in (int,float) and math.isfinite(v) for v in point)
            identifier=None;stamp=time.time()
            if valid:
                rows=self.db.execute('SELECT id,point FROM objects WHERE session=? AND label=?',(session,label)).fetchall()
                close=[(math.dist(point,json.loads(q)),i) for i,q in rows if i not in used and math.dist(point,json.loads(q))<=.3]
                identifier=min(close)[1] if close else uuid.uuid4().hex
                used.add(identifier);rec={**rec,'object_id':identifier,'last_seen':stamp}
                self.db.execute('INSERT OR REPLACE INTO objects VALUES (?,?,?,?,?,?)',(identifier,session,label,json.dumps(point),stamp,json.dumps(rec)))
            self.db.execute('INSERT INTO observations(session,capture,object_id,time,record) VALUES (?,?,?,?,?)',(session,capture,identifier,stamp,json.dumps(rec)))
        self.db.commit()
        return [json.loads(row[0]) for row in self.db.execute('SELECT record FROM objects WHERE session=?',(session,))]
    def close(self):self.db.close()


class RoomMapper:
    def __init__(self,owner,adapter,memory_path):
        self.o,self.a,self.nav=owner,adapter,owner.navigation
        self.memory=ObjectMemory(memory_path);self.visited=[];self.failed=[];self.traveled=[]
    def event(self,kind,**fields):self.o.event({'type':kind,**fields})
    def guard(self):
        self.a.check_safety()
        if self.nav.state().get('bt_path')!=self.session:raise ValueError('Map session changed; old coordinates cannot be reused')
    def snapshot(self):
        self.guard();s=self.nav.call('mapping_snapshot',{});self.memory.save_map(self.session,s);return s
    def travel(self,g,rotation=False):
        if rotation:
            self.guard();return self.travel_leg(g,self.a.plan_rotation(g))
        while True:
            self.guard();current=self.nav.state()['pose'];self.record_position(current)
            plan=self.a.plan(g);leg,final=route_leg(plan,current,g)
            # Revalidate each intermediate destination. If its new route detours,
            # shorten it again before dispatch instead of sending a long leg.
            for _ in range(5):
                if final:break
                plan=self.a.plan(leg);shorter,fits=route_leg(plan,current,leg)
                if fits:break
                leg=shorter
            else:raise ValueError('Could not plan a short room-navigation leg')
            self.active_leg=leg
            self.event('ROOM_NAVIGATION_LEG',goal=leg,viewpoint=g,final_leg=final)
            self.travel_leg(leg,plan)
            self.record_position(self.nav.state()['pose'])
            if final:return
            self.snapshot()  # Refresh the live map before the next leg.

    def record_position(self,pose):
        point={k:pose[k] for k in ('x','y','yaw')}
        if not self.traveled or math.hypot(point['x']-self.traveled[-1]['x'],point['y']-self.traveled[-1]['y'])>=.2:
            self.traveled.append(point)
            with self.o.lock:self.o.job['traveled_positions']=list(self.traveled)

    def travel_leg(self,g,plan):
        self.guard()
        self.a.navigate(g,plan,None,None,'AUTO',on_pose=self.record_position)
        # Independently confirm this skill's arrival tolerance, including heading.
        from .navigation_contract import verified_action_arrival
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            self.guard();state=self.nav.state()
            if verified_action_arrival(state,g,state.get('action_id'),.15,8):return
            self.nav.call('heartbeat',{});time.sleep(.15)
        raise ValueError('Room mapping arrival is outside 15 cm / 8 degree tolerance')
    def turn_to(self,yaw):
        # Reuse the existing <=45-degree swept-footprint rotation contract.
        for _ in range(12):
            self.guard();pose=self.nav.state()['pose']
            delta=math.atan2(math.sin(yaw-pose['yaw']),math.cos(yaw-pose['yaw']))
            if abs(delta)<=math.radians(8):return
            step=max(-math.radians(40),min(math.radians(40),delta))
            g={'x':pose['x'],'y':pose['y'],'yaw':math.atan2(math.sin(pose['yaw']+step),math.cos(pose['yaw']+step))}
            self.travel(g,True)
        raise ValueError('Room camera heading could not be reached within bounded turns')

    def advance_viewpoint(self,snap):
        """Retry native aborts; reset the consecutive-failure budget on progress."""
        from .search_executor import NavigationReplan
        rejected=None;attempt=0;failures=0;limit=10
        checkpoint=dict(self.nav.state()['pose'])
        while failures<limit:
            self.guard()
            attempt+=1
            choices=candidates(snap,self.visited,self.failed,traveled=self.traveled)
            if not choices:return None,'NO_FURTHER_VIEWPOINTS_UNDER_SPACING_AND_CLEARANCE_RULES'
            if rejected is not None:
                current=self.nav.state()['pose']
                bearing=math.atan2(rejected['y']-current['y'],rejected['x']-current['x'])
                def same_direction(candidate):
                    angle=math.atan2(candidate['y']-current['y'],candidate['x']-current['x'])-bearing
                    return abs(math.atan2(math.sin(angle),math.cos(angle)))<math.radians(60)
                # Preserve frontier/spacing ranking within each directional tier.
                choices.sort(key=same_direction)
            target=None
            for candidate in choices:
                self.guard()
                candidate={**candidate,'yaw':random.uniform(-math.pi,math.pi)}
                try:self.a.plan(candidate)
                except ValueError as error:
                    self.guard()  # Never treat a lost connection/stop as a bad spot.
                    self.failed.append(candidate);self.event('ROOM_CANDIDATE_REJECTED',goal=candidate,reason=str(error));continue
                target=candidate;break
            if target is None:return None,'NO_REACHABLE_CANDIDATES'
            self.event('ROOM_VIEWPOINT_SELECTED',goal=target,attempt=attempt)
            self.active_leg=target
            try:self.travel(target)
            except NavigationReplan as error:
                # Native Nav2 has aborted. Confirm rest and refresh the live map
                # before planning again, including when it moved partway there.
                self.a.stop_and_verify();self.guard()
                self.failed.append(self.active_leg);rejected=self.active_leg
                current=self.nav.state()['pose']
                self.record_position(current)
                distance=math.hypot(current['x']-checkpoint['x'],current['y']-checkpoint['y'])
                if distance>=.5:
                    failures=0;checkpoint=dict(current)
                    self.event('ROOM_NAVIGATION_PROGRESS',distance_m=distance,pose=current,consecutive_failures=0,retry_limit=limit)
                else:failures+=1
                self.event('ROOM_VIEWPOINT_NAVIGATION_FAILED',goal=target,reason=str(error),attempt=attempt,retrying=failures<limit,consecutive_failures=failures,retry_limit=limit)
                if failures<limit:snap=self.snapshot()
                continue
            return target,None
        return None,'VIEWPOINT_NAVIGATION_RETRY_LIMIT_REACHED'

    def observe_inventory(self):
        deadline=time.monotonic()+3
        self.event('ROOM_WAITING_FOR_DEPTH',seconds=3)
        while True:
            self.guard()
            try:
                scene=self.nav.call('scene_snapshot',{});scene['depth_available']=True;break
            except ValueError as error:
                depth_reason=str(error)
                if time.monotonic()>=deadline:
                    self.guard();scene=self.nav.call('room_rgb_snapshot',{})
                    self.event('ROOM_RGB_ONLY_CAPTURE',reason=depth_reason,policy='CONTINUE_WITHOUT_OBJECT_COORDINATES');break
                time.sleep(.15)
        self.o.frame(scene['id'],scene['jpeg']);return scene

    def inventory_records(self,scene,claims):
        if not claims['objects']:return []
        reason='Depth unavailable after 3-second attempt'
        if scene.get('depth_available'):
            try:return self.nav.call('ground_inventory',{'observation_id':scene['id'],'objects':claims['objects']})['objects']
            except ValueError as error:
                reason=str(error);self.event('ROOM_DEPTH_GROUNDING_UNAVAILABLE',reason=reason)
        return [{**obj,'localized':False,'reason':reason,'observation_id':scene['id'],
                 'image_stamp':scene['image_stamp'],'observed_from':scene['pose'],
                 'map_id':scene['map_id']} for obj in claims['objects']]

    def prepare_camera(self,angle):
        self.guard();self.a.stop_and_verify()
        result=self.nav.call('arm_scan_begin',{'elevation_degrees':angle})
        self.arm_begun=True;self.arm_verified=False
        self.event('ROOM_CAMERA_POSE',**result)
        try:
            self.nav.call('arm_scan_next',{})
            self.nav.call('room_arm_hold',{})
            self.arm_verified=True;self.a.wait(.35)
        except Exception as error:
            self.event('ROOM_CAPTURE_FAILED',reason=str(error),camera_movement_verified=False);raise

    def capture(self,angle,heading):
        self.guard();self.a.stop_and_verify()
        scene=self.observe_inventory();claims=self.o.vision(scene,self.guard,inventory=True)
        records=self.inventory_records(scene,claims)
        objects=self.memory.record(self.session,scene['id'],records)
        (self.folder/(scene['id']+'.jpg')).write_bytes(self.o.frames[scene['id']])
        with self.o.lock:
            self.o.job['objects']=objects
            self.o.job['captures'].append({'observation_id':scene['id'],'pan':heading,'tilt':angle,'pose':scene['pose'],'objects':records,'recognition_errors':claims.get('rejected',[])})
        self.event('ROOM_OBJECTS_RECORDED',heading_degrees=heading,objects=records)
    def run(self,p):
        self.session=self.o.job['map_session'];self.folder=Path(self.o.job['saved_directory']);self.folder.mkdir(parents=True,exist_ok=True)
        result='VIEWPOINT_LIMIT_REACHED';failure=None;returned=False
        try:
            self.guard();self.a.stop_and_verify();self.start={k:self.nav.state()['pose'][k] for k in ('x','y','yaw')}
            with self.o.lock:self.o.job['start_pose']=self.start
            self.prepare_camera(p['camera_elevation_degrees'])
            target=self.start
            for index in range(p['max_viewpoints']):
                self.guard()
                if time.monotonic()-self.o.started>=p['max_viewpoints']*300:result='EXPLORATION_TIME_LIMIT';break
                actual={k:self.nav.state()['pose'][k] for k in ('x','y','yaw')}
                if any(math.hypot(actual['x']-v['x'],actual['y']-v['y'])<.75 for v in self.visited):raise ValueError('Measured viewpoint spacing is below 0.75 metres')
                self.visited.append(actual);self.event('ROOM_VIEWPOINT_REACHED',index=index+1,goal=target)
                self.capture(p['camera_elevation_degrees'],math.degrees(actual['yaw']))
                snap=self.snapshot()
                with self.o.lock:self.o.job['visited_viewpoints']=list(self.visited)
                if index+1>=p['max_viewpoints']:break
                target,ended=self.advance_viewpoint(snap)
                if ended:
                    result=ended;self.event('ROOM_EXPLORATION_ENDED',reason=result)
                    if ended=='VIEWPOINT_NAVIGATION_RETRY_LIMIT_REACHED':failure=ended
                    break
        except Exception as error:failure=str(error)
        finally:
            # Return on normal completion and recoverable failure only. User stop,
            # lost heartbeat, active arm or unavailable sensing must not cause motion.
            try:
                self.a.stop_and_verify();self.guard()
                if getattr(self,'arm_begun',False) and not getattr(self,'arm_verified',False):raise ValueError('Camera movement unverified; restore arm before returning')
                if hasattr(self,'start'):
                    current=self.nav.state().get('pose')
                    already=current and math.hypot(current['x']-self.start['x'],current['y']-self.start['y'])<=.15 and abs(math.atan2(math.sin(current['yaw']-self.start['yaw']),math.cos(current['yaw']-self.start['yaw'])))<=math.radians(8)
                    self.event('ROOM_ALREADY_AT_START' if already else 'ROOM_RETURN_TO_START',goal=self.start)
                    if not already:self.travel(self.start)
                    returned=True
                    self.snapshot()
                if getattr(self,'arm_verified',False):
                    self.guard();self.nav.call('arm_scan_restore',{});self.arm_verified=False
            except Exception as error:failure=(failure+'; ' if failure else '')+'Return not completed: '+str(error)
            try:self.a.stop_and_verify();self.nav.call('search_mode',{'enabled':False})
            except Exception:pass
            with self.o.lock:
                self.o.job.update(active=False,status='NEEDS_HELP' if failure else 'SUCCEEDED',vision_request=None,
                    outcome={'reason':failure or result,'returned_to_start':returned,'viewpoints':len(self.visited),'coverage':'BOUNDED_EXPLORATION_NOT_FULL_ROOM_GUARANTEE'})
                (self.folder/'mission.json').write_text(json.dumps(self.o.job,indent=2))
            self.memory.close()
