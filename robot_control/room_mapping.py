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
    def objects(self,session):
        return [json.loads(row[0]) for row in self.db.execute('SELECT record FROM objects WHERE session=?',(session,))]
    def record(self,session,capture,records):
        known={o['object_id']:o for o in self.objects(session)};used=set()
        def normalized(label):return ' '.join(re.sub(r'[^a-z0-9 ]','',label.lower()).split())
        def point_valid(rec):
            p=rec.get('point');return rec.get('localized') and isinstance(p,list) and len(p)==3 and all(type(v) in (int,float) and math.isfinite(v) for v in p)
        def bearing_agrees(p,observer):
            if not observer:return False
            angle=math.atan2(p[1]-observer['y'],p[0]-observer['x'])-observer['yaw']
            return abs(math.atan2(math.sin(angle),math.cos(angle)))<=math.radians(80)
        for rec in records:
            label=normalized(rec.get('label',''));valid=point_valid(rec);identifier=None;stamp=time.time()
            proposed=rec.get('match_object_id');old=known.get(proposed)
            if old and proposed not in used and rec.get('match_confidence',0)>=.9 and rec.get('confidence',1)>=.8:
                old_valid=point_valid(old)
                consistent=(math.dist(rec['point'],old['point'])<=.75 if valid and old_valid else
                    bearing_agrees(old['point'],rec.get('observed_from')) if old_valid else
                    bearing_agrees(rec['point'],old.get('observed_from')) if valid else False)
                if consistent:identifier=proposed;rec['identity_method']='VLM_MATCH_WITH_GEOMETRY'
                else:rec['possible_duplicate_of']=proposed;rec['identity_method']='UNCONFIRMED_MATCH'
            if identifier is None and valid:
                close=[(math.dist(rec['point'],o['point']),i) for i,o in known.items() if i not in used and point_valid(o) and normalized(o['label'])==label and math.dist(rec['point'],o['point'])<=.3]
                if close:identifier=min(close)[1];rec['identity_method']='SAME_LABEL_NEARBY_DEPTH'
            identifier=identifier or uuid.uuid4().hex;used.add(identifier);old=known.get(identifier,{})
            rec.update(object_id=identifier,last_seen=stamp)
            evidence={k:rec[k] for k in ('observation_id','image_stamp','observed_from','heading_degrees','map_id','bbox','label','localized') if k in rec}
            evidence.setdefault('observation_id',capture)
            merged={**rec,'label':old.get('label',rec['label']),'appearance':rec.get('appearance') or old.get('appearance',''),
                'aliases':sorted(set(old.get('aliases',[])+[rec['label']])),
                'observation_count':old.get('observation_count',1 if old else 0)+1,'evidence':old.get('evidence',[])+[evidence]}
            if not valid and point_valid(old):merged.update(localized=True,point=old['point'],location_source_observation_id=old.get('location_source_observation_id',old.get('observation_id')))
            elif valid:merged['location_source_observation_id']=capture
            if merged.get('localized'):merged.pop('estimated_region',None)
            point=merged.get('point') if merged.get('localized') else None
            self.db.execute('INSERT OR REPLACE INTO objects VALUES (?,?,?,?,?,?)',(identifier,session,normalized(merged['label']),json.dumps(point),stamp,json.dumps(merged)))
            self.db.execute('INSERT INTO observations(session,capture,object_id,time,record) VALUES (?,?,?,?,?)',(session,capture,identifier,stamp,json.dumps(rec)))
            known[identifier]=merged
        self.db.commit()
        return self.objects(session)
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
    def plan_leg(self,goal):
        # Live SLAM can change between candidate preview and short-leg planning.
        # Destination/path rejection is recoverable; sensor/stop errors are not.
        self.guard();self.active_leg=dict(goal)
        try:return self.a.plan(goal)
        except ValueError as error:
            self.guard()
            if str(error).startswith(('Target is in unknown space','Target is occupied',
                                      'Target is outside the known map','No safe path found',
                                      'Map changed; preview the path again')):
                from .search_executor import NavigationReplan
                self.event('ROOM_LEG_PLAN_REJECTED',goal=goal,reason=str(error))
                raise NavigationReplan(str(error)) from error
            raise

    def travel(self,g,rotation=False,one_leg=False):
        if rotation:
            self.guard();return self.travel_leg(g,self.a.plan_rotation(g))
        while True:
            self.guard();current=self.nav.state()['pose'];self.record_position(current)
            plan,leg,final=self.short_leg_plan(g,current)
            self.active_leg=leg
            self.event('ROOM_NAVIGATION_LEG',goal=leg,viewpoint=g,final_leg=final)
            self.travel_leg(leg,plan)
            self.record_position(self.nav.state()['pose'])
            if final or one_leg:return leg
            self.snapshot()  # Refresh the live map before the next leg.

    def short_leg_plan(self,goal,current):
        from .search_executor import NavigationReplan
        original=self.plan_leg(goal);last_error=None
        for length in (1.0,.75,.5,.3):
            leg,final=route_leg(original,current,goal,max_distance=length)
            if final:return original,leg,True
            try:
                for _ in range(5):
                    plan=self.plan_leg(leg)
                    shorter,fits=route_leg(plan,current,leg,max_distance=length)
                    if fits:
                        if length<1:self.event('ROOM_SHORTER_LEG_SELECTED',goal=leg,max_distance_m=length)
                        return plan,leg,False
                    leg=shorter
                last_error=NavigationReplan('Could not plan a short room-navigation leg')
            except NavigationReplan as error:last_error=error
        raise last_error

    def record_position(self,pose):
        point={k:pose[k] for k in ('x','y','yaw')}
        if not self.traveled or math.hypot(point['x']-self.traveled[-1]['x'],point['y']-self.traveled[-1]['y'])>=.2:
            self.traveled.append(point)
            with self.o.lock:self.o.job['traveled_positions']=list(self.traveled)

    def travel_leg(self,g,plan):
        self.guard()
        self.a.navigate(g,plan,None,None,'AUTO',on_pose=self.record_position)
        # Native navigation owns arrival. Mapping photographs the actual stopped
        # pose; it does not require precise docking at a viewpoint or heading.
        self.a.stop_and_verify();self.guard()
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
            try:reached=self.travel(target,one_leg=True)
            except NavigationReplan as error:
                # Native Nav2 has aborted. Confirm rest and refresh the live map
                # before planning again, including when it moved partway there.
                self.a.stop_and_verify();self.guard()
                self.failed.extend([dict(self.active_leg),dict(target)]);rejected=target
                current=self.nav.state()['pose']
                self.record_position(current)
                distance=math.hypot(current['x']-checkpoint['x'],current['y']-checkpoint['y'])
                if all(math.hypot(current['x']-v['x'],current['y']-v['y'])>=.5 for v in self.visited):
                    self.event('ROOM_PARTIAL_PROGRESS_CAPTURE',pose=current,reason=str(error))
                    return {k:current[k] for k in ('x','y','yaw')},None
                if distance>=.5:
                    failures=0;checkpoint=dict(current)
                    self.event('ROOM_NAVIGATION_PROGRESS',distance_m=distance,pose=current,consecutive_failures=0,retry_limit=limit)
                else:failures+=1
                self.event('ROOM_VIEWPOINT_NAVIGATION_FAILED',goal=target,reason=str(error),attempt=attempt,retrying=failures<limit,consecutive_failures=failures,retry_limit=limit)
                if failures<limit:snap=self.snapshot()
                continue
            return reached or target,None
        return None,'VIEWPOINT_NAVIGATION_RETRY_LIMIT_REACHED'

    def return_home(self):
        self.guard()
        current=self.nav.state()['pose']
        if math.hypot(current['x']-self.start['x'],current['y']-self.start['y'])<=.3:
            self.event('ROOM_ALREADY_AT_START',pose=current,position_tolerance_m=.3)
            return
        goal=self.start
        try:
            self.a.plan(goal)
            self.event('ROOM_RETURN_TO_START',goal=goal)
            self.travel(goal)
        except ValueError as error:
            self.guard()
            # Only planner destination errors admit a nearby known-free fallback.
            if not any(t in str(error).lower() for t in ('unknown space','occupied','no safe path')):raise
            snap=self.snapshot();meta=snap['map'];w=meta['width'];r=meta['resolution']
            ox,oy,yaw=meta['origin'];c,s=math.cos(yaw),math.sin(yaw)
            choices=[]
            for index,value in enumerate(snap['data']):
                if value!=0:continue
                x,y=(index%w+.5)*r,(index//w+.5)*r
                x,y=ox+c*x-s*y,oy+s*x+c*y
                distance=math.hypot(x-self.start['x'],y-self.start['y'])
                if distance<=.5:choices.append((distance,{'x':x,'y':y,'yaw':self.start['yaw']}))
            goal=None
            for _,candidate in sorted(choices,key=lambda item:item[0])[:40]:
                self.guard()
                try:
                    self.a.plan(candidate)
                    self.event('ROOM_RETURN_NEAR_START',goal=candidate,original_start=self.start)
                    self.travel(candidate)
                except ValueError as rejected:
                    self.guard()
                    if not any(t in str(rejected).lower() for t in ('unknown space','occupied','no safe path')):raise
                    continue
                goal=candidate;break
            if goal is None:raise ValueError('No reachable known-free return position within 0.5 m of start')
        self.guard();current=self.nav.state()['pose']
        distance=math.hypot(current['x']-self.start['x'],current['y']-self.start['y'])
        self.event('ROOM_RETURN_POSITION',pose=current,distance_from_start_m=distance)
        if distance>.65:raise ValueError('Native return ended more than 0.65 m from start')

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
        scene=self.observe_inventory();snap=self.snapshot()
        from .room_evidence import map_png
        known=self.memory.objects(self.session)
        previous=self.o.job.get('captures',[])[-3:]
        captured_map_at=time.time()
        png=map_png(snap,scene['pose'],previous,known)
        with self.o.lock:
            self.o.map_frames={k:v for k,v in self.o.map_frames.items() if k in self.o.frames}
            self.o.map_frames[scene['id']]=png
        evidence={'map':snap,'map_sampled_at':captured_map_at,'image_stamp':scene['image_stamp'],'pose':scene['pose'],'heading_degrees':math.degrees(scene['pose']['yaw'])}
        (self.folder/(scene['id']+'.map.json')).write_text(json.dumps(evidence))
        (self.folder/(scene['id']+'.map.png')).write_bytes(png)
        (self.folder/(scene['id']+'.context.map.png')).write_bytes(png)
        scene['room_context']={'map_session':self.session,'map_metadata':snap['map'],'map_sampled_at':captured_map_at,
            'image_stamp':scene['image_stamp'],'capture_pose':scene['pose'],'heading_degrees':evidence['heading_degrees'],
            'known_objects':[{k:o[k] for k in ('object_id','label','appearance','aliases','localized','point','observed_from','observation_count','possible_duplicate_of') if k in o} for o in known[-100:]],
            'previous_captures':[{k:c[k] for k in ('observation_id','pose','heading_degrees','image_stamp','objects') if k in c} for c in previous]}
        # Preserve camera evidence even if the remote recognizer never replies.
        (self.folder/(scene['id']+'.jpg')).write_bytes(self.o.frames[scene['id']])
        from .search_gateway import RecognitionError
        recognition_status='COMPLETE'
        try:claims=self.o.vision(scene,self.guard,inventory=True)
        except RecognitionError as error:
            self.guard()  # Stop/disconnect still ends the mission.
            recognition_status='INCOMPLETE'
            claims={'objects':[],'rejected':[{'reason':str(error)}]}
            self.event('ROOM_RECOGNITION_INCOMPLETE',observation_id=scene['id'],reason=str(error),continuing=True)
        records=self.inventory_records(scene,claims) if claims['objects'] else []
        for record in records:record.update(observed_from=scene['pose'],heading_degrees=evidence['heading_degrees'],map_id=scene['map_id'])
        from .room_evidence import add_landmark_regions
        add_landmark_regions(records,known)
        objects=self.memory.record(self.session,scene['id'],records)
        evidence.update(objects=records,consolidated_objects=objects,recognition_status=recognition_status,recognition_errors=claims.get('rejected',[]))
        (self.folder/(scene['id']+'.map.json')).write_text(json.dumps(evidence))
        consolidated_png=map_png(snap,scene['pose'],previous,objects)
        (self.folder/(scene['id']+'.map.png')).write_bytes(consolidated_png)
        (self.folder/(scene['id']+'.jpg')).write_bytes(self.o.frames[scene['id']])
        with self.o.lock:
            self.o.map_frames[scene['id']]=consolidated_png
            self.o.job['objects']=objects
            self.o.job['captures'].append({'observation_id':scene['id'],'pan':heading,'tilt':angle,'pose':scene['pose'],'heading_degrees':evidence['heading_degrees'],'image_stamp':scene['image_stamp'],'map_id':scene['map_id'],'map_sampled_at':captured_map_at,'map_available':True,'objects':records,'recognition_status':recognition_status,'recognition_errors':claims.get('rejected',[])})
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
                    self.return_home()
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
