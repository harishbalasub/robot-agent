"""Pure checks shared by gateway and the onboard navigation adapter."""
import math,time

def goal(value):
    if not isinstance(value,dict) or set(value)!={'x','y','yaw'}:raise ValueError('A map goal requires x, y and yaw')
    if any(type(value[k]) not in (int,float) or not math.isfinite(value[k]) for k in value):raise ValueError('Goal coordinates must be finite numbers')
    if max(abs(value['x']),abs(value['y']))>1000:raise ValueError('Goal outside supported map range')
    return {k:float(value[k]) for k in ['x','y','yaw']}

def map_cell(target,metadata):
    dx=target['x']-metadata['origin'][0];dy=target['y']-metadata['origin'][1];angle=metadata['origin'][2];r=metadata['resolution']
    return math.floor((math.cos(angle)*dx+math.sin(angle)*dy)/r),math.floor((-math.sin(angle)*dx+math.cos(angle)*dy)/r)

def require_free_goal(target,metadata,data):
    x,y=map_cell(target,metadata)
    if not(0<=x<metadata['width'] and 0<=y<metadata['height']):raise ValueError('Target is outside the known map')
    occupancy=data[y*metadata['width']+x]
    if occupancy<0:raise ValueError('Target is in unknown space; map this area first')
    if occupancy>=50:raise ValueError('Target is occupied; select free space')

def require_preview(preview,token,map_id,pose,now,max_age=30):
    if not preview or token!=preview['token']:raise ValueError('Preview this target before navigating')
    if preview['map_id']!=map_id:raise ValueError('Map changed; preview the path again')
    if now-preview['created']>max_age:raise ValueError('Path preview expired; preview again')
    if math.hypot(pose['x']-preview['start']['x'],pose['y']-preview['start']['y'])>.15:raise ValueError('Robot moved; preview the path again')


def path_is_free(points,metadata,data,start_clearance=0):
    try:
        for a,b in zip(points,points[1:]):
            steps=max(1,math.ceil(math.hypot(b[0]-a[0],b[1]-a[1])/(metadata['resolution']/2)))
            for i in range(steps+1):
                target={'x':a[0]+(b[0]-a[0])*i/steps,'y':a[1]+(b[1]-a[1])*i/steps}
                x,y=map_cell(target,metadata)
                # Nav2 clears the current robot footprint, which LiDAR cannot see.
                if 0<=x<metadata['width'] and 0<=y<metadata['height'] and data[y*metadata['width']+x]<0 and math.hypot(target['x']-points[0][0],target['y']-points[0][1])<start_clearance:continue
                require_free_goal(target,metadata,data)
        return len(points)>1
    except ValueError:return False

def footprint_path_free(points,metadata,data,radius):
    """Conservative circular footprint; test cell areas, not point samples."""
    if radius<=0 or not path_is_free(points,metadata,data,radius):return False
    step=metadata['resolution'];angle=metadata['origin'][2]
    def local(p):
        dx=p[0]-metadata['origin'][0];dy=p[1]-metadata['origin'][1]
        return math.cos(angle)*dx+math.sin(angle)*dy,-math.sin(angle)*dx+math.cos(angle)*dy
    start=local(points[0]);epsilon=1e-9
    # Expand by half a sampling interval so intervening swept space is covered.
    swept_radius=radius+step/4
    for a,b in zip(points,points[1:]):
        count=max(1,math.ceil(math.hypot(b[0]-a[0],b[1]-a[1])/(step/2)))
        for i in range(count+1):
            cx,cy=local([a[0]+(b[0]-a[0])*i/count,a[1]+(b[1]-a[1])*i/count])
            for x in range(math.floor((cx-swept_radius)/step),math.floor((cx+swept_radius)/step)+1):
                for y in range(math.floor((cy-swept_radius)/step),math.floor((cy+swept_radius)/step)+1):
                    dx=max(x*step-cx,0,cx-(x+1)*step);dy=max(y*step-cy,0,cy-(y+1)*step)
                    if dx*dx+dy*dy>swept_radius*swept_radius+epsilon:continue
                    if not 0<=x<metadata['width'] or not 0<=y<metadata['height']:return False
                    occupied=data[y*metadata['width']+x]
                    if occupied>=50:return False
                    if occupied<0:
                        # Only the already occupied initial robot area may be unknown.
                        farthest=max(math.hypot(px-start[0],py-start[1]) for px in (x*step,(x+1)*step) for py in (y*step,(y+1)*step))
                        if farthest>radius+epsilon:return False
    return True

def polygon_route_check(poses,metadata,data,footprint,padding=.01,allow_unknown_margin=False):
    """Check the configured convex Nav2 footprint, including turns, against cells.

    Unknown cells already intersecting the initial body are not new exploration.
    Occupied cells are never exempt. Returns the first rejection for inspection.
    """
    if not poses or len(footprint)<3:return {'valid':False,'reason':'Missing route poses or footprint'}
    r=metadata['resolution'];angle=metadata['origin'][2];origin=metadata['origin'];radius=max(math.hypot(*p) for p in footprint)
    def polygon(pose,extra):
        c=math.cos(pose['yaw']);s=math.sin(pose['yaw']);result=[]
        # This adapter's configured footprint is an axis-aligned body rectangle.
        lo=[min(p[i] for p in footprint)-extra for i in (0,1)];hi=[max(p[i] for p in footprint)+extra for i in (0,1)]
        for x,y in [(lo[0],lo[1]),(hi[0],lo[1]),(hi[0],hi[1]),(lo[0],hi[1])]:
            dx=pose['x']+c*x-s*y-origin[0];dy=pose['y']+s*x+c*y-origin[1]
            result.append([math.cos(angle)*dx+math.sin(angle)*dy,-math.sin(angle)*dx+math.cos(angle)*dy])
        return result
    def overlaps(poly,x,y):
        square=[(x*r,y*r),((x+1)*r,y*r),((x+1)*r,(y+1)*r),(x*r,(y+1)*r)]
        axes=[(1,0),(0,1)]+[(poly[(i+1)%4][1]-poly[i][1],poly[i][0]-poly[(i+1)%4][0]) for i in (0,1)]
        for ax,ay in axes:
            a=[p[0]*ax+p[1]*ay for p in poly];b=[p[0]*ax+p[1]*ay for p in square]
            if max(a)<min(b)-1e-10 or max(b)<min(a)-1e-10:return False
        return True
    def cells(poly):
        for x in range(math.floor(min(p[0] for p in poly)/r),math.floor(max(p[0] for p in poly)/r)+1):
            for y in range(math.floor(min(p[1] for p in poly)/r),math.floor(max(p[1] for p in poly)/r)+1):
                if overlaps(poly,x,y):yield x,y
    initial=set(cells(polygon(poses[0],padding+r/4)));samples=[poses[0]];unknown_margin=set()
    if allow_unknown_margin:
        for a,b in zip(poses,poses[1:]):
            count=max(1,math.ceil(math.hypot(b['x']-a['x'],b['y']-a['y'])/(r/2)))
            for i in range(count+1):
                target={'x':a['x']+(b['x']-a['x'])*i/count,'y':a['y']+(b['y']-a['y'])*i/count};x,y=map_cell(target,metadata)
                if not(0<=x<metadata['width'] and 0<=y<metadata['height']):return {'valid':False,'reason':'Route centerline is outside map'}
                value=data[y*metadata['width']+x]
                if value>=50 or value<0 and (x,y) not in initial:return {'valid':False,'reason':'Route centerline is occupied or unknown','cell':[x,y]}

    for a,b in zip(poses,poses[1:]):
        delta=math.atan2(math.sin(b['yaw']-a['yaw']),math.cos(b['yaw']-a['yaw']))
        count=max(1,math.ceil((math.hypot(b['x']-a['x'],b['y']-a['y'])+radius*abs(delta))/(r/4)))
        for i in range(1,count+1):samples.append({'x':a['x']+(b['x']-a['x'])*i/count,'y':a['y']+(b['y']-a['y'])*i/count,'yaw':a['yaw']+delta*i/count})
    # Expansion covers motion between samples, rather than testing just waypoints.
    for index,pose in enumerate(samples):
        for x,y in cells(polygon(pose,padding+r/4)):
            outside=not(0<=x<metadata['width'] and 0<=y<metadata['height'])
            value=-1 if outside else data[y*metadata['width']+x]
            if value<0 and not outside and (x,y) not in initial:unknown_margin.add((x,y))
            reason='outside map' if outside else 'occupied' if value>=50 else 'unknown' if value<0 and (x,y) not in initial and not allow_unknown_margin else None
            if reason:
                gx=(x+.5)*r;gy=(y+.5)*r;wx=origin[0]+math.cos(angle)*gx-math.sin(angle)*gy;wy=origin[1]+math.sin(angle)*gx+math.cos(angle)*gy;dx=wx-pose['x'];dy=wy-pose['y']
                return {'valid':False,'reason':reason,'cell':[x,y],'cell_world':[wx,wy],'cell_in_body':[math.cos(pose['yaw'])*dx+math.sin(pose['yaw'])*dy,-math.sin(pose['yaw'])*dx+math.cos(pose['yaw'])*dy],'sample':index,'pose':pose,'model':'configured rectangular Nav2 footprint with swept turns'}
    return {'valid':True,'samples':len(samples),'unknown_margin_cells':len(unknown_margin),'unknown_policy':'known-free route centerline; peripheral unknown handled by live local costmap and clearance review' if allow_unknown_margin else 'strict whole footprint known space','model':'configured rectangular Nav2 footprint with swept turns'}


def costmap_obstacles(values):
    """Nav2 OccupancyGrid: lethal=100, unknown=-1, inflation costs=1..99."""
    return [100 if value==100 else -1 if value<0 else 0 for value in values]

def require_scan_goal(current,target):
    target=goal(target)
    delta=abs(math.atan2(math.sin(target['yaw']-current['yaw']),math.cos(target['yaw']-current['yaw'])))
    if math.hypot(target['x']-current['x'],target['y']-current['y'])>.03 or delta>math.radians(46):raise ValueError('A scan turn must stay in place and be at most 45 degrees')
    return target

def gated_velocity(x,y,angular,max_linear,max_angular,search=False,rotation_only=False,forward_only=False):
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in (x,y,angular,max_linear,max_angular)):raise ValueError('Finite controller velocities required')
    if search and forward_only and not rotation_only and (abs(y)>.001 or x<-.001):raise ValueError('Search controller requested sideways or reverse travel; stopping')
    limit=max_linear
    if rotation_only:return [0.,0.,max(-min(max_angular,.15),min(min(max_angular,.15),angular))]
    scale=min(1.,limit/max(math.hypot(x,y),1e-9))
    return [x*scale,y*scale,max(-max_angular,min(max_angular,angular))]


def search_route_poses(poses,rotation_only=False):
    """Forward-only polyline: turn in place, drive each leg, face the target."""
    if not poses:return []
    if rotation_only:return [dict(p) for p in poses]
    points=[dict(poses[0])]
    for p in poses[1:-1]:
        if math.hypot(p['x']-points[-1]['x'],p['y']-points[-1]['y'])>=.025:points.append(dict(p))
    last=dict(poses[-1])
    if math.hypot(last['x']-points[-1]['x'],last['y']-points[-1]['y'])>1e-6:points.append(last)
    route=[dict(points[0])]
    for a,b in zip(points,points[1:]):
        heading=math.atan2(b['y']-a['y'],b['x']-a['x'])
        route.extend([{**a,'yaw':heading},{**b,'yaw':heading}])
    route.append(last)
    return route


def forward_route_check(poses,metadata,data,footprint,rotation_only=False):
    """Global grid headings are not controller trajectories for a holonomic base.

    Pure scans have an enforced in-place trajectory and can be swept exactly.
    Translation sweeps forward travel legs, corner turns and the final observation turn;
    the configured DWB ObstacleFootprint critic checks the executed trajectories.
    """
    if rotation_only:return polygon_route_check(poses,metadata,data,footprint,.01,allow_unknown_margin=True)
    if not poses:return {'valid':False,'reason':'Missing route'}
    for label,pose in [('start',poses[0]),('goal',poses[-1])]:
        checked=polygon_route_check([pose],metadata,data,footprint,.01,allow_unknown_margin=True)
        if not checked['valid']:return {**checked,'stage':label}
    # Use the same forward-only path/turn poses sent to the path follower.
    # Grid-planner waypoint yaws are not commands; route and turns need clearance.
    transit=search_route_poses(poses)
    checked=polygon_route_check(transit,metadata,data,footprint,.01,allow_unknown_margin=True)
    return {**checked,'stage':'transit_and_destination_turn','model':'swept forward travel, corner turns and destination rotation; live Nav2 ObstacleFootprint checks actual trajectories','trajectory_checker':'DWB ObstacleFootprint'}


def nav2_route_check(poses,metadata,data,footprint,rotation_only=False,motion_profile='LEGACY_NAV2'):
    if motion_profile=='FORWARD_ONLY' or rotation_only:return forward_route_check(poses,metadata,data,footprint,rotation_only)
    if motion_profile!='LEGACY_NAV2':raise ValueError('Unknown navigation motion profile')
    if not poses:return {'valid':False,'reason':'Missing route'}
    # Earlier app policy: NavFn grid headings are not enforced corner turns.
    center_check=polygon_route_check(poses,metadata,data,footprint,.01,allow_unknown_margin=True)
    if not center_check['valid'] and str(center_check.get('reason','')).startswith('Route centerline'):return center_check
    for label,pose in [('start',poses[0]),('goal',poses[-1])]:
        checked=polygon_route_check([pose],metadata,data,footprint,.01,allow_unknown_margin=True)
        if not checked['valid']:return {**checked,'stage':label}
    return {'valid':True,'model':'earlier Nav2 policy: known-free route centres and endpoint footprints; DWB checks actual swept trajectories','unknown_margin_cells':center_check.get('unknown_margin_cells'),'trajectory_checker':'DWB ObstacleFootprint'}

def verified_action_arrival(state,goal,action_id,position_tolerance=.05,heading_tolerance_degrees=5):
    """A previous action's cached ARRIVED is never evidence for this destination."""
    if not action_id or state.get('action_id')!=action_id or state.get('status')!='ARRIVED':return False
    if state.get('active') or state.get('navigation_pending') or state.get('cancel_pending'):return False
    pose=state.get('pose');age=state.get('connection_age_seconds')
    if not pose or age is None or not 0<=age<2 or not 0<=pose.get('age_seconds',float('inf'))<1.5:return False
    try:
        values=[pose[k] for k in ('x','y','yaw')]+[goal[k] for k in ('x','y','yaw')]
        if not all(math.isfinite(v) for v in values):return False
        return math.hypot(pose['x']-goal['x'],pose['y']-goal['y'])<=position_tolerance and abs(math.atan2(math.sin(pose['yaw']-goal['yaw']),math.cos(pose['yaw']-goal['yaw'])))<=math.radians(heading_tolerance_degrees)
    except (KeyError,TypeError):return False
