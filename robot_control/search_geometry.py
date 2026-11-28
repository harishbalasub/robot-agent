"""Geometry and strict contracts for bounded occluded-object search; no ROS imports."""
import math

SPEC_KEYS={'mission_type','target','relation','reference','preferred_side','max_viewpoints','timeout_seconds','clarification'}
def validate_spec(s):
    if not isinstance(s,dict) or set(s)!=SPEC_KEYS:raise ValueError('Incomplete search mission specification')
    if s['mission_type'] not in ('FIND_OCCLUDED_OBJECT','CLARIFY','UNSUPPORTED'):raise ValueError('Unsupported mission type')
    if not isinstance(s['clarification'],str) or len(s['clarification'])>1000:raise ValueError('Invalid clarification')
    if s['mission_type']!='FIND_OCCLUDED_OBJECT':return dict(s)
    if s['target']!='RED_CUBE' or s['relation']!='BEHIND' or s['reference']!='OBSTACLE_AHEAD':raise ValueError('Supported search: red cube behind the obstacle ahead')
    if s['preferred_side'] not in ('AUTO','LEFT','RIGHT'):raise ValueError('Invalid search side')
    if type(s['max_viewpoints']) is not int or not 1<=s['max_viewpoints']<=3:raise ValueError('Viewpoint budget must be 1–3')
    if type(s['timeout_seconds']) is not int or not 30<=s['timeout_seconds']<=180:raise ValueError('Time budget must be 30–180 seconds')
    return dict(s)

def local(point,anchor):
    dx=point[0]-anchor['x'];dy=point[1]-anchor['y'];a=anchor['yaw']
    return [math.cos(a)*dx+math.sin(a)*dy,-math.sin(a)*dx+math.cos(a)*dy]
def world(point,anchor):
    a=anchor['yaw'];return [anchor['x']+math.cos(a)*point[0]-math.sin(a)*point[1],anchor['y']+math.sin(a)*point[0]+math.cos(a)*point[1]]
def angle_error(a,b):return abs(math.atan2(math.sin(a-b),math.cos(a-b)))
def obstacle_candidates(points,anchor):
    """Cluster measured non-floor depth points in initial robot XY, not language guesses."""
    cells={}
    for p in points:
        x,y=local(p,anchor)
        if .2<x<2.5 and abs(y)<.8:
            key=(math.floor(x/.07),math.floor(y/.07));cells.setdefault(key,[]).append([x,y])
    groups=[];remaining=set(cells)
    while remaining:
        start=remaining.pop();todo=[start];group=[]
        while todo:
            c=todo.pop();group.extend(cells[c])
            for dx in (-1,0,1):
                for dy in (-1,0,1):
                    n=(c[0]+dx,c[1]+dy)
                    if n in remaining:remaining.remove(n);todo.append(n)
        if len(group)<20:continue
        bounds=[min(p[0] for p in group),max(p[0] for p in group),min(p[1] for p in group),max(p[1] for p in group)]
        if bounds[1]-bounds[0]>1.5 or bounds[3]-bounds[2]>1.5:continue
        # The reference must intersect a forward corridor, not merely be somewhere nearby.
        if bounds[2]>.35 or bounds[3]<-.35:continue
        groups.append({'bounds':bounds,'points':len(group),'distance':bounds[0]})
    groups.sort(key=lambda g:(g['distance'],g['bounds'][2],g['bounds'][3],g['bounds'][1]))
    if not groups:raise ValueError('No distinct obstacle ahead could be localized from depth; clarify the reference')
    return groups

def obstacle_from_points(points,anchor):
    groups=obstacle_candidates(points,anchor)
    if len(groups)>1 and groups[1]['distance']-groups[0]['distance']<.3:raise ValueError('Multiple obstacles ahead could match; clarify the reference')
    return groups[0]

def selected_obstacle(points,anchor,selection):
    if not selection:return obstacle_from_points(points,anchor)
    old=selection['obstacle']['bounds'];old_center=world([(old[0]+old[1])/2,(old[2]+old[3])/2],selection['anchor']);matches=[]
    for candidate in obstacle_candidates(points,anchor):
        b=candidate['bounds'];center=world([(b[0]+b[1])/2,(b[2]+b[3])/2],anchor);distance=math.hypot(center[0]-old_center[0],center[1]-old_center[1])
        if distance<.15 and abs((b[1]-b[0])-(old[1]-old[0]))<.15 and abs((b[3]-b[2])-(old[3]-old[2]))<.15:matches.append((distance,candidate))
    matches.sort(key=lambda pair:pair[0])
    if not matches or len(matches)>1 and matches[1][0]-matches[0][0]<.04:raise ValueError('Selected obstacle changed or is no longer distinct; refresh obstacle choices')
    return matches[0][1]
def viewpoints(obstacle,anchor,preferred='AUTO',clearance=.65,current_pose=None,adaptive=False):
    xmin,xmax,ymin,ymax=obstacle['bounds'];look=[xmax+.5,(ymin+ymax)/2];result=[]
    for side,sign in [('RIGHT',-1),('LEFT',1)]:
        if preferred not in ('AUTO',side):continue
        y=ymin-clearance if sign<0 else ymax+clearance
        # Side viewpoints remain beside the measured obstacle; never assume unseen floor is clear.
        for x in [max(.15,xmin-.2),(xmin+xmax)/2]:
            p=world([x,y],anchor);heading=anchor['yaw']+(math.pi/2 if side=='RIGHT' else -math.pi/2)
            result.append({'id':f'{side.lower()}_{len(result)+1}','side':side,'goal':{'x':p[0],'y':p[1],'yaw':math.atan2(math.sin(heading),math.cos(heading))}})
    if adaptive:
        here=local([current_pose['x'],current_pose['y']],anchor) if current_pose else [0,0]
        for side,sign in [('RIGHT',-1),('LEFT',1)]:
            if preferred not in ('AUTO',side):continue
            for x,margin in [(min(here[0],max(.05,xmin-.45)),.65),(max(.15,xmin-.2),.85),(max(.15,xmin-.2),.5)]:
                y=ymin-margin if sign<0 else ymax+margin;p=world([x,y],anchor);heading=anchor['yaw']+(math.pi/2 if side=='RIGHT' else -math.pi/2)
                result.append({'id':f'{side.lower()}_adaptive_{len(result)+1}','side':side,'goal':{'x':p[0],'y':p[1],'yaw':math.atan2(math.sin(heading),math.cos(heading))}})
        # A short first step beside the obstacle, before attempting to reveal its far side.
        for side,sign in [('RIGHT',-1),('LEFT',1)]:
            if preferred not in ('AUTO',side):continue
            for x in (.05,max(.25,min(.4,xmin-.2))):
                for margin in (.35,.55):
                    y=ymin-margin if sign<0 else ymax+margin;p=world([x,y],anchor)
                    result.append({'id':side.lower()+'_near_staging_'+str(len(result)),'side':side,'phase':'STAGING','goal':{'x':p[0],'y':p[1],'yaw':anchor['yaw']}})
        for candidate in result:
            candidate['phase']='STAGING';candidate['goal']['yaw']=anchor['yaw']
        # A side staging pose cannot reveal the occluded region by itself. Offer
        # destinations past the measured far edge, subject to the same live checks.
        for side,sign in [('RIGHT',-1),('LEFT',1)]:
            if preferred not in ('AUTO',side):continue
            for offset in (.35,.65):
                x=xmax+offset;y=ymin-clearance if sign<0 else ymax+clearance
                p=world([x,y],anchor)
                heading=anchor['yaw']+math.atan2(look[1]-y,look[0]-x)
                result.append({'id':f'{side.lower()}_beyond_{int(offset*100)}','side':side,'phase':'REVEAL','goal':{'x':p[0],'y':p[1],'yaw':math.atan2(math.sin(heading),math.cos(heading))}})
    return result

def target_in_region(point,obstacle,anchor):
    x,y=local(point,anchor);xmin,xmax,ymin,ymax=obstacle['bounds']
    return xmax+.03<=x<=xmax+2.0 and ymin-1.0<=y<=ymax+1.0

def side_path_valid(path,obstacle,anchor,side,clearance=.35):
    xmin,xmax,ymin,ymax=obstacle['bounds']
    for p in path:
        x,y=local(p,anchor)
        if xmin<=x<=xmax:
            if side=='RIGHT' and y>ymin-clearance:return False
            if side=='LEFT' and y<ymax+clearance:return False
    return True

def tree_description():
    def action(identifier,skill,**extra):return {'id':identifier,'type':'Action','skill':skill,**extra}
    def visit(suffix=''):
        return {'id':'visit'+suffix,'type':'Sequence','children':[
          action('select'+suffix,'SELECT_VIEWPOINT',parameters={'selection':'User selects orange map target and heading; explicit confirmation required on every invocation'}),action('plan'+suffix,'VALIDATE_PATH'),
          action('navigate'+suffix,'NAVIGATE',parameters={'destination':'selected map x/y','heading':'selected viewpoint heading','execution':'Nav2; verify measured arrival before target checks'})]}
    return {'id':'search','type':'Sequence','children':[
      action('observe','OBSERVE_RGBD'),action('resolve','RESOLVE_REFERENCE_OBSTACLE'),
      {'id':'viewpoints','type':'BoundedSearch','parameters':{'max_reached_viewpoints':'mission max_viewpoints (1–3)','max_attempts_per_viewpoint':4,'deadline':'mission timeout (30–180 seconds)'},'children':[
        action('refresh_scene','OBSERVE_RGBD'),
        {'id':'reach_viewpoint','type':'Fallback','children':[
          visit(),*[{'id':'recover_and_reselect_'+str(i),'type':'Sequence','children':[
            action('scan_relocalize_'+str(i),'SCAN_RELOCALIZE',parameters={'heading_offsets_degrees':[45,0,-45,0],'reference':'heading at recovery start','translation':'disabled','max_consecutive_recoveries':3,'reset':'verified arrival at a selected viewpoint','completion':'fresh map update and stable localization; never assume recovery'}),visit('_after_scan_'+str(i))]} for i in range(1,4)]]},
        action('observe_again','OBSERVE_RGBD'),{'id':'find_from_viewpoint','type':'Fallback','children':[action('verify_again','VERIFY_TARGET'),action('arm_scan','SCAN_CAMERA_ARM',parameters={'offsets_degrees':[[0,20],[30,20],[-30,20]],'positive_pan':'left','capture':'after measured settling at every pose','finish':'restore measured initial pose before navigation'})]}]},
      action('stop','STOP_AND_VERIFY_STATIONARY'),action('report','REPORT_WITH_EVIDENCE')],
      'on_failure':action('safe_stop','STOP_AND_REQUEST_HELP')}

def flatten_tree(tree):
    nodes=[]
    def visit(n):
        kids=n.get('children',[]);nodes.append({'id':n['id'],'type':n['type'],'skill':n.get('skill','NONE'),'children':[c['id'] for c in kids]})
        for c in kids:visit(c)
    visit(tree);return {'root':tree['id'],'nodes':nodes}

def validate_tree(proposal):
    """Accept an LLM proposal only if its semantics match the bounded skill contract."""
    import re
    if not isinstance(proposal,dict) or set(proposal)!={'root','nodes'} or not isinstance(proposal['nodes'],list) or not 1<=len(proposal['nodes'])<=60:raise ValueError('Invalid behavior-tree proposal')
    nodes={}
    for n in proposal['nodes']:
        if not isinstance(n,dict) or set(n)!={'id','type','skill','children'} or not isinstance(n['id'],str) or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]{0,40}',n['id']) or n['id'] in nodes:raise ValueError('Behavior-tree node IDs must be unique safe labels')
        if not isinstance(n['children'],list) or any(not isinstance(c,str) for c in n['children']):raise ValueError('Invalid behavior-tree child list')
        nodes[n['id']]=n
    used=set()
    def expand(identifier,expected):
        if identifier in used or identifier not in nodes:raise ValueError('Behavior tree has a cycle, shared child or missing node')
        used.add(identifier);n=nodes[identifier]
        if n['type']!=expected['type'] or n['skill']!=expected.get('skill','NONE') or len(n['children'])!=len(expected.get('children',[])):raise ValueError('Behavior tree violates the observe/verify/bounded-search/stop contract')
        return {'id':identifier,'type':n['type'],**({'skill':n['skill']} if n['skill']!='NONE' else {}),'children':[expand(c,e) for c,e in zip(n['children'],expected.get('children',[]))]}
    root=expand(proposal['root'],tree_description())
    if len(used)!=len(nodes):raise ValueError('Behavior tree contains unreachable nodes')
    
    parameters={}
    def collect(n):
        if 'parameters' in n:parameters[n.get('skill',n['type'])]=n['parameters']
        for child in n.get('children',[]):collect(child)
    collect(tree_description())
    def describe(n):
        key=n.get('skill',n['type'])
        if key in parameters:n['parameters']=parameters[key]
        for child in n.get('children',[]):describe(child)
    describe(root);root['on_failure']=tree_description()['on_failure'];return root
