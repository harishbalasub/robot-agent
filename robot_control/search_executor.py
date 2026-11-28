"""Interprets a validated LLM behavior tree using bounded sensing/navigation skills."""
import math,time,copy
from .search_geometry import validate_spec,obstacle_from_points,viewpoints,target_in_region,side_path_valid,tree_description,validate_tree
class NavigationReplan(ValueError):pass
class SearchStopped(Exception):pass
class SearchBudgetExceeded(SearchStopped):pass
class SearchExecutor:
    def __init__(self,spec,adapter,emit=lambda e:None,clock=time.monotonic,tree=None):
        self.spec=validate_spec(spec)
        if self.spec['mission_type']!='FIND_OCCLUDED_OBJECT':raise ValueError('Clarify the mission before execution')
        self.adapter=adapter;self.emit=emit;self.clock=clock;self.started=None;self.cancelled=False;self.nodes={};self.anchor=None;self.obstacle=None;self.tried=[];self.evidence=None;self.scene=None;self.candidate=None;self.plan=None;self.stationary=False;self.last_error=None;self.navigation_attempts=0;self.scan_turns=0;self.visited_goals=[];self.failed_goals=[];self.scan_goal=None;self.scan_plan=None;self.recovery_scans=0;self.consecutive_recoveries=0;self.navigation_failed=False;self.arrival_verified=False;self.native_replan_pending=False;self.iteration=0;self.tree=validate_tree(tree) if tree is not None else tree_description()
    def event(self,kind,**data):self.emit(copy.deepcopy({'type':kind,'time':time.time(),**data}))
    def guard(self):
        if self.cancelled:raise SearchStopped('Search cancelled')
        if self.clock()-self.started>=self.spec['timeout_seconds']:raise SearchBudgetExceeded('Search time budget exhausted')
        self.adapter.check_safety()
    def skill(self,name):
        if name=='OBSERVE_RGBD':
            self.scene=self.adapter.observe()
            if self.anchor is None:self.anchor=dict(self.scene['pose'])
        elif name=='RESOLVE_REFERENCE_OBSTACLE':
            self.obstacle=self.adapter.resolve_reference(self.scene,self.anchor) if hasattr(self.adapter,'resolve_reference') else obstacle_from_points(self.scene['obstacle_points'],self.anchor)
            self.event('REFERENCE_RESOLVED',anchor=self.anchor,obstacle=self.obstacle,relation='BEHIND',source='USER_PRIOR_NOT_TARGET_OBSERVATION')
        elif name=='VERIFY_TARGET':
            if not self.arrival_verified:raise SearchStopped('Target verification requires arrival at the selected viewpoint')
            evidence=self.adapter.verify_target(self.scene)
            if evidence is None:return False
            if not evidence.get('verified') or not evidence.get('point') or not target_in_region(evidence['point'],self.obstacle,self.anchor):
                self.event('TARGET_REJECTED',reason='Fresh target evidence did not match the initial behind-region');return False
            self.evidence=evidence
        elif name=='SCAN_CAMERA_ARM':
            if not self.arrival_verified:raise SearchStopped('Camera arm scan requires verified arrival')
            if not hasattr(self.adapter,'scan_camera_arm'):
                self.event('ARM_SCAN_UNAVAILABLE',reason='Adapter does not support camera arm scan');return False
            def accept(evidence):
                return bool(evidence and evidence.get('verified') and evidence.get('point') and target_in_region(evidence['point'],self.obstacle,self.anchor))
            evidence=self.adapter.scan_camera_arm(accept)
            if not accept(evidence):return False
            self.evidence=evidence
        elif name=='SELECT_VIEWPOINT':
            self.arrival_verified=False
            if not self.select_viewpoint():return False
            self.event('VIEWPOINT_SELECTED',viewpoint=self.candidate)
            self.event('NAVIGATION_TARGET_RESOLVED',skill='NAVIGATE',args=self.candidate['goal'],heading_degrees=math.degrees(self.candidate['goal']['yaw']),side=self.candidate['side'])
        elif name=='VALIDATE_PATH':
            self.plan=self.adapter.plan(self.candidate['goal'])
        elif name=='NAVIGATE':
            self.stationary=False;self.navigation_attempts+=1
            try:self.adapter.navigate(self.candidate['goal'],self.plan,self.obstacle,self.anchor,self.candidate['side'])
            except SearchStopped:raise
            except Exception as error:
                self.failed_goals.append(dict(self.candidate['goal']))
                self.navigation_failed=True
                self.native_replan_pending=isinstance(error,NavigationReplan)
                if self.native_replan_pending:self.event('REPLAN_INTERRUPT',reason=str(error),failed_goal=self.candidate['goal'],policy='STOP_SCAN_RELOCALIZE_REFRESH_REFERENCE_SELECT_NEW_VIEWPOINT')
                raise ValueError('Navigation to selected viewpoint failed: '+str(error)) from error
            self.arrival_verified=True;self.navigation_failed=False
            if self.consecutive_recoveries:self.event('RECOVERY_PROGRESS_RESET',previous_consecutive=self.consecutive_recoveries,goal=self.candidate['goal'])
            self.consecutive_recoveries=0
            self.tried.append(self.candidate['id']);self.visited_goals.append(dict(self.candidate['goal']))
        elif name=='SCAN_RELOCALIZE':
            if self.consecutive_recoveries>=3:raise SearchStopped('Three consecutive scan recoveries without reaching a viewpoint; request help')
            if len(self.visited_goals)>=self.spec['max_viewpoints']:raise SearchStopped('Viewpoint budget exhausted')
            self.recovery_scans+=1;self.consecutive_recoveries+=1;self.arrival_verified=False
            self.adapter.stop_and_verify();self.stationary=True
            self.scene=self.adapter.observe();start=dict(self.scene['pose'])
            baseline=self.adapter.map_update_count()
            self.event('RELOCALIZATION_SCAN_STARTED',heading=start['yaw'],offsets_degrees=[45,0,-45,0],consecutive_recoveries=self.consecutive_recoveries,total_recoveries=self.recovery_scans)
            for offset in (45,0,-45,0):
                self.guard();pose=self.scene['pose']
                if math.hypot(pose['x']-start['x'],pose['y']-start['y'])>.05:raise SearchStopped('Scan base drift exceeded 5 cm')
                heading=start['yaw']+math.radians(offset)
                goal={'x':pose['x'],'y':pose['y'],'yaw':math.atan2(math.sin(heading),math.cos(heading))}
                plan=self.adapter.plan_rotation(goal)
                self.event('RELOCALIZATION_SCAN_TURN',offset_degrees=offset,goal=goal)
                self.adapter.rotate(goal,plan,self.obstacle,self.anchor,self.spec['preferred_side'])
                self.scan_turns+=1;self.adapter.stop_and_verify();self.scene=self.adapter.observe()
                actual=self.scene['pose']
                if math.hypot(actual['x']-start['x'],actual['y']-start['y'])>.05 or abs(math.atan2(math.sin(actual['yaw']-heading),math.cos(actual['yaw']-heading)))>math.radians(5):raise SearchStopped('Scan turn did not reach its measured stationary heading')
            self.adapter.wait_for_map_localization(baseline)
            self.scene=self.adapter.observe()
            from .search_geometry import selected_obstacle
            self.obstacle=selected_obstacle(self.scene['obstacle_points'],self.anchor,{'obstacle':self.obstacle,'anchor':self.anchor})
            self.candidate=None;self.plan=None;self.stationary=True
            self.event('RELOCALIZATION_SCAN_COMPLETED',pose=self.scene['pose'],reference=self.obstacle)
        elif name=='SELECT_SCAN_HEADING':
            if self.scan_turns>=3:return False
            self.adapter.stop_and_verify();self.stationary=True
            self.scene=self.adapter.observe()
            direction=1 if self.spec['preferred_side']=='LEFT' else -1
            if self.spec['preferred_side']=='AUTO' and self.scan_turns>0:direction=1
            pose=self.scene['pose'];angle=direction*math.radians(30)
            self.scan_goal={'x':pose['x'],'y':pose['y'],'yaw':math.atan2(math.sin(pose['yaw']+angle),math.cos(pose['yaw']+angle))}
            self.event('SCAN_SELECTED',turn=self.scan_turns+1,relative_degrees=direction*30,goal=self.scan_goal)
        elif name=='VALIDATE_ROTATION':
            self.scan_plan=self.adapter.plan_rotation(self.scan_goal)
        elif name=='ROTATE_RELATIVE':
            self.scan_turns+=1;self.stationary=False
            self.adapter.rotate(self.scan_goal,self.scan_plan,self.obstacle,self.anchor,self.spec['preferred_side'])
            self.adapter.stop_and_verify();self.stationary=True
            self.event('SCAN_COMPLETED',turn=self.scan_turns,goal=self.scan_goal)
        elif name=='STOP_AND_VERIFY_STATIONARY':self.adapter.stop_and_verify();self.stationary=True
        elif name=='REPORT_WITH_EVIDENCE':
            if not self.evidence or not self.stationary:raise ValueError('Completion requires target evidence and verified stationary feedback')
            self.event('TARGET_VERIFIED',evidence=self.evidence)
        else:raise ValueError('Unsupported robot skill')
        return True
    def select_viewpoint(self):
        if len(self.visited_goals)>=self.spec['max_viewpoints']:return False
        if hasattr(self.adapter,'select_viewpoint'):
            self.adapter.stop_and_verify();self.stationary=True
            while True:
                goal=self.adapter.select_viewpoint(self.scene,self.obstacle,self.anchor)
                self.guard()
                try:plan=self.adapter.plan(goal)
                except SearchStopped:raise
                except Exception as error:
                    self.event('HUMAN_VIEWPOINT_REJECTED',goal=goal,reason=str(error));continue
                self.candidate={'id':'human_viewpoint_'+str(self.navigation_attempts+1),'side':self.spec['preferred_side'],'phase':'HUMAN_SELECTED','goal':goal,'source':'EXPLICIT_HUMAN_CHOICE'}
                self.plan=plan
                return True
        candidates=viewpoints(self.obstacle,self.anchor,self.spec['preferred_side'],current_pose=self.scene['pose'],adaptive=True)
        here=self.scene['pose']
        candidates.sort(key=lambda c:(0 if c.get('phase')==('REVEAL' if self.visited_goals else 'STAGING') else 1,math.hypot(c['goal']['x']-here['x'],c['goal']['y']-here['y'])))
        for candidate in candidates:
            self.guard();goal=candidate['goal']
            if not self.visited_goals and (candidate.get('phase')!='STAGING' or math.hypot(goal['x']-here['x'],goal['y']-here['y'])>.85):continue
            if any(math.hypot(goal['x']-g['x'],goal['y']-g['y'])<.15 for g in self.visited_goals+self.failed_goals):continue
            try:
                plan=self.adapter.plan(goal);self.guard()
                self.candidate={**candidate,'id':candidate['id']+'_round_'+str(self.iteration)};self.plan=plan;return True
            except (SearchStopped,SearchBudgetExceeded):raise
            except Exception as error:
                self.last_error=str(error);self.event('VIEWPOINT_REJECTED',iteration=self.iteration,viewpoint=candidate['id'],goal=goal,reason=str(error))
        return False
    def search(self,node):
        # Repeat the actual BT children with fresh sensing; navigation/scan budgets are separate.
        stationary_rounds=0
        for iteration in range(1,self.spec['max_viewpoints']*4+1):
            self.iteration=iteration;self.guard()
            def reset(n):
                self.nodes[n['id']]='IDLE'
                for child in n.get('children',[]):reset(child)
            for child in node['children']:reset(child)
            before=(self.navigation_attempts,self.scan_turns)
            self.event('SEARCH_ITERATION',iteration=iteration,navigation_attempts=self.navigation_attempts,scan_turns=self.scan_turns,visited=self.tried)
            self.last_error=None
            if all(self.tick(child) for child in node['children']):return True
            self.adapter.stop_and_verify();self.stationary=True
            if self.navigation_failed:raise SearchStopped('Navigation failed after bounded viewpoint recovery attempts: '+str(self.last_error or 'No verified arrival'))
            if before==(self.navigation_attempts,self.scan_turns):
                stationary_rounds+=1
                if stationary_rounds>=2:break
                if hasattr(self.adapter,'wait'):self.adapter.wait(.5)
                self.event('REPLAN_INTERRUPT',iteration=iteration,reason=self.last_error or 'No validated action yet',policy='REFRESH_RGBD_AND_MAP_THEN_REPLAN')
            else:
                stationary_rounds=0
                self.event('REPLAN_INTERRUPT',iteration=iteration,reason=self.last_error or 'Target not yet verified',policy='REFRESH_RGBD_AND_SELECT_NEW_ACTION')
            if len(self.visited_goals)>=self.spec['max_viewpoints']:break
        self.last_error=self.last_error or 'Adaptive search exhausted safe viewpoints/scan turns; no fresh target evidence'
        return False
    def tick(self,node):
        self.guard();identifier=node['id'];self.nodes[identifier]='RUNNING';self.event('BT_NODE',node=identifier,status='RUNNING')
        try:
            if node['type']=='Sequence':ok=all(self.tick(c) for c in node['children'])
            elif node['type']=='Fallback':ok=any(self.tick(c) for c in node['children'])
            elif node['type']=='BoundedSearch':ok=self.search(node)
            elif node['type']=='Action':ok=self.skill(node['skill'])
            else:raise ValueError('Unsupported behavior-tree node type')
            self.guard();self.nodes[identifier]='SUCCESS' if ok else 'FAILURE';self.event('BT_NODE',node=identifier,status=self.nodes[identifier]);return ok
        except (SearchStopped,SearchBudgetExceeded):
            self.nodes[identifier]='FAILURE';self.event('BT_NODE',node=identifier,status='FAILURE');raise
        except Exception as error:
            self.last_error=str(error);self.nodes[identifier]='FAILURE';self.event('BT_NODE',node=identifier,status='FAILURE',reason=str(error));return False
    def run(self):
        self.started=self.clock();self.event('SEARCH_STARTED',spec=self.spec)
        try:
            if not self.tick(self.tree):raise SearchStopped(self.last_error or 'Target not found within the viewpoint budget')
            self.event('SEARCH_SUCCEEDED',visited=self.tried,evidence=self.evidence)
            return {'status':'SUCCEEDED','evidence':self.evidence,'visited':self.tried,'navigation_attempts':self.navigation_attempts,'scan_turns':self.scan_turns,'iterations':self.iteration}
        except Exception as error:
            self.nodes[self.tree['id']]='FAILURE';self.nodes['safe_stop']='RUNNING'
            try:self.adapter.stop_and_verify();self.nodes['safe_stop']='SUCCESS'
            except Exception as stop_error:
                self.nodes['safe_stop']='FAILURE';self.event('STOP_UNVERIFIED',reason=str(stop_error));self.event('SEARCH_FAILED',reason=str(error),stop_verified=False)
                return {'status':'STOP_UNVERIFIED','reason':str(error),'visited':self.tried,'navigation_attempts':self.navigation_attempts,'scan_turns':self.scan_turns,'iterations':self.iteration}
            status='CANCELLED' if self.cancelled else 'NEEDS_HELP';self.event('SEARCH_FAILED',reason=str(error),stop_verified=True)
            return {'status':status,'reason':str(error),'visited':self.tried,'navigation_attempts':self.navigation_attempts,'scan_turns':self.scan_turns,'iterations':self.iteration}
