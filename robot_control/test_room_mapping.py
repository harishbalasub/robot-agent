import json, math, tempfile, unittest
from pathlib import Path
from unittest.mock import patch, Mock
from .room_mapping import candidates, validate_parameters, ObjectMemory, RoomMapper,route_leg

class MappingTests(unittest.TestCase):
    def retry_mapper(self):
        m=object.__new__(RoomMapper);m.nav=Mock();m.a=Mock();m.guard=Mock();m.event=Mock();m.snapshot=Mock(return_value={'fresh':True})
        m.nav.state.return_value={'pose':{'x':0,'y':0,'yaw':0}};m.visited=[{'x':0,'y':0,'yaw':0}];m.failed=[];m.traveled=[];m.record_position=Mock();m.travel=Mock()
        return m
    def test_leg_uses_route_distance_and_follows_corner(self):
        goal={'x':2,'y':.6,'yaw':-2}
        leg,final=route_leg({'path':[[0,0],[0,.6],[2,.6]]},{'x':0,'y':0},goal)
        self.assertFalse(final);self.assertAlmostEqual(leg['x'],.4);self.assertAlmostEqual(leg['y'],.6);self.assertEqual(leg['yaw'],0)
        final_goal,final=route_leg({'path':[[1.5,.6],[2,.6]]},{'x':1.5,'y':.6},goal)
        self.assertTrue(final);self.assertEqual(final_goal,goal)
    def test_long_travel_replans_short_legs_and_preserves_final_heading(self):
        m=self.retry_mapper();del m.travel
        m.travel_leg=Mock();m.a.plan.side_effect=lambda g:{'path':[[m.nav.state()['pose']['x'],0],[g['x'],g['y']]]}
        def arrived(g,plan):m.nav.state.return_value['pose']=dict(g)
        m.travel_leg.side_effect=arrived
        m.travel({'x':2.7,'y':0,'yaw':1.2})
        goals=[c.args[0] for c in m.travel_leg.call_args_list]
        self.assertEqual([round(g['x'],2) for g in goals],[1,2,2.7])
        self.assertEqual([g['yaw'] for g in goals],[0,0,1.2]);self.assertEqual(m.snapshot.call_count,2)
    def test_exploration_yields_after_one_leg_for_photo(self):
        m=self.retry_mapper();del m.travel
        m.a.plan.side_effect=lambda g:{'path':[[m.nav.state()['pose']['x'],0],[g['x'],0]]}
        def arrive(g,plan):m.nav.state.return_value['pose']=dict(g)
        m.travel_leg=Mock(side_effect=arrive)
        reached=m.travel({'x':4,'y':0,'yaw':1},one_leg=True)
        self.assertAlmostEqual(reached['x'],1);self.assertEqual(m.travel_leg.call_count,1)

    def test_mapping_trusts_native_arrival_at_measured_pose(self):
        m=self.retry_mapper()
        m.nav.state.return_value['pose']={'x':.8,'y':.1,'yaw':.3}
        m.travel_leg({'x':1,'y':0,'yaw':0},{})
        m.a.navigate.assert_called_once();m.a.stop_and_verify.assert_called_once()

    def test_return_uses_known_free_near_start_when_start_unknown(self):
        m=self.retry_mapper();m.start={'x':1,'y':1,'yaw':0}
        m.nav.state.return_value['pose']={'x':3,'y':3,'yaw':0}
        m.snapshot.return_value=self.snapshot()
        calls=[]
        def plan(goal):
            calls.append(goal)
            if goal==m.start:raise ValueError('Target is in unknown space; map this area first')
            return {}
        m.a.plan.side_effect=plan
        def arrive(goal):m.nav.state.return_value['pose']=dict(goal)
        m.travel.side_effect=arrive;m.return_home()
        goal=m.travel.call_args.args[0]
        self.assertLessEqual(math.hypot(goal['x']-1,goal['y']-1),.5)
        self.assertNotEqual(goal,m.start)
        self.assertTrue(any(c.args[0]=='ROOM_RETURN_NEAR_START' for c in m.event.call_args_list))

    def test_return_already_near_home_does_not_require_heading(self):
        m=self.retry_mapper();m.start={'x':.2,'y':0,'yaw':math.pi}
        m.return_home();m.travel.assert_not_called()

    def test_unknown_short_leg_refreshes_and_selects_another_viewpoint(self):
        m=self.retry_mapper();del m.travel
        east={'x':3,'y':0,'yaw':0};west={'x':-1,'y':0,'yaw':0}
        def plan(g):
            if 0<g['x']<3:raise ValueError('Target is in unknown space; map this area first')
            return {'path':[[0,0],[g['x'],g['y']]]}
        m.a.plan.side_effect=plan
        def arrived(g,plan):m.nav.state.return_value['pose']=dict(g)
        m.travel_leg=Mock(side_effect=arrived)
        with patch('robot_control.room_mapping.candidates',side_effect=[[east],[west]]):
            reached,reason=m.advance_viewpoint({})
        self.assertIsNone(reason);self.assertEqual(reached['x'],-1)
        m.snapshot.assert_called_once();m.travel_leg.assert_called_once()
        self.assertAlmostEqual(m.failed[0]['x'],.3);self.assertEqual(m.failed[1]['x'],3)
        self.assertTrue(any(c.args[0]=='ROOM_LEG_PLAN_REJECTED' for c in m.event.call_args_list))
    def test_unknown_recheck_after_initial_preview_is_retried(self):
        m=self.retry_mapper();del m.travel
        m.a.plan.side_effect=[{},ValueError('Target is in unknown space; map this area first'),{}, {'path':[[0,0],[-1,0]]}]
        m.travel_leg=Mock()
        with patch('robot_control.room_mapping.candidates',side_effect=[[{'x':1,'y':0,'yaw':0}],[{'x':-1,'y':0,'yaw':0}]]):
            reached,reason=m.advance_viewpoint({})
        self.assertIsNone(reason);self.assertEqual(reached['x'],-1);m.snapshot.assert_called_once()
    def test_leg_planning_sensor_error_is_not_reclassified(self):
        m=self.retry_mapper();m.a.plan.side_effect=ValueError('LiDAR observations are stale')
        from .search_executor import NavigationReplan
        try:m.plan_leg({'x':1,'y':0,'yaw':0})
        except ValueError as error:self.assertNotIsInstance(error,NavigationReplan)
        else:self.fail('Expected sensor error')

    def test_unknown_one_metre_endpoint_uses_shorter_validated_leg(self):
        m=self.retry_mapper();del m.travel
        def plan(g):
            if .9<g['x']<1.1:raise ValueError('Target is in unknown space; map this area first')
            return {'path':[[0,0],[g['x'],0]]}
        m.a.plan.side_effect=plan;m.travel_leg=Mock()
        reached=m.travel({'x':3,'y':0,'yaw':0},one_leg=True)
        self.assertAlmostEqual(reached['x'],.75)
        self.assertAlmostEqual(m.travel_leg.call_args.args[0]['x'],.75)
    def test_failed_destination_is_excluded_not_just_intermediate_leg(self):
        from .search_executor import NavigationReplan
        m=self.retry_mapper();target={'x':3,'y':0,'yaw':0}
        def abort(g,one_leg=False):
            m.active_leg={'x':1,'y':0,'yaw':0};raise NavigationReplan('Native navigation did not produce verified arrival')
        m.travel.side_effect=abort
        with patch('robot_control.room_mapping.candidates',side_effect=[[target],[]]):m.advance_viewpoint({})
        self.assertEqual([p['x'] for p in m.failed],[1,3])
    def test_return_unknown_intermediate_leg_tries_nearby_home(self):
        from .search_executor import NavigationReplan
        m=self.retry_mapper();m.start={'x':1,'y':1,'yaw':0};m.snapshot.return_value=self.snapshot()
        m.nav.state.return_value['pose']={'x':3,'y':3,'yaw':0}
        def travel(g):
            if g==m.start:raise NavigationReplan('Target is in unknown space; map this area first')
            m.nav.state.return_value['pose']=dict(g)
        m.travel.side_effect=travel;m.return_home()
        self.assertEqual(m.travel.call_count,2)
        self.assertLessEqual(math.hypot(m.travel.call_args.args[0]['x']-1,m.travel.call_args.args[0]['y']-1),.5)

    def test_actual_travel_history_excludes_uncaptured_places(self):
        import threading
        from types import SimpleNamespace
        m=self.retry_mapper();del m.record_position
        m.o=SimpleNamespace(lock=threading.RLock(),job={})
        for x in (2,2.1,2.5):m.record_position({'x':x,'y':3,'yaw':0})
        self.assertEqual(len(m.traveled),2)
        self.assertEqual(m.o.job['traveled_positions'],m.traveled)
        points=candidates(self.snapshot(),[{'x':1,'y':1,'yaw':0}],[],traveled=m.traveled)
        self.assertTrue(points)
        self.assertTrue(all(math.hypot(p['x']-q['x'],p['y']-q['y'])>=.5 for p in points for q in m.traveled))
    def test_partial_positions_retained_when_native_navigation_aborts(self):
        import threading
        from types import SimpleNamespace
        from .search_executor import NavigationReplan
        m=self.retry_mapper();del m.record_position
        m.o=SimpleNamespace(lock=threading.RLock(),job={})
        def aborted(*args,on_pose):
            on_pose({'x':0,'y':0,'yaw':0});on_pose({'x':.6,'y':0,'yaw':0})
            raise NavigationReplan('trajectory infeasible')
        m.a.navigate.side_effect=aborted
        with self.assertRaises(NavigationReplan):m.travel_leg({'x':1,'y':0,'yaw':0},{'path':[[0,0],[1,0]]})
        self.assertEqual([p['x'] for p in m.traveled],[0,.6]);self.assertEqual(len(m.visited),1)
    def test_native_abort_refreshes_map_and_prefers_different_direction(self):
        from .search_executor import NavigationReplan
        m=self.retry_mapper();east={'x':1,'y':0,'yaw':0};near_east={'x':2,'y':.1,'yaw':0};west={'x':-1,'y':0,'yaw':0}
        m.travel.side_effect=[NavigationReplan('trajectory infeasible'),None]
        with patch('robot_control.room_mapping.candidates',side_effect=[[east],[near_east,west]]) as choose:
            target,ended=m.advance_viewpoint({'initial':True})
        self.assertIsNone(ended);self.assertEqual(target['x'],-1);self.assertEqual(m.travel.call_count,2)
        m.a.stop_and_verify.assert_called_once();m.snapshot.assert_called_once()
        self.assertEqual(choose.call_args.args[0],{'fresh':True});self.assertEqual(m.failed[0]['x'],1)
        self.assertEqual(len(m.visited),1)  # Failed destinations never count as captures.
    def test_repeated_native_failures_are_bounded(self):
        from .search_executor import NavigationReplan
        m=self.retry_mapper();m.travel.side_effect=NavigationReplan('infeasible')
        with patch('robot_control.room_mapping.candidates',return_value=[{'x':1,'y':0,'yaw':0}]):
            target,ended=m.advance_viewpoint({})
        self.assertIsNone(target);self.assertEqual(ended,'VIEWPOINT_NAVIGATION_RETRY_LIMIT_REACHED')
        self.assertEqual(m.travel.call_count,10);self.assertEqual(m.snapshot.call_count,9)
    def test_movement_resets_budget_even_after_native_abort(self):
        from .search_executor import NavigationReplan
        m=self.retry_mapper()
        def travel(goal,one_leg=False):
            count=m.travel.call_count
            if count==9:m.nav.state.return_value['pose']={'x':.6,'y':0,'yaw':0}
            if count<18:raise NavigationReplan('aborted')
        m.travel.side_effect=travel
        with patch('robot_control.room_mapping.candidates',return_value=[{'x':2,'y':0,'yaw':0}]):
            target,ended=m.advance_viewpoint({})
        self.assertIsNone(ended);self.assertIsNotNone(target);self.assertEqual(m.travel.call_count,9)
        resets=[c for c in m.event.call_args_list if c.args[0]=='ROOM_PARTIAL_PROGRESS_CAPTURE']
        self.assertEqual(len(resets),1);self.assertEqual(target['x'],.6)
    def test_rotation_and_pose_jitter_do_not_reset_budget(self):
        from .search_executor import NavigationReplan
        m=self.retry_mapper()
        def travel(goal,one_leg=False):
            m.nav.state.return_value['pose']={'x':.01*(m.travel.call_count%2),'y':0,'yaw':m.travel.call_count*.2}
            raise NavigationReplan('aborted')
        m.travel.side_effect=travel
        with patch('robot_control.room_mapping.candidates',return_value=[{'x':2,'y':0,'yaw':0}]):
            target,ended=m.advance_viewpoint({})
        self.assertEqual(ended,'VIEWPOINT_NAVIGATION_RETRY_LIMIT_REACHED');self.assertEqual(m.travel.call_count,10)
        self.assertFalse(any(c.args[0]=='ROOM_NAVIGATION_PROGRESS' for c in m.event.call_args_list))
    def test_stop_or_arm_error_never_retries(self):
        from .search_executor import SearchStopped
        for error in (SearchStopped('cancelled'),ValueError('Measured arm feedback timed out')):
            m=self.retry_mapper();m.travel.side_effect=error
            with patch('robot_control.room_mapping.candidates',return_value=[{'x':1,'y':0,'yaw':0}]):
                with self.assertRaises(type(error)):m.advance_viewpoint({})
            self.assertEqual(m.travel.call_count,1);m.snapshot.assert_not_called()
    def test_stop_during_abort_prevents_replanning(self):
        from .search_executor import NavigationReplan,SearchStopped
        m=self.retry_mapper();m.travel.side_effect=NavigationReplan('infeasible');m.a.stop_and_verify.side_effect=SearchStopped('cancelled')
        with patch('robot_control.room_mapping.candidates',return_value=[{'x':1,'y':0,'yaw':0}]):
            with self.assertRaises(SearchStopped):m.advance_viewpoint({})
        m.snapshot.assert_not_called();self.assertEqual(m.travel.call_count,1)
    def snapshot(self):
        w=h=60;r=.1;data=[-1]*(w*h)
        for y in range(5,55):
            for x in range(5,55):data[y*w+x]=0
        return {'map':{'width':w,'height':h,'resolution':r,'origin':[0,0,0]},'data':data,'footprint_radius':.25}
    def test_arm_failure_preserves_original_reason(self):
        mapper=object.__new__(RoomMapper);mapper.nav=Mock();mapper.a=Mock();mapper.guard=Mock();mapper.event=Mock()
        mapper.nav.call.side_effect=[{},ValueError('Measured camera elevation does not match requested horizon angle')]
        with self.assertRaisesRegex(ValueError,'Measured camera elevation'):
            mapper.prepare_camera(0)
        self.assertEqual([c.args[0] for c in mapper.nav.call.call_args_list],['arm_scan_begin','arm_scan_next'])
        self.assertTrue(any(c.args[0]=='ROOM_CAPTURE_FAILED' for c in mapper.event.call_args_list))

    def test_native_room_mapping_sensing_policy(self):
        from .navigation_worker import require_search_sensing
        require_search_sensing({'obstacle_avoidance_enabled':True},{'ready':False},room_mapping=True)
        with self.assertRaisesRegex(ValueError,'RGB-D'):
            require_search_sensing({'obstacle_avoidance_enabled':True},{'ready':False})
        for room in (True,False):
            with self.assertRaisesRegex(ValueError,'obstacle avoidance'):
                require_search_sensing({'obstacle_avoidance_enabled':False},{'ready':True},room_mapping=room)

    def test_mapping_guard_does_not_require_depth(self):
        import time, threading
        from types import SimpleNamespace
        from .search_gateway import SearchAdapter
        nav=Mock();nav.state.return_value={'connection_age_seconds':.1,'pose':{'x':0,'y':0,'yaw':0},
            'scan_age_seconds':.1,'odom_age_seconds':.1,'footprint_verified':True,
            'obstacle_avoidance_enabled':True,'rgbd':{'ready':False,'motion_ready':False}}
        owner=SimpleNamespace(navigation=nav,cancel_event=threading.Event(),heartbeat=time.monotonic(),
            started=time.monotonic(),job={'kind':'ROOM_MAPPING','spec':{'timeout_seconds':60}})
        SearchAdapter(owner).check_safety()

    def test_optional_depth_capture(self):
        mapper=object.__new__(RoomMapper);mapper.nav=Mock();mapper.o=Mock();mapper.guard=Mock();mapper.event=Mock()
        scene={'id':'rgb','jpeg':'encoded','pose':{'x':1,'y':2,'yaw':0},'map_id':'m','image_stamp':123,'depth_available':False}
        mapper.nav.call.side_effect=[ValueError('No synchronized RGB-D'),ValueError('No synchronized RGB-D'),scene]
        with patch('robot_control.room_mapping.time.monotonic',side_effect=[0,1,4]),patch('robot_control.room_mapping.time.sleep'):
            got=mapper.observe_inventory()
        self.assertEqual(got,scene)
        self.assertEqual(mapper.nav.call.call_args.args[0],'room_rgb_snapshot')
        mapper.o.frame.assert_called_once_with('rgb','encoded')
        calls=mapper.nav.call.call_count
        records=mapper.inventory_records(got,{'objects':[{'label':'chair','bbox':[0,0,1,1],'confidence':.9}]})
        self.assertFalse(records[0]['localized']);self.assertNotIn('point',records[0])
        self.assertEqual(records[0]['observed_from'],scene['pose']);self.assertEqual(mapper.nav.call.call_count,calls)

    def test_depth_capture_retains_grounding(self):
        mapper=object.__new__(RoomMapper);mapper.nav=Mock();mapper.o=Mock();mapper.guard=Mock();mapper.event=Mock()
        mapper.nav.call.return_value={'id':'depth','jpeg':'encoded'}
        scene=mapper.observe_inventory();self.assertTrue(scene['depth_available'])
        mapper.nav.call.return_value={'objects':[{'localized':True,'point':[1,2,3]}]}
        records=mapper.inventory_records(scene,{'objects':[{'label':'chair'}]})
        self.assertTrue(records[0]['localized'])

    def test_stop_prevents_rgb_fallback(self):
        mapper=object.__new__(RoomMapper);mapper.nav=Mock();mapper.o=Mock();mapper.guard=Mock(side_effect=ValueError('Search cancelled'));mapper.event=Mock()
        with self.assertRaisesRegex(ValueError,'cancelled'):mapper.observe_inventory()
        mapper.nav.call.assert_not_called()

    def test_frontier_spacing_and_clearance(self):
        s=self.snapshot();visited=[{'x':1,'y':1,'yaw':0}];choices=candidates(s,visited,[])
        self.assertTrue(choices)
        for q in choices:
            self.assertGreaterEqual(math.hypot(q['x']-1,q['y']-1),.75)
            self.assertEqual(s['data'][int(q['y']/.1)*60+int(q['x']/.1)],0)
        self.assertTrue(candidates({**s,'data':[0]*3600},visited,[]))
    def test_shorter_frontier_viewpoints_are_fallbacks(self):
        s=self.snapshot();visited=[{'x':3,'y':3,'yaw':0}]
        points=candidates(s,visited,[])
        self.assertTrue(points)
        # In a compact known-free patch, only 0.75--1m centres fit.
        s['data']=[-1]*3600
        for y in range(20,41):
            for x in range(20,41):s['data'][y*60+x]=0
        points=candidates(s,visited,[])
        distances=[math.hypot(p['x']-3,p['y']-3) for p in points]
        self.assertTrue(any(.75<=d<1 for d in distances))
        tiers=[d>=1 for d in distances]
        self.assertEqual(tiers,sorted(tiers,reverse=True))

    def test_parameter_limits(self):
        self.assertEqual(validate_parameters({'camera_elevation_degrees':60,'max_viewpoints':5})['max_viewpoints'],5)
        for count in (0,1.5,21,True):
            with self.assertRaises(ValueError):validate_parameters({'camera_elevation_degrees':60,'max_viewpoints':count})
        with self.assertRaises(ValueError):validate_parameters({'camera_elevation_degrees':float('nan'),'max_viewpoints':5})
    def test_persistent_dedup_and_map_isolation(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'memory.sqlite3';m=ObjectMemory(path)
            def rec(x):return {'label':'Red Cube','localized':True,'point':[x,0,0]}
            a=m.record('map1','a',[rec(1)])[0]
            b=m.record('map1','b',[rec(1.05)])
            self.assertEqual(len(b),1);self.assertEqual(b[0]['object_id'],a['object_id'])
            self.assertEqual(len(m.record('map1','c',[rec(1.05),rec(1.2)])),2)
            c=m.record('map2','d',[rec(1)])[0];self.assertNotEqual(a['object_id'],c['object_id'])
            m.record('map1','e',[{'label':'chair','localized':False}]);m.close()
            m=ObjectMemory(path);self.assertEqual(len(m.record('map1','f',[])),3);m.close()
    def test_five_short_leg_captures_then_return(self):
        import threading,time
        class Nav:
            pose={'x':0,'y':0,'yaw':0}
            def state(self):return {'pose':dict(self.pose),'bt_path':'map1','arm_scan_active':False}
            def call(self,*args):return {}
        class Adapter:
            def check_safety(self):pass
            def stop_and_verify(self):pass
            def plan(self,g):return {'path':[[o.navigation.pose['x'],o.navigation.pose['y']],[g['x'],g['y']]]}
        class Owner:
            def event(self,e):self.job['events'].append(e)
        with tempfile.TemporaryDirectory() as d:
            o=Owner();o.lock=threading.RLock();o.navigation=Nav();o.started=time.monotonic();o.job={'map_session':'map1','saved_directory':d,'events':[]};a=Adapter()
            m=RoomMapper(o,a,Path(d)/'db');turns=[];captures=[];travels=[]
            def travel(g,rotation=False,one_leg=False):
                if rotation:turns.append(abs(math.atan2(math.sin(g['yaw']-o.navigation.pose['yaw']),math.cos(g['yaw']-o.navigation.pose['yaw']))))
                travels.append(g);o.navigation.pose=dict(g)
            setups=[]
            m.prepare_camera=lambda angle:setups.append(angle);m.travel_leg=lambda g,plan:travel(g);m.snapshot=self.snapshot;m.capture=lambda angle,heading:captures.append((angle,heading))
            with patch('robot_control.room_mapping.candidates',return_value=[{'x':8,'y':0,'yaw':0}]),patch('robot_control.room_mapping.random.uniform',return_value=.5):
                m.run({'camera_elevation_degrees':0,'max_viewpoints':5})
            self.assertEqual(setups,[0]);self.assertEqual(len(captures),5)
            self.assertEqual(captures[0],(0,0));self.assertEqual([v['x'] for v in m.visited],[0,1,2,3,4])
            self.assertTrue(all(v<=math.radians(40)+1e-9 for v in turns))
            self.assertEqual(travels[-1],{'x':0,'y':0,'yaw':0})
            self.assertTrue(o.job['outcome']['returned_to_start']);self.assertEqual(o.job['status'],'SUCCEEDED')
    def test_cancel_never_initiates_return(self):
        import threading,time
        class Nav:
            def state(self):return {'bt_path':'map','pose':{'x':0,'y':0,'yaw':0}}
            def call(self,*a):return {}
        class Adapter:
            def check_safety(self):raise ValueError('Search cancelled')
            def stop_and_verify(self):pass
        class Owner:
            def event(self,e):pass
        with tempfile.TemporaryDirectory() as d:
            o=Owner();o.navigation=Nav();o.lock=threading.RLock();o.started=time.monotonic();o.job={'map_session':'map','saved_directory':d}
            m=RoomMapper(o,Adapter(),Path(d)/'db');m.travel=lambda *a: self.fail('motion after cancel')
            m.run({'camera_elevation_degrees':60,'max_viewpoints':5})
            self.assertFalse(o.job['outcome']['returned_to_start']);self.assertEqual(o.job['status'],'NEEDS_HELP')

if __name__=='__main__':unittest.main()
