"""Offline checks of motion, independent LiDAR evidence and mission geometry."""
from contextlib import redirect_stdout
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

import preview_alpha_visit as demo
from sketch_encounters import KINDS


class LidarPanelTests(unittest.TestCase):
    def test_full_range_in_every_direction(self):
        angles = np.deg2rad(np.arange(360))
        points = demo.LIDAR_RANGE_M*np.column_stack((np.cos(angles),np.sin(angles)))
        panel = demo.lidar_panel(points)
        self.assertEqual(panel.shape,(150,140,3))
        for x,y in np.rint([70,82]+65*np.column_stack((np.sin(angles),-np.cos(angles)))).astype(int):
            self.assertTupleEqual(tuple(panel[y,x]),(0,255,185))
        self.assertEqual(demo.lidar_panel(points[:0]).shape,panel.shape)


class StandVisionTests(unittest.TestCase):
    def setUp(self):
        self.bay = np.array([-275.5,-31.25])
        self.sensor = demo.sketch_rgb.StandVision({'델타 2':self.bay},{'델타 2':self.bay-[22.,0.]})
        self.image = np.full((400,800,3),160,np.uint8)
        self.image[194:208,370:430] = 0
        self.cloud = self.bay+np.array([[6.7,.3],[6.7,-.3],[1.,0.],[-2.,.5]])

    def feed(self,i,angle=0,delay=2,cloud=None):
        pose = (self.bay+[40.,0.],np.pi-np.deg2rad(angle))
        self.sensor.prepare(i,pose,{angle:(i-delay,self.image)})
        self.sensor.update(self.cloud if cloud is None else cloud)

    def test_all_views_require_stationary_lidar(self):
        for angle in (0,90,180,-90):
            self.sensor = demo.sketch_rgb.StandVision({'bay':self.bay},{'bay':self.bay-[22.,0.]})
            for i in range(12):
                self.feed(i,angle)
            self.assertTrue(self.sensor.stationary(self.bay,1.))
            self.feed(12,angle,cloud=self.cloud+[.6,0.])
            self.assertFalse(self.sensor.stationary(self.bay,1.1))
            self.feed(13,angle,cloud=np.empty((0,2)))
            self.assertFalse(self.sensor.confirmed)

    def test_rgb_confirmation_precedes_overtake_classification(self):
        bay = np.array([203.,-149.])
        route = np.column_stack((np.full(180,198.),-76.+np.arange(180)*.4))
        sensor = demo.Yield(np.zeros(180),route,{'bay':bay},{'bay':bay-[0.,22.]}).perception
        sensor.vision = demo.sketch_rgb.StandVision(sensor.bays,sensor.hangars)
        for i in range(9):
            # Only eight valid edge scans, but six matched rear images.
            sensor.vision.prepare(i,(bay+[0.,40.],np.pi/2),{180:(i-2,self.image)})
            extent = np.linspace(-6.+.6*i,6.73 if i else 4.9,28)
            tracks = sensor.update(bay+np.column_stack((np.zeros(28),extent)),0,.08*i)
            self.assertFalse(tracks)
        self.assertIsNotNone(sensor.tracks[0].velocity())
        self.assertEqual(sensor.vision.confirmed,{'bay'})
        self.assertEqual(sensor.vision.rejected,{'bay'})

    def test_stand_axes_are_map_relative(self):
        for axis in (np.array([0.,1.]),np.array([0.,-1.]),np.array([-1.,0.])):
            self.sensor = demo.sketch_rgb.StandVision({'new':self.bay},{'new':self.bay-22*axis})
            local = self.cloud-self.bay
            cloud = self.bay+local@np.array([axis,[-axis[1],axis[0]]])
            for i in range(12):
                self.feed(i,180,cloud=cloud)
            self.assertEqual(self.sensor.confirmed,{'new'})
            self.sensor.prepare(12,None,{180:(10,self.image)})
            self.sensor.update(cloud)
            self.assertFalse(self.sensor.confirmed)

    def test_unrelated_fresh_image_cannot_keep_stale_lock(self):
        for i in range(12):
            self.feed(i,-90)
        self.assertTrue(self.sensor.confirmed)
        for i in range(12,20):
            self.sensor.prepare(i,(self.bay+[40.,0.],np.pi),{180:(i-2,self.image)})
            self.sensor.update(self.cloud)
        self.assertFalse(self.sensor.confirmed)

    def test_unmatched_or_blank_images_cannot_confirm(self):
        for i in range(12):
            self.feed(i,delay=5)
        self.assertFalse(self.sensor.confirmed)
        self.image[:]=160
        for i in range(12,26):
            self.feed(i)
        self.assertFalse(self.sensor.confirmed)


class EncounterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        xml = Path(__file__).resolve().parents[1]/'maps/sketch_town_wide.xodr'
        cls.town = demo.carla.Map('map',xml.read_text())
        cls.roads = demo.vehicle_network(cls.town)[0]
        cls.layout = tuple(demo.placements(cls.town))

    def test_hangars_control_has_eight_fixed_models(self):
        hangars = dict(demo.named_hangars(self.layout))
        sim = demo.Traffic(hangars,42,'station',tuple(hangars),tour=True)
        for t in (0.,20.,80.):
            sim.update(None,t,np.zeros(2),0,10000,())
            self.assertEqual(len(sim.tracks),8)
            self.assertFalse(sim.announced or sim.events)
            for name,(path,start) in sim.tracks.items():
                self.assertIsNone(start)
                np.testing.assert_allclose(path[0],hangars[name])

    def test_replay_same_sensor_frames_without_scene(self):
        from sketch_trace import replay
        bay = np.array([145.,-91.])
        route = np.column_stack((np.linspace(185.,220.,100),np.full(100,-91.)))
        guard = demo.Yield(np.zeros(100),route,{'A2':bay},{'A2':bay-[22.,0.]})
        guard.perception.vision = demo.sketch_rgb.StandVision(guard.perception.bays,guard.perception.hangars)
        image = np.full((400,800,4),160,np.uint8)
        image[194:208,370:430,:3] = 0
        raw = np.zeros((24,4),np.float32)
        raw[:,0] = np.linspace(-43.,-33.3,len(raw))
        obs = SimpleNamespace(raw_data=raw.tobytes(),gyroscope=SimpleNamespace(z=0.),
                              accelerometer=SimpleNamespace(x=0.,y=0.))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'sensor.zip'
            trace = demo.SensorTrace(path,guard)
            for tick in range(12):
                obs.frame = tick
                images = {180:(tick-2,image)}
                guard.perception.vision.prepare(tick,(route[0],0.),images)
                result = guard.update(obs,route[0],0.,route[0],0.,0,0.,tick*.08)
                trace.record(guard,obs,obs,obs,images,route[0],0.,0,0.,0.,tick*.08,*result)
            trace.close()
            self.assertEqual(guard.perception.vision.confirmed,{'A2'})
            for row,copy,blocked in replay(path):
                self.assertEqual(blocked,row['blocked'])
                self.assertEqual(sorted(copy.perception.vision.confirmed),row['confirmed'])
            for row,copy,blocked in replay(path,views=(0,90)):
                self.assertFalse(copy.perception.vision.confirmed)

    def plan(self, codes, kind, mode='station', seed=42, south=False, section=None):
        labels = (dict(demo.named_hangars(self.layout)) if mode=='station'
                  else demo.parking_stops(self.layout))
        selected = [('알파 ' if k[0]=='A' else '델타 ')+k[1] for k in codes]
        sim = demo.Traffic(labels,seed,mode,selected,tour=True,requested=kind)
        mission = demo.sketch_routes.schedule(self.town,self.roads,codes,demo.resample,sim,south,section)
        baseline = demo.sketch_routes.build(self.town,self.roads,codes,demo.resample,mode=='landing',south)
        np.testing.assert_array_equal(mission[0],baseline[0])
        self.assertEqual(mission[4],baseline[4])
        return sim,mission

    def test_shaker_only_on_departure_during_creep(self):
        shaker = demo.SketchMarkings(self.town).shaker
        for mode in ('station','landing'):
            _,mission = self.plan(['A2','A3'],'auto',mode)
            route,inbound,_,private,_,turns = mission
            _,heading,_,limits,_,_ = demo.drive_profile(route,inbound,private,turns)
            bounce = np.array([shaker.bounce(p,h,1.) for p,h in zip(route,heading)])
            active = np.flatnonzero(abs(bounce)>.01)
            self.assertGreater(len(active),15)
            self.assertLess(active[-1],inbound)
            self.assertLessEqual(max(limits[active]),1.2)
            self.assertLessEqual(max(abs(bounce)),1.6)
            i = active[0]
            self.assertEqual(shaker.bounce(route[i],heading[i],0.),0.)

    def test_deer_requires_a_ring_and_crosses_past_both_shoulders(self):
        with self.assertRaisesRegex(ValueError,'outer road'):
            self.plan(['A1','A4'],'deer')
        for mode in ('station','landing'):
            for codes,south,road in [(['D2'],False,'B'),(['D2'],True,'I'),
                                     (['A3','D2'],False,'I'),(['A1','D2'],False,'B')]:
                for seed in (0,42):
                    sim,mission = self.plan(codes,'deer',mode,seed,south)
                    deer = sim.deer
                    self.assertFalse(sim.movements or sim.scenario)
                    self.assertEqual(deer.road,road if deer.leg==0 else 'I')
                    a,b = mission[3][deer.leg]
                    self.assertTrue(a<deer.trigger<deer.crossing<b)
                    np.testing.assert_allclose(deer.origin,mission[0][deer.crossing],atol=.25)
                    deer.first = 10
                    offsets = np.array([deer.offset(i) for i in range(10,104)])
                    self.assertTrue(np.all(np.diff(offsets)>0))
                    self.assertLess(offsets[0],deer.entry-4.)
                    self.assertGreater(offsets[-1],deer.exit+25.)
                    for d in offsets:
                        if deer.entry-.5<d<deer.exit+.5:
                            continue
                        p = demo.carla.Location(*(deer.origin+d*deer.axis))
                        self.assertIsNone(self.town.get_waypoint(p,project_to_road=False,
                                                               lane_type=demo.carla.LaneType.Any))

    def test_one_deer_across_repeated_traversals_even_after_rerouting(self):
        codes = ['D2','A2','D4','A4']
        sim,mission = self.plan(codes,'auto','landing',seed=0)
        self.assertTrue(sim.scenario)
        self.assertEqual(len(mission[3]),4)
        deer = sim.deer
        self.assertEqual(deer.leg,3)
        first = deer.trigger
        route,_,_,spans,_ = demo.sketch_routes.build(
            self.town,self.roads,codes,demo.resample,True,edge_waits={0:None,2:None})
        deer.rebind(route,spans)
        self.assertNotEqual(first,deer.trigger)
        self.assertTrue(spans[3][0]<deer.trigger<spans[3][1])
        np.testing.assert_allclose(route[deer.crossing],deer.origin,atol=.25)
        world = Mock()
        deer.advance(world,1,deer.trigger-1)
        world.spawn_actor.assert_not_called()
        for i in range(130):
            deer.advance(world,i+2,deer.trigger+i)
        self.assertTrue(deer.finished)
        deer.rebind(mission[0],mission[3])
        deer.advance(world,200,len(route)-1)
        world.spawn_actor.assert_called_once()
        world.spawn_actor.return_value.destroy.assert_called_once()

    def test_mandatory_deer_independent_of_background_and_short_sections(self):
        for kind in ('auto','access','delayed','pause'):
            for seed,leg in ((42,0),(0,1)):
                sim,_ = self.plan(['D2'],kind,seed=seed)
                self.assertTrue(sim.scenario)
                self.assertEqual(sim.deer.leg,leg)
        sim,_ = self.plan(['D2'],'auto',section='delta-entry')
        self.assertIsNone(sim.deer)
        sim,_ = self.plan(['D2'],'deer',seed=0,section='deer')
        self.assertEqual(sim.deer.leg,0)
        sim,_ = self.plan(['A1','A4'],'auto')
        self.assertIsNone(sim.deer)

    def test_five_metre_turn_signals_and_ring_bends(self):
        for south,side in ((False,'right'),(True,'left')):
            _,mission = self.plan(['D2'],'auto',south=south)
            route,entry,end,spans,_,turns = mission
            _,h,s,_,ring,_ = demo.drive_profile(route,entry,spans,turns)
            windows = demo.turn_windows(h,s,entry,end,ring)
            self.assertEqual(windows[0][0],s[entry])
            for a,b,direction in windows[:2]:
                self.assertEqual(direction,side)
                self.assertEqual(demo.indicator_at(windows,a-5.01,False),'off')
                self.assertEqual(demo.indicator_at(windows,a-5.,False),side)
                self.assertEqual(demo.indicator_at(windows,a,True),'hazard')
                self.assertEqual(demo.indicator_at(windows,a+.1,False),side)
                self.assertEqual(demo.indicator_at(windows,b+.01,False),'off')
            for a,b in spans:
                for progress in s[a+5:b-15:10]:
                    self.assertEqual(demo.indicator_at(windows,progress,False),'off')

    def test_lamp_bits(self):
        car = Mock()
        lamps = demo.carla.VehicleLightState
        for side,expected in [('left',lamps.LeftBlinker),('right',lamps.RightBlinker),
                              ('hazard',lamps.LeftBlinker|lamps.RightBlinker),('off',lamps.NONE)]:
            demo.set_indicator(car,side)
            self.assertEqual(int(car.set_light_state.call_args.args[0]),int(expected))

    def test_earlier_slowdown_only_north_to_delta(self):
        s = np.arange(501.)
        u = np.clip(np.minimum(s,500.-s)/85.,0.,1.)
        baseline = 20+20*u*u*(3-2*u)
        for codes in (['A1','D2','D3'],['A4','D2','A2']):
            _,mission = self.plan(codes,'auto','landing')
            for i,(_,end) in enumerate(mission[3]):
                speed = demo.outer_speed_profile(s,mission[0][end])*3.6
                if codes[0]=='A1' and i==0:
                    np.testing.assert_allclose(speed[:396],baseline[:396])
                    np.testing.assert_allclose(speed[395:481],baseline[415:])
                    np.testing.assert_allclose(speed[480:],20.)
                else:
                    np.testing.assert_allclose(speed,baseline)

    def test_delta_entry_profile_independent_of_background(self):
        profiles = []
        for kind in ('pause','access','delayed'):
            _,mission = self.plan(['D2','D3','D4','A2','A4'],kind,seed=1228615361)
            route,inbound,_,private,_,turns = mission
            _,_,arc,limits,_,_ = demo.drive_profile(route,inbound,private,turns)
            profiles.append(limits)
            a,b = private[0]
            line = demo.DELTA_ENTRY[1]-demo.DELTA_HALF_WIDTH-demo.SHUTTLE_RADIUS-demo.DELTA_BUFFER
            last = b+np.flatnonzero(route[b:,1]>=line)[0]
            first = np.searchsorted(arc,arc[b]-20.)
            self.assertGreater(last,b)
            self.assertTrue(np.all(limits[first:last+1]<=2.51))
            self.assertTrue(np.all(limits[a:last+1]>0))
            self.assertGreater(limits[np.searchsorted(arc,arc[b]-50.)],20./3.6)
            np.testing.assert_array_equal(profiles[0],limits)

    def test_delta_wait_off_all_inbound_paths(self):
        sim,_ = self.plan(['D3','A2','A4'],'pause','landing')
        for code in ('D1','D2','D3','D4'):
            waits = {0:None}
            route,a,b,private,visits = demo.sketch_routes.build(
                self.town,self.roads,[code,'A2','A4'],demo.resample,True,False,waits)
            _,h,_,limits,_,_ = demo.drive_profile(route,a,private,visits[:-1])
            i = waits[0]
            self.assertTrue(np.isfinite(limits).all())
            np.testing.assert_allclose(route[i],[-248.,-73. if code=='D1' else -52.5],atol=.5)
            self.assertGreater(np.sin(h[i]),.995)
            self.assertGreater(np.min(route[i-80:i,1]),-100.)
            self.assertLess(i,visits[0])
            self.assertAlmostEqual(route[visits[0],1],demo.sketch_routes.DELTA_ROW[code],delta=.6)
            sensor = demo.Yield(np.zeros(len(route)),route,{}).perception
            self.assertTrue(sensor.entering_row((-214.,-23.),(-6.,.1),i))
            for name,(path,_) in sim.tracks.items():
                if name.startswith('델타 '):
                    self.assertGreater(np.min(np.linalg.norm(path-route[i],axis=1)),13.)

    def test_demo_seed(self):
        sim,_ = self.plan(['D4','A2','A3'],'auto',seed=2652359219,south=True)
        self.assertEqual(sim.scenario,('알파 4',5437,18))
        self.assertIsNotNone(sim.crossing_gate)

    def test_served_bay_only_after_dropoff(self):
        sim,mission = self.plan(['A3','A4'],'rear')
        key,i,_ = sim.scenario
        self.assertEqual(key,'알파 3')
        sim.update(None,0.,mission[0][i],0.,i,())
        self.assertFalse(sim.announced)
        sim.update(None,1.,mission[0][i],0.,i,sim.selected)
        self.assertEqual(len(sim.announced),1)

    def test_rear_only_at_alpha(self):
        with self.assertRaisesRegex(ValueError,'rear unavailable'):
            self.plan(['D3','D4'],'rear')
        sim,_ = self.plan(['D3','D4'],'auto')
        self.assertIsNotNone(sim.scenario)
        self.assertNotEqual(sim.kind,'rear')
        sim,mission = self.plan(['D3','A4'],'rear')
        key,i,_ = sim.scenario
        self.assertEqual(key,'알파 3')
        self.assertGreater(i,mission[4][1])
        route = mission[0]
        self.assertLess((sim.tracks[key][0][0]-route[i])@(route[i+1]-route[i]),0)
        sim.update(None,0.,route[mission[4][0]],0.,mission[4][0],())
        self.assertFalse(sim.announced)
        sim.update(None,1.,route[i],0.,i,sim.selected)
        self.assertEqual(len(sim.announced),1)

    def test_merge_shoulder(self):
        for seed in (42,60556223):
            sim,mission = self.plan(['A1','A4','D1','D4'],'merge-shoulder','landing',seed)
            route = mission[0]
            _,i,_ = sim.scenario
            sim.update(None,1.,route[i],0.,i,())
            self.assertEqual(sim.announced,{'알파 1'})
            m = sim.movements['알파 1']
            path = sim.tracks[m.key][0]
            self.assertLess(path[m.gate+120,1],path[m.gate,1]-15)
            j = sim.movements['알파 4'].trigger
            self.assertGreater(j,i)
            sim.update(None,60.,route[j],0.,j,())
            self.assertEqual(sim.announced,{'알파 1','알파 4'})
        with self.assertRaises(ValueError):
            self.plan(['A1','A4'],'merge-shoulder','station')

    def test_directional_routes(self):
        for kind in ('head-on','overtake'):
            sim,mission = self.plan(['A2','A3'],kind)
            key,i,_ = sim.scenario
            self.assertEqual(key,'알파 1')
            self.assertEqual(i>mission[4][0],kind=='overtake')
            self.assertNotIn(key,sim.selected)
            with self.assertRaises(ValueError):
                self.plan(['A2','A3','A1'],kind)

    def test_delta_inbound_selects_only_unvisited_bays(self):
        for last in ('D2','D3'):
            sim,_ = self.plan(['D1','D4',last],'delta-inbound','landing')
            self.assertEqual(sim.scenario[0],'델타 3' if last=='D2' else '델타 2')
        with self.assertRaises(ValueError):
            self.plan(['D1','D4','D2','D3'],'delta-inbound','landing')

    def test_delta_background_arrival(self):
        for kind in ('delta-inbound','delta-2','delta-3'):
            sim,mission = self.plan(['D1','D4'],kind,'landing')
            key,i,_ = sim.scenario
            self.assertNotIn(key,sim.selected)
            self.assertEqual(len(mission[4]),3)
            self.assertIn(key,('델타 2','델타 3'))
            move = sim.movements[key]
            path = sim.tracks[key][0]
            self.assertLess(abs(path[move.gate,0]+263),1.)
            self.assertLess(path[-1,0],-270)
            self.assertGreater(path[0,0],-10)
            self.assertEqual(path[0,1],-99)  # third in line, ahead of idle traffic
        with self.assertRaises(ValueError):
            self.plan(['D1','D4','D2'],'delta-2','landing')

    def test_motion(self):
        for kind in KINDS:
            with self.subTest(kind=kind),redirect_stdout(io.StringIO()):
                sim,mission = self.plan(['A4'] if kind=='rear' else ['A2'],kind)
                _,i,_ = sim.scenario
                where = mission[0][i]
                if kind=='rear':
                    self.assertEqual(sim.scenario[0],'알파 3')
                    self.assertGreater(i,mission[4][0])
                sim.update(None,0.,where,0.,i-1,())
                self.assertFalse(sim.announced)
                sim.update(None,1.,where,0.,i,())
                moves = list(sim.movements.values())
                self.assertEqual(len(moves),2 if kind in ('consecutive','simultaneous') else 1)
                self.assertEqual(len(sim.announced),len(moves))
                m = moves[0]
                if kind=='delayed':
                    self.assertEqual(m.index(4.9),0)
                    self.assertGreater(m.index(5.2),0)
                if kind=='pause':
                    at = m.gate/m.rate
                    self.assertEqual(m.index(at+5.9),m.gate)
                    self.assertGreater(m.index(at+6.2),m.gate)
                if len(moves)==2:
                    b = moves[1]
                    self.assertGreaterEqual(b.delay+b.gate/b.rate-m.gate/m.rate,8.99)
                    if kind=='simultaneous':
                        self.assertLess(b.delay,m.gate/m.rate)
                        u,v = [sim.tracks[o.key][0][o.gate]-sim.tracks[o.key][0][o.gate-60] for o in moves]
                        self.assertLess(u@v,0)
                    else:
                        self.assertGreater(b.delay,0)
                for t in np.arange(1,90,.2):
                    sim.update(None,t,where,0.,i,())
                self.assertEqual(sim.actual,set(sim.movements))
                self.assertFalse(sim.contacts)
                self.assertEqual(len(sim.announced),len(moves))

    def test_landing(self):
        for kind in ('access','pause','delayed','consecutive'):
            sim,_ = self.plan(['D2','D3'],kind,'landing')
            self.assertEqual(sim.kind,kind)
            self.assertTrue(set(sim.movements).issubset(sim.selected))


if __name__=='__main__':
    unittest.main()
