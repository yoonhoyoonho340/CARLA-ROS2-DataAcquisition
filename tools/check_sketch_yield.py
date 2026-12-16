"""Use synthetic point clouds only. No live server or background timing."""
from types import SimpleNamespace
import unittest
import numpy as np
from sketch_yield import Yield


class SmallCrossingTests(unittest.TestCase):
    def setUp(self):
        self.route = np.column_stack((np.arange(200)*.4,np.zeros(200)))
        self.guard = Yield(np.zeros(200),self.route,{})
        self.frame = 0

    def step(self,y):
        # Only scanner returns and ego pose. Stop the synthetic ego after
        # 12 m, leaving the object ten metres ahead of the sensor.
        i = min(self.frame*2,30)
        raw = np.empty((0,4),np.float32)
        if y is not None:
            raw = np.zeros((8,4),np.float32)
            raw[:,0] = 22.-self.route[i,0]
            raw[:,1] = y+np.linspace(-.3,.3,len(raw))
            raw[:,2] = -1.45
        scan = SimpleNamespace(raw_data=raw.tobytes())
        t = .08*self.frame
        self.frame += 1
        return self.guard.update(scan,self.route[i],0.,self.route[i],0.,i,10. if i<30 else 0.,t)[0]

    def test_both_directions_release_only_after_measured_exit(self):
        for sign in (-1,1):
            with self.subTest(sign=sign):
                self.setUp()
                brakes = [self.step(sign*y) for y in np.arange(-10.,2.6,.5)]
                self.assertFalse(any(brakes[:3]))
                self.assertTrue(all(brakes[3:]))
                self.assertTrue(self.guard.small.occupied)
                self.assertTrue(self.step(None))
                self.assertTrue(self.step(sign*3.5))
                self.assertTrue(self.step(sign*4.))
                self.assertFalse(self.step(sign*4.5))
                self.assertEqual((self.guard.observations,self.guard.cycles),(1,1))
                self.assertFalse(self.step(None))

    def test_side_return_does_not_brake_for_ego_motion_or_retreat(self):
        for y in [5.]*8+list(np.arange(5.,12.,.5)):
            self.assertFalse(self.step(y))

    def test_missing_scans_do_not_prove_clearance(self):
        for y in np.arange(-10.,.1,.5):
            self.step(y)
        self.assertTrue(self.guard.small.occupied)
        for _ in range(35):
            self.assertTrue(self.step(None))
        self.assertEqual(self.guard.observations,0)


class TestYield(unittest.TestCase):
    def setUp(self):
        self.route = np.column_stack((245.-np.arange(240)*.4,np.full(240,-21.)))
        self.guard = Yield(np.zeros(240),self.route,{'A2':np.array([145.,-91.])})
        self.t = 0.

    def step(self,*centers,i=0,speed=0.):
        pos = self.route[i]
        pts = np.zeros((len(centers)*24,4),np.float32)
        for k,c in enumerate(centers):
            # Heading west, GNSS and compass compensate for ego translation.
            block = pts[k*24:(k+1)*24]
            block[:,:2] = pos-np.array(c)
            block[:,0] += np.linspace(-3.,3.,24)
            block[:,2] = -.6
        self.t += .08
        scan = SimpleNamespace(raw_data=pts.tobytes())
        return self.guard.update(scan,pos,np.pi,pos,np.pi,i,speed,self.t)

    def test_ego_motion_is_not_oncoming(self):
        for i in range(65):
            self.step([203.,-40.],i=i)
        self.assertEqual(self.guard.state,'LANE')

    def test_empty_scan_cannot_trigger_yield(self):
        for _ in range(500):
            self.assertFalse(self.step()[0])
        self.assertEqual(self.guard.state,'LANE')
        self.assertEqual(self.guard.observations,0)
        self.assertFalse(hasattr(self.guard,'reserve_access'))
        self.assertFalse(hasattr(self.guard,'departure'))

    def test_motion_away_from_junction(self):
        for y in np.linspace(-42,-65,60):
            self.assertFalse(self.step([203.,y])[0])
        self.assertEqual(self.guard.state,'LANE')

    def test_shoulder_requires_motion_and_room(self):
        self.guard.margins[:] = 5.
        for _ in range(80):
            self.step([203.,-57.])
        self.assertEqual(self.guard.state,'LANE')
        for y in np.linspace(-57,-43,40):
            self.step([203.,y])
        self.assertEqual(self.guard.state,'PULL')

    def test_short_shoulder(self):
        self.guard.margins[:55] = 5.
        for y in np.linspace(-57,-43,40):
            self.step([203.,y])
        self.assertEqual(self.guard.state,'HOLD')

    def test_ego_rotation_is_not_object_motion(self):
        pos = self.route[0]
        obj = np.column_stack((np.linspace(200.,206.,24),np.full(24,-40.)))
        for yaw in np.linspace(2.,4.,50):
            c,s = np.cos(yaw),np.sin(yaw)
            raw = np.zeros((24,4),np.float32)
            raw[:,:2] = (obj-pos)@np.array([[c,-s],[s,c]])
            self.t += .08
            self.guard.update(SimpleNamespace(raw_data=raw.tobytes()),pos,yaw,
                              pos,np.pi,0,0.,self.t)
        self.assertEqual(self.guard.state,'LANE')

    def test_delayed_pause_and_clear(self):
        for _ in range(65):
            self.step([203.,-50.])
        self.assertEqual(self.guard.state,'LANE')
        for y in np.linspace(-50,-21,80):
            self.step([203.,y])
        for _ in range(90):
            self.assertTrue(self.step([203.,-21.])[0])
        self.assertEqual(self.guard.observations,0)
        for y in np.linspace(-21,8,80):
            self.step([203.,y])
        for _ in range(20):
            self.step()
        self.assertEqual((self.guard.cycles,self.guard.observations),(1,1))

    def test_parked_delta_after_crossing_clears_curved_exit(self):
        bay = np.array([-275.5,-10.75])
        self.route = np.column_stack((np.linspace(-251.,-263.,100),
                                      np.linspace(-25.,-10.75,100)))
        self.guard = Yield(np.zeros(100),self.route,{'델타 3':bay})
        self.guard.state = 'HOLD'
        sensor = self.guard.perception
        sensor.delta_arrivals.add('델타 3')
        sensor.arrived['델타 3'] = 0.
        # The observed edge intersects the straight box but the route bends away.
        edge = bay+[0.,-5.]
        for _ in range(20):
            self.assertTrue(self.step(edge,[-260.,-15.])[0])
        for _ in range(20):
            self.step(edge)
        self.assertEqual(self.guard.state,'LANE')

    def test_approach_then_lost_returns(self):
        for y in np.linspace(-50,-35,40):
            self.step([203.,y])
        for _ in range(70):
            self.assertTrue(self.step()[0])
        self.assertEqual(self.guard.observations,0)

    def test_fragment_cannot_steal_approaching_track(self):
        from sketch_lidar import Track
        for y in np.linspace(-50,-40,30):
            self.step([203.,y])
        sensor = self.guard.perception
        active = sensor.tracks[0]
        self.assertIsNotNone(active.zone)
        fragment = Track(99)
        fragment.frames.append((self.t,np.array([203.,-38.])))
        sensor.tracks.append(fragment)
        self.step([203.,-38.])
        self.assertEqual(active.frames[-1][0],self.t)
        self.assertLess(fragment.frames[-1][0],self.t)

    def bay_approach(self,alpha=False):
        # A changing visible face during the entry bend appears to move
        # toward the junction. Both environments use the same scan logic.
        x,y = (145.,-91.) if alpha else (-275.5,-31.25)
        start = 192. if alpha else -212.
        self.route = np.column_stack((start-np.arange(200)*.4,np.full(200,y)))
        self.guard = Yield(np.zeros(200),self.route,{'stand':np.array([x,y])})
        for dx in np.linspace(-1.,3.,15):
            self.step([x+dx,y],speed=2.)
        self.assertEqual(self.guard.state,'HOLD')
        return np.array([x+3.,y])

    def test_bay_recheck_only_when_stopped(self):
        for alpha in (True,False):
            c = self.bay_approach(alpha)
            for _ in range(48):
                self.assertTrue(self.step(c,speed=.5)[0])
            for _ in range(38):
                self.assertTrue(self.step(c)[0])
            for _ in range(20):
                brake,cap = self.step(c)
            self.assertFalse(brake)
            self.assertLessEqual(cap,2.)
            self.assertEqual(self.guard.state,'LANE')
            self.assertEqual((self.guard.observations,self.guard.cycles),(0,0))

    def test_recheck_needs_uninterrupted_returns_and_clear_path(self):
        c = self.bay_approach()
        for _ in range(34):
            self.step(c)
        for _ in range(50):
            self.assertTrue(self.step()[0])
        for _ in range(25):
            self.assertTrue(self.step(c)[0])
        for _ in range(60):
            self.assertTrue(self.step(c,[-222.,-31.25])[0])
        for _ in range(20):
            self.step(c)
        self.assertEqual(self.guard.state,'LANE')

    def test_sparse_bay_returns_and_later_departure(self):
        c = self.bay_approach()
        # At 63 m a stop can leave only three points, below the minimum
        # cluster size. They still span the parked object's visible face.
        raw = np.zeros((3,4),np.float32)
        raw[:,:2] = self.route[0]-np.array([[-268.77,-31.12],[-268.77,-31.47],[-276.32,-31.58]])
        scan = SimpleNamespace(raw_data=raw.tobytes())
        for i in range(60):
            self.t += .08
            brake,cap = self.guard.update(scan,self.route[0],np.pi,self.route[0],np.pi,0,0.,self.t)
            if i<49:
                self.assertTrue(brake)
        self.assertFalse(brake)
        self.assertEqual(self.guard.observations,0)
        for dx in np.linspace(0,8,28):
            self.step(c+[dx,0])
        self.assertEqual(self.guard.state,'HOLD')

    def test_new_motion_during_clearance_restarts_hold(self):
        c = self.bay_approach()
        for _ in range(44):
            self.assertTrue(self.step(c)[0])
        for dx in np.linspace(.4,11.,35):
            self.assertTrue(self.step(c+[dx,0])[0])
        self.assertEqual(self.guard.state,'HOLD')

    def test_rechecked_stand_rearms_on_exit_or_missing_evidence(self):
        c = self.bay_approach()
        for _ in range(60):
            self.step(c)
        for dx in np.linspace(0,-5,20):
            self.step(c+[dx,0])
        for dx in np.linspace(-5,0,20):
            self.step(c+[dx,0])
        self.assertEqual(self.guard.state,'LANE')
        self.assertTrue(self.guard.perception.verified_stands)
        self.step()
        self.assertFalse(self.guard.perception.verified_stands)
        for dx in np.linspace(0,9,32):
            self.step(c+[dx,0])
        self.assertEqual(self.guard.state,'HOLD')

    def test_recheck_follows_bend_around_confirmed_neighbour(self):
        c = self.bay_approach()
        # Turn away from a second parked object inside the straight box.
        self.route[25:,:] = self.route[25]
        self.route[25:,1] -= np.arange(175)*.4
        other = np.array([-240.,-32.])
        sensor = self.guard.perception
        sensor.bays['neighbour'] = other
        for _ in range(65):
            self.assertTrue(self.step(c,other)[0])
        self.assertFalse(sensor.parked('neighbour',self.t))
        for _ in range(22):
            self.step(c,other)
        self.assertTrue(sensor.parked('neighbour',self.t))
        # A return on the actual bend is outside the straight box.
        for _ in range(18):
            self.assertTrue(self.step(c,other,self.route[66])[0])
        for _ in range(16):
            self.step(c,other)
        self.assertEqual(self.guard.state,'LANE')

    def test_pause_outside_bay_stays_blocked(self):
        c = self.bay_approach()
        for dx in np.linspace(0,13,35):
            self.step(c+[dx,0])
        for _ in range(85):
            self.assertTrue(self.step(c+[13,0])[0])
        self.assertEqual(self.guard.state,'HOLD')

    def test_two_observed_tracks(self):
        for dy in np.arange(0,91,.4):
            self.step([203.,5.-dy],[203.,-80.+dy])
            if 46<dy<70:
                self.assertEqual(self.guard.state,'HOLD')
        self.assertEqual(self.guard.observations,2)
        self.assertEqual(self.guard.cycles,1)

    def test_delta_entry_waits_beyond_bay_departure_and_pause(self):
        self.route = np.vstack((np.linspace([-210.,-47.],[-226.,-24.5],72),
                                np.linspace([-226.,-24.5],[-270.,-32.],120)))
        self.guard = Yield(np.zeros(len(self.route)),self.route,{})
        for _ in range(25):
            self.assertFalse(self.step([-280.,-51.75])[0])
        for x in np.linspace(-280.,-270.,32):
            self.step([x,-51.75])
        self.assertEqual(self.guard.state,'HOLD')
        for point in np.linspace([-270.,-51.75],[-242.,-21.],120):
            self.assertTrue(self.step(point)[0])
        for x in np.linspace(-242.,-226.,48):
            self.assertTrue(self.step([x,-21.])[0])
        for _ in range(80):
            self.assertTrue(self.step([-226.,-21.])[0])
        self.assertEqual(self.guard.observations,0)
        for x in np.linspace(-226.,-185.,120):
            self.step([x,-21.])
        self.assertEqual(self.guard.observations,1)
        self.assertEqual(self.guard.state,'LANE')

    def test_delta_hangar_face_then_departure(self):
        route = np.column_stack((np.full(130,-270.),np.linspace(-32,19.6,130)))
        self.guard = Yield(np.zeros(130),route,{}, {'stand':(-297.5,-10.75)})
        self.route = route
        for x in np.linspace(-300,-294,30):
            self.step([x,-10.75])
        self.assertEqual(self.guard.state,'LANE')
        for x in np.linspace(-294,-285,30):
            self.step([x,-10.75])
        self.assertEqual(self.guard.state,'HOLD')

    def test_clipped_stand_then_real_departure_in_both_directions(self):
        bay = np.array([203.,-149.])
        for sign,direction in ((1,'overtake'),(-1,'head-on')):
            with self.subTest(direction=direction):
                route = np.column_stack((np.full(180,203.-5*sign),-56+sign*np.arange(180)*.4))
                sensor = Yield(np.full(180,4.),route,{'bay':bay},{'bay':bay-[0.,22.]}).perception
                # The back disappears at the range limit, but the front stays fixed.
                for i in range(16):
                    cloud = bay+np.column_stack((np.zeros(28),np.linspace(-6.+.32*i,6.73,28)))
                    self.assertFalse(sensor.update(cloud,0,i*.08))
                self.assertIsNotNone(sensor.tracks[0].velocity())
                # Translation of the entire shape must rearm detection immediately.
                tracks = sensor.update(cloud+[0.,.48],0,16*.08)
                self.assertEqual(tracks[0].direction,direction)

    def test_stand_edge_needs_continuous_scans(self):
        bay = np.array([-275.5,-31.25])
        sensor = Yield(np.zeros(240),self.route,{'D2':bay},{'D2':bay-[22.,0.]}).perception
        cloud = bay+np.array([[6.7,.3],[6.7,-.3],[1.,0.],[-2.,.5]])
        for i in range(9):
            sensor.update(cloud,0,.08*i)
        self.assertTrue(sensor.stationary_candidate(bay,.64))
        sensor.update(cloud,0,.88)
        self.assertFalse(sensor.stationary_candidate(bay,.88))
        for i in range(9):
            sensor.update(cloud,0,.96+.08*i)
        self.assertTrue(sensor.stationary_candidate(bay,1.60))
        sensor.update(np.empty((0,2)),0,1.68)
        self.assertFalse(sensor.stationary_candidate(bay,1.68))

    def test_same_and_opposing_pass(self):
        for direction,sign in [('overtake',1),('head-on',-1)]:
            route = np.column_stack((np.full(180,203.-5*sign),-56+sign*np.arange(180)*.4))
            guard = Yield(np.full(180,4.),route,{})
            for i,y in enumerate(np.linspace(-109,-30,200)):
                # Right shoulder for each direction, in the sensor frame.
                pos = route[0]+[-sign*(3.9 if i>20 else 0.),0.]
                points = np.zeros((31,4),np.float32)
                points[:,0] = (y-pos[1])*sign+np.linspace(-4,4,31)
                points[:,1] = (pos[0]-203)*sign
                points[:,2] = -.6
                guard.update(SimpleNamespace(raw_data=points.tobytes()),pos,
                             sign*np.pi/2,route[0],sign*np.pi/2,0,0.,.08*i)
                if i==100:
                    self.assertEqual(guard.state,'HOLD')
                    self.assertEqual(guard.observations,0)
            self.assertEqual(guard.edge_passes,{direction})
            self.assertEqual(guard.observations,1)

    def test_partial_silhouette_reclassified_before_junction_exit(self):
        route = np.column_stack((np.full(180,208.),-42-np.arange(180)*.4))
        sensor = Yield(np.full(180,4.),route,{}).perception
        for i in range(136):
            # A grazing return initially suggests a transverse approach.
            x = 204.-.17*min(i,12)
            y = -100.+.14*min(i,12)+.24*max(0,i-12)
            cloud = np.column_stack((x+np.linspace(-3,3,24),np.full(24,y)))
            tracks = sensor.update(cloud,0,i*.08)
            if i==12:
                self.assertIsNone(tracks[0].direction)
                self.assertTrue(tracks[0].occupied)
        self.assertEqual(tracks[0].direction,'head-on')
        self.assertFalse(tracks[0].occupied)
        self.assertEqual(sensor.passages,0)

    def test_delta_wait_on_bend_then_park_inside_junction_radius(self):
        route = np.vstack((np.linspace([-253.,-43.],[-263.,-35.],50),
                           np.column_stack((np.full(60,-263.),np.linspace(-35.,-11.,60)))))
        bays = {'델타 2':np.array([-275.5,-31.25])}
        sensor = Yield(np.zeros(len(route)),route,bays).perception
        def observe(i,x,y):
            cloud = np.column_stack((x+np.linspace(-5,5,20),np.full(20,y)))
            return sensor.update(cloud,0,i*.08)
        for i,x in enumerate(np.linspace(-220.,-263.,90)):
            active = observe(i,x,-21.-10.25*i/89)
        self.assertTrue(active[0].inbound)
        for i in range(90,135):
            self.assertTrue(observe(i,-263.,-31.25))
        for i,x in enumerate(np.linspace(-263.,-275.5,26),135):
            observe(i,x,-31.25)
        for i in range(161,208):
            active = observe(i,-275.5,-31.25)
        self.assertFalse(active)
        self.assertEqual(sensor.delta_arrivals,{'델타 2'})
        self.assertEqual(sensor.passages,1)

    def test_delta_aisle_release(self):
        route = np.column_stack((np.full(160,-263.),np.linspace(-45,18.6,160)))
        bays = {'델타 2':np.array([-275.5,-31.25]),'델타 3':np.array([-275.5,-10.75])}
        for name,bay in bays.items():
            sensor = Yield(np.zeros(len(route)),route,bays).perception
            def observe(x,y,t):
                cloud = np.column_stack((x+np.linspace(-5,5,20),np.full(20,y)))
                return sensor.update(cloud,0,t)
            for i,x in enumerate(np.linspace(-214,-263,100)):
                observe(x,-21+(bay[1]+21)*i/99,i*.08)
            for i in range(60):
                self.assertTrue(observe(-263,bay[1],8+i*.08))
            # Losing sight of an occupied aisle cannot establish clearance.
            for i in range(40):
                self.assertTrue(sensor.update(np.empty((0,2)),0,12.8+i*.08))
            self.assertFalse(sensor.delta_arrivals)
            for i,x in enumerate(np.linspace(-263,-275.5,24)):
                observe(x,bay[1],16+i*.08)
            # A gap during parking must restart the stability check.
            for i in range(16):
                self.assertTrue(observe(-275.5,bay[1],18+i*.08))
            for i in range(8):
                self.assertTrue(sensor.update(np.empty((0,2)),0,19.28+i*.08))
            for i in range(45):
                active = observe(-275.5,bay[1],19.92+i*.08)
                if i<24:
                    self.assertTrue(active)
            self.assertFalse(active)
            self.assertEqual(sensor.delta_arrivals,{name})
            self.assertEqual(sensor.passages,1)

    def test_short_range_obstacle(self):
        self.assertTrue(self.step([238.,-21.])[0])

    def test_a4_pickup_silhouette_changes(self):
        sensor = self.guard.perception
        sensor.route = np.column_stack((np.full(150,203.),91.-.4*np.arange(150)))
        sensor.bays['A4'] = np.array([203.,107.])
        sensor.cloud = np.column_stack((np.linspace(200.,206.,24),np.full(24,107.)))
        self.assertFalse(sensor.parked('A4',0.))
        self.assertTrue(sensor.parked('A4',1.6))
        v = np.array([0.,-1.8])
        self.assertIsNone(sensor.conflict(np.array([203.,104.8]),v,0))
        self.assertIsNotNone(sensor.conflict(np.array([203.,98.]),v,0))

    def test_pickup_needs_stationary_points(self):
        sensor = self.guard.perception
        sensor.cloud = np.empty((0,2))
        self.assertFalse(sensor.parked('A2',100.))
        sensor.cloud = np.column_stack((np.linspace(142,148,20),np.full(20,-91)))
        self.assertFalse(sensor.parked('A2',101.))
        self.assertTrue(sensor.parked('A2',102.6))


if __name__=='__main__':
    unittest.main()
