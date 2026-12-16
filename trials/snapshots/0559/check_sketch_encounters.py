"""Offline checks of motion, independent LiDAR evidence and mission geometry."""
from contextlib import redirect_stdout
import io
from pathlib import Path
import unittest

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


class EncounterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        xml = Path(__file__).resolve().parents[1]/'maps/sketch_town_wide.xodr'
        cls.town = demo.carla.Map('map',xml.read_text())
        cls.roads = demo.vehicle_network(cls.town)[0]
        cls.layout = tuple(demo.placements(cls.town))

    def plan(self, codes, kind, mode='station', seed=42, south=False):
        labels = (dict(demo.named_hangars(self.layout)) if mode=='station'
                  else demo.parking_stops(self.layout))
        selected = [('알파 ' if k[0]=='A' else '델타 ')+k[1] for k in codes]
        sim = demo.Traffic(labels,seed,mode,selected,tour=True,requested=kind)
        mission = demo.sketch_routes.schedule(self.town,self.roads,codes,demo.resample,sim,south)
        baseline = demo.sketch_routes.build(self.town,self.roads,codes,demo.resample,mode=='landing',south)
        np.testing.assert_array_equal(mission[0],baseline[0])
        self.assertEqual(mission[4],baseline[4])
        return sim,mission

    def test_demo_seed(self):
        sim,_ = self.plan(['D4','A2','A3'],'auto',seed=2652359219,south=True)
        self.assertEqual(sim.scenario,('알파 4',5437,18))
        self.assertIsNotNone(sim.crossing_gate)

    def test_served_bay_only_after_dropoff(self):
        sim,mission = self.plan(['A3','A4'],'rear')
        key,i,_ = sim.scenario
        self.assertEqual(key,'알파 3')
        sim.update(None,0.,mission[0][i],0.,i,())
        self.assertFalse(sim.reservations)
        sim.update(None,1.,mission[0][i],0.,i,sim.selected)
        self.assertEqual(len(sim.reservations),1)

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
        self.assertFalse(sim.reservations)
        sim.update(None,1.,route[i],0.,i,sim.selected)
        self.assertEqual(len(sim.reservations),1)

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
                self.assertFalse(sim.reservations)
                sim.update(None,1.,where,0.,i,())
                moves = list(sim.movements.values())
                self.assertEqual(len(moves),2 if kind in ('consecutive','simultaneous') else 1)
                self.assertTrue(all(not g.flags.writeable for g in sim.reservations))
                self.assertEqual(len(sim.reservations),len(moves))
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
                        u,v = [g[1]-g[0] for g in sim.reservations]
                        self.assertLess(u@v,0)
                    else:
                        self.assertGreater(b.delay,0)
                for t in np.arange(1,90,.2):
                    sim.update(None,t,where,0.,i,())
                self.assertEqual(sim.actual,set(sim.movements))
                self.assertFalse(sim.contacts)
                self.assertEqual(len(sim.reservations),len(moves))

    def test_wait_for_both(self):
        guard = demo.Yield([])
        gates = np.array([[-12,0],[0,0],[12,0]])
        guard.reserve_access([gates,gates])
        def observe(x,count):
            points = np.empty((0,2)) if x is None else np.c_[np.full(20,x),np.linspace(-2,2,20)]
            for _ in range(count):
                waiting = guard.access_busy(points,0.)
            return waiting
        for n in range(2):
            self.assertTrue(observe(None,120))
            self.assertTrue(observe(12,5))
            self.assertTrue(observe(-12,3))
            self.assertTrue(observe(0,100))
            self.assertTrue(observe(None,40))
            self.assertEqual(observe(12,3),n==0)
            self.assertEqual(guard.observations,n+1)

    def test_landing(self):
        for kind in ('access','pause','delayed','consecutive'):
            sim,_ = self.plan(['D2','D3'],kind,'landing')
            self.assertEqual(sim.kind,kind)
            self.assertTrue(set(sim.movements).issubset(sim.selected))


if __name__=='__main__':
    unittest.main()
