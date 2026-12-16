"""Small offline checks for the controller; never imported by the demo."""
from types import SimpleNamespace
import unittest
import numpy as np
from sketch_yield import Yield


class TestYield(unittest.TestCase):
    def setUp(self):
        self.guard = Yield(np.full(100,8.))
        self.t = 0.

    def step(self, distance=None, shift=0., progress=0., speed=0.):
        points = np.zeros((0 if distance is None else 100,4),np.float32)
        if distance is not None:
            points[:,0] = distance
            points[:,1] = np.linspace(-8,0,len(points))-shift
            points[:,2] = -.5
        self.t += .08
        scan = SimpleNamespace(raw_data=points.tobytes())
        return self.guard.update(scan,np.array([progress,shift]),0.,np.array([progress,0.]),
                                 0.,0,speed,self.t)

    def approaching(self):
        for i in range(14):
            self.step(45-i*.64,progress=i*.4,speed=5)

    def test_ego_motion_is_not_oncoming(self):
        for i in range(20):
            self.step(45-i*.4,progress=i*.4,speed=5)
        self.assertEqual(self.guard.state,'LANE')

    def test_no_shoulder(self):
        self.guard.margins[:] = 0.
        self.approaching()
        self.assertEqual(self.guard.state,'LANE')
        self.assertTrue(self.step(5)[0])

    def test_planned_crossing_needs_ordered_lidar_evidence(self):
        route = np.column_stack([np.arange(150)*.4,np.zeros(150)])
        plan = np.column_stack([np.full(101,40.),np.linspace(-25,25,101)])
        self.guard.departure(plan+[80.,0.],route,0)
        self.assertIsNone(self.guard.crossing)
        self.guard.departure(plan,route,0)
        self.step()
        self.assertEqual(self.guard.state,'PULL')
        self.step(shift=4)
        for _ in range(350):
            self.step(shift=4)
        self.assertEqual(self.guard.state,'HOLD')
        def observe(side):
            pts = np.column_stack([np.linspace(37,43,30),np.full(30,side)])
            for _ in range(4):
                self.guard.crossing_busy(pts,self.t)
        observe(15)
        self.assertEqual(self.guard.phase,0)
        observe(-6)
        observe(0)
        for _ in range(30):
            self.step(shift=4)
        self.assertEqual(self.guard.state,'HOLD')
        observe(14)
        observe(0)
        self.assertFalse(self.guard.passed)
        for _ in range(16):
            self.step(shift=4)
        self.assertEqual(self.guard.state,'RETURN')

    def test_short_shoulder_is_not_a_merge_lane(self):
        route = np.column_stack([np.arange(150)*.4,np.zeros(150)])
        plan = np.column_stack([np.full(101,40.),np.linspace(-25,25,101)])
        self.guard.departure(plan,route,0)
        self.guard.margins[55:] = 0
        self.step()
        self.assertEqual(self.guard.state,'LANE')

    def test_hold_until_passed(self):
        self.approaching()
        self.assertEqual(self.guard.state,'PULL')
        for i in range(50):
            self.step(25)
        self.assertEqual(self.guard.state,'PULL')
        self.step(20,shift=4)
        for _ in range(340):
            self.step(None,shift=4)
        self.assertEqual(self.guard.state,'HOLD')
        self.step(-10,shift=4)
        for _ in range(20):
            self.step(9,shift=4)
        self.assertEqual(self.guard.state,'HOLD')
        for _ in range(15):
            self.step(None,shift=4)
        self.assertEqual(self.guard.state,'RETURN')
        for _ in range(60):
            self.step(None,speed=4)
        self.assertEqual(self.guard.cycles,1)


if __name__ == '__main__':
    unittest.main()
