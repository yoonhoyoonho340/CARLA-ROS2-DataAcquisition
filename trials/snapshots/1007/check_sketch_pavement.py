"""Projection and wheel-paint checks. No CARLA server required."""
from pathlib import Path
from types import SimpleNamespace
import unittest

import carla
import numpy as np

from collision_avoidance_system.sketch_hangars import named_hangars, parking_stops, placements
from preview_sketch_taxi import c_straight, f_parking, taxi_pavement
from sketch_pavement import Pavement, ground_projection
from sketch_traffic import taxi_path, wheel_path


class PavementTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        xml = Path(__file__).resolve().parents[1] / 'maps/sketch_town_wide.xodr'
        cls.town = carla.Map('map',xml.read_text())

    def test_taxi_previews_include_both_endpoints(self):
        for route in (c_straight,f_parking):
            position,length,*_ = route(self.town)
            line,normal = taxi_pavement(position,length).stripes[0]
            self.assertTrue(np.isfinite(normal).all())
            for i,s in ((0,0),(-1,length)):
                self.assertAlmostEqual(np.linalg.norm(line[i]-position(s)),4.0635,places=4)

    def test_front_contact_on_every_arrival_and_departure(self):
        layout = tuple(placements(self.town))
        for station in (False,True):
            stops = dict(named_hangars(layout)) if station else parking_stops(layout)
            self.assertEqual(len(stops),8)
            for key,home in stops.items():
                for slot in range(4):
                    path = taxi_path(home,key.startswith('알파'),slot,station)
                    wheels = wheel_path(path)
                    for i in (0,len(path)//2,len(path)-1):
                        heading = path[min(i+4,len(path)-1)]-path[max(i-4,0)]
                        np.testing.assert_allclose(wheels[i]-path[i],4.0635*heading/np.linalg.norm(heading),atol=1e-6)
                    # Place an overhead camera on the bend with the greatest turn.
                    turn = np.linalg.norm(np.diff(path,n=2,axis=0),axis=1).argmax()+1
                    frame = SimpleNamespace(fov=90.,transform=carla.Transform(
                        carla.Location(*wheels[turn],5.),carla.Rotation(pitch=-90)))
                    rgb = np.full((128,128,3),[112,101,97],np.uint8)
                    Pavement([wheels]).render(rgb,frame)
                    self.assertTrue(self.yellow(rgb[64,64]),(station,key,slot))

    @staticmethod
    def yellow(pixel):
        r,g,b = pixel
        return r>200 and g>145 and b<75

    def test_same_point_from_two_viewpoints(self):
        p = Pavement([np.array([[-100,2],[100,2]])])
        for yaw in (0.,15.):
            pose = carla.Transform(carla.Location(0,0,8),carla.Rotation(pitch=-25,yaw=yaw))
            frame = SimpleNamespace(fov=90.,transform=pose)
            rgb = np.full((480,800,3),[117,105,101],np.uint8)
            p.render(rgb,frame)
            for x in (10.,16.,26.):
                d,lateral,up,_ = np.asarray(pose.get_inverse_matrix()) @ [x,2,0,1]
                u,v = round(400+400*lateral/d),round(240-400*up/d)
                self.assertTrue(self.yellow(rgb[v,u]))
                ground = ground_projection(800,480,400,pose) @ [u,v,1.]
                self.assertAlmostEqual(ground[1]/ground[2],2.,delta=.08)

    def test_preserve_vehicle_grass_markings_and_sky(self):
        frame = SimpleNamespace(fov=90.,transform=carla.Transform(carla.Location(z=8)))
        p = Pavement([np.array([[-20.,0.],[200.,0.]])])
        image = np.full((200,240,3),[105,93,90],np.uint8)
        colours = [(255,0,75),(0,0,0),(220,220,220),(0,210,0),(98,117,70),(240,199,0)]
        for i,colour in enumerate(colours):
            image[110+i*12:122+i*12,100:140] = colour
        before = image.copy()
        p.render(image,frame)
        np.testing.assert_array_equal(image[:100],before[:100])
        np.testing.assert_array_equal(image[110:182,100:140],before[110:182,100:140])
        self.assertTrue(self.yellow(image[190,120]))
        self.assertFalse(np.array_equal(image[190,95],before[190,95]))


if __name__=='__main__':
    unittest.main()
