"""One grass-to-grass crossing on an outer road. Background and display only."""
import math
import random

import carla
import cv2
import numpy as np

from sketch_ground import GROUND_Z


class Deer:
    speed = 5.8
    stride = 2.6

    def __init__(self,town,roads,route,spans,seed,first_only=False):
        # One draw over the entire mission, independent of the traffic RNG.
        # A dedicated section preview always runs toward Delta.
        self.leg = 0 if first_only else random.Random(seed).randrange(len(spans))
        # Pick a gentle stretch on the selected B or I link.
        # The waypoint is on our lane, so the two edges are asymmetric.
        a,b = spans[self.leg]
        wp = town.get_waypoint(carla.Location(*route[(a+b)//2]),project_to_road=False)
        road = next((name for name in ('B','I') if wp and int(roads[name].get('id'))==wp.road_id),None)
        if road is None:
            raise ValueError('No outer road for the deer crossing')
        rng = random.Random(seed)
        s = (235. if road=='B' else 296.)+rng.uniform(-14.,14.)
        lane = town.get_waypoint_xodr(wp.road_id,wp.lane_id,s)
        opposite = town.get_waypoint_xodr(wp.road_id,-wp.lane_id,s)
        right = lane.lane_width/2+lane.get_right_lane().lane_width
        left = lane.lane_width/2+opposite.lane_width+opposite.get_right_lane().lane_width
        self.road = road
        p = lane.transform.location
        self.origin = np.array([p.x,p.y])
        side = lane.transform.get_right_vector()
        self.axis = np.array([side.x,side.y])
        if rng.choice((False,True)):
            self.axis *= -1.
            left,right = right,left
        self.entry,self.exit = -left,right
        self.first = self.actor = None
        self.finished = self.crossed = False
        self.clearance = math.inf
        self.rebind(route,spans)
        print('Encounter plan deer',road,'leg',self.leg+1,'of',len(spans),'at',self.origin.round(1),flush=True)

    def rebind(self,route,spans):
        """A Delta waiting loop may shift later indices but never re-roll the crossing."""
        if self.first is not None:
            return
        a,b = spans[self.leg]
        self.crossing = a+int(np.argmin(np.linalg.norm(route[a:b]-self.origin,axis=1)))
        self.trigger = self.crossing-60  # 24 m upstream at 0.4 m per sample

    def offset(self,frame):
        # Keep running well into the opposite grass, past the camera frustum.
        return -11.+self.speed*.08*(frame-self.first)

    def ground(self,d):
        return GROUND_Z*min(1.,max(0.,self.entry-d,d-self.exit)*2)

    def bounce(self,d):
        return .055*math.cos(2*math.pi*d/self.stride)

    def advance(self,world,tick,index):
        """Place the torso for the next physics step, independently of braking."""
        if self.finished or index<self.trigger:
            return
        if self.first is None:
            self.first = tick+1
            print('Audit deer start',self.road,'grass',round(self.entry+11.,1),'m',flush=True)
        d = self.offset(tick+1)
        if d>=32.:
            self.close()
            self.finished = True
            print('Audit deer finished in grass',round(d-self.exit,1),'m past edge',flush=True)
            return
        # A sideways native rounded prop has a 70 x 43 x 38 cm envelope.
        # Its local origin is at one end. The raw ray_cast sensor sees the prop.
        xy = self.origin+(d+.353)*self.axis
        tf = carla.Transform(carla.Location(*xy,.69+self.ground(d)+self.bounce(d)),
                             carla.Rotation(pitch=90,yaw=math.degrees(math.atan2(*self.axis[::-1]))))
        if self.actor is None:
            bp = world.get_blueprint_library().find('static.prop.trashbag')
            self.actor = world.spawn_actor(bp,tf)
            self.actor.set_simulate_physics(False)
        else:
            self.actor.set_transform(tf)

    def audit(self,tick,pos,yaw):
        if self.first is None or tick<self.first or self.finished:
            return
        d = self.offset(tick)
        if d>=self.exit+1. and not self.crossed:
            self.crossed = True
            print('Audit deer beyond opposite shoulder',self.road,flush=True)
        # Conservative envelope for legs/head beyond the physical torso.
        c,s = math.cos(yaw),math.sin(yaw)
        delta = self.origin+d*self.axis-pos
        rel = np.abs(np.array([[c,s],[-s,c]])@delta)
        self.clearance = min(self.clearance,np.linalg.norm(np.maximum(0.,rel-[2.55,1.]))-1.)

    def close(self):
        if self.actor is not None:
            self.actor.destroy()
            self.actor = None

    def render(self,rgb,frame):
        if self.first is None or frame.frame<self.first:
            return
        d = self.offset(frame.frame)
        if d<32.:
            draw_deer(rgb,frame,self.origin+d*self.axis,self.axis,self.ground(d),
                      2*math.pi*d/self.stride,self.bounce(d))


def draw_deer(rgb,frame,xy,axis,ground,phase,bob):
    """Articulated water deer in the spectator camera's *captured* pose."""
    h,w = rgb.shape[:2]
    f = w/(2*math.tan(math.radians(frame.fov)/2))
    across = np.array([-axis[1],axis[0]])
    local = np.array([[*axis,0.,0.],[*across,0.,0.],[0.,0.,1.,0.],[*xy,ground,1.]])
    camera = local @ np.array(frame.transform.get_inverse_matrix()).T
    depth,right,up = camera[3,:3]
    if depth<1.:
        return
    u,v = w/2+f*right/depth,h/2-f*up/depth
    r = math.ceil(2*f/depth)+3
    x,y = max(0,int(u)-r),max(0,int(v)-r)
    crop = rgb[y:max(0,int(v)+r),x:max(0,int(u)+r)]
    if not crop.size:
        return
    # Supersample just the animal (typically 20–40 pixels high).
    image = cv2.resize(crop,None,fx=3,fy=3,interpolation=cv2.INTER_LINEAR)
    def project(points):
        a,b,c = (np.asarray(points)@camera[:3,:3]+camera[3,:3]).T
        return np.rint(3*np.column_stack((w/2-x+f*b/a,h/2-y-f*c/a))).astype(np.int32)

    def patch(colour,points,side=0.):
        uv = project([(px,side,pz+.69+bob) for px,pz in points])
        cv2.fillPoly(image,[uv],colour,cv2.LINE_AA)

    shadow = image.copy()
    angles = np.linspace(0,2*math.pi,18)
    outline = project([(.73*math.cos(a),.28*math.sin(a),.01) for a in angles])
    cv2.fillConvexPoly(shadow,outline,(39,28,20),cv2.LINE_AA)
    cv2.addWeighted(shadow,.35,image,.65,0,dst=image)
    dark,coat,light,cream = (60,33,23),(158,84,37),(207,132,65),(250,221,173)
    near = 1 if camera[1,0]<0 else -1

    def legs(side):
        # Hooves sweep backwards in stance and fold on recovery. The hind
        # hocks flex in the opposite direction to the front knees.
        for end in (-1,1):
            step = (phase/(2*math.pi)+.08*side+(.5 if end<0 else 0.))%1.
            hip = end*.30
            if step<.25:
                # A quarter-stride of ground contact without sliding.
                lift = 0.
                hoof = hip+Deer.stride*(.125-step)
            else:
                swing = math.pi*(step-.25)/.75
                lift = .22*math.sin(swing)
                hoof = hip-Deer.stride*.125*math.cos(swing)
            z = -.69-bob+lift
            knee = .55*hip+.45*hoof+end*(.06+lift*.36)
            ankle = .22*hip+.78*hoof-.07*end
            patch(coat if side==near else dark,
                  [(hip-.105,.01),(hip+.11,.02),(knee+.05,-.33+lift*.4),
                   (ankle+.033,z+.13),(hoof+.027,z),(hoof-.037,z),
                   (ankle-.04,z+.13),(knee-.06,-.33+lift*.4)],side*.14)
            patch(dark,[(hoof-.042,z+.07),(hoof+.025,z+.07),(hoof+.07,z),(hoof-.045,z)],side*.14)

    legs(-near)
    patch(cream,[(-.4,.13),(-.62,.16),(-.53,.035),(-.4,0.)])
    patch(dark,[(-.51,.08),(-.41,.23),(-.22,.28),(.32,.24),(.54,.38),(.55,.06),
                (.4,-.16),(.18,-.22),(-.33,-.21),(-.51,-.11)])
    patch(coat,[(-.49,.06),(-.4,.21),(-.24,.25),(.3,.21),(.57,.44),(.63,.27),
                (.44,-.06),(.23,-.2),(-.31,-.19),(-.49,-.09)])
    patch(light,[(-.46,.08),(-.26,.18),(.29,.12),(.48,.24),(.36,-.08),
                 (.12,-.17),(-.3,-.15),(-.45,-.03)],near*.12)
    patch(cream,[(.38,-.09),(.61,.33),(.66,.27),(.5,-.02)],near*.11)
    legs(near)
    # Antlerless profile, upright ears and a short, dark muzzle.
    for side in (-1,1):
        ear = .42+.10*side
        patch(dark,[(.53,.39),(ear-.05,.67),(ear+.055,.63),(.65,.41)],side*.09)
        patch(light,[(.56,.42),(ear,.61),(.62,.44)],side*.1)
    patch(coat,[(.48,.41),(.57,.51),(.72,.48),(.89,.32),(.82,.23),(.59,.27)])
    patch(light,[(.54,.39),(.69,.45),(.84,.31),(.73,.27),(.57,.3)],near*.09)
    patch(dark,[(.8,.32),(.9,.34),(.9,.25),(.84,.23)])
    patch((25,17,15),[(.645,.42),(.715,.42),(.71,.36),(.65,.36)],near*.11)
    cv2.resize(image,(crop.shape[1],crop.shape[0]),dst=crop,interpolation=cv2.INTER_AREA)
