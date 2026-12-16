"""Raw 360-degree LiDAR obstacle yielding on the flat Sketch Town map."""
from sketch_lidar import Perception, SmallCrossing
import math
import numpy as np
import carla


def shoulders(town, route, headings):
    # Navigation data only. Require a continuous, paved right shoulder.
    margins = np.zeros(len(route))
    for i, (x,y) in enumerate(route):
        wp = town.get_waypoint(carla.Location(x=x,y=y),project_to_road=False)
        if not wp or wp.is_junction or wp.lane_width < 7:
            continue
        side = wp.get_right_lane()
        if not side or side.lane_type != carla.LaneType.Shoulder:
            continue
        a = headings[i]
        q = wp.transform.location
        # The standalone mesh interpolates between section endpoints on
        # straight roads. Interior polynomial bulges may have no pavement.
        # Use the narrowest section width and the route-to-centre distance.
        offset = (q.y-y)*math.cos(a)-(q.x-x)*math.sin(a)
        margins[i] = wp.lane_width/2 + side.lane_width + offset
    paved = np.flatnonzero(margins)
    for part in np.split(paved,np.flatnonzero(np.diff(paved)>1)+1):
        if len(part):
            margins[part] = max(0.,min(margins[part])-2.05)
    return margins


class Yield:
    def __init__(self, margins, route, bays, hangars=None):
        self.margins = np.asarray(margins)
        self.perception = Perception(route,bays,hangars)
        self.small = SmallCrossing()
        self.state = 'LANE'
        self.offset = self.goal = 0.
        self.clear_since = None
        self.points = np.empty((0,2))
        self.cycles = 0
        self.status = ''
        self.edge_passes = set()
        self.caution_until = 0
        self.last_yield_passages = 0

    @property
    def observations(self):
        return self.perception.passages+self.small.passages

    def change(self, new, t, shift, speed):
        print('LiDAR',self.state,'->',new,'at',round(t,2),'shift',round(shift,2),
              'speed',round(speed,2),'m/s',flush=True)
        self.state = new

    def stand_exit_blocked(self,index,near,verified):
        # At a bend the old straight clearance box can run into a parked
        # neighbour. Keep every unconfirmed return and check the actual
        # next 32 m of route even where it curves outside that box.
        sensor = self.perception
        points = sensor.cloud
        for bay in ([tr.verification[2] for tr in verified] +
                    [sensor.bays[k] for k in sensor.arrived]):
            near &= np.linalg.norm(points-bay,axis=1)>=7.
        if near.any():
            return True
        path = sensor.route[index:index+81:2]
        return np.any(np.linalg.norm(points[:,None]-path,axis=2)<3.)

    def update(self, scan, pos, yaw, center, heading, index, speed, t):
        # No semantic labels, scene handles, scenario times or actor transforms.
        raw = np.frombuffer(scan.raw_data, np.float32).reshape(-1,4)
        xy = raw[(raw[:,2]>-1.75)&(raw[:,2]<1.1),:2]
        xy = xy[(abs(xy[:,0])>2.65)|(abs(xy[:,1])>1.15)]
        self.points = xy
        f = np.array([math.cos(heading), math.sin(heading)])
        n = np.array([-f[1], f[0]])
        shift = float((pos-center)@n)
        a = yaw-heading
        x,y = (xy @ np.array([[math.cos(a),math.sin(a)],[-math.sin(a),math.cos(a)]])).T
        y += shift
        cloud = pos + x[:,None]*f + (y-shift)[:,None]*n
        active = self.perception.update(cloud,index,t)
        self.status = 'CROSSING' if any(tr.occupied for tr in active) else 'APPROACH SEEN'
        longitudinal = [tr for tr in active if tr.direction]
        for tr in longitudinal:
            if (tr.frames[-1][0]==t and tr.occupied and abs(tr.along)<3
                    and tr.direction not in self.edge_passes):
                if self.state=='HOLD' and shift>3.5 and speed<.1:
                    self.edge_passes.add(tr.direction)
                    print('LiDAR edge pass',tr.direction,round(t,2),'shift',round(shift,2),flush=True)
        approach_cap = math.inf
        if active and self.state in ('LANE','RETURN'):
            self.clear_since = None
            room = self.margins[index:index+70]
            # Pull over only if there is sufficient road before the conflict.
            gap = min(abs(tr.along) if tr.direction else np.linalg.norm(pos-tr.zone)
                      for tr in active)
            # A vehicle approaching from behind moves in the same direction
            # as the shuttle during the manoeuvre. A head-on pass closes faster.
            rear_only = longitudinal and all(tr.direction=='overtake' for tr in active)
            clearance = 24. if rear_only else 36.
            if (self.state=='LANE' and gap>clearance and len(room)==70 and min(room)>3.5
                    and not np.any((x>-4)&(x<28)&(y>1)&(y<12))):
                self.goal = min(4.,min(room))
                self.change('PULL',t,shift,speed)
            elif (self.state=='LANE' and gap>(clearance if longitudinal else 45.) and
                  any(len(self.margins[j:j+70])==70 and min(self.margins[j:j+70])>3.5
                      for j in range(index+1,index+(110 if longitudinal else 31)))):
                approach_cap = 4. if longitudinal else 2.5
            else:
                self.change('HOLD',t,shift,speed)
        cap,brake = approach_cap,False
        if self.state=='PULL':
            self.offset = min(self.goal,self.offset+.135)
            cap = 3.75
            if shift>=self.goal-.25:
                brake = True
                if speed<.1:
                    self.change('HOLD',t,shift,speed)
        if self.state=='HOLD':
            brake = True
            verified = [tr for tr in active if self.perception.stationary_in_stand(tr,t,speed<.08)]
            waiting = len(verified)!=len(active)
            if not waiting:
                self.status = 'CHECK CLEAR'
            elif any(tr.verification for tr in active) and not any(tr.occupied for tr in active):
                self.status = 'RECHECK BAY'
            near = (x>-6)&(x<32)&(y>-10)&(y<shift+2)
            busy = near.any()
            # An inbound track is removed once parked. Its returns can
            # still intersect the straight box outside the curved path.
            delta_clear = self.perception.delta_arrivals and -280<center[0]<-240
            if (verified or delta_clear) and not waiting and self.offset==0 and abs(shift)<.6:
                busy = self.stand_exit_blocked(index,near,verified)
            if waiting or busy:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = t
            elif t-self.clear_since>1.:
                for tr in verified:
                    # Discard the false alert, not the track. Subsequent
                    # measured movement can establish a new conflict.
                    print('LiDAR stationary in stand',tr.number,round(t,2),
                          'at',tr.verification[2].round(1),flush=True)
                    self.perception.verified_stands.add(tuple(tr.verification[2]))
                    tr.zone = tr.direction = tr.along = tr.verification = None
                    self.caution_until = index+25  # 10 m at 0.4 m per sample
                self.change('RETURN',t,shift,speed)
        if self.state=='RETURN':
            self.offset = max(0.,self.offset-min(.15,speed*.08*.54))
            cap = 4.6
            if self.offset==0 and abs(shift)<.35:
                self.change('LANE',t,shift,speed)
                if self.perception.passages>self.last_yield_passages:
                    self.cycles += 1
                    self.last_yield_passages = self.perception.passages
        if index<self.caution_until:
            cap = min(cap,2.)
        # Check the swept path as well as the immediate front of the car.
        target = shift + np.clip(x/13,0,1)*(self.goal-shift if self.state=='PULL'
                                             else -shift if self.state=='RETURN' else 0.)
        risk = (x>0)&(abs(y-target)<1.7)
        self.near_brake = False
        if np.any(risk):
            gap = min(x[risk])-2.6
            cap = min(cap,math.sqrt(4*max(0.,gap-3)))
            self.near_brake = gap < 3.2+speed**2/9
            brake |= self.near_brake
        # This detector runs on all routes, with or without a scheduled event.
        crossing = self.small.active
        self.small.update(self.perception.compact,cloud,self.perception.route[index:index+91],speed,t)
        if crossing and not self.small.active:
            self.cycles += 1
        return brake or self.small.active,cap
