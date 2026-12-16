"""Raw 360-degree LiDAR obstacle yielding on the flat Sketch Town map."""
from collections import deque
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
    def __init__(self, margins):
        self.margins = np.asarray(margins)
        self.history = deque(maxlen=12)
        self.state = 'LANE'
        self.offset = self.goal = 0.
        self.passed = False
        self.clear_since = None
        self.points = np.empty((0,2))
        self.confirm = 0
        self.cycles = 0
        self.crossing = None
        self.local_wait = False
        self.phase = 0
        self.samples = 0
        self.pending = deque()
        self.observations = 0

    def reserve_access(self, gates):
        self.pending.extend(gates)
        self.phase = self.samples = 0
        self.clear_since = None

    def access_busy(self, cloud, t):
        gates = self.pending[0]
        distance = np.linalg.norm(cloud[:,None]-gates,axis=2)
        if self.phase<3:
            hits = distance[:,self.phase]<6
            seen = hits.sum()>=6 and np.linalg.norm(np.ptp(cloud[hits],axis=0))>1.5
            self.samples = self.samples+1 if seen else 0
            if self.samples>=3:
                print('LiDAR crossing',('approach','occupied','outgoing')[self.phase],round(t,2),flush=True)
                self.phase += 1
                self.samples = 0
        if self.phase==3 and not np.any(distance[:,1]<10):
            self.pending.popleft()
            self.observations += 1
            self.phase = 0
        return bool(self.pending)

    def departure(self, plan, route, index):
        """Look for a transverse conflict on the remaining car route."""
        if self.crossing is not None or self.state!='LANE':
            return
        for i in range(index,len(route)-1,2):
            delta = plan-route[i]
            d = np.einsum('ij,ij->i',delta,delta)
            j = int(d.argmin())
            if d[j] > .5**2:
                continue
            f = route[i+1]-route[i]
            f = f/np.linalg.norm(f)
            n = np.array([-f[1],f[0]])
            path_dir = plan[min(j+4,len(plan)-1)]-plan[max(0,j-4)]
            if abs(path_dir@n) < .5*np.linalg.norm(path_dir):
                continue
            # Short apron links have no continuous road shoulder. Hold on
            # the departure side of the crossing, at the edge of the turn.
            self.local_wait = (i-index)*.4<36 and not np.any(self.margins[index:i]>3.5)
            if self.local_wait:
                across = path_dir/np.linalg.norm(path_dir)
                self.crossing = (i,route[i].copy(),np.array([-across[1],across[0]]),across)
            else:
                self.crossing = (i,route[i].copy(),f,n*np.sign(path_dir@n))
            self.phase = self.samples = 0
            print("Planned crossing ahead",route[i].round(1),flush=True)
            return

    def crossing_busy(self, points, t):
        # In the fixed road frame require ordered observations on BOTH
        # sides of the conflict, then an empty return/crossing corridor.
        _,origin,along,across = self.crossing
        rel = points-origin
        longitudinal = rel@along
        side = rel@across
        zone = abs(longitudinal)<16
        if self.phase<3:
            lo,hi = [(-16,-2),(-3,3),(10,32)][self.phase]
            hits = zone & (side>lo) & (side<hi)
            seen = hits.sum()>=6 and np.ptp(longitudinal[hits])>1.5
            self.samples = self.samples+1 if seen else 0
            if self.samples>=3:
                self.phase += 1
                self.samples = 0
                print('LiDAR crossing',('approach','occupied','outgoing')[self.phase-1],
                      round(t,2),'hits',int(hits.sum()),flush=True)
        busy = np.any((longitudinal>-20)&(longitudinal<25)&(side>-16)&(side<9))
        self.passed = self.phase==3 and not busy
        return busy

    def change(self, new, t, shift, speed):
        print('LiDAR',self.state,'->',new,'at',round(t,2),'shift',round(shift,2),
              'speed',round(speed,2),'m/s',flush=True)
        self.state = new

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
        # Track a broad moving return in a straight road frame. Compare its
        # near face in fixed coordinates to remove ego translation.
        region = (x>8)&(x<58)&(abs(y)<13)
        moving = False
        if region.sum() >= 15:
            near = np.percentile(x[region], 2)
            obj = region & (x<near+16)
            width = np.ptp(y[obj])
            self.history.append((t,pos+f*near,heading))
            dt = t-self.history[0][0]
            if dt>.48 and math.cos(heading-self.history[0][2])>.998:
                closing = (self.history[0][1]-self.history[-1][1])@f/dt
                moving = closing>1.45 and width>3.2 and near>19 and min(abs(y[obj]))<8
        else:
            self.history.clear()
        if region.sum()>=15 and round(t/.08)%10==0:
            print("LiDAR returns",int(region.sum()),"range",round(near,1),"span",round(width,1),
                  "closing",moving,"room",round(self.margins[index],1),"at",round(t,2),flush=True)
        self.confirm = self.confirm+1 if moving else 0
        if self.pending:
            if self.state=='LANE':
                self.change('HOLD',t,shift,speed)
            cloud = pos + x[:,None]*f + (y-shift)[:,None]*n
            self.passed = speed<.1 and not self.access_busy(cloud,t)
            self.confirm = 0
        planned = self.crossing is not None
        distance = (self.crossing[0]-index)*.4 if planned else math.inf
        prepare = 36 <= distance <= 56 if planned else self.confirm>=3
        if self.state=='LANE' and prepare:
            # Reserve both the pull-in and the merge back before the
            # shoulder ends. Route samples are spaced at 0.4 m.
            count = 70 if planned else 48
            room = self.margins[index:index+count]
            if len(room)==count and min(room)>3.5 and not np.any((x>-4)&(x<count*.4)&(y>1)&(y<12)):
                self.goal = min(4.,min(room))
                self.change('PULL',t,shift,speed)
                self.passed = False
                self.clear_since = None
        cap = math.inf  # route speed limits are applied by the driver
        brake = False
        if planned and self.state=='LANE':
            # If the shoulder is blocked, never drift into the conflict.
            hold_gap = 15. if self.local_wait else 16.
            cap = min(cap, math.sqrt(3*max(0.,distance-hold_gap)))
            brake = distance<=hold_gap
            if self.local_wait and brake and speed<.1:
                self.change('HOLD',t,shift,speed)
        if self.state=='PULL':
            self.offset = min(self.goal,self.offset+.135)
            cap = 3.75
            if shift >= self.goal-.25:
                brake = True
                if speed<.1:
                    self.change('HOLD',t,shift,speed)
        if self.state=='HOLD':
            brake = True
            # Require positive evidence of passage behind the car, then
            # continuous clearance of the side, rear and return corridor.
            rear = (x < -4)&(x > -25)&(y < shift-1)&(y > -13)
            if not self.pending and rear.sum()>8:
                self.passed = True
            busy = np.any((x>-6)&(x<42)&(y>-13)&(y<shift+2))
            if planned:
                cloud = pos + x[:,None]*f + (y-shift)[:,None]*n
                busy = self.crossing_busy(cloud,t) or busy
            if self.pending or busy or not self.passed:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = t
            elif t-self.clear_since>1.:
                self.change('RETURN',t,shift,speed)
        if self.state=='RETURN':
            self.offset = max(0.,self.offset-min(.15,speed*.08*.54))
            cap = 4.6
            if self.offset==0 and abs(shift)<.35:
                self.change('LANE',t,shift,speed)
                if self.crossing is not None:
                    self.observations += 1
                self.crossing = None
                self.local_wait = False
                self.cycles += 1
                self.history.clear()
                self.confirm = 0
        # Check the swept path as well as the immediate front of the car.
        target = shift + np.clip(x/13,0,1)*(self.goal-shift if self.state=='PULL'
                                             else -shift if self.state=='RETURN' else 0.)
        risk = (x>0)&(abs(y-target)<1.7)
        if np.any(risk):
            gap = min(x[risk])-2.6
            cap = min(cap,math.sqrt(4*max(0.,gap-3)))
            brake |= gap < 3.2+speed**2/9
        return brake,cap
