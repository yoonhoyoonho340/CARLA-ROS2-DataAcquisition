"""Track non-semantic scans in the ground plane. No simulator actor/event access."""
from collections import deque
import cv2
import numpy as np


DELTA_ENTRY = np.array([-226.,-21.])


def stand_axes(bays,hangars):
    axes = {}
    for name,bay in bays.items():
        if name in hangars:
            axis = np.subtract(bay,hangars[name])
            length = np.linalg.norm(axis)
            if length>0:
                axes[name] = axis/length
    return axes


def lidar_edge(points, bay, axis):
    """The lane-facing edge is steadier than the centroid during a turn."""
    offset = points-bay
    radius = np.linalg.norm(offset,axis=1)
    if np.any((radius>7.5)&(radius<10.)):
        return None
    local = offset[radius<7.5]
    if len(local)<3:
        return None
    along = local @ axis
    edge = along.max()
    front = local[along>edge-.25] @ (-axis[1],axis[0])
    if 5.<edge<7.1 and np.max(abs(front))<.9:
        return edge
    return None


def stand_edges(cloud,bays,axes):
    return {k:lidar_edge(cloud,bays[k],axis) for k,axis in axes.items()}


def clusters(points, compact=None):
    """Connect nearby returns on a one metre grid in world coordinates."""
    if len(points)<4:
        return []
    cells = np.floor(points).astype(np.int32)
    cells -= cells.min(axis=0)
    image = np.zeros(tuple(cells.max(axis=0)+1),np.uint8)
    image[tuple(cells.T)] = 1
    _,labels = cv2.connectedComponents(cv2.dilate(image,np.ones((5,5),np.uint8)))
    ids = labels[tuple(cells.T)]
    result = []
    for k in np.flatnonzero(np.bincount(ids)>=4):
        group = points[ids==k]
        low,high = group.min(axis=0),group.max(axis=0)
        span = np.linalg.norm(high-low)
        if compact is not None and .2 <= span <= 1.6:
            compact.append((low+high)/2)
        if len(group)>=6 and 1.6 < span < 22:
            result.append((low+high)/2)
    # A grazing scan can see two wing tips without the body. Combine
    # fragments within one silhouette before assigning track numbers.
    merged = []
    for center in result:
        for i,prev in enumerate(merged):
            if np.linalg.norm(center-prev)<14.:
                merged[i] = (prev+center)/2
                break
        else:
            merged.append(center)
    return merged


class SmallCrossing:
    """Short transverse tracks, separate from large junction traffic."""
    def __init__(self):
        self.history = deque(maxlen=4)
        self.axis = None
        self.passages = 0
        self.occupied = False
        self.clear = 0

    @property
    def active(self):
        return self.axis is not None

    def update(self, centers, cloud, path, speed, t):
        if self.active:
            # Keep the measured crossing fixed in world space as the ego brakes.
            # Missing returns never establish that the object reached the far side.
            dt = min(.48,t-self.seen)
            predicted = self.previous+dt*self.rate
            nearby = [(p-self.origin)@self.axis for p in centers
                      if abs((p-self.origin)@self.forward)<1.5]
            lateral = min(nearby,key=lambda z:abs(z-predicted),default=np.inf)
            observed = abs(lateral-predicted)<1.0+dt
            if observed:
                self.previous,self.seen = lateral,t
                if not self.occupied and abs(lateral)<1.4:
                    self.occupied = True
                    print('LiDAR small crossing occupied',round(t,2),flush=True)
            delta = cloud-self.origin
            busy = np.any((abs(delta@self.forward)<2.) & (abs(delta@self.axis)<2.))
            self.clear = self.clear+1 if observed and self.occupied and lateral>2.5 and not busy else 0
            if self.clear>=3:
                self.axis = None
                self.passages += 1
                print('LiDAR small crossing clear',round(t,2),flush=True)
            return
        if not centers or len(path)<3 or speed<1.:
            self.history.clear()
            return
        # Use the closest point of the upcoming route, including gentle bends.
        candidates = []
        for p in centers:
            dist = np.linalg.norm(path-p,axis=1)
            i = int(dist.argmin())
            if 0<i<len(path)-1 and dist[i]<13.:
                candidates.append((p,i))
        if not candidates:
            self.history.clear()
            return
        if self.history and not 0<t-self.history[-1][0]<=.12:
            self.history.clear()
        anchor = self.history[-1][1] if self.history else path[0]
        p,i = min(candidates,key=lambda pair:np.linalg.norm(pair[0]-anchor))
        self.history.append((t,p))
        if len(self.history)<self.history.maxlen:
            return
        forward = path[i+1]-path[i-1]
        forward /= np.linalg.norm(forward)
        side = np.array([-forward[1],forward[0]])
        steps = np.diff([q for _,q in self.history],axis=0)
        lateral = steps@side
        dt = t-self.history[0][0]
        velocity = lateral.sum()/dt
        # Reject speckle, changing silhouettes and objects moving away.
        if not (3.<abs(velocity)<13. and np.all(lateral*np.sign(velocity)>.12)
                and np.max(abs(steps@forward))<.3):
            return
        offset = (p-path[i])@side
        eta = -offset/velocity
        gap = np.linalg.norm(path[i]-path[0])-2.6
        if not (0.<eta<2.5 and 0.<gap<speed*2.6+3. and abs(gap/speed-eta)<1.1):
            return
        self.origin = path[i].copy()
        self.forward = forward
        self.axis = side*np.sign(velocity)
        self.previous,self.seen,self.rate = -abs(offset),t,abs(velocity)
        self.occupied = abs(offset)<1.4
        self.clear = 0
        self.history.clear()
        print('LiDAR small crossing approach',round(t,2),'gap',round(gap,1),
              'm lateral',round(abs(velocity)*3.6,1),'km/h',flush=True)


class Track:
    def __init__(self, number):
        self.number = number
        self.frames = deque(maxlen=16)
        self.zone = None
        self.occupied = False
        self.done = False
        self.direction = None
        self.along = None
        self.inbound = False
        self.settled = 0
        self.bay = None
        self.verification = None

    def predict(self,t):
        # Associate by predicted position when two silhouettes briefly merge.
        last,center = self.frames[-1]
        start,origin = self.frames[0]
        if last-start<.4:
            return center
        return center+(center-origin)*(min(3.5,t-last)/(last-start))

    def velocity(self):
        now,center = self.frames[-1]
        then,origin = self.frames[0]
        dt = now-then
        if len(self.frames)<7 or not .64<=dt<=1.6:
            return None
        delta = center-origin
        if not 2.0<np.linalg.norm(delta)<12*dt:
            return None
        # Reject abrupt changes of silhouette and isolated scan jumps.
        mid = len(self.frames)//2
        early = self.frames[mid][1]-origin
        late = center-self.frames[mid][1]
        if min(early@delta,late@delta)<.13*(delta@delta):
            return None
        return delta/dt


class Perception:
    def __init__(self, route, bays, hangars=None):
        self.route = route
        self.bays = bays
        self.hangars = hangars or {}
        self.axes = stand_axes(bays,self.hangars)
        self.edge_history = {k:deque(maxlen=9) for k in self.axes}
        # Both the apron stops and hangar interiors are static map geometry.
        self.stands = list(bays.values())+list((hangars or {}).values())
        self.verified_stands = set()
        self.vision = None
        self.tracks = []
        self.count = 0
        self.arrived = {}
        self.still = {}
        self.passages = 0
        self.delta_arrivals = set()
        self.cloud = np.empty((0,2))
        self.compact = []
        # All fixed junctions, regardless of the mission or traffic seed.
        self.zones = np.array([(203.,y) for y in (-91.,-21.,49.)]+
                              [DELTA_ENTRY,(-245.,-21.)]+
                              [(-270.,y) for y in (-51.75,-31.25,-10.75,9.75)])

    def parked(self, name, t):
        """Confirm a persistent stationary return at the mapped pickup bay."""
        # A completed pickup approach stays armed through the U-turn, when
        # the sensor can see a different face of the parked model.
        if name in self.arrived:
            return True
        target = self.bays[name]
        local = self.cloud[np.linalg.norm(self.cloud-target,axis=1)<7.]
        if len(local)<8:
            self.still.pop(name,None)
            return False
        center = (local.min(axis=0)+local.max(axis=0))/2
        start,anchor = self.still.setdefault(name,(t,center))
        if np.linalg.norm(center-anchor)>1.:
            self.still[name] = t,center
        elif t-start>=1.5:
            print('LiDAR bay occupied',name,round(t,2),flush=True)
            self.arrived[name] = t
            return True
        return False

    def stationary_in_stand(self,tr,t,stopped):
        """Recheck an approach in raw returns while the shuttle is at rest."""
        previous = tr.verification
        tr.verification = None
        if not stopped or tr.occupied or tr.inbound or not self.stands:
            return False
        last,center = tr.frames[-1]
        if previous is None and t-last>.16:
            return False
        bay = min(self.stands,key=lambda point:np.linalg.norm(center-point))
        if np.linalg.norm(center-bay)>7.:
            return False
        # At the range limit a stationary silhouette can have fewer than
        # six returns. Require a spatially extended, stable footprint at
        # this same stand, never absence of returns or just a stale track.
        local = self.cloud[np.linalg.norm(self.cloud-bay,axis=1)<7.]
        if len(local)<3:
            return False
        bounds = np.array([local.min(axis=0),local.max(axis=0)])
        middle = bounds.mean(axis=0)
        if (np.linalg.norm(bounds[1]-bounds[0])<1.6 or
                np.linalg.norm(middle-bay)>4.5 or np.linalg.norm(middle-center)>5.):
            return False
        if previous is not None:
            start,seen,stand,anchor = previous
            if (t-seen<=.12 and stand is bay and
                    np.max(np.linalg.norm(bounds-anchor,axis=1))<.65):
                tr.verification = start,t,bay,anchor
                return t-start>=3.
        tr.verification = t,t,bay,bounds
        return False

    def observe_stands(self,cloud,t):
        """Measure the same map-relative edge even when the visible centre moves."""
        edges = stand_edges(cloud,self.bays,self.axes)
        if self.vision is not None:
            self.vision.update(cloud,edges)
        for name,edge in edges.items():
            history = self.edge_history[name]
            if edge is None or (history and not 0<t-history[-1][0]<=.12):
                history.clear()
            if edge is not None:
                history.append((t,edge))

    def inside_known_stand(self,center):
        return (any(np.linalg.norm(center-self.bays[k])<7.5 for k in self.arrived)
                or any(np.linalg.norm(center-p)<7.5 for p in self.hangars.values()))

    def stationary_candidate(self,center,t):
        # Apply before choosing crossing, inbound, following or opposing traffic.
        if self.inside_known_stand(center):
            return True
        if any(np.linalg.norm(center-stand)<7. for stand in self.verified_stands):
            return True
        if self.vision is not None and self.vision.stationary(center,t):
            return True
        # Without a usable image require the edge to stay fixed for the
        # minimum motion interval (nine consecutive 80 ms scans).
        for name,history in self.edge_history.items():
            if (len(history)==history.maxlen and t-history[0][0]>=.64-1e-6
                    and np.linalg.norm(center-self.bays[name])<6.5
                    and np.ptp([edge for _,edge in history])<.35):
                return True
        return False

    def conflict(self, center, velocity, index):
        # Only after measured motion, compare the heading to mapped junctions
        # reachable by both the shuttle and the moving return.
        # Require the observed centre to leave the stand footprint. Use
        # the same map-relative rule at every hangar; raw braking stays on.
        if self.inside_known_stand(center):
            return None
        x,y = center
        direction = velocity/np.linalg.norm(velocity)
        ahead = self.route[index:index+200:3]
        # From the perimeter, every eastbound departure from a Delta stand
        # still has to cross the entry. Clearing its own bay is not a pass.
        # On the apron itself the individual bay crossings remain relevant.
        if (-290 <= x < -242 and -60 < y < 18 and direction[0] > .5 and
                ahead[0,0] > DELTA_ENTRY[0] and
                np.any(np.linalg.norm(ahead-DELTA_ENTRY,axis=1)<6.)):
            return DELTA_ENTRY
        candidates = []
        for zone in self.zones:
            rel = zone-center
            along = rel@direction
            lateral = abs(rel[0]*direction[1]-rel[1]*direction[0])
            if not 2<along<56 or lateral>10+.18*along:
                continue
            distances = np.linalg.norm(ahead-zone,axis=1)
            if distances.min()>17 or distances[0]>62:
                continue
            candidates.append((distances.argmin()+lateral+along*.2,zone))
        return min(candidates,key=lambda item:item[0])[1] if candidates else None

    def corridor(self, center, velocity, index):
        # Infer the relative direction from world-frame scan motion and
        # the tangent of the next shared straight, including its entry bend.
        if abs(center[0]-203)>7 or not -163<center[1]<-73:
            return None
        if velocity[1]<1.4 or abs(velocity[0])>velocity[1]:
            return None
        ahead = self.route[index:index+110]
        strip = ahead[(np.abs(ahead[:,0]-203)<6)&(ahead[:,1]>-71)&(ahead[:,1]<-41)]
        if len(strip)<24:
            return None
        return 'overtake' if strip[-1,1]>strip[0,1] else 'head-on'

    def entering_row(self, center, velocity, index):
        # Include the curved pickup waiting area before the straight aisle.
        # An arrival can finish inside the 18 m generic junction exit radius.
        x,y = self.route[index]
        # The waiting lane faces +y. The main aisle can be beyond the
        # lookahead when the route starts with a descending visit order.
        if not (center[0]>-257 and abs(center[1]+21)<14 and
                velocity[0]<-2 and abs(velocity[1])<-velocity[0]):
            return False
        if abs(x+248)<1. and -75<y<-49:
            return True
        if not (-266<x<-246 and -65<y<20):
            return False
        ahead = self.route[index:index+100]
        service = (abs(ahead[:,0]+263)<2.) & (ahead[:,1]>-55) & (ahead[:,1]<13)
        return np.count_nonzero(service)>=8 and center[0]<-190

    def observe_arrival(self,tr,center,t):
        # The track ends in the bay, so a far-side junction exit is not
        # available. Require crossing, stable bay returns and a clear aisle.
        if not tr.occupied and center[0]<-257:
            tr.occupied = True
            print('LiDAR aisle occupied',round(t,2),center.round(1),flush=True)
        if not tr.occupied:
            return
        targets = [k for k in self.bays if k.startswith('델타 ')]
        if not targets:
            return
        target = min(targets,key=lambda k:abs(self.bays[k][1]-center[1]))
        bay = self.bays[target]
        aisle = (abs(self.cloud[:,0]+263)<4)&(abs(self.cloud[:,1]-bay[1])<10)
        clear = center[0]<-269 and abs(center[1]-bay[1])<6 and not aisle.any()
        # Missing returns or an ambiguous bay interrupt both confirmations.
        if not clear or target!=tr.bay or t-tr.frames[-2][0]>.12:
            tr.settled = 0
            self.still.pop(target,None)
        tr.bay = target
        if not clear:
            return
        tr.settled += 1
        if tr.settled>=8 and self.parked(target,t):
            tr.done = True
            self.delta_arrivals.add(target)
            self.passages += 1
            print('LiDAR aisle clear',target,round(t,2),flush=True)

    def update(self, cloud, index, t):
        self.cloud = cloud
        self.observe_stands(cloud,t)
        # A partial silhouette can acquire a new track number as we turn.
        # Keep the stationary evidence only while the stand remains visible
        # and no returns extend past its footprint. Raw braking stays live.
        for stand in self.verified_stands.copy():
            radius = np.linalg.norm(cloud-stand,axis=1)
            if np.count_nonzero(radius<7.)<3 or np.any((radius>7.5)&(radius<10.)):
                self.verified_stands.remove(stand)
        self.tracks = [tr for tr in self.tracks if t-tr.frames[-1][0]<1.5 or
                       (tr.zone is not None and not tr.done)]
        unused = list(self.tracks)
        self.compact.clear()
        for center in clusters(cloud,self.compact):
            # An unresolved pair cannot establish passage of either track.
            matches = [a for a in unused if a.zone is not None and not a.done
                       and np.linalg.norm(a.predict(t)-center)<9]
            if len(matches)>1:
                continue
            # A new fragment of the same silhouette must not steal a live
            # approach and leave its previous track waiting at the crossing.
            tr = matches[0] if matches else min(
                unused,key=lambda a:np.linalg.norm(a.predict(t)-center),default=None)
            if tr is None or np.linalg.norm(tr.predict(t)-center)>14:
                self.count += 1
                tr = Track(self.count)
                self.tracks.append(tr)
            else:
                unused.remove(tr)
            tr.frames.append((t,center))
            if tr.done:
                continue
            if tr.zone is None:
                velocity = tr.velocity()
                if velocity is None or self.stationary_candidate(center,t):
                    continue
                tr.inbound = self.entering_row(center,velocity,index)
                tr.direction = self.corridor(center,velocity,index)
                zone = np.array([203.,-56.]) if tr.direction else self.conflict(center,velocity,index)
                if tr.inbound:
                    zone = np.array([-263.,-21.])
                    print('LiDAR inbound to Delta row',round(t,2),flush=True)
                if zone is None:
                    continue
                tr.zone = zone
                print('LiDAR motion',tr.number,round(t,2),'at',center.round(1),
                      'velocity',velocity.round(1),'junction',zone,flush=True)
                if tr.direction:
                    print('LiDAR direction',tr.direction,round(t,2),flush=True)
            # Partial silhouettes can first look transverse. Refine the
            # classification while still outside the shared straight.
            if not tr.inbound and not tr.direction:
                velocity = tr.velocity()
                if velocity is not None and not self.stationary_candidate(center,t):
                    direction = self.corridor(center,velocity,index)
                    if direction:
                        tr.direction = direction
                        tr.zone = np.array([203.,-56.])
                        tr.occupied = False
                        print('LiDAR direction',direction,round(t,2),flush=True)
            if tr.inbound:
                self.observe_arrival(tr,center,t)
                continue
            if tr.direction:
                # A junction exit does not prove a longitudinal pass.
                tr.along = center[1]-self.route[index,1]
                if not tr.occupied and abs(tr.along)<8:
                    tr.occupied = True
                    print('LiDAR alongside',tr.direction,round(t,2),flush=True)
                if tr.occupied and tr.along>16:
                    tr.done = True
                    self.passages += 1
                    print('LiDAR passed',tr.direction,round(t,2),flush=True)
                continue
            distance = np.linalg.norm(center-tr.zone)
            if not tr.occupied and distance<14:
                tr.occupied = True
                print('LiDAR occupied',tr.number,round(t,2),flush=True)
            if tr.occupied and distance>18:
                tr.done = True
                self.passages += 1
                print('LiDAR outgoing',tr.number,round(t,2),flush=True)
        return [tr for tr in self.tracks if tr.zone is not None and not tr.done]
