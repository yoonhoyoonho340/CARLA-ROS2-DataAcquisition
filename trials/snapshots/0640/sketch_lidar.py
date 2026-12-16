"""Track non-semantic scans in the ground plane. No simulator actor/event access."""
from collections import deque
import cv2
import numpy as np


def clusters(points):
    """Connect nearby returns on a one metre grid in world coordinates."""
    if len(points)<6:
        return []
    cells = np.floor(points).astype(np.int32)
    cells -= cells.min(axis=0)
    image = np.zeros(tuple(cells.max(axis=0)+1),np.uint8)
    image[tuple(cells.T)] = 1
    _,labels = cv2.connectedComponents(cv2.dilate(image,np.ones((5,5),np.uint8)))
    ids = labels[tuple(cells.T)]
    result = []
    for k in np.flatnonzero(np.bincount(ids)>=6):
        group = points[ids==k]
        low,high = group.min(axis=0),group.max(axis=0)
        if 1.6 < np.linalg.norm(high-low) < 22:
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


class Track:
    def __init__(self, number):
        self.number = number
        self.frames = deque(maxlen=16)
        self.zone = None
        self.occupied = False
        self.done = False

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
    def __init__(self, route, bays):
        self.route = route
        self.bays = bays
        self.tracks = []
        self.count = 0
        self.arrived = {}
        self.still = {}
        self.passages = 0
        self.cloud = np.empty((0,2))
        # All fixed junctions, regardless of the mission or traffic seed.
        self.zones = np.array([(203.,y) for y in (-91.,-21.,49.)]+
                              [(-226.,-21.),(-245.,-21.)]+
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

    def conflict(self, center, velocity, index):
        # Only after measured motion, compare the heading to mapped junctions
        # reachable by both the shuttle and the moving return.
        # The visible face of a parked model can change as the ego turns.
        # Require the measured cluster to leave the fixed hangar footprint.
        # On the pickup U-turn different parts of a stationary silhouette
        # come into view. Require displacement beyond the observed bay
        # footprint before opening a new track conflict. Raw braking stays on.
        if any(np.linalg.norm(center-self.bays[name])<7.5 for name in self.arrived):
            return None
        x,y = center
        if x < -290 or (110<x<131 and min(abs(y+91),abs(y-49))<10):
            return None
        if abs(x-203)<10 and (y < -163 or y > 121):
            return None
        direction = velocity/np.linalg.norm(velocity)
        ahead = self.route[index:index+200:3]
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

    def update(self, cloud, index, t):
        self.cloud = cloud
        self.tracks = [tr for tr in self.tracks if t-tr.frames[-1][0]<1.5 or
                       (tr.zone is not None and not tr.done)]
        unused = list(self.tracks)
        for center in clusters(cloud):
            # An unresolved pair cannot establish passage of either track.
            if sum(a.zone is not None and not a.done and
                   np.linalg.norm(a.predict(t)-center)<9 for a in unused)>1:
                continue
            tr = min(unused,key=lambda a:np.linalg.norm(a.predict(t)-center),default=None)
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
                if velocity is None:
                    continue
                zone = self.conflict(center,velocity,index)
                if zone is None:
                    continue
                tr.zone = zone
                print('LiDAR motion',tr.number,round(t,2),'at',center.round(1),
                      'velocity',velocity.round(1),'junction',zone,flush=True)
            distance = np.linalg.norm(center-tr.zone)
            if not tr.occupied and distance<14:
                tr.occupied = True
                print('LiDAR occupied',tr.number,round(t,2),flush=True)
            if tr.occupied and distance>18:
                tr.done = True
                self.passages += 1
                print('LiDAR outgoing',tr.number,round(t,2),flush=True)
        return [tr for tr in self.tracks if tr.zone is not None and not tr.done]
