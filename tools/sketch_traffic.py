"""Independent scenery tracks for the eight Sketch Town exhibits."""
import math
import random

import numpy as np

from collision_avoidance_system.sketch_exhibit import draw_exhibit, FRONT_WHEEL_X, LENGTH_SCALE
from sketch_encounters import delta_arrival_key


def rounded_path(points):
    path = [np.array(points[0], float)]
    for a,b,c in zip(points, points[1:], points[2:]):
        incoming = np.subtract(a,b)
        outgoing = np.subtract(c,b)
        radius = min(16., .46*np.linalg.norm(incoming), .46*np.linalg.norm(outgoing))
        left = b + radius*incoming/np.linalg.norm(incoming)
        right = b + radius*outgoing/np.linalg.norm(outgoing)
        for t in np.linspace(0,1,25):
            path.append((1-t)**2*left + 2*t*(1-t)*np.array(b) + t*t*right)
    path.append(points[-1])
    path = np.array(path)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
    return np.column_stack([np.interp(np.linspace(0,arc[-1],math.ceil(arc[-1]*5)),arc,v)
                            for v in path.T])


def taxi_path(home, alpha, slot, station):
    """Static taxi geometry, shared by the background and map previews."""
    x = 52 if alpha else -7
    points = [(x,-49-25*slot),(x,-21)]
    if alpha:
        points.append((203,-21))
        if home[0]<180:
            points.append((203,home[1]))
    else:
        points += [(-242,-21),(-270,home[1])]
    track = rounded_path(points+[home])
    return track[::-1] if station else track


HEADING_STEP = 4


def wheel_path(path, directions=None):
    """Ground contact of the front wheel using the exhibit's actual heading."""
    if directions is None:
        i = np.arange(len(path))
        directions = path[np.minimum(i+HEADING_STEP,len(path)-1)] - path[np.maximum(i-HEADING_STEP,0)]
    unit = directions / np.linalg.norm(directions,axis=1,keepdims=True)
    return path + (FRONT_WHEEL_X * LENGTH_SCALE) * unit


def overlaps(center, yaw, other, angle):
    # Conservative plan-view rectangles, used only by the replay auditor.
    def axes(a):
        return np.array([[math.cos(a), math.sin(a)],[-math.sin(a), math.cos(a)]])
    vehicle, model = axes(yaw), axes(angle)
    directions = np.vstack((vehicle,model))
    limits = abs(directions@vehicle.T)@[2.55,1.] + abs(directions@model.T)@[8.3,5.4]
    return np.all(abs(directions@(center-other)) < limits)


class Traffic:
    def __init__(self, labels, seed, mode="landing", selected=(), solids=None, tour=False, requested="auto"):
        self.seed = seed
        self.requested = requested
        self.kind = 'crossing'
        self.movements = {}
        self.observed_motion = set()
        self.actual = set()
        self.selected = tuple(selected)
        self.solids = solids
        self.tour = tour
        self.rng = random.Random(seed)
        self.tracks = {}
        self.events = {}
        self.scenario = None
        self.deer = None
        self.announced = set()
        self.last_draw = {}
        self.contacts = set()
        self.crossing_gate = None
        self.station = mode == "station"
        self.fixed = set(selected) if self.station else set()
        if not self.fixed.issubset(labels):
            raise ValueError("Unknown hangar")
        for group in ('알파','델타'):
            order = [key for key in labels if key.startswith(group)]
            self.rng.shuffle(order)
            if self.station:
                order.sort(key=lambda k: k in self.fixed)
            else:
                if requested.startswith('delta-') and group=='델타':
                    # Leave the taxi exit clear for the unscheduled arrival.
                    extra = delta_arrival_key(requested,self.selected,seed)
                    order.sort(key=lambda k: (k not in self.selected,k!=extra,k))
                elif requested=='merge-shoulder':
                    order.sort(key=lambda k: self.selected.index(k) if k in self.selected else len(self.selected))
                else:
                    order.sort(key=lambda k: k not in self.selected)
            alpha = group=='알파'
            start = self.rng.uniform(0,3)
            for rank, key in enumerate(order):
                home = labels[key]
                slot = 3-rank if self.station else rank
                track = taxi_path(home,alpha,slot,self.station)
                if key in self.fixed or (not self.station and key not in self.selected):
                    self.tracks[key] = (track, None)
                    continue
                self.tracks[key] = (track, start)
                if self.station:
                    start += self.rng.uniform(6,10)
                else:
                    start += self.rng.uniform(1.3,2.5) if self.rng.random()<.65 else self.rng.uniform(4,8)
        if tour and self.station:
            self.tracks = {k:(path,None) for k,(path,_) in self.tracks.items()}
        print('seed',seed,flush=True)

    def reserve(self,key,trigger,rate):
        self.scenario = key,trigger,rate

    def start_delta_section(self,advance_encounter=True):
        """Initialise the shortened demo's background, independent of sensing."""
        for key,(path,start) in self.tracks.items():
            if start is not None:
                self.tracks[key] = path,-float(len(path))
        # A full taxi from staging takes longer than the entire section.
        # Start the queue mid-trip so the crossing occurs in the entry bend.
        if advance_encounter and self.movements:
            first = next(iter(self.movements.values()))
            elapsed = first.gate/first.rate-30.
            for key in self.movements:
                self.tracks[key] = self.tracks[key][0],-elapsed
                self.announced.add(key)

    def update(self, debug, now, position, yaw, progress=0, served=()):
        if self.movements:
            for key,m in self.movements.items():
                trigger = self.scenario[1] if m.trigger is None else m.trigger
                if (progress>=trigger and key not in self.announced and
                        (key not in self.fixed or key in served)):
                    self.tracks[key] = self.tracks[key][0],now
                    self.announced.add(key)
                    print('Audit dispatch',key,round(now,2),flush=True)
        elif self.tour and self.scenario is not None:
            chosen,trigger,rate = self.scenario
            if progress>=trigger and chosen not in self.announced and (chosen not in self.fixed or chosen in served):
                self.tracks[chosen] = self.tracks[chosen][0],now
        for key,(path,start) in self.tracks.items():
            if self.tour and self.station and start is not None and now>=start and key not in self.announced:
                self.announced.add(key)
                print('Audit dispatch',key,round(now,2),flush=True)
            rate = 50 if not self.station and self.movements else 35
            if self.station and self.scenario:
                rate = self.scenario[2]
            idx = 0 if start is None else min(len(path)-1,max(0,int((now-start)*rate)))
            if key in self.movements and start is not None:
                m = self.movements[key]
                idx = min(len(path)-1,m.index(now-start))
                if idx>0 and key not in self.observed_motion:
                    self.observed_motion.add(key)
                    print('Actual movement',key,round(now,2),flush=True)
            gate = self.movements[key].gate if key in self.movements else self.crossing_gate
            if gate is not None and idx>=gate and key not in self.actual:
                self.actual.add(key)
                print('Actual gate',key,round(now,2),flush=True)
            if start is not None and idx==len(path)-1 and key not in self.events:
                self.events[key] = now
                print(key,'D' if self.station else 'HOME',round(now,1),flush=True)
            delta = path[min(idx+HEADING_STEP,len(path)-1)]-path[max(0,idx-HEADING_STEP)]
            angle = math.atan2(delta[1],delta[0])
            center = path[idx]
            if self.solids:
                self.solids.place(key,center,angle,idx>0 and (idx<len(path)-1 or self.events.get(key)==now))
            if np.linalg.norm(center-position)<14 and overlaps(position,yaw,center,angle):
                self.contacts.add(key)
            if debug is None or np.linalg.norm(center-position)>150:
                continue
            moving = 0<idx<len(path)-1
            if now-self.last_draw.get(key,-10)<(.08 if moving else .65):
                continue
            self.last_draw[key] = now
            draw_exhibit(debug,.22 if moving else .91,center_x=center[0],center_y=center[1],heading=angle)
        if self.solids:
            self.solids.flush()
