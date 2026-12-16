"""Local traffic reservations. Only immutable geometry goes to the shuttle."""
from dataclasses import dataclass
import itertools
import random

import numpy as np

SPECIAL = ('merge-shoulder','overtake','head-on','delta-inbound','delta-2','delta-3','deer')
KINDS = ('access', 'delayed', 'pause', 'consecutive', 'simultaneous', 'rear')


@dataclass(frozen=True)
class Movement:
    key: str
    gate: int
    rate: float
    delay: float = 0.
    pause: float = 0.
    trigger: int | None = None

    def index(self, elapsed):
        motion = max(0., elapsed-self.delay)*self.rate
        return int(motion if motion < self.gate else max(self.gate, motion-self.pause*self.rate))


def nearest(path, point):
    d = path-point
    return int(np.argmin(np.einsum('ij,ij->i',d,d)))


def delta_arrival_key(requested, selected, seed):
    options = [k for k in ('델타 2','델타 3') if k not in selected]
    if requested!='delta-inbound':
        options = [k for k in options if k.endswith(requested[-1])]
    if not options:
        raise ValueError('Intermediate arrival must not be a mission stop')
    return random.Random(seed).choice(options)


def configure(traffic, mission, preferred):
    """Use the first local entrance, or an already served bay on the way out."""
    route, entry, _, private, visits, _ = mission
    selected = traffic.selected
    alpha = selected[0].startswith('알파')
    group = selected[0].split()[0]
    paths = {k:p for k,(p,_) in traffic.tracks.items() if k.startswith(group)}
    pivot = (203,-21) if alpha else (-226,-21)
    trigger = entry-53 if alpha else private[0][1]-54
    choices = {}
    if traffic.requested in ('overtake','head-on'):
        if not traffic.station or selected[:2]!=('알파 2','알파 3') or '알파 1' in selected:
            raise ValueError('Use --mode station --via A2 A3 without A1')
        # One fixed A1 taxi path. Vary the background dispatch and taxi speed.
        start,rate = (visits[0]+5,16.8) if traffic.requested=='overtake' else (entry-37,14.5)
        j = nearest(paths['알파 1'],(203,-56))
        choices[traffic.requested] = start,[Movement('알파 1',j,rate)]
    if traffic.requested.startswith('delta-'):
        if traffic.station or selected[:2]!=('델타 1','델타 4'):
            raise ValueError('Delta arrivals require --mode landing --via D1 D4')
        key = delta_arrival_key(traffic.requested,selected,traffic.seed)
        path = paths[key]
        # Keep the normal route from the staging area and put the crossing
        # on the D1-D4 service aisle, not the entrance from the perimeter.
        gate = nearest(path,(-263,path[-1,1]))
        start = private[0][1]
        # Stage the farther crossing later so the shuttle has travelled
        # farther along the aisle when the extra arrival becomes visible.
        rate = gate/(42. if key=='델타 2' else 46.)
        choices[traffic.requested] = start,[Movement(key,gate,rate)]
    if traffic.requested=='merge-shoulder':
        if traffic.station or selected[:2]!=('알파 1','알파 4'):
            raise ValueError('merge-shoulder requires landing with A1 A4 first')
        # The lead model takes the northbound branch. The next arrival
        # crosses the return lane as the shuttle heads south from A1.
        first,second = selected[:2]
        moves = [Movement(first,nearest(paths[first],pivot),32.),
                 Movement(second,nearest(paths[second],pivot),35.,trigger=visits[0]-3)]
        choices['merge-shoulder'] = trigger,moves
    rng = random.Random(traffic.seed)
    roll = rng.random()
    if traffic.station:
        keys = [k for k in paths if k not in selected]
    else:
        # The last inbound movement in the queue crosses after earlier arrivals.
        arrivals = sorted((k for k in selected if k in paths),key=lambda k:traffic.tracks[k][1])
        keys = arrivals[-1:]
    gates = {k:nearest(p,pivot) for k,p in paths.items()}
    if keys:
        key = rng.choice(keys)
        for kind in ('access','delayed','pause'):
            choices[kind] = trigger, [Movement(key,gates[key],32 if not traffic.station else 22,
                                                5. if kind=='delayed' else 0.,
                                                6. if kind=='pause' else 0.)]
    if not traffic.station and len(arrivals)>=2:
        a,b = arrivals[-2:]
        # The two arrivals share the same approach, separated by nine seconds.
        delay = 9.-(gates[b]-gates[a])/32.
        choices['consecutive'] = trigger,[Movement(a,gates[a],32.),Movement(b,gates[b],32.,delay)]
    # Two outbound movements must clear the common taxiway in parking order.
    for a,b in itertools.combinations(keys,2):
        if paths[a][-1,1]>paths[b][-1,1]:
            a,b = b,a
        first = Movement(a,gates[a],26.)
        gap = 9.
        second_time = first.gate/first.rate+gap
        rate = max(16.,min(26.,gates[b]/second_time))
        delay = max(0.,second_time-gates[b]/rate)
        split = (int(a[-1])<=2) != (int(b[-1])<=2)
        for kind in ('consecutive','simultaneous'):
            if kind=='simultaneous' and (not split or delay>=first.gate/first.rate-4):
                continue
            second = Movement(b,gates[b],rate,delay if kind=='simultaneous' else max(delay,6.))
            # Verify spacing throughout the merge, including the final turn.
            ts = np.arange(0.,second.delay+len(paths[b])/rate+1,.2)
            def positions(move):
                p = paths[move.key]
                return p[np.clip(((ts-move.delay)*move.rate).astype(int),0,len(p)-1)]
            if np.linalg.norm(positions(first)-positions(second),axis=1).min()>20:
                choices[kind] = trigger,[first,second]
    if traffic.station:
        # Search all Alpha visits, including those following a Delta leg.
        alpha_paths = {k:p for k,(p,_) in traffic.tracks.items() if k.startswith('알파 ')}
        # Rear departure from a bay behind the shuttle. Check the full
        # braking envelope, including the inside of the return bend.
        for n,key in enumerate(selected):
            if key not in alpha_paths:
                continue
            i = visits[n]+5
            tangent = route[i+1]-route[i]
            for other,path in sorted(alpha_paths.items()):
                if other in selected and selected.index(other)>=n:
                    continue
                if (path[0]-route[i])@tangent>=0:
                    continue
                # The model behind the shuttle must reach a junction still ahead.
                junction = (203,-91 if int(other[-1])<=2 else 49)
                j = nearest(path,junction)
                if np.linalg.norm(route[i]-path[j])>48:
                    continue
                if np.min(np.linalg.norm(route[i:i+24,None]-path[None,::4],axis=2))<15:
                    continue
                end = min(len(route),i+350)
                if np.linalg.norm(route[i:end]-path[j],axis=1).min()<10:
                    choices.setdefault('rear',(i,[Movement(other,j,20.)]))
    requested = traffic.requested
    if preferred and requested=='auto' and (roll>=.5 or not choices):
        return
    if not choices:
        # All four bays assigned. On any later visit to this group a
        # previously served bay may now dispatch. Stay inside its junction.
        for key,path in paths.items():
            # Northern/southern pairs also share their branch junction.
            junction = (203,-91 if int(key[-1])<=2 else 49) if alpha else (-249,-21)
            j = nearest(path,junction)
            distances = np.linalg.norm(route-path[j],axis=1)
            served = visits[selected.index(key)]+5
            for i in np.flatnonzero((distances<46)&(distances>25)):
                if i<served or min(distances[i:i+140])>16:
                    continue
                if np.min(np.linalg.norm(route[i:i+24,None]-path[None,::4],axis=2))>15:
                    choices['access'] = i,[Movement(key,j,22.)]
                    break
            if choices:
                break
    if requested!='auto' and requested not in choices:
        raise ValueError(f'{requested} unavailable on this route. Available: {", ".join(choices)}')
    if not choices:
        if preferred:
            return
        raise ValueError('No safe local traffic reservation')
    kind = rng.choice(list(choices)) if requested=='auto' else requested
    trigger,moves = choices[kind]
    if not traffic.station:
        # Clear earlier inbound traffic before G reaches the junction.
        # Slots are 25 m apart. Release the queue together at 10 m/s.
        for key,(path,start) in traffic.tracks.items():
            if start is not None:
                traffic.tracks[key] = path,0.
    traffic.movements = {m.key:m for m in moves}
    traffic.crossing_gate = None
    traffic.kind = kind
    traffic.reserve(moves[0].key,trigger,moves[0].rate)
    for m in moves:
        traffic.tracks[m.key] = traffic.tracks[m.key][0],None
    print('Encounter plan',kind,trigger,*moves,flush=True)
