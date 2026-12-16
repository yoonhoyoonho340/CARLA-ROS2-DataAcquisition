"""Ordered Sketch Town stops. Vehicle links use the outer roads B/I only."""
import math
import numpy as np

CODES = tuple(f'{g}{i}' for g in 'AD' for i in range(1,5))


DELTA_ROW = {'D1': -51.75, 'D2': -31.25, 'D3': -10.75, 'D4': 9.75}


def build(town, roads, codes, resample, landing=False, south_first=False, edge_waits=None):
    path, stops, private = [], [], []
    def samples():
        points = np.asarray(path)
        if landing:
            # Parked arrivals extend into the apron. Keep the service line
            # clear of the nose and leave the access road unchanged.
            points[:,0] += np.clip((-249.-points[:,0])/21.,0.,1.)*7
        return resample(points)

    def index():
        return len(samples())-1

    def lane(key, side):
        r = roads[key]
        length = {'G_plaza':42.58,'G_in':137.7}.get(key,float(r.get('length')))
        values = np.linspace(.01,length-.01,math.ceil(length*2))
        for s in (values if side<0 else values[::-1]):
            p = town.get_waypoint_xodr(int(r.get('id')),side,float(s)).transform.location
            path.append((p.x,p.y))

    def curve(b,c,d):
        a,b,c,d = map(np.asarray,(path[-1],b,c,d))
        for t in np.linspace(0,1,61)[1:]:
            path.append((1-t)**3*a+3*t*(1-t)**2*b+3*t*t*(1-t)*c+t**3*d)

    def arc(x,y,start,end):
        for a in np.linspace(start,end,65):
            path.append((x+8*math.cos(a),y+8*math.sin(a)))

    def hub(a,b):
        # Incoming and outgoing tangents at the two ends of the E corridor.
        ports = {'A1':((198,-111),(208,-111)), 'A2':((179,-87.5),(179,-94.5)),
                 'B':((223,-94.5),(223,-87.5)), 'A3':((179,52.5),(179,45.5)),
                 'A4':((208,69),(198,69)), 'I':((223,45.5),(223,52.5)),
                 'G':((223,-24.5),(223,-17.5))}
        outward = {'A1':(0,-1),'A2':(-1,0),'B':(1,0),'A3':(-1,0),
                   'A4':(0,1),'I':(1,0),'G':(1,0)}
        def band(k):
            return -1 if k in ('A1','A2','B') else 0 if k=='G' else 1
        def join(end,u,v):
            p,q = np.array(path[-1]),np.array(end)
            length = np.linalg.norm(q-p)
            arm = length*(.39 if np.dot(u,v)==0 else .33)
            curve(p+arm*np.array(u),q-arm*np.array(v),q)
        path.append(ports[a][0])
        u = -np.array(outward[a])
        if band(a)!=band(b):
            sign = 1 if band(b)>band(a) else -1
            x = 203-5*sign
            join((x,-21+70*band(a)+sign*19),u,(0,sign))
            path.append((x,-21+70*band(b)-sign*19))
            u = (0,sign)
        join(ports[b][1],u,outward[b])

    lane('G_plaza',1)
    lane('G_in',1)
    inbound = index()
    previous = 'G'
    for i,code in enumerate(codes):
        if code.startswith('D'):
            following = next((k for k in codes[i+1:] if k[0]=='A'),'G')
            if previous!='D':
                via = 'I' if previous in ('A3','A4') or (south_first and previous=='G') else 'B'
                print('Delta inbound',via,flush=True)
                hub(previous,via)
                begin = index()
                lane(via,1)
                private.append((begin,index()))
                y = -24.5
                x = path[-1][0]
                curve((x,y-8 if via=='B' else y+11),(-217,y),(-226.5,y))
                # Approach the service row on the parallel return aisle.
                # Start at the end that preserves the requested visit order.
                direction = (-1 if i+1<len(codes) and codes[i+1][0]=='D'
                             and codes[i+1]<code else 1)
                stop_y = DELTA_ROW[code]
                if landing and edge_waits is not None and i in edge_waits:
                    # Turn on the open D1 end before waiting. The shuttle
                    # faces back into the apron (+y) and drives out forward.
                    wait_y = -73. if code=='D1' else -52.5
                    path.append((-233.,-25.2))
                    curve((-253.,-27.3),(-270.,-32.),(-270.,wait_y-5.))
                    def apron_turn(y,sign):
                        for a in np.linspace(math.pi,2*math.pi,81)[1:]:
                            x = -255.5-sign*7.5*math.cos(a)
                            # Invert the landing offset in samples() for this arc.
                            path.append((x+min(0.,x+249.)*.5,y-sign*7.5*math.sin(a)))
                    apron_turn(wait_y-5.,-1)
                    path.append((-248.,wait_y))
                    edge_waits[i] = index()
                    if direction<0:
                        path.append((-248.,stop_y+6.))
                        apron_turn(stop_y+6.,1)
                    else:
                        join_y = min(stop_y,wait_y+27.)
                        path.append((-248.,wait_y+4.))
                        curve((-248.,wait_y+12.),(-270.,join_y-8.),(-270.,join_y))
                elif (stop_y+26.2)*direction >= 12:
                    path.append((-242.5,-26.2))
                    curve((-257,-26.2),(-270,stop_y-direction*11),(-270,stop_y))
                else:
                    path.append((-242.5,-26.2))
                    # Use only the space beside the first requested bay.
                    bend = min(direction*stop_y-4, -26.2*direction-8)*direction
                    curve((-247,-26.2),(-251,-30 if direction==1 else -22),(-251,-26.2-8*direction))
                    if abs(path[-1][1]-bend)>.01:
                        path.append((-251,bend))
                    for a in np.linspace(0,-direction*math.pi,81)[1:]:
                        path.append((-260.5+9.5*math.cos(a),bend+9.5*math.sin(a)))
            elif (code>codes[i-1]) != (direction==1):
                # Reversing the order requires a loop. Clear the row before
                # turning, then re-enter it in the opposite direction.
                end = 25 if direction==1 else -67
                path.append((-270,end))
                for angle in np.linspace(math.pi,0,61)[1:]:
                    path.append((-259.5+10.5*math.cos(angle),end+direction*10.5*math.sin(angle)))
                direction *= -1
                curve((-249,end+direction*15),(-270,end+direction*12),(-270,end+direction*27))
            y = DELTA_ROW[code]
            if tuple(path[-1]) != (-270,y):
                path.append((-270,y))
            stops.append(index())
            previous = 'D'
            if i+1==len(codes) or codes[i+1][0]!='D':
                if (-15.8-y)*direction >= 12:
                    curve((-270,y+direction*11),(-257,-15.8),(-242.5,-15.8))
                else:
                    bend = max(direction*y+4,-15.8*direction+8)*direction
                    path.append((-270,bend))
                    for a in np.linspace(math.pi,0,81)[1:]:
                        path.append((-260.5+9.5*math.cos(a),bend+direction*9.5*math.sin(a)))
                    if abs(bend+15.8)>8.01:
                        path.append((-251,-15.8+direction*8))
                    curve((-251,-15.8+direction*4),(-247,-15.8),(-242.5,-15.8))
                path.append((-226.5,-17.5))
                via = 'B' if following in ('A1','A2') else 'I'
                print('Delta outbound',via,flush=True)
                if via=='I':
                    curve((-217,-17.5),(-210,-10),(-210,-1))
                else:
                    curve((-212,-17.5),(-203,-31),(-203,-41))
                begin = index()
                lane(via,-1)
                private.append((begin,index()))
                previous = via
            continue
        hub(previous,code)
        if code in ('A1','A4'):
            arc(203,-126 if code=='A1' else 84,0 if code=='A1' else math.pi,
                -math.pi if code=='A1' else 0)
        else:
            arc(168,-91 if code=='A2' else 49,-math.pi/2,-1.5*math.pi)
        stops.append(index()-32)
        previous = code
    hub(previous,'G')
    outbound = index()
    lane('G_in',-1)
    lane('G_plaza',-1)
    route = samples()
    return route,inbound,outbound,private,stops+[len(route)-1]


def schedule(town,roads,codes,resample,traffic,south_first=False,section=None):
    """Freeze the mission before looking for optional, local encounters."""
    rng = traffic.rng
    route,entry,exit_,private,visits = build(town,roads,codes,resample,landing=not traffic.station,south_first=south_first)
    turns = visits[:-1]
    mission = route,entry,exit_,private,visits,turns
    if private and section in (None,'deer'):
        from sketch_deer import Deer
        traffic.deer = Deer(town,roads,route,private,traffic.seed,first_only=section=='deer')
    if traffic.requested=='deer':
        if traffic.deer is None:
            raise ValueError('deer requires an outer road (include a Delta stop in --via)')
        traffic.kind = 'deer'
        return mission
    from sketch_encounters import configure
    if traffic.station and traffic.requested=="auto":
        plan_crossing(traffic, town, codes, route, visits, turns, rng)
    configure(traffic,mission,traffic.scenario is not None)
    if not traffic.movements:
        print('Scenario',*traffic.scenario,flush=True)
    return mission


def plan_crossing(traffic, town, codes, route, visits, turns, rng):
    from sketch_yield import shoulders
    local = []
    for k,(a,b) in enumerate(zip(codes,codes[1:])):
        if a[0]!='D' or b[0]!='D':
            continue
        for number in range(min(int(a[1]),int(b[1]))+1,max(int(a[1]),int(b[1]))):
            key = f'델타 {number}'
            if key in traffic.fixed and traffic.selected.index(key)>k:
                continue
            plan = traffic.tracks[key][0]
            # Verify a real lateral crossing before the next stop.
            for i in range(visits[k]+7,visits[k+1]-5):
                d = plan-route[i]
                j = np.argmin(np.sum(d*d,axis=1))
                if np.linalg.norm(d[j])>.45 or j<60:
                    continue
                f = route[i+1]-route[i]
                across = plan[j+2]-plan[j-2]
                if abs(f@across) < .8*np.linalg.norm(f)*np.linalg.norm(across):
                    local.append((key,visits[k]+5,int(j)))
                    break
    if local:
        key,trigger,traffic.crossing_gate = rng.choice(local)
        traffic.reserve(key,trigger,rng.randint(16,19))
        return
    if not any(code.startswith('A') for code in codes):
        return
    h = np.unwrap(np.arctan2(*np.gradient(route,axis=0).T[::-1]))
    room = shoulders(town,route,h)
    options = []
    # Avoid starting the encounter on a bend or across a service stop.
    starts = np.flatnonzero((room>3.5) & (np.r_[0.,room[:-1]]<=3.5))
    for start in starts:
        if start+70>len(room) or min(room[start:start+70])<=3.5 or start<90:
            continue
        if np.ptp(h[start:start+70])>.12:
            continue
        # The entire trigger window must lie inside the Alpha hub.
        if not np.all(np.linalg.norm(route[start-70:start+1]-[203,-21],axis=1)<116):
            continue
        for key,(path,_) in traffic.tracks.items():
            if not key.startswith('알파 '):
                continue
            if key in traffic.fixed and visits[traffic.selected.index(key)] >= start-90:
                continue
            # Require a transverse crossing 36-56 m beyond a usable refuge.
            forward = np.array([np.cos(h[start]),np.sin(h[start])])
            delta = path-route[start]
            along = delta@forward
            lateral = delta@np.array([-forward[1],forward[0]])
            jj = np.where((along>36)&(along<56)&(abs(lateral)<.5))[0]
            if not len(jj):
                continue
            j = jj[0]
            if j<100 or j+100>=len(path) or along[j-100]<along[j]+6 or lateral[j-100]*lateral[j+100]>=0:
                continue
            at = start+int(round(along[j]/.4))
            if at>=len(route) or np.linalg.norm(route[at]-path[j])>1.0:
                continue
            if abs(h[at]-h[start])>.1 or any(start-80<i<at for i in turns):
                continue
            options.append((key,int(start),int(j)))
    if options:
        key,start,j = rng.choice(options)
        trigger = start-rng.randint(42,70)
        rate = rng.randint(17,21)
        traffic.reserve(key,trigger,rate)
        traffic.crossing_gate = j
        return
