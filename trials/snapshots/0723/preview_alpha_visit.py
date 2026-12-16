"""Continuous station or landing preview from G."""
from collections import deque
import argparse
import sketch_routes
from sketch_encounters import KINDS, SPECIAL
import secrets
from sketch_traffic import Traffic
from sketch_solid import SolidScenery
from sketch_yield import Yield, shoulders
from queue import Queue, Empty
import math
import xml.etree.ElementTree as ET

import carla
import cv2
import numpy as np
import pygame

from collision_avoidance_system.sketch_exhibit import draw_ground_cover
from collision_avoidance_system.sketch_hangars import placements, named_hangars, parking_stops, draw_layout
from collision_avoidance_system.sketch_plaza import Plaza
from collision_avoidance_system.sketch_markings import SketchMarkings
from preview_sketch_grass import grass_image
from sketch_hangar import shade_hangar


LIDAR_RANGE_M = 72
LIDAR_PANEL_SIZE = (140, 150)


def lidar_panel(points):
    """Top-down sensor frame. Leave the top strip free for the legend."""
    width, height = LIDAR_PANEL_SIZE
    center = (width//2, 82)
    radius = 65
    panel = np.zeros((height, width, 3), np.uint8)
    for r in (radius//2, radius):
        cv2.circle(panel, center, r, (36, 63, 69), 1, cv2.LINE_AA)
    cx, cy = center
    cv2.fillConvexPoly(panel, np.array([(cx,cy-4),(cx+2,cy+2),(cx-2,cy+2)]),
                       (255,90,40))
    # CARLA x points forward and y points right. Keep equal scales on both axes.
    scale = radius / LIDAR_RANGE_M
    px = np.rint(points @ np.array([[0.,-scale],[scale,0.]]) + center).astype(int)
    px = px[(px[:,0]>=0)&(px[:,0]<width)&(px[:,1]>=0)&(px[:,1]<height)]
    panel[px[:,1],px[:,0]] = (0,255,185)
    return panel


def resample(points):
    points = np.array(points)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    return np.column_stack([np.interp(np.arange(0,arc[-1],.4),arc,v) for v in points.T])


def vehicle_network(town):
    # Select permitted streets before constructing the directed junction graph.
    elements = ET.fromstring(town.to_opendrive()).findall('road')
    streets = {'B', 'I', 'A_access', 'F_access', 'top_access', 'lowleft_access',
               'bottom_access', 'E12', 'E23', 'G_in', 'G_plaza', 'H_gate'}
    roads = {r.get('name'): r for r in elements if r.get('name') in streets}
    edges = {}
    for road in elements:
        name = road.get('name')
        if '->' not in name:
            continue
        source, target = name.split(':')[-1].split('->')
        if source in roads and target in roads:
            edges.setdefault(source, {})[target] = name
            roads[name] = road
    return roads, edges


def outer_speed_profile(s, endpoint):
    """Move the 85 m slowdown 20 m upstream at the north road's Delta end."""
    north_to_delta = np.linalg.norm(endpoint-(-210.,-41.))<2.
    remaining = s[-1]-s-(20. if north_to_delta else 0.)
    u = np.clip(np.minimum(s,remaining)/85.,0.,1.)
    return (20+20*u*u*(3-2*u))/3.6


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed",type=int,default=secrets.randbits(32))
    parser.add_argument("--mode",choices=("station","landing"),default="landing")
    parser.add_argument("--second",type=int,choices=(2,4))
    parser.add_argument("--alpha2-delta3", action="store_true")
    parser.add_argument("--alpha-tour",action="store_true",help="Station A1 A2 A4 with raw LiDAR")
    parser.add_argument("--via",nargs="+",type=str.upper,choices=sketch_routes.CODES)
    parser.add_argument('--south-first',action='store_true',help='Approach Delta from G on the southern road')
    parser.add_argument('--require-encounter',action='store_true',help='Require a scheduled encounter and completed LiDAR yield')
    parser.add_argument('--encounter',choices=('auto',)+SPECIAL+KINDS,default='auto')
    args = parser.parse_args()
    if args.alpha_tour and (args.mode!="station" or args.second or args.alpha2_delta3):
        parser.error("--alpha-tour requires --mode station without another preset")
    mixed = args.alpha2_delta3
    if mixed and args.second:
        parser.error("Choose either --alpha2-delta3 or --second")
    second = args.second or (2 if args.mode=="station" else 4)
    station = args.mode=="station"
    codes = ('A2', 'D3') if mixed else ('A1', f'A{second}')
    if args.alpha_tour:
        codes = ('A1','A2','A4')
    if args.via:
        if mixed or args.second or args.alpha_tour or len(set(args.via))!=len(args.via):
            parser.error("Use --via with distinct stops and no other preset")
        codes = tuple(args.via)
    title = args.mode.upper()+' G > '+' > '.join(codes)+' > G'
    client = carla.Client('localhost',2000)
    client.set_timeout(10.)
    world = client.get_world()
    town = world.get_map()
    layout = tuple(placements(town))
    labels = dict(named_hangars(layout)) if station else parking_stops(layout)
    destinations = tuple(('알파 ' if k[0]=='A' else '델타 ')+k[1] for k in codes)
    stops = len(destinations)
    solids = SolidScenery(client,world)
    traffic = Traffic(labels,args.seed,args.mode,destinations,solids,tour=True,requested=args.encounter)
    plaza = Plaza(town)
    markings = SketchMarkings(town)
    try:
        route,inbound,outbound,private,visits,turns = sketch_routes.schedule(
            town,vehicle_network(town)[0],codes,resample,traffic,south_first=args.south_first)
    except ValueError as exc:
        parser.error(str(exc))
    if args.require_encounter and not traffic.scenario:
        parser.error("No local encounter for this route")
    gates = [max(0,i-50) for i in turns]
    # Round the tangent changes at the apron entrances without moving the
    # access-road endpoints. Blend into the original route over eight metres.
    for visit in turns:
        section = slice(visit-85, visit+86)
        window = route[section]
        smooth = cv2.GaussianBlur(window, (1, 31), sigmaX=5., sigmaY=5.)
        blend = np.clip((85-np.abs(np.arange(-85,86)))/20,0,1)
        route[section] += blend[:,None]*(smooth-window)
    # Limit lateral acceleration and taper the speed before each curve.
    headings = np.unwrap(np.arctan2(*np.gradient(route,axis=0).T[::-1]))
    arc_length = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(route,axis=0),axis=1))]
    curvature = abs(np.gradient(headings,arc_length))
    curvature = np.convolve(curvature, np.ones(9)/9, mode="same")
    limits = np.minimum(7.,np.sqrt(1.5/np.maximum(.001,curvature)))
    # Blend from 20 to 40 km/h and back. Apply curve limits before the
    # backwards braking pass; these spans cover only the outer lanes.
    ring = np.zeros(len(route),dtype=int)
    blend = np.zeros(len(route))
    stats = {}
    for number,(a,b) in enumerate(private,1):
        s = arc_length[a:b]-arc_length[a]
        u = np.clip(np.minimum(s,s[-1]-s)/85.,0.,1.)
        blend[a:b] = u*u*(3-2*u)
        ring[a:b] = number
        # Preserve the original steering lookahead and all turn limits.
        limits[a:b] = np.minimum(outer_speed_profile(s,route[b]),
                                 np.sqrt(3.4/np.maximum(.001,curvature[a:b])))
    for visit in turns:
        limits = np.minimum(limits, 3.25 + .17*np.maximum(0.,abs(arc_length-arc_length[visit])-22))
    # Creep up to the blind shared junction on G_in in every mission.
    # No scene schedule, actor state or time input to the speed profile.
    approach = (route[:,0]>220)&(route[:,0]<249)&(abs(route[:,1]+21)<8)&(np.arange(len(route))<=inbound+10)
    limits[approach] = np.minimum(limits[approach],1.2)
    # Approach either E12 refuge with room to steer and brake.
    e12 = (abs(route[:,0]-198)<1)&(route[:,1]>-77)&(route[:,1]<-60)&(np.sin(headings)>.99)
    e12 |= (abs(route[:,0]-208)<1)&(route[:,1]<-36)&(route[:,1]>-53)&(np.sin(headings)<-.99)
    limits[e12] = np.minimum(limits[e12],3.25)
    for i in range(len(limits)-2,-1,-1):
        limits[i] = min(limits[i],math.sqrt(limits[i+1]**2+2*.4*1.2))
    for i in range(1,len(limits)):
        if ring[i]:
            limits[i] = min(limits[i],math.sqrt(limits[i-1]**2+.8))
    guard = Yield(shoulders(town,route,headings),route,parking_stops(layout),
                  dict(named_hangars(layout)))
    origin = town.transform_to_geolocation(carla.Location())
    scale = np.array([100/town.transform_to_geolocation(carla.Location(100,0,0)).longitude,
                      100/town.transform_to_geolocation(carla.Location(0,100,0)).latitude])
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = .08
    settings.max_substeps = 10
    actors = []
    def spawn(name,pose,parent=None,**attrs):
        bp = world.get_blueprint_library().find(name)
        for k,v in attrs.items():
            bp.set_attribute(k,str(v))
        actor = world.spawn_actor(bp,pose,attach_to=parent)
        actors.append(actor)
        return actor
    try:
        world.apply_settings(settings)
        car = spawn('vehicle.dodge.charger_2020',plaza.departure(),color='210,10,4')
        car.apply_control(carla.VehicleControl(brake=1.))
        display,fixes,imu,hits = [deque(maxlen=n) for n in (1,80,1,10)]
        spawn('sensor.camera.rgb',carla.Transform(carla.Location(x=-10,z=8),
              carla.Rotation(pitch=-25)),car,image_size_x=800,image_size_y=480,sensor_tick=.08).listen(display.append)
        scans = Queue()
        spawn("sensor.lidar.ray_cast",carla.Transform(carla.Location(z=2.15)),car,
              channels=64,range=LIDAR_RANGE_M,points_per_second=800000,rotation_frequency=12.5,
              upper_fov=5,lower_fov=-20,dropoff_general_rate=0,dropoff_zero_intensity=0,
              noise_stddev=0).listen(scans.put)
        spawn('sensor.other.gnss',carla.Transform(),car).listen(fixes.append)
        spawn('sensor.other.imu',carla.Transform(),car).listen(imu.append)
        spawn('sensor.other.collision',carla.Transform(),car).listen(hits.append)
        pygame.init()
        screen = pygame.display.set_mode((800,480))
        pygame.display.set_caption(title)
        font = pygame.font.Font(None,26)
        lidar_legend = pygame.font.Font(None,18).render(
            f'LiDAR   360°   {LIDAR_RANGE_M} m',True,'white')
        clock = pygame.time.Clock()
        lifetime = len(route)*.4/3+120
        draw_ground_cover(world.debug,lifetime)
        draw_layout(world.debug,layout,lifetime,keyed=True)
        plaza.draw(world.debug,lifetime,True)
        markings.draw(world.debug,lifetime)
        index = stage = 0
        start = hold = None
        last = -1
        hazard = False
        cruise = 0.
        pedal = 0.
        last_steer = 0.
        def fix(g):
            return np.array([g.longitude-origin.longitude,g.latitude-origin.latitude])*scale
        missed = 0
        while True:
            clock.tick(30)
            tick = world.tick(10.)
            try:
                scan = scans.get(timeout=5)
                while scan.frame<tick:
                    scan = scans.get(timeout=5)
            except Empty:
                car.apply_control(carla.VehicleControl(brake=1.))
                missed += 1
                print('LiDAR frame missing, braking',tick,flush=True)
                if missed>=3:
                    raise RuntimeError('LiDAR stream unavailable')
                continue
            missed = 0
            if scan.frame!=tick:
                raise RuntimeError("LiDAR frame mismatch")
            if any(e.type==pygame.QUIT or (e.type==pygame.KEYDOWN and e.key==pygame.K_ESCAPE)
                   for e in pygame.event.get()):
                break
            if not display or len(fixes)<6 or not imu:
                continue
            frame = display.pop()
            g = fixes[-1]
            if start is None:
                start = g.timestamp
            t = g.timestamp-start
            pos = fix(g)
            earlier = fixes[-3]
            speed = np.linalg.norm(pos-fix(earlier))/max(.01,g.timestamp-earlier.timestamp)
            yaw = imu[-1].compass-math.pi/2
            index += int(np.argmin(np.linalg.norm(route[index:index+32]-pos,axis=1)))
            normal = np.array([-math.sin(headings[index]),math.cos(headings[index])])
            error = np.linalg.norm(route[index]-pos+guard.offset*normal)
            traffic.update(world.debug,t,pos,yaw,index,destinations[:stage])
            blocked,lidar_cap = guard.update(scan,pos,yaw,route[index],headings[index],index,speed,t)
            if hold is not None and t-hold>=3 and stage<stops:
                stage += 1
                hold = None
            ready = station or stage==stops or guard.perception.parked(destinations[stage],t)
            goal = visits[stage] if ready else gates[stage]
            shared = inbound <= index < outbound and not any(a <= index < b for a,b in private)
            segment = ring[index]
            if segment:
                data = stats.setdefault(segment,[t,progress,0.,0.,0.])
                if blend[index]>=.999:
                    data[2] += speed*3.6
                    data[3] += 1
                data[4] = speed*3.6
            elif stats:
                for key,(start_time,start_s,total,count,end_speed) in stats.items():
                    print('Ring',key,'mean',round(3.6*(progress-start_s)/(t-start_time),1),
                          'middle',round(total/max(count,1),1),'exit',round(end_speed,1),flush=True)
                stats.clear()
            forward = np.array([math.cos(headings[index]), math.sin(headings[index])])
            progress = arc_length[index] + np.dot(pos-route[index],forward)
            gap = arc_length[goal]-progress
            if error>6 or hits:
                raise RuntimeError((pos,error,[(h.other_actor.type_id,h.normal_impulse) for h in hits]))
            if ready and gap<.55 and speed<.08 and hold is None:
                hold = t
                print('STOP',stage,pos.round(1),round(t,1),flush=True)
            target = math.sqrt(2.0*max(0.,gap-.35))
            target = min(target,limits[index],lidar_cap)
            cruise = min(target,cruise+.08*1.35)
            target = cruise
            stop = blocked or gap<.55 or hold is not None or t<1
            if stop:
                cruise = 0.
            boarding = hold is not None and stage < stops
            requested_hazard = boarding or (shared and blocked) or guard.state!="LANE"
            if hazard != requested_hazard:
                hazard = requested_hazard
                lights = carla.VehicleLightState
                car.set_light_state(lights(lights.LeftBlinker|lights.RightBlinker) if hazard else lights.NONE)
                print('Hazards',hazard,round(t,1),flush=True)
            aim = min(len(route)-1,np.searchsorted(arc_length,progress+4.4+1.2*blend[index]))
            dx,dy = route[aim]-pos
            dx -= guard.offset*math.sin(headings[aim])
            dy += guard.offset*math.cos(headings[aim])
            steer = np.clip(math.atan2(5.8*(dy*math.cos(yaw)-dx*math.sin(yaw)),
                                      max(2.,dx*dx+dy*dy))/1.22,-.9,.9)
            last_steer += float(np.clip(steer-last_steer,-.065,.065))
            # One signed pedal command. Safety stops bypass comfort limits.
            request = .19 + .23*(target-speed) + (.30 if segment else 0.)
            if stop:
                request = -.45
            if blocked:
                pedal = -.75
            else:
                pedal += float(np.clip(request-pedal,-.07,.07))
                if not stop and pedal < 0 and speed < .1:
                    pedal = 0.
            car.apply_control(carla.VehicleControl(steer=last_steer,
                throttle=min(.65,max(0.,pedal)), brake=max(0.,-pedal)))
            rgb = cv2.cvtColor(np.frombuffer(frame.raw_data,np.uint8).reshape(480,800,4),cv2.COLOR_BGRA2RGB)
            mask = cv2.inRange(rgb,(0,126,0),(49,255,49))
            cv2.copyTo(grass_image(800,480,90,frame.transform),mask,rgb)
            shade_hangar(rgb)
            screen.blit(pygame.image.frombuffer(rgb,(800,480),'RGB'),(0,0))
            name = (*codes,'G')[stage]
            status = 'VISITED' if hold else 'WAIT' if stop else 'DRIVE'
            if hold is not None and stage<stops:
                status = 'DROP OFF / HAZARDS' if station else 'PICK UP / HAZARDS'
            if guard.state!='LANE':
                status = guard.state+' / HAZARDS'
                if guard.state=='HOLD':
                    status = guard.status
            elif blocked:
                status = 'LiDAR STOP'
            panel = lidar_panel(guard.points)
            screen.blit(pygame.image.frombuffer(panel,LIDAR_PANEL_SIZE,'RGB'),(650,260))
            screen.blit(lidar_legend,(655,262))
            text = f'{title}   |   {name}   {status}    {speed*3.6:.1f} km/h'
            screen.blit(font.render(text,True,'white','#16242c'),(10,10))
            arrivals = sorted((at,k) for k,at in guard.perception.arrived.items() if k in destinations)
            summary = 'Arrivals   ' + '   '.join(f'{codes[destinations.index(k)]} {at:.1f}s' for at,k in arrivals)
            if station:
                summary = ' + '.join(codes)+f'   |   LiDAR passages: {guard.observations}'
            screen.blit(font.render(summary,True,'white','#16242c'),(10,448))
            pygame.display.flip()
            if int(t/10)!=last:
                last=int(t/10)
                print(round(t),pos.round(1),status,round(speed*3.6,1),'km/h hazards',hazard,flush=True)
            if stage==stops and hold is not None and t-hold>12:
                break
        expected = len(traffic.movements) or 1
        print('Actual gates',len(traffic.actual),'planned',expected,flush=True)
        print('LiDAR confirmed passages',guard.observations,flush=True)
        print('LiDAR completed yields' ,guard.cycles,flush=True)
        print('Model contacts',traffic.contacts,'physical contacts',len(hits),flush=True)
        if (args.require_encounter and args.encounter.startswith('delta-') and
                guard.perception.delta_arrivals!=set(traffic.movements)):
            raise RuntimeError('Intermediate landing not confirmed at the correct bay')
        if args.require_encounter and args.encounter in ('overtake','head-on') and args.encounter not in guard.edge_passes:
            raise RuntimeError('No confirmed stationary edge pass for requested direction')
        if args.require_encounter and (len(traffic.actual)!=expected or
                guard.observations!=expected or not guard.cycles):
            raise RuntimeError('Encounter incomplete. Check actual gates and LiDAR observations.')
    finally:
        if solids:
            solids.close()
        for actor in reversed(actors):
            actor.destroy()
        world.apply_settings(original)
        pygame.quit()


if __name__=='__main__':
    main()
