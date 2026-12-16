"""Optional sensor-only traces. No world, actor, or traffic interfaces."""
import json
import zipfile
from types import SimpleNamespace

import cv2
import numpy as np


def _json(x):
    if isinstance(x,np.ndarray):
        return x.tolist()
    if isinstance(x,np.generic):
        return x.item()
    raise TypeError(type(x))


class SensorTrace:
    """Keep the inputs used by the detector, including delayed RGB frame IDs."""
    def __init__(self,path,guard):
        self.file = zipfile.ZipFile(path,'x',zipfile.ZIP_DEFLATED,compresslevel=1)
        self.route = None
        self.version = 0
        self.frames = []
        self.last_image = {}
        self.write('map',dict(bays=guard.perception.bays,hangars=guard.perception.hangars,
                              rgb=guard.perception.vision is not None))

    def write(self,key,value):
        self.file.writestr(key+'.json',json.dumps(value,default=_json,ensure_ascii=False,allow_nan=False))

    def record(self,guard,scan,fix,imu,images,pos,yaw,index,heading,speed,t,blocked,cap):
        sensor = guard.perception
        if sensor.route is not self.route:
            self.version += 1
            self.route = sensor.route
            self.write(f'route{self.version}',dict(route=self.route,margins=guard.margins))
        for angle,(n,image) in images.items():
            if self.last_image.get(angle)==n:
                continue
            self.last_image[angle] = n
            mask = cv2.inRange(image,(0,0,0,0),(49,49,49,255))
            self.file.writestr(f'{angle}/{n}.bits',np.packbits(mask).tobytes())
        tracks = []
        for tr in sensor.tracks:
            if tr.frames[-1][0] != t:
                continue
            start,origin = tr.frames[0]
            delta = tr.frames[-1][1]-origin
            dt = t-start
            tracks.append(dict(id=tr.number,center=tr.frames[-1][1],dt=dt,delta=delta,
                               kmh=np.linalg.norm(delta)*3.6/dt if dt else None,
                               motion=tr.velocity() is not None,zone=tr.zone,done=tr.done))
        self.frames.append(dict(frame=scan.frame,gnss=fix.frame,imu=imu.frame,
            rgb={a:n for a,(n,_) in images.items()},pos=pos,yaw=yaw,gyro=imu.gyroscope.z,
            accel=[imu.accelerometer.x,imu.accelerometer.y],index=index,route=self.version,
            t=t,speed=speed,heading=heading,points=guard.points,tracks=tracks,
            state=guard.state,blocked=bool(blocked),near=bool(guard.near_brake),
            cap=cap if np.isfinite(cap) else None,
            confirmed=sorted(sensor.vision.confirmed) if sensor.vision else []))

    def close(self):
        try:
            self.write('frames',self.frames)
        finally:
            self.file.close()


def replay(path, with_rgb=True, views=None):
    """Re-evaluate identical recorded observations. No closed-loop simulation."""
    from sketch_yield import Yield
    from sketch_rgb import StandVision, HEIGHT, WIDTH
    with zipfile.ZipFile(path) as source:
        meta = json.loads(source.read('map.json'))
        bays = {k:np.array(v) for k,v in meta['bays'].items()}
        guard = version = None
        for row in json.loads(source.read('frames.json')):
            if row['route']!=version:
                version = row['route']
                route = json.loads(source.read(f'route{version}.json'))
                points = np.array(route['route'])
                if guard is None:
                    guard = Yield(route['margins'],points,bays,meta['hangars'])
                    if with_rgb and meta['rgb']:
                        guard.perception.vision = StandVision(bays,meta['hangars'])
                else:
                    guard.perception.route = points
                    guard.margins = np.array(route['margins'])
            pos,yaw,i = np.array(row['pos']),row['yaw'],row['index']
            tick = row['frame']
            if guard.perception.vision:
                frames = {}
                for angle,n in row['rgb'].items():
                    if views is not None and int(angle) not in views:
                        continue
                    buf = np.frombuffer(source.read(f'{angle}/{n}.bits'),np.uint8)
                    frames[int(angle)] = n,np.unpackbits(buf).reshape(HEIGHT,WIDTH)
                pose = (pos,yaw) if row['imu']==row['gnss']==tick else None
                guard.perception.vision.prepare(tick,pose,frames)
            raw = np.zeros((len(row['points']),4),np.float32)
            raw[:,:2] = np.asarray(row['points']).reshape(-1,2)
            scan = SimpleNamespace(raw_data=raw.tobytes())
            blocked,cap = guard.update(scan,pos,yaw,points[i],row['heading'],i,row['speed'],row['t'])
            if 'pickup' in row:
                guard.perception.parked(row['pickup'],row['t'])
            yield row,guard,blocked
