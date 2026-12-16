"""Frame-matched visual confirmation at any mapped parking position."""
from collections import deque
import math

import numpy as np

from sketch_lidar import stand_axes, stand_edges


WIDTH, HEIGHT, FOV = 800, 400, 100
FOCAL = WIDTH / (2 * math.tan(math.radians(FOV / 2)))
CAMERAS = (0, 90, 180, -90)


def silhouette(image, depth, lateral):
    """Horizontal residual of the dark Sketch Town silhouette, in metres."""
    if not 15 < depth < 74:
        return None
    scale = FOCAL / depth
    u = WIDTH / 2 + scale * lateral
    half = 6 * scale
    if u-half < 0 or u+half >= WIDTH:
        return None
    top = int(HEIGHT/2 - 2.4*scale - 3)
    left = int(u-half)
    roi = image[top:HEIGHT-top, left:math.ceil(u+half)]
    # A trace contains exactly this binary mask, without the display overlay.
    rows, cols = np.where(roi if roi.ndim==2 else roi[:,:,:3].max(axis=2)<50)
    # Reject empty pavement, thin hangar outlines and a fully dark image.
    if not 6*scale**2 < len(cols) < 38*scale**2:
        return None
    if np.ptp(cols) < 4*scale or np.ptp(rows) < 1.5*scale:
        return None
    error = (cols.mean()+left-u)/scale
    return error if abs(error)<2.6 else None


class StandVision:
    """Use only frame-numbered RGB, ego pose, static bays and raw LiDAR."""
    def __init__(self,bays,hangars):
        self.axes = stand_axes(bays,hangars)
        self.bays = {name:np.asarray(bays[name]) for name in self.axes}
        self.history = deque(maxlen=6)
        self.samples = {k:deque(maxlen=8) for k in self.bays}
        self.confirmed = set()
        self.anchors = {}
        self.rejected = set()
        self.frames = {}

    def prepare(self,tick,pose,frames):
        # A camera may be several ticks behind the CPU sensors. No use of
        # camera.transform or of an actor's simulator position.
        self.tick,self.pose,self.frames = tick,pose,frames

    def update(self,cloud,edges=None):
        self.confirmed.clear()
        if edges is None:
            edges = stand_edges(cloud,self.bays,self.axes)
        self.history.append((self.tick,self.pose,edges))
        for name,bay in self.bays.items():
            samples = self.samples[name]
            if edges[name] is None or self.pose is None:
                samples.clear()
                self.anchors.pop(name,None)
                continue
            # Maintain continuity across adjacent fields of view
            # only while the current raw range agrees with the visual lock.
            if name in self.anchors:
                anchor = self.anchors[name]
                if (abs(edges[name]-anchor)<.3 and samples and self.tick-samples[-1][0]<=5
                        and any(0<=self.tick-n<=3 for n,_ in self.frames.values())):
                    self.confirmed.add(name)
                else:
                    self.anchors.pop(name)
            for angle,(frame,image) in self.frames.items():
                if not 0<=self.tick-frame<=3 or (samples and frame<=samples[-1][0]):
                    continue
                match = next((row for row in self.history if row[0]==frame),None)
                if not match or match[1] is None or match[2][name] is None:
                    continue
                pos,yaw = match[1]
                theta = yaw+math.radians(angle)
                c,s = math.cos(theta),math.sin(theta)
                x,y = bay-pos
                error = silhouette(image,x*c+y*s,y*c-x*s)
                if error is None:
                    continue
                if samples and frame-samples[-1][0]>2:
                    samples.clear()
                samples.append((frame,error,match[2][name]))
                if (len(samples)>=6 and np.ptp([r[1] for r in samples])<.85 and
                        np.ptp([r[2] for r in samples]+[edges[name]])<.35):
                    self.confirmed.add(name)
                    self.anchors.setdefault(name,edges[name])
                break

    def stationary(self,center,t):
        for name in self.confirmed:
            if np.linalg.norm(center-self.bays[name])<6.5:
                if name not in self.rejected:
                    print('RGB + LiDAR stationary',name,round(t,2),flush=True)
                    self.rejected.add(name)
                return True
        return False
