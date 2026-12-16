"""World-aligned concrete and taxi paint for the Sketch Town display only."""
from functools import lru_cache
import math

import cv2
import numpy as np

from collision_avoidance_system.sketch_hangars import named_hangars
from sketch_traffic import taxi_path, wheel_path


TEXELS_PER_METRE = 48
PAINT_WIDTH = .24


@lru_cache(maxsize=1)
def concrete():
    """Tile of cast slabs with aggregate, broom finish and recessed joints."""
    rng = np.random.default_rng(1612)
    slab = 6*TEXELS_PER_METRE
    size = 4*slab

    def noise(n, m=None):
        a = rng.standard_normal((n,m or n),dtype=np.float32)
        return cv2.resize(a,(size,size),interpolation=cv2.INTER_LINEAR)

    tile = 151 + 3.2*noise(4) + 4*noise(22) + 3*noise(85) + 3*noise(315)
    tile += 1.8*noise(size,24) + 5.3*noise(size)
    tile += cv2.resize(rng.uniform(-5,5,(4,4)),(size,size),interpolation=cv2.INTER_NEAREST)
    grit = rng.random((size,size),dtype=np.float32)
    tile[grit<.021] -= 25
    tile[grit>.982] += 16
    # Hairline cuts with a weathered lip. Vary the two axes independently.
    d = (np.arange(size,dtype=np.float32)+slab/2)%slab-slab/2
    for axis in (d[:,None],d[None,:]):
        edge = axis + .22*noise(96)
        tile -= (38+6*noise(380))*np.exp(-1.6*edge**2)
        tile -= 8*np.exp(-.09*edge**2)
        tile += 10*np.exp(-2*(edge-1.4)**2)
    levels = [np.uint8(np.clip(tile,0,255))]
    for _ in range(6):
        levels.append(cv2.resize(levels[-1],None,fx=.5,fy=.5,interpolation=cv2.INTER_AREA))
    # Keep the average visible patch inside the tile. This avoids paying
    # OpenCV's border-wrap cost on almost every pixel of a moving camera.
    return [np.tile(level,(2,2)) for level in levels]


def ground_projection(width,height,f,pose):
    """Map pixels to the road plane. The last coordinate is inverse depth."""
    rays = np.array([[0,0,f],[1,0,-width/2],[0,-1,height/2]])
    p = pose.location
    plane = np.array([[p.z,0,-p.x],[0,p.z,-p.y],[0,0,-1.]])
    return (plane @ np.asarray(pose.get_matrix())[:3,:3] @ rays) / (p.z*f)


def pavement_mask(rgb,projection):
    # The stock OpenDRIVE surface is warm grey across the exposure range.
    # Work before the scenery colour keys are replaced. Preserve white lines,
    # the shaker, coloured vehicles, grass and the silhouettes above the road.
    channels = cv2.transform(rgb,np.float32([[1,-1,0,0],[0,1,-1,8],[0,0,1,0]]))
    mask = cv2.inRange(channels,(5,7,48),(36,47,188))
    w = mask.shape[1]
    a,b,c = projection[2]
    # Exclude the horizon and the distant background beyond the map.
    c -= 1/900
    if b>0 and min(c,c+a*w)<0:
        horizon = np.array([[0,0],[w,0],[w,math.floor(-(c+a*w)/b)],[0,math.floor(-c/b)]])
        cv2.fillConvexPoly(mask,horizon.astype(np.int32),0)
    return cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))


def project_concrete(shape,projection,focal):
    """Use progressively filtered textures towards the horizon to limit shimmer."""
    h,w = shape
    texture = np.empty(shape,np.uint8)
    a,b,c = projection[2]
    ppm = focal*(a*(w/2)+b*np.arange(h)+c)
    levels = concrete()
    index = np.searchsorted([.75,1.5,3,6,12,24],ppm)
    cuts = np.r_[0,1+np.flatnonzero(np.diff(index)),h]
    for y,end in zip(cuts,cuts[1:]):
        level = len(levels)-1-index[y]
        if b>0 and ppm[end-1]<=0:
            texture[y:end] = 151
            continue
        transform = projection.copy()
        transform[:,2] += y*transform[:,1]
        scale = 2**level
        transform[:2] *= TEXELS_PER_METRE / scale
        centre = transform @ [w/2,(end-y)/2,1.]
        period = levels[level].shape[0]//2
        if centre[2]>0:
            tiles = 1-np.rint(centre[:2]/(period*centre[2]))
            offset = tiles*period + .5/scale-.5
            transform[:2] += offset[:,None]*transform[2]
        cv2.warpPerspective(levels[level],transform,(w,int(end-y)),dst=texture[y:end],
                            flags=cv2.WARP_INVERSE_MAP|cv2.INTER_LINEAR,borderMode=cv2.BORDER_WRAP)
    return texture


class Pavement:
    def __init__(self,lines=()):
        concrete()  # Warm the texture cache before the first control tick.
        self.stripes = []
        for path in lines:
            line = cv2.approxPolyDP(np.float32(path),.012,False).reshape(-1,2)
            steps = np.diff(line,axis=0)
            steps /= np.linalg.norm(steps,axis=1,keepdims=True)
            tangent = np.vstack((steps[0],steps[:-1]+steps[1:],steps[-1]))
            normal = np.column_stack((-tangent[:,1],tangent[:,0]))
            normal /= np.linalg.norm(normal,axis=1,keepdims=True)
            self.stripes.append((line,normal))

    @classmethod
    def overview(cls,layout):
        return cls(wheel_path(taxi_path(home,key.startswith('알파'),i%4,True))
                   for i,(key,home) in enumerate(named_hangars(layout)))

    def paint(self,image,projection,z):
        # The two edges of a stripe project separately to keep its width in
        # metres, including on bends. Give the overhead map a legible minimum.
        matrix = np.linalg.inv(projection)
        h,w = image.shape[:2]
        # Keep the cut below the viewport even at steep camera angles.
        near = .25*z
        half = max(PAINT_WIDTH/2,.55*z/w)
        for width,colour in ((half+.055,(78,72,56)),(half,(255,201,25))):
            for line,normal in self.stripes:
                offset = width*normal
                outline = np.vstack((line+offset,(line-offset)[::-1]))
                screen = outline @ matrix[:,:2].T + matrix[:,2]
                # Clip against the camera plane before perspective division.
                inside = screen[:,2]>near
                if not inside.any():
                    continue
                if not inside.all():
                    i = np.flatnonzero(inside!=np.roll(inside,1))
                    p = screen[i-1]
                    diff = screen[i]-p
                    cuts = p+diff*((near-p[:,2])/diff[:,2])[:,None]
                    screen = np.insert(screen[inside],np.searchsorted(np.flatnonzero(inside),i),cuts,axis=0)
                uv = screen[:,:2]/screen[:,2:]
                if np.any(uv.max(0)<0) or np.any(uv.min(0)>[w,h]):
                    continue
                polygon = np.rint(uv*16).astype(np.int32)
                cv2.fillPoly(image,[polygon],colour,lineType=cv2.LINE_AA,shift=4)

    def render(self,rgb,frame):
        """Replace only pavement pixels on the spectator copy, before the HUD."""
        h,w = rgb.shape[:2]
        pose = frame.transform
        z = pose.location.z
        if z<=0:
            return
        focal = w/(2*math.tan(math.radians(frame.fov)/2))
        projection = ground_projection(w,h,focal,pose)
        mask = pavement_mask(rgb,projection)
        if not cv2.countNonZero(mask):
            return
        texture = project_concrete(mask.shape,projection,focal)
        surface = cv2.cvtColor(texture,cv2.COLOR_GRAY2RGB)
        cv2.add(surface,(4,3,-2,0),dst=surface)
        if self.stripes:
            self.paint(surface,projection,z)
        # Retain low-contrast illumination without the plastic specular band.
        cv2.addWeighted(surface,.87,rgb,.13,0,dst=surface)
        cv2.copyTo(surface,mask,rgb)
