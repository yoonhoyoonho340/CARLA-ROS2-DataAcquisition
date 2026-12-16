"""World-side collision geometry for the debug artwork. No perception API."""
import math
import carla


class SolidScenery:
    def __init__(self, client, world):
        self.client = client
        # Native movable props block CARLA's LiDAR trace channel. The movable
        # Engine cube blocks collision but is invisible to ray_cast in 0.9.16.
        lib = world.get_blueprint_library()
        self.blueprints = {name:lib.find("static.prop."+name) for name in ("box01","creasedbox02")}
        self.ids = {}
        self.commands = []
        self.new = []
        self.parts = [(i*.64,0.,1.21,"box01") for i in range(-10,11)]
        for side in (-1,1):
            for i in range(1,8):
                y = .68*i
                self.parts.append((1.25-y,side*y,1.275,"creasedbox02"))

    def place(self, key, center, angle, moving):
        if key in self.ids and not moving:
            return
        c, s = math.cos(angle), math.sin(angle)
        for i, (x, y, z, name) in enumerate(self.parts):
            tf = carla.Transform(carla.Location(center[0]+x*c-y*s, center[1]+x*s+y*c, z),
                                 carla.Rotation(yaw=math.degrees(angle)))
            if key in self.ids:
                self.commands.append(carla.command.ApplyTransform(self.ids[key][i], tf))
            else:
                self.commands.append(carla.command.SpawnActor(self.blueprints[name],tf).then(
                    carla.command.SetSimulatePhysics(carla.command.FutureActor, False)))
                self.new.append((len(self.commands)-1,key))

    def flush(self):
        if not self.commands:
            return
        results = self.client.apply_batch_sync(self.commands, False)
        for i,key in self.new:
            if not results[i].error:
                self.ids.setdefault(key,[]).append(results[i].actor_id)
        self.commands.clear()
        self.new.clear()
        for res in results:
            if res.error:
                raise RuntimeError(res.error)

    def close(self):
        self.client.apply_batch_sync([carla.command.DestroyActor(i)
                                      for group in self.ids.values() for i in group], False)
