"""One persistent, flat collision surface for Sketch Town's unpaved areas."""
import carla


GROUND_Z = -.08
ROLE = 'sketch_town_ground'
MESH = '/Game/Carla/Static/Terrain/Town05/Town05_TerrainNode_8.Town05_TerrainNode_8'


def ensure_ground(world):
    """Share one fixed terrain mesh between previews until the map is unloaded."""
    for actor in world.get_actors().filter('static.prop.mesh'):
        if actor.attributes.get('role_name') == ROLE:
            return actor
    if 'sketch_town' not in world.get_map().to_opendrive():
        raise RuntimeError('Load Sketch Town before adding its ground.')
    # The tile is flat, roughly 48 x 47 m, with vertices offset from its
    # origin. Cover the entire green area (-520..740, -390..390). Keep its
    # centre away from the routes so Low quality's 100 m visual cutoff
    # never switches the stretched material on and off during a drive.
    scale = 36.
    position = carla.Location(110.-374.*scale, 425.+274.*scale, GROUND_Z)
    bp = world.get_blueprint_library().find('static.prop.mesh')
    bp.set_attribute('role_name', ROLE)
    bp.set_attribute('mesh_path', MESH)
    bp.set_attribute('scale', str(scale))
    bp.set_attribute('mass', '0')
    ground = world.spawn_actor(bp, carla.Transform(position))
    ground.set_simulate_physics(False)
    return ground
