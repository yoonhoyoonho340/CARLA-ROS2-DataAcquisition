from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.substitutions import ThisLaunchFileDir
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    rob_pkg_launch_dir = os.path.join(get_package_share_directory('carla_ros_bridge'))
    wp_pkg_launch_dir = os.path.join(get_package_share_directory('carla_waypoint_publisher'))
    master_launch_dir =  os.path.join(get_package_share_directory('task_launch'), 'launch')
    
    # Get the HOME directory
    home_dir = os.environ["HOME"]

    # Project root is overridable because install layouts differ between machines
    # (default matches the CARLA_PROJECT_MIGRATE layout, override with CARLA_PROJECT_ROOT)
    carla_project_root = os.environ.get(
        "CARLA_PROJECT_ROOT",
        os.path.join(home_dir, "CARLA", "CARLA_PROJECT_MIGRATE")
    )

    # Construct full path to your JSON file
    # CARLA_OBJECTS_FILE=car_definition_file_full.json spawns all 24 NPCs (needs >4GB VRAM)
    objects_file_name = os.environ.get("CARLA_OBJECTS_FILE", "car_definition_file.json")
    vehicle_def_file_path = os.path.join(carla_project_root, "carla_ros2_ws/src/Self-Driving-Car-CARLA-ROS2", objects_file_name)


    # role_name must be passed explicitly: the ika-rwth-aachen bridge defaults to
    # 'ego_vehicle' while this project's car_definition_file.json spawns 'hero'
    # (the old ttgamage bridge defaulted to 'hero')
    ego_vehicle_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
             os.path.join(rob_pkg_launch_dir,'carla_ros_bridge_with_example_ego_vehicle.launch.py')
        ),
        launch_arguments={
            'objects_definition_file': vehicle_def_file_path,
            'role_name': 'hero',
            # short map name; the bridge suffix-matches it against the loaded map
            # so an already-loaded town is never redundantly reloaded
            'town': os.environ.get("CARLA_TOWN", "Town01"),
            'timeout': '120',
        }.items()
    )

    way_point_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
             os.path.join(wp_pkg_launch_dir,'carla_waypoint_publisher.launch.py')
        ),
        launch_arguments={
            'role_name': 'hero',
        }.items()
    )

    control_navig_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
             os.path.join(master_launch_dir,'multi_node_launch.py')
        )
    )

    actions = [
        ego_vehicle_launch,
        way_point_launch,
        control_navig_launch
    ]

    # NPC traffic drives automatically; TRAFFIC_LIMIT=N nearest cars (default 5,
    # 0 = all), TRAFFIC_LIMIT=off disables
    traffic_limit = os.environ.get("TRAFFIC_LIMIT", "5")
    if traffic_limit != "off":
        actions.append(ExecuteProcess(
            cmd=['python3',
                 os.path.join(carla_project_root,
                              'carla_ros2_ws/src/Self-Driving-Car-CARLA-ROS2/scripts/traffic_autopilot.py'),
                 '--limit', traffic_limit],
            output='screen'))

    return LaunchDescription(actions)



