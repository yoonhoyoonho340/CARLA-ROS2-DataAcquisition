# 🚗 CARLA-ROS2-DataAcquisition

A self-driving car stack on **CARLA 0.9.16** + **ROS 2 Humble**: waypoint navigation with
collision avoidance (AEB), goal selection from RViz, keyboard manual control, NPC traffic,
and a **YOLOPX dataset recorder** (images + detection / drivable-area / lane-line annotations).

Originally based on [asujaykk/Self-Driving-Car-CARLA-ROS2](https://github.com/asujaykk/Self-Driving-Car-CARLA-ROS2),
migrated from CARLA 0.9.15 to 0.9.16 with the ROS bridge switched to the
[ika-rwth-aachen fork](https://github.com/ika-rwth-aachen/carla-ros-bridge).

## What runs

| Component | What it does |
|---|---|
| `master_launch.py` | One command: CARLA bridge, ego (Dodge Charger 2020) + sensors + 8 NPC cars, route planner, controller, collision monitor, navigation HMI, manual-control window |
| Collision monitor (AEB) | Camera-based (RGB + segmentation + depth): cruises up to 50 km/h (Indonesian urban limit), brakes behind obstacles, resumes when clear. Detection view window shows speed + status overlay |
| RViz config | Road network, vehicle boxes, planned route, front camera — set goals by clicking |
| `scripts/traffic_autopilot.py` | Makes NPC cars drive (CARLA Traffic Manager) |
| `dataset_recorder` | Press `r` → records YOLOPX training data from KITTI-mounted 720p cameras |

## Software requirements

1. **Ubuntu 22.04**, **ROS 2 Humble**, **Python 3.10**
2. **CARLA 0.9.16** (dedicated GPU; on a 4 GB GPU run Town01 and the default 8-NPC car file)

## Folder structure

Everything lives under one root folder. The location is up to you, just put it
in the CARLA_PROJECT_ROOT variable used by all commands below. After
installation it looks like this:

    $CARLA_PROJECT_ROOT/
    ├── CARLA_0.9.16/                     CARLA simulator binary
    ├── carla_env.zsh                     env script — source this in every terminal
    ├── yolopx_dataset/                   recorder output (created on first recording)
    ├── ros2_bridge_ws/
    │   └── ros-bridge/                   carla-ros-bridge workspace
    │       ├── src/                      bridge source (tag v0.9.16 + 2 fixes)
    │       ├── build/  install/  log/
    └── carla_ros2_ws/                    this project's workspace
        ├── build/  install/  log/
        └── src/CARLA-ROS2-DataAcquisition/
            ├── README.md                 you are here
            ├── MANUAL_LAUNCH.md          per-node startup (alternative to master_launch)
            ├── carla_selfdrive.rviz      RViz config used below
            ├── car_definition_file.json       DEFAULT: ego + sensors + 8 NPC cars
            ├── car_definition_file_full.json  ego + sensors + all 24 NPC cars
            ├── requirements.txt
            ├── scripts/                  traffic_autopilot.py
            └── src/                      ros2 packages: navigation, task_launch,
                                          collision_avoidance_system

**The two car files** contain the *same* ego vehicle (Dodge Charger 2020) with the *same*
sensor set — they differ only in how many NPC cars spawn with it:
`car_definition_file.json` (default) has 8 NPCs at fixed spawn points, safe for a 4 GB GPU;
`car_definition_file_full.json` has all 24 catalog cars and needs a bigger GPU
(25 vehicles crashes a 4 GB card). Switch with
`ros2 launch task_launch master_launch.py objects_definition_file:=$CARLA_PROJECT_ROOT/carla_ros2_ws/src/CARLA-ROS2-DataAcquisition/car_definition_file_full.json`
(or the older `CARLA_OBJECTS_FILE=car_definition_file_full.json ros2 launch task_launch master_launch.py`, still supported as the fallback default).

## Installation

Base Python packages:

    sudo apt install python3-pip
    pip install -r requirements.txt

Pick the project root (any path works) and create the layout:

    export CARLA_PROJECT_ROOT=~/carla_project    # change to wherever you want
    mkdir -p $CARLA_PROJECT_ROOT
    cd $CARLA_PROJECT_ROOT
    mkdir ros2_bridge_ws carla_ros2_ws

**CARLA 0.9.16 simulator** — download and extract:

    wget https://carla-releases.s3.us-east-005.backblazeb2.com/Linux/CARLA_0.9.16.tar.gz
    mkdir CARLA_0.9.16
    tar -xzvf CARLA_0.9.16.tar.gz -C CARLA_0.9.16

**CARLA ROS 2 bridge** — clone the release tag `v0.9.16` (NOT `main`, and don't use their
Docker images — those default to ROS 2 Jazzy):

    mkdir -p $CARLA_PROJECT_ROOT/ros2_bridge_ws/ros-bridge
    cd $CARLA_PROJECT_ROOT/ros2_bridge_ws/ros-bridge
    git clone --recurse-submodules --branch v0.9.16 https://github.com/ika-rwth-aachen/carla-ros-bridge.git
    mv carla-ros-bridge src

Two one-line fixes are required on top of the tag (already applied in this workspace,
see `git log` in the bridge repo):
1. `carla_ros_bridge/src/carla_ros_bridge/camera.py`: `numpy.bool` → `numpy.bool_`
   (upstream commit `600529d`; without it the DVS camera crashes on numpy ≥ 1.24)
2. `carla_ros_bridge/src/carla_ros_bridge/bridge.py`: suffix-match the town name
   (`if not carla_world.get_map().name.endswith(parameters["town"]):`) so the map
   isn't pointlessly reloaded on every launch

Build (plain Humble environment, no conda):

    conda deactivate
    source /opt/ros/humble/setup.bash
    cd $CARLA_PROJECT_ROOT/ros2_bridge_ws/ros-bridge
    rosdep install --from-paths src --ignore-src -r
    colcon build --symlink-install

**This repository**:

    source /opt/ros/humble/setup.bash
    source $CARLA_PROJECT_ROOT/ros2_bridge_ws/ros-bridge/install/setup.bash
    cd $CARLA_PROJECT_ROOT/carla_ros2_ws
    mkdir -p src && cd src
    git clone https://github.com/SywlAchmd/CARLA-ROS2-DataAcquisition.git
    cd ..
    colcon build --symlink-install

Convenience env script (`$CARLA_PROJECT_ROOT/carla_env.zsh`) sources everything:

    export CARLA_PROJECT_ROOT=~/carla_project    # same path you chose above
    source /opt/ros/$ROS_DISTRO/setup.zsh
    source $CARLA_PROJECT_ROOT/ros2_bridge_ws/ros-bridge/install/setup.zsh
    export CARLA_ROOT=$CARLA_PROJECT_ROOT/CARLA_0.9.16
    export PYTHONPATH=$PYTHONPATH:$CARLA_ROOT/PythonAPI/carla
    source $CARLA_PROJECT_ROOT/carla_ros2_ws/install/setup.zsh

## How to run

Every new terminal needs to know where your project root is, so either run
`export CARLA_PROJECT_ROOT=~/carla_project` first (your chosen path) or put that
line in your `~/.zshrc` / `~/.bashrc` once and forget about it.

**Terminal 1 — CARLA server** (always `-prefernvidia`, otherwise it silently software-renders):

    bash $CARLA_PROJECT_ROOT/CARLA_0.9.16/CarlaUE4.sh -prefernvidia
    # headless: add -RenderOffScreen -quality-level=Low -nosound

**Terminal 2 — full stack** (bridge, ego + NPCs, planner, controller, collision monitor):

    source $CARLA_PROJECT_ROOT/carla_env.zsh
    ros2 launch task_launch master_launch.py

Wait for `All objects spawned.` Two windows open automatically: the AEB **detection view**
and **CARLA ROS manual control**.

**Terminal 3 — RViz** (set driving goals):

    source /opt/ros/humble/setup.zsh
    rviz2 -d $CARLA_PROJECT_ROOT/carla_ros2_ws/src/CARLA-ROS2-DataAcquisition/carla_selfdrive.rviz

Click **2D Goal Pose** in the toolbar, then click-drag anywhere on the green road network.
The red line is the planned route; the car drives it and the collision monitor handles
braking behind traffic.

### Manual control

Click the **CARLA ROS manual control** window, press **`B`** to take over, drive with
**arrows/WASD**, press **`B`** again to hand control back to the autonomous stack.

### NPC traffic

Traffic starts **automatically** with `master_launch.py`: the 5 NPC cars nearest the ego
drive by themselves (CARLA Traffic Manager). Control it with an env variable:

    TRAFFIC_LIMIT=8  ros2 launch task_launch master_launch.py   # more cars driving (0 = all)
    TRAFFIC_LIMIT=off ros2 launch task_launch master_launch.py  # everyone stays parked

(`scripts/traffic_autopilot.py` can still be run standalone, e.g. with the per-node startup.)

### Dataset recorder (YOLOPX)

    source $CARLA_PROJECT_ROOT/carla_env.zsh
    ros2 run collision_avoidance_system dataset_recorder

Press **`r`** to start/stop recording. Output (flat, split train/val yourself later),
default `$CARLA_PROJECT_ROOT/yolopx_dataset/` (override with `DATASET_ROOT`):

    images/<id>.jpg               1280x720 RGB (KITTI camera mount: 1.65 m height)
    det_annotations/<id>.json     BDD/YOLOP format, boxes projected from CARLA 3D bounding
                                  boxes and tightened to segmentation pixels
    da_seg_annotations/<id>.png   drivable area mask (0/255)
    ll_seg_annotations/<id>.png   lane line mask (0/255)
    seg_images/<id>.png           CityScapes-colored segmentation frame
    depth_images/<id>.png         depth visualization (0-80 m grayscale)

## Notes

- Default town is Town01 (override: `ros2 launch task_launch master_launch.py town:=Town02`,
  or the older `CARLA_TOWN=Town02 ros2 launch ...`, still supported as the fallback default).
- Detailed per-node startup (instead of `master_launch.py`): see [MANUAL_LAUNCH.md](MANUAL_LAUNCH.md).
