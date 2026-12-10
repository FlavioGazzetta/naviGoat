# Navigation

*Benoit Ben Moubamba (02225687): navigation and social navigation*

RTAB-Map for the map, Nav2 to drive (State Lattice planner, MPPI controller), and our nodes for places, people and the
vibrations.

![GIF to record in RViz: mapping the lab with the keyboard, the map growing as the robot drives](../../../../assets/mapping_lab.gif)

## How it works

- **Planner**: State Lattice, with the real footprint, so it won't aim for gaps the robot can't fit. Replans when the
  path is blocked, the goal changes, or every 5 s. Voice and place goals arrive facing whichever way is natural
  (within 0.25 m), and within 1 m the robot just turns towards the goal and drives there. 2D Goal Pose goals too:
  the arrow's direction is ignored, so the robot doesn't turn on the spot at the end.
- **Controller**: MPPI, turns while driving, 0.7 m/s, never reverses. When the path is behind it (a dead end), it
  first turns on the spot towards it. If it gets stuck it backs up 20 cm once.
- **Obstacles** (lidar and camera) are in both costmaps, so the path goes round things that aren't on the map. They
  fade about 1 s after they're last seen.
- **People** (social layer, in both costmaps). Only the person blocks, so in a corridor the robot still gets through:

  | Rule | Cost |
  | --- | --- |
  | The person | lethal within 0.3 m |
  | Personal space | fades out over 1.3 m (the path keeps ~1.3 m when there's room), further in front of a walker |
  | Walkers (over 0.25 m/s) | a 0.85 m disc just under lethal (cyan): kept well clear, never a wall |
  | Two people within 2.2 m of each other | the space between them, worth a ~4 m detour |
  | Where walkers are going | where they'll be in the next 4 s, just under lethal too, with a thin lethal line down the middle for the planner: the robot plans again as soon as it crosses the path |

- **Vibrations** (`[side, strength]`, side 0 left, 1 right): the handle gets the next turn on the path within 2 m, the
  wristband the closest person within 2 m (255 at 0.5 m), of those the camera saw in the last second.
- **Places** are kept next to their map (`lab.db` → `lab_places.yaml`).
- **Following** skips Nav2 (`person_follower.py`, through `mode_manager.py` like the joystick): it turns towards the
  closest person within 2.5 m and drives until its front is 40 cm behind them, at up to 0.6 m/s and 0.8 rad/s. It
  keeps that person up to 3.5 m, stands still when it hasn't seen them for 0.7 s, and never reverses or avoids
  obstacles. The camera picture is ~0.3 s old, so it places the person using where the camera was when it took it.

![GIF to record in RViz: real people from the camera (blue cylinders) with their cost around them, the robot going around them](../../../../assets/people.gif)

## Start it on Jetson 1

Laptop plugged into the Jetson's USB-C port:
```bash
ssh navigoat@192.168.55.1
cd ~/naviGoat
docker run --rm -it --name navigoat-dev --network=host --ipc=host --runtime nvidia --gpus all --privileged -v /dev:/dev \
  -v /run/dbus:/run/dbus --security-opt apparmor=unconfined -e DISPLAY -v "$PWD:/workspace" -w /workspace \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro navigoat:dev bash
source install/setup.bash
ros2 launch bringup jetson1_navigation.launch.py
```
More terminals: `docker exec -it navigoat-dev bash`, then `source install/setup.bash`. Stop: one Ctrl+C, wait 10–15 s
while the map saves.

## RViz on the laptop

From the repository folder on the laptop. Pick one way per laptop: both build into `build/` and `install/`.

First, the cable: the Jetson's navigation must start while the laptop's cable is plugged in, or RViz stays empty. After
a reboot without the laptop plugged in, run `sudo systemctl restart navigoat-jetson1` on the Jetson once the cable is
in (see "RViz stays empty" below). RViz itself can be started at any time.

**Without Docker** (ROS Jazzy installed):
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to p2os_urdf     # once, for the robot's 3D model
source install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/ros/src/autonomy/navigation/config/fastdds_usb.xml   # ROS over the cable
rviz2 -d ros/src/autonomy/navigation/config/robot.rviz
```

**With Docker**:
```bash
xhost +si:localuser:root
docker run --rm -it --name navigoat-rviz --network=host -e DISPLAY -v "$PWD:/workspace" -w /workspace \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro navigoat:dev bash
colcon build --symlink-install --packages-up-to p2os_urdf     # once, for the robot's 3D model
source install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/ros/src/autonomy/navigation/config/fastdds_usb.xml   # ROS over the cable
rviz2 -d ros/src/autonomy/navigation/config/robot.rviz
```

- **RViz stays empty**: plug the cable in before the robot's launch starts. The Jetson only uses the network
  connections that exist when the launch starts, so if the cable came later it hears RViz but never answers. Restart
  the launch with the cable in (`sudo systemctl restart navigoat-jetson1` on the Jetson; not a reboot, ~30 s).
  Check from the laptop, with the export above: `ros2 topic list --no-daemon --spin-time 5` lists ~60 topics, not 2.
- **Wi-Fi instead of the cable**: `ssh navigoat@<address>` (`hostname -I` on the Jetson), and for RViz
  `unset FASTRTPS_DEFAULT_PROFILES_FILE; export ROS_STATIC_PEERS=<address>`. Use a phone hotspot on 5 GHz (campus
  Wi-Fi blocks devices from reaching each other) and untick the lidar cloud and `/cloud_map`.
- **Firewall**, once per network: `sudo ufw allow from 192.168.55.0/24` (cable) or `sudo ufw allow from <address>`.
- **2D Pose Estimate**: where the robot is. **2D Goal Pose**: a goal (only the position counts). **Publish Point**: a test person.

## Run parts on their own

Instead of `jetson1_navigation.launch.py` (no handle, wristband or managers). One launch at a time.
```bash
NAV=ros/src/autonomy/navigation/navigation_nodes/launch/navigation_robot.launch.py
ros2 launch $NAV database_path:=/workspace/map/lab.db                      # map, drive with Nav2 goals
ros2 launch $NAV database_path:=/workspace/map/lab.db teleop:=true         # map, drive with the keyboard
ros2 launch $NAV database_path:=/workspace/map/lab.db mode:=localisation   # navigate on a finished map
ros2 launch $NAV --show-args                                                # every flag and its default
ros2 launch bringup base.launch.py                                          # only the base
ros2 run teleop_twist_keyboard teleop_twist_keyboard                        # the keyboard, with teleop:=true or the base
```
Camera only: `use_depth_camera:=true use_lidar:=false`. In localisation, start where the map was started or use 2D Pose
Estimate. Maps used to be in `ros/src/bringup/maps`: move them to `/workspace/map`.

## Commands

Going somewhere, places, maps and drive modes: [root README](../../../../README.md#commands). The rest:
```bash
# an object, faking the middleman and perception: object mode, then where it is (stops 0.8 m before it)
ros2 topic pub --once /middleman/mode std_msgs/msg/String "{data: '{\"mode\": \"object\", \"target\": \"chair\", \"stop\": false}'}"
ros2 topic pub --once /object_mapping geometry_msgs/msg/PointStamped "{header: {frame_id: camera_link}, point: {x: 2.0, y: 0.0}}"
# controller and planner, from the next goal (back: FollowPath, GridBased)
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable /controller_selector std_msgs/msg/String "{data: FollowPathRPP}"
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable /planner_selector std_msgs/msg/String "{data: GridBased2D}"
# a social rule, live, in both costmaps (group_cost 0 = groups off)
ros2 param set /global_costmap/global_costmap social_layer.group_cost 0
ros2 param set /local_costmap/local_costmap social_layer.group_cost 0
# is it working
ros2 topic hz /unilidar/cloud                                                  # lidar, ~10 Hz
ros2 topic echo /people navigoat_msgs/msg/People --no-daemon
ros2 topic echo /wristband/vibration std_msgs/msg/UInt8MultiArray --no-daemon --field data
```
Always give `echo` the type: on a busy Jetson looking it up fails with `Could not determine the type`.

## Topics

| Topic | | What |
| --- | --- | --- |
| `/middleman/mode` | in | JSON: `location` drives to a place, `object` waits for `/object_mapping`, `manual` and `follow` switch the drive mode, anything else stops |
| `/object_mapping` | in | where the object is: drive to 0.8 m before it |
| `/social_perception/tracks` | in | JSON: the people the camera sees (for the costmaps, and the person to follow) |
| `/navigation/goto`, `/goto_point`, `/save_place`, `/forget_place`, `/cancel` | in | places and points |
| `/navigation/use_map`, `/map_mode`, `/drive_mode_command`, `/cmd_vel_teleop` | in | maps, manual and follow mode |
| `/navigation/status` | out | `saved:`, `going:`, `arrived:`, `failed:`, `waiting:`, `error:` |
| `/middleman/done`, `/pete/response` | out | arrived, and what Pete says |
| `/people` | out | everyone on the map, with their velocity |
| `/people_seen` | out | the same, only those seen in the last second (what the wristband feels) |
| `/handle/vibration`, `/wristband/vibration` | out | `[side, strength]` |

## When something's wrong

| Symptom | Likely cause |
| --- | --- |
| Base never connects (`SYNC failed`) | base off, battery low (red light) or stuck: switch it off and on |
| RViz empty | base not connected yet, laptop not sourced, wrong network settings, or the cable was plugged in after the launch started: restart the launch ([RViz on the laptop](#rviz-on-the-laptop)) |
| "Action server is inactive" | Nav2 switched itself off: restart the launch |
| No path | wrong pose (2D Pose Estimate) or a noisy map (re-map with `filter:=object`) |
| Base and lidar both fail | a second launch is running: `pgrep -af "ros2 launch"`, stop the extra one |

Known limits: the lidar only sees from about 0.5 m up (low obstacles need the camera); localisation can't find the
robot from scratch; the collision monitor is off (no `/scan`); the camera's forward offset in the URDF is a guess.
