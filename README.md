# naviGoat: P3te, a socially aware guide robot

<p align="center"><img src="assets/pete_walk_3.gif" alt="Pete driving towards the camera" width="100%"></p>

P3te is a socially aware navigatuon platform with multimodal layers of feedback, built to guide blind and visually impaired people in dynamic environments. Build on a Pioneer 3-AT it includes a dog like animated external design along with a movable stick and a handle for feedback. It is controlled via an audio interface and can take orders such as. 

- "Remember this place as -the kitchen-": P3te can remeber places on the map it continuously updates.
- "bring me to -the kitchen-": It can then bring the user back to previously map places; or use its GPS to guide the user to google maps available locations. 
- "go to manual mode": A manual mode is available using the joystick placed on the handle. It is most useful for development and manual mapping of locations.
- "describe the scene in front of me": P3te can describe the scene the user is in, either quickly or in detail if the user specifies it. 
- "follow the person in front of me": Person following is also implemented. Although it assumes the person followed clears a safe path for the robot (no obstacles between them)

<p align="center">
  <img src="assets/pete_walk_1.gif" alt="Pete driving past, its legs moving with the wheels" width="48%">
  <img src="assets/pete_walk_2.gif" alt="Pete from above, driving across the room" width="48%">
</p>
<p align="center"><em>The legs are driven by the wheels, so Pete walks as it drives.</em></p>

<p align="center">
  <img src="assets/pete_photo.jpg" alt="Pete guiding someone down a corridor" width="32%">
  <img src="assets/system_overview.png" alt="System overview: handle, LiDAR, camera, the two Jetsons, the wristband and the earbud on the Pioneer 3-AT" width="64%">
</p>

The three layers of feedback are: 

- A haptick stick giving user directional cues in the direction the robot is steering towards
- A handle with vibration motors and a touch sensor to give the user cues in where the robot is about to turn and how sharply. Touch sensor is used to stop the robot if the user lets go of the handle
- A vibrating wristbands that lets the user know if people are around them, and in which direction these people are.

THe audio interface is also considered as an extra layer of feedback as it lets the user know what the robot is doing and if it succeeds to achieve its given goal. 

## The team

Each part, and who did it:

- [Navigation and social navigation](ros/src/autonomy/navigation/README.md): Benoit Ben Moubamba (02225687)
- [Social perception](ros/src/autonomy/perception/): Enid
- [Person following](ros/src/autonomy/person_following/README.md): Tara Venkatesam
- [Simulation](ros/src/simulation/README.md): navigation and social navigation Benoit Ben Moubamba (02225687), SLAM
  and Gazebo Max Ryan
- [Mechanical design](mechanical_design/README.md)
  - [External design](mechanical_design/external_design/): Benoit Ben Moubamba (02225687)
  - [Handle](mechanical_design/handle/): Nabiha
  - [Guide pole](mechanical_design/haptic_stick/): Misha
  - [Wristband](mechanical_design/Wristband%20CAD/): Maciej
- [Handle firmware](firmware/handle/): Nabiha
- [Manual mode](ros/src/interaction/handle_nodes/handle_nodes/joystick_manualmode.py): Nabiha
- [Wristband firmware](firmware/wristband/): Maciej
- [Jetson 2: voice, perception, middleman](ros/src/core/README.md): Lia and Flavio
- [Bringup](ros/src/bringup/README.md): Max, Flavio, Benoit
- [SLAM](ros/src/autonomy/slam/README.md): Max Ryan
- [Handle and wristband nodes](ros/src/interaction/README.md): Max Ryan
- [GPS navigation](ros/src/autonomy/gps/README.md): Antek. Long walks outdoors. "GPS take me to ..." plans a route on
  OpenStreetMap and stops at every road crossing until the user says go

## What runs where

| Machine | Runs | Started with |
| --- | --- | --- |
| Jetson 1 (navigation) | base, lidar, RTAB-Map, Nav2, navigation nodes, handle, wristband | `ros2 launch bringup jetson1_navigation.launch.py` |
| Jetson 2 (perception) | camera, voice, middleman, YOLO, people tracker, LLM | `ros/src/core/start_pete.sh voice:=true people:=true` |
| Laptop | RViz | `rviz2 -d ros/src/autonomy/navigation/config/robot.rviz` |

The Jetsons are joined by an Ethernet cable. The laptop plugs into Jetson 1 by USB, or joins it over Wi-Fi
([connecting and RViz](ros/src/autonomy/navigation/README.md#rviz-on-the-laptop)).

## Setup

```bash
git submodule update --init --recursive
docker build -f docker/Dockerfile.dev -t navigoat:dev .
```
Add `--build-arg PETE=true` for perception ([perception README](ros/src/autonomy/perception/README.md)) and
`--build-arg GPS=true` for GPS.

Start the container from the repository folder (it gets mounted as `/workspace`):
```bash
docker run --rm -it --name navigoat-dev --network=host --ipc=host \
  --runtime nvidia --gpus all --privileged -v /dev:/dev \
  -v /run/dbus:/run/dbus --security-opt apparmor=unconfined \
  -e DISPLAY -v "$PWD:/workspace" -w /workspace -v /tmp/.X11-unix:/tmp/.X11-unix:ro navigoat:dev bash
```
- More terminals: `docker exec -it navigoat-dev bash`
- No NVIDIA GPU (a laptop): leave out `--runtime nvidia --gpus all`
- VS Code: **Dev Containers: Reopen in Container** builds and opens it for you

Build once, inside the container:
```bash
colcon build --packages-ignore unitree_lidar_ros unitree_lidar_sdk --symlink-install
source install/setup.bash
```

## Run Jetson 1

```bash
ros2 launch bringup jetson1_navigation.launch.py
```

Headless, everything on. The motors switch on once the base connects (`Connected to Imperial_3097` in the output).

- **Maps** are in `/workspace/map`: `<name>.db`, with its places in `<name>_places.yaml`. It opens the last map used
  (`lab` the first time), and `map:=corridor` opens another. An existing map opens for localisation, a new name starts
  mapping, `map_mode:=mapping` extends an existing one.
- **Manual mode**: "Pete, manual mode" stops Nav2 and gives the wheels to a teleop on `/cmd_vel_teleop`. "Pete, exit
  manual mode" (or any other request) hands back to Nav2.
- **Follow mode**: "Pete, follow the person in front of me" stops Nav2 and drives after the closest person within
  2.5 m, 40 cm behind them, like a joystick (no path, no obstacle avoidance, never reverses). If it loses them it
  waits. "Pete, stop" (or any other request) ends it.
- **Turning parts off**: `use_lidar:=false`, `camera_obstacles:=false`, `local_obstacles:=false`, `handle:=false`,
  `wristband:=false`.
- **Stopping**: one Ctrl+C, then wait 10–15 s while RTAB-Map saves the map.

One launch at a time: two base drivers on the same serial port both fail.

## Commands

```bash
# go somewhere
ros2 topic pub --once /navigation/goto_point   geometry_msgs/msg/PointStamped "{header: {frame_id: map}, point: {x: 1.0, y: 2.0}}"
ros2 topic pub --once /navigation/goto         std_msgs/msg/String "{data: kitchen}"
ros2 topic pub --once /navigation/cancel       std_msgs/msg/String "{data: stop}"
# places, saved where the robot is now
ros2 topic pub --once /navigation/save_place   std_msgs/msg/String "{data: kitchen}"
ros2 topic pub --once /navigation/forget_place std_msgs/msg/String "{data: kitchen}"
# maps and drive modes
ros2 topic pub --once /navigation/use_map            std_msgs/msg/String "{data: corridor}"
ros2 topic pub --once /navigation/drive_mode_command std_msgs/msg/String "{data: manual}"    # or follow, auto
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop  # drive in manual mode
# what it's doing
ros2 topic echo /navigation/status std_msgs/msg/String --field data
```

By voice: "Pete, remember this place as the kitchen", "Pete, take me to the kitchen", "Pete, manual mode", "Pete,
follow the person in front of me".

## Auto startup

Jetson 1 starts `jetson1_navigation.launch.py` at boot once its service is installed: [bringup README](ros/src/bringup/README.md#at-boot). Not tried on the Jetson yet.

Install it once, from the laptop plugged into Jetson 1 (it asks for the Jetson's password):
```bash
ssh -t navigoat@192.168.55.1 'sudo ~/naviGoat/ros/src/bringup/autostart/install.sh'
```

To run things by hand (your own `docker run` and launches), stop it first. From the laptop:
```bash
ssh -t navigoat@192.168.55.1 'sudo systemctl stop navigoat-jetson1'            # like Ctrl+C: the map is saved, ~15 s
ssh -t navigoat@192.168.55.1 'sudo systemctl start navigoat-jetson1'           # back on (or reboot)
ssh -t navigoat@192.168.55.1 'sudo systemctl restart navigoat-jetson1'         # e.g. the base was off at boot
ssh -t navigoat@192.168.55.1 'sudo systemctl disable --now navigoat-jetson1'   # off, even after a reboot
ssh navigoat@192.168.55.1 'journalctl -u navigoat-jetson1 -f'                  # its output
```
Already on the Jetson: the same without `ssh -t navigoat@192.168.55.1` and the quotes. Over Wi-Fi, the Jetson's address
instead of `192.168.55.1`. `enable --now` turns the autostart back on.

Stop it with `systemctl`, not `docker stop`, or systemd may restart it. While it runs, `docker exec -it navigoat-dev bash`
is fine for looking at topics, just don't start a second launch. "Name already in use" on your `docker run` means it's
still running.
