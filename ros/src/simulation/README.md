# Simulation

*Navigation and social navigation in simulation (Results, Navigate, Scenarios, Real people): Benoit Ben Moubamba (02225687)*\
*Gazebo and SLAM in simulation: Max Ryan*

The robot's navigation in Gazebo. Nav2 runs with the robot's own settings, behaviour trees and nodes; only the frames,
topics and sensors are changed for Gazebo ([config/nav2_sim_overrides.yaml](config/nav2_sim_overrides.yaml)). So what
works here should work on the robot.

| Launch | Starts |
| --- | --- |
| [sim_world.launch.py](launch/sim_world.launch.py) | Gazebo and the robot |
| [sim_slam.launch.py](launch/sim_slam.launch.py) | the same, plus RTAB-Map and RViz: map a world or localise on it |
| [sim_navigation.launch.py](launch/sim_navigation.launch.py) | the same, plus Nav2 and our navigation nodes, with made-up people |

## Results

Headless runs on the laptop, 2026-12-06, the robot driven across the indoor room with `/navigation/goto_point`:

| Run | Goals reached | Time |
| --- | --- | --- |
| Mapping, no one | 5/5 | 80 s |
| People standing | 5/5 | 116 s |
| People walking | 5/5 | 134 s |
| Group of two | 3/3, around them both ways | 57 s |

No path looped near the goal.

## Start

On the laptop (Gazebo needs a screen), from the repository folder. Stop any launch on the Jetson first, or the laptop
sees both robots at once.
```bash
xhost +si:localuser:root
docker run --rm -it --name navigoat-sim --network=host -e DISPLAY -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v "$PWD:/workspace" -w /workspace -v /tmp/.X11-unix:/tmp/.X11-unix:ro navigoat:dev bash
colcon build --symlink-install --packages-up-to p2os_urdf navigation_nodes social_layer middleman   # once
source install/setup.bash
ros2 launch ros/src/simulation/launch/sim_navigation.launch.py scenario:=static     # Gazebo, Nav2, RViz, people
```
More terminals: `docker exec -it navigoat-sim bash`, then `source install/setup.bash`.

Without Docker (ROS Jazzy installed), the same last three lines from the repository folder, after:
```bash
source /opt/ros/jazzy/setup.bash
unset FASTRTPS_DEFAULT_PROFILES_FILE ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST     # ROS stays on the laptop, even with the Jetson plugged in
```
Pick one per laptop: both build into `build/` and `install/`. The first time, make the map (below).

Just Gazebo and the keyboard: `ros2 launch ros/src/simulation/launch/sim_world.launch.py`, then
`ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/model/pioneer3at/cmd_vel`
(`i` forward, `,` back, `j` / `l` turn, `k` stop).

## Make the map (once)

```bash
ros2 launch ros/src/simulation/launch/sim_slam.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/model/pioneer3at/cmd_vel -p speed:=0.3 -p turn:=0.5
```
Drive around the whole room, come back near the start, then Ctrl+C both and wait for RTAB-Map to save
`maps/indoor.db`. The maps aren't in git, so everyone makes their own. If you re-map, delete `maps/indoor_places.yaml`:
the old places don't fit the new map. `mode:=localisation` drives on the saved map without changing it.

<p align="center">
  <img src="../../../assets/sim_mapping.gif" alt="Mapping the indoor world in RViz: the map grows as the robot drives around the room" width="600">
</p>

## Navigate

```bash
ros2 launch ros/src/simulation/launch/sim_navigation.launch.py scenario:=static
```
- Wait for `Managed nodes are active`, and `People ready: N standing and M walking`.
- RViz opens with the robot's config. If the robot isn't on the map, **2D Pose Estimate** at (0, 0) facing +x.
- Send goals with the same commands as on the robot ([root README](../../../README.md#commands)), or 2D Goal Pose.
- `scenario:=` `none` (default), `static`, `moving`, `group`, or `fake_people:=<your file>`. Also `world:=`,
  `mode:=mapping`, `headless:=true rviz:=false`.
- Between runs: one Ctrl+C, wait 10–15 s, launch again. The robot restarts at (0, 0); the places stay.

## Scenarios

The room is 10 × 10 m with a 1 × 1 m box at (2, 1). The robot starts at (0, 0) facing +x, so map coordinates are
world coordinates. The people are only in RViz (purple cylinders) and Nav2's costmaps: Gazebo and the lidar don't
see them, so record RViz.

<p align="center">
  <img src="../../../assets/sim_world.png" alt="The indoor world in Gazebo: the room, the box and the robot" width="450">
</p>

| Scenario | People | The robot should |
| --- | --- | --- |
| [none](scenarios/none.yaml) | nobody | drive straight lines |
| [static](scenarios/static.yaml) | 4 standing, two of them together | go around them, and around the pair rather than through it |
| [moving](scenarios/moving.yaml) | 3 walking back and forth | pass behind walkers, not cut in front |
| [group](scenarios/group.yaml) | two talking 2 m apart across y = -2.5 | go around them, not through the gap |

<p align="center">
  <img src="../../../assets/sim_static.gif" alt="Scenario static in RViz: the robot goes around the people standing, and around the pair (red) rather than through it" width="600">
</p>

**Static.** People within 2.2 m of each other count as a group: the space between them gets a higher cost
(the red circle), so the robot goes around the pair instead of cutting between them, and still keeps clear of each
person's personal space.

<p align="center">
  <img src="../../../assets/sim_moving.gif" alt="Scenario moving in RViz: the robot replans around the walkers and gets through once they've moved on" width="600">
</p>

**Moving.** The robot replans as the walkers move. Each walker's velocity is used to predict where they'll be over
the next 4 s, and that strip in front of them is costed just under lethal (cyan), with a thin lethal line down its
middle in the planner's costmap. Nav2 only replans when something lethal lands on the path, so the line is what makes
the robot react to where a walker is going and not only to where they are. At the start of the clip a walker blocks
the robot: it gets stuck, backs up slowly, and looks for a way again a bit later. By then the walkers have moved on,
and it gets through.

### Useful publish commands (mimics what the other jetson and voice commands and middle man do)

```bash
# places and points
ros2 topic pub --once /navigation/save_place   std_msgs/msg/String "{data: placename}"
ros2 topic pub --once /navigation/goto         std_msgs/msg/String "{data: placename}"
ros2 topic pub --once /navigation/forget_place std_msgs/msg/String "{data: placename}"
ros2 topic pub --once /navigation/goto_point   geometry_msgs/msg/PointStamped "{header: {frame_id: map}, point: {x: 1.0, y: 2.0}}"
ros2 topic pub --once /navigation/cancel       std_msgs/msg/String "{data: stop}"

# the middleman: "take me to the placename"
ros2 topic pub --once /middleman/mode std_msgs/msg/String "{data: '{\"mode\": \"location\", \"target\": \"placename\", \"stop\": false}'}"
# the middleman and perception: an object. Object mode first, then where it is (the robot stops 0.8 m before it)
ros2 topic pub --once /middleman/mode std_msgs/msg/String "{data: '{\"mode\": \"object\", \"target\": \"objectname\", \"stop\": false}'}"
ros2 topic pub --once /object_mapping geometry_msgs/msg/PointStamped "{header: {frame_id: map}, point: {x: 1.0, y: 2.0}}"

# the people tracker: a person 2 m in front of the camera, 0.5 m to its left, for as long as it runs
ros2 topic pub -r 5 /social_perception/tracks std_msgs/msg/String "{data: '{\"tracks\": [{\"id\": 1, \"x\": 2.0, \"y\": 0.5}]}'}"

# what navigation does
ros2 topic echo /navigation/status std_msgs/msg/String --field data
```

`/object_mapping` also takes `frame_id: camera_link` (x metres in front of the camera, y to the left), like the real
perception sends. Group rule off: `group_cost` 0 in both costmaps ([navigation README](../autonomy/navigation/README.md#commands)).

## Real people on the simulated map

With the people tracker running on the real camera, whoever stands in front of the camera shows up in front of the
simulated robot:
```bash
ros2 launch ros/src/simulation/launch/sim_navigation.launch.py real_people:=true
export ROS_DOMAIN_ID=42     # in every other terminal used with this simulation
```
The simulation goes on its own ROS domain (`sim_domain`, 42) so the two cameras' topics don't mix, and people_node
listens to the tracker on `tracker_domain` (0).