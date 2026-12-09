# Person following: two independent backends

Use one launch file and select `follow_backend:=nav2` (default) or
`follow_backend:=velocity`. Exactly one following runner starts. Both reuse the
shared camera, YOLO server and person tracks, plus the middleman's command/status
protocol. Neither backend loads another detection model.

Both select the nearest confirmed, observed person once and retain the track ID.
Both target a 0.4 m camera-relative separation with 0.05 m holding tolerance.
That is distance from the camera origin in this shared launch, not clearance from
the front of the robot. Actual physical distance still depends on the camera
mount, tracking quality and motion-control behaviour.

## Choose the backend

Inside the existing ROS container, from `/workspace`, keep your usual camera,
YOLO URL, voice and other launch arguments and select one backend:

```bash
ros2 launch /workspace/ros/src/core/launch/jetson2_perception.launch.py \
  follow:=true follow_drive:=true follow_backend:=nav2
```

Or:

```bash
ros2 launch /workspace/ros/src/core/launch/jetson2_perception.launch.py \
  follow:=true follow_drive:=true follow_backend:=velocity
```

Stop the old launch before selecting the other backend. The flags also work
through `start_pete.sh`, `start_pete.launch.py` and `everything.launch.py`.
`follow_drive:=false` is preview only for either backend. The node starts idle;
"Hey Pete, start following" enables it. Use `follow_distance:=0.4` to override
the common launch distance. The input timeout is 1.0 s in the shared launch.

If the camera is on Jetson 1, retain your normal `camera:=false` and
`yolo_url:=http://<Jetson-1>:8767` arguments. Following then consumes the existing
tracker rather than starting another one. `follow` automatically enables the
local tracker when it is needed; local missed tracks are retained for two seconds.
A tracker supplied by another machine must be configured with the same retention
window. All nodes need the same ROS domain and synchronised camera/following
clocks; both backends reject stale or future capture timestamps.

## Robot-side integration

Update the checkout on both Jetsons and restart their normal launches. If using
installed launch files, rebuild `bringup` and `navigation_nodes` with
`colcon build --packages-select bringup navigation_nodes --symlink-install` and
source `install/setup.bash` first. The updated `jetson1_navigation.launch.py` or
`everything.launch.py` automatically configures the managed command path:

```text
Nav2 (including smoother/monitor) → /cmd_vel ──────────────┐
Manual input → /cmd_vel_teleop ──────────────────────────┤
Velocity following → /person_following/velocity_command ─┤
                                                        ▼
                                               mode_manager.py
                                                        ▼
                                               /cmd_vel_selected
                                                        ▼
                                                  Base driver
```

Only the selected source reaches the managed base. The default source is Nav2.
The selected following runner announces its backend on the latched
`/person_following/backend` topic. In a middleman follow session, the velocity
backend selects its own source and blocks both Nav2 and joystick commands.
Manual mode selects joystick input; location/object/GPS modes return to Nav2.
Stop/help and `/navigation/cancel` block movement until another mode command.

Velocity candidates contain `{request_id, linear_mps, angular_rps}` in a
`std_msgs/String`; the ID must match the current middleman follow request.
The robot-side selector converts the selected values to `geometry_msgs/Twist`.
Late commands from old sessions are ignored. The following-command watchdog
stops and invalidates a moving session after 0.25 s without a new candidate,
checked every 0.05 s, and reports the failure to the middleman.

The velocity runner checks `/person_following/velocity_gate_ready` before
publishing nonzero drive candidates. This requires the updated mode manager and
a subscriber on `/cmd_vel_selected`; an old/unmanaged robot launch cannot pass
the check. Start the robot-side stack before enabling following. This handshake
checks ROS wiring, not motor health or physical stopping.

Standalone `base.launch.py` and `navigation_robot.launch.py` retain `/cmd_vel` as
their default base input. They do not provide the managed velocity backend by
themselves. The robot's normal Jetson-1 and combined launches supply the selector
and set `base_cmd_vel_topic:=/cmd_vel_selected` automatically.

## Separate movement implementations

| File | Responsibility |
| --- | --- |
| `ros_nav2_follow.py` | Nav2 runner: tracks, modes, transforms, goal previews and optional direct Nav2 actions |
| `goal_generator.py` | Nav2 standoff geometry and goal-update filtering |
| `nav2_goal_client.py` | Direct-action acceptance, replacement, cancellation and timeouts |
| `../../core/follow_to_navigation.py` | Existing shared-launch Nav2 bridge: camera-frame previews to `/navigation/goto_point` |
| `ros_velocity_follow.py` | Independent velocity runner: no Nav2 client, goal publisher or global-map transform dependency |
| `velocity_controller.py` | Independent proportional range/bearing controller with speed and acceleration limits |
| `perception_adapter.py` | Shared tracking JSON validation and capture-time freshness |
| `state_machine.py` | Shared nearest-person selection, target lock and lifecycle; separate instance in each selected runner |
| `mode_bridge.py` | Shared middleman protocol and request-ID correlation |
| `../navigation/navigation_nodes/drive_selector.py` | Select one drive source; reject old sessions and enforce command watchdogs |
| `../navigation/navigation_nodes/mode_manager.py` | ROS wrapper for the drive selector, cancellation and managed-base handshake |

The Nav2 launch path remains camera-frame preview → navigation bridge →
`places_node` → Nav2. Nav2 owns route planning and velocities. Its existing
bridge limitations around hold/loss forwarding and moving-frame goal filtering
remain; adding the velocity backend does not repair that baseline.

The velocity backend uses radial range and bearing directly. It publishes at
20 Hz, caps forward speed at 0.2 m/s and turning at 0.5 rad/s, accelerates forward
at up to 0.4 m/s², does not reverse, and turns in place for bearings of 30 degrees
or more. Hold, target loss, invalid input and stop immediately request zero
forward and angular velocity. These are software commands, not measured stop
latencies. Camera forward/left must align with robot forward/left; the controller
does not perform full 3D mounting compensation.

## Middleman and status

| Interface | Type / data |
| --- | --- |
| `/social_perception/tracks` | `String` JSON: capture time and observed/confirmed tracks |
| `/middleman/mode` | `String` JSON: `{mode, target, intent, stop, request_id}` |
| `/person_following/status` | `String` JSON: state, event, selected ID, request ID and backend information |
| `/person_following/goal_preview` | `PoseStamped`, Nav2 backend only, up to 2 Hz |
| `/person_following/velocity_preview` | `Twist`, velocity backend only, 20 Hz |
| `/person_following/velocity_command` | Session-correlated velocity candidate JSON, execution only |
| `/person_following/set_enabled` | `SetBool`; velocity execution requires a middleman follow request |

Commands always select the nearest person rather than a named contact. Another
person cannot steal the lock. Predicted tracks do not count as sightings.
Temporary loss stops the velocity output while retaining the selected ID for
reacquisition. Two seconds since the last actual sighting ends that session and
reports `target_lost` to the middleman. A new follow command is required after
exit. Freshness faults can exit sooner. The velocity backend does not use the
Nav2 bridge's automatic-restart loop.

Typed commands in a sourced ROS terminal:

```bash
ros2 topic pub --once /speech/text std_msgs/msg/String "{data: 'pete start following'}"
ros2 topic pub --once /speech/text std_msgs/msg/String "{data: 'pete stop following'}"
ros2 topic echo /person_following/status std_msgs/msg/String
ros2 topic echo /person_following/velocity_preview geometry_msgs/msg/Twist
```

## Validation and comparison

Offline tests cover both controllers, target selection, middleman feedback,
exclusive launch selection, actual node callbacks with fake transports, source
arbitration, old-session rejection and watchdog stopping:

```bash
cd ros/src/autonomy/person_following
python3 -B -m unittest discover -s tests
python3 -B goal_demo.py
python3 -B ros_velocity_follow.py --help
```

These checks do not validate DDS discovery, the installed driver's topic remap,
real hardware stopping, obstacle avoidance or performance on a Jetson. Check the
base's actual subscription before velocity execution: the managed base must
consume `/cmd_vel_selected`, and the mode manager must be its only command source.

For a fair comparison, use the same tracking source, distance definition, route
and speed cap. The velocity controller starts with a 0.2 m/s limit; Nav2's existing
limit is larger. Compare moving time/stops, separation error, tracking loss,
command/stop latency and CPU/GPU load. Publishing velocities at 20 Hz does not
increase the camera's detection rate.

The direct velocity path has no path planner or obstacle avoidance. Its commands
are acceleration-limited by its own controller and selected by the mode manager;
they do not pass through Nav2's smoother/costmap controller. The current Nav2
collision-monitor approach zone and scan source are disabled. Physical velocity
tests need a working obstacle-stop layer; do not count that monitor as active.
Both backends still rely on a tracker with a stationary/level-camera association
assumption. Reliable moving-robot tracking and physical following remain unverified.
