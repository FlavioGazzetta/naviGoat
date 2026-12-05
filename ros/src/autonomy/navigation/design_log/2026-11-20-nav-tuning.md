# Navigation tuning log: 2026-11-20

A record of what we looked at and tried for navigation, and why, so the report can go through the different attempts.

Status tags: **changed, not tested yet** / **tested offline only** / **idea, not tried** / **tried, rejected**

## Setup at this point

- **Real robot** (`config/nav2_params.yaml`): Smac 2D planner, and the Rotation Shim with Regulated Pure Pursuit (RPP)
  as the controller. The MPPI settings are still in the file as `FollowPathMPPI`, but they aren't loaded.
- **Sim** (`config/nav2_sim_params.yaml`): Smac Hybrid-A* planner (Dubins, 0.4 m turning radius) with MPPI (DiffDrive).
- **Footprint** is a polygon, not a circle: 0.52 x 0.52 m on the real robot, 0.60 x 0.52 m in sim. `robot_radius` is
  ignored when a footprint is set. Since 2026-12-05 (J) the real robot's footprint is 0.57 x 0.61 m, for the enclosure
  and the camera.
- **MPPI** uses `CostCritic`, not `ObstaclesCritic`, so there is no `collision_margin_distance`. The clearance comes
  from the inflation layer.
- **Collision monitor**: its polygon is `FootprintApproach`, the robot's footprint projected 1.2 s ahead along the
  current velocity. It's on in sim and off on the real robot.
- **Real global costmap**: it has no live obstacle layer (see the earlier attempts at the bottom). With RPP, that means
  an obstacle that isn't on the map makes the robot stop. It doesn't drive around it.

## Problems seen

1. When Nav2 can't plan or follow the path, the robot spins on the spot (and backs up).
2. The robot moves more than it needs to, keeps far from walls and furniture, and gets stuck.
3. On the depth-camera map, a table is seen from far away but forgotten up close, once the camera sees under the
   top. Some simple obstacles are never picked up at all, while walls come out clean.
4. People in the costmap lag behind the real person, the walking-direction (prediction) cost is rarely visible, and
   no group cost showed up in real tests.
5. At the end of a route the robot works hard to face one particular direction. For a saved place that's the way it
   faced when the place was saved, which a voice command can't even ask for.
6. Camera-only test: the robot sits still on a short, clear path. The planner found the path, so the controller is
   refusing to drive. The map is full of speckle obstacles (camera noise). Suspects, to confirm from the
   `controller_server` log:
   - the local costmap goes stale (`Costmap timed out waiting for update`). The depth source has
     `expected_update_rate` 0.5 s, the controller waits only `costmap_update_timeout` 0.3 s, and the full-resolution
     cloud is ~6 MB per frame;
   - RPP stops for noise in the local costmap (`detected collision ahead`), e.g. floor points above
     `min_obstacle_height` 0.05 m because the camera pose is a guess.

   Confirmed from the logs on 2026-11-19 (camera only, localisation on `irl_indoorsdf.db`): two goals failed, for
   two different reasons.
   - Goal 1: `controller_server`: `Costmap timed out waiting for update`, 0.3 s after receiving the path. The
     `/camera/depth/points` cloud averaged 2.2 Hz but with gaps of up to 1.57 s, so the 0.5 s `expected_update_rate`
     kept the local costmap "not current". `expected_update_rate` was set to 2.0 s that day; the change was later lost
     and is back in J.
   - Goal 2: `planner_server`: `"Start occupied"`. The saved map had 7 occupied cells within 0.3 m of the robot's start
     (0, 0), so after inflation the robot's own cell was 99 (inscribed). Driving the robot off that spot, or mapping
     again with nothing near the robot at the start, is the way round it.
7. The local costmap keeps marking obstacles that aren't there and blocks the robot (2026-12-05). Measured causes and
   the fix are in J.

## Attempts

### A. Stop instead of spinning when stuck: changed, not tested yet

- **Cause**: Nav2's default behaviour tree cycles through its recoveries (clear the costmaps, Spin 90°, Wait 5 s,
  BackUp 0.3 m), up to 6 times.
- **Change**: two trees of our own, `behavior_trees/navigate_to_pose_no_spin.xml` and
  `behavior_trees/navigate_through_poses_no_spin.xml`. They're the default trees with Spin and BackUp taken out.
  - When stuck, the robot clears the costmaps, waits 3 s and tries again.
  - After 3 tries the goal fails and the robot stays stopped.
  - `navigation_robot.launch.py` and `simulation.launch.py` load them, writing the absolute paths in with
    `RewrittenYaml`.
- **Why**: spinning or backing up while someone holds the handle is unsafe and confusing for them.
- **Side effect**: BackUp was the only way the robot could ever reverse (`vx_min` is 0 in sim). In a dead end it now
  stops and the goal fails, instead of backing out.
- **Not affected**: the Rotation Shim's on-the-spot turns (when the path points more than 45° away) are normal
  driving, not a recovery, so they still happen on the real robot.

### B. Smoother, cheaper inflation so the robot passes closer: changed, not tested yet

The inflation cost is `252 * exp(-factor * (d - 0.26))`, where d is the distance to the obstacle and 0.26 m is the
footprint's inscribed radius.

**Problem with the old values**: the radius cut the cost off while it was still high. The cost jumped from ~90 straight
to 0 at the edge of the inflation, so the path and speed jumped whenever the robot crossed that edge.

| costmap | before (factor / radius) | after | cost at the cutoff, before -> after |
|---|---|---|---|
| local, real | 5.0 / 0.45 m | 5.0 / 0.8 m | ~97 -> ~17 |
| global, real | 3.0 / 0.6 m | 5.0 / 0.9 m | ~91 -> ~10 |
| local, sim | 3.0 / 0.7 m | 5.0 / 0.8 m | ~67 -> ~17 |
| global, sim | 3.0 / 0.7 m | 5.0 / 0.9 m | ~67 -> ~10 |

- **Closer to walls**: with the steeper factor, the global cost 0.4 m from a wall goes from ~165 to ~125. The middle
  of a 1.5 m corridor (~22) is still a little cheaper than its sides.
- **RPP**: `cost_scaling_dist` 0.3 -> 0.2, so it only slows down when it's really close to something, e.g. in
  doorways.

### C. Global costmap updated at 3 Hz instead of 1 Hz (real and sim): changed, not tested yet

People were drawn on the global costmap up to 1 s late, and with RPP the planner is the only thing that steers around
them. This costs more CPU on the Jetson, so watch it.

### D. Less lag on people (`navigation_nodes/people_node.py`): tested offline only

- **Ghost tracks**: the tracker's Kalman filter works in the camera frame and assumes the camera doesn't move. When it
  misses a detection, it outputs a prediction (`observed: false`), and that prediction drifts as soon as the robot
  moves. We used to treat those predictions as measurements; now they're ignored, since `people_node` keeps its own
  memory of people.
- **Latency**: YOLO over HTTP plus the tracker take a few tenths of a second. Walkers are now moved forward by the age
  of the image they were seen in, up to 0.5 s (`max_extrapolation`).
- **Velocity**: it was a line fit over the last 1.0 s, available only after 0.5 s of data. So a person counted as
  standing for the first 0.5-1 s of walking, which is why the prediction cost barely showed. Now `velocity_window` is
  0.8 s and `min_velocity_span` 0.4 s. Shorter gets the speed sooner but makes it noisier.
- **Offline check** with fake tracker messages: a walker at 1 m/s was published 0.3 s ahead of the last image, its speed
  came out at 1.0 m/s, and the ghost track was dropped.
- **RViz**: part of the lag we saw is only on screen. The local costmap is published at 2 Hz and the global at 1 Hz.

### E. Goals are positions only, any heading: tested offline only

- **Problem**: every goal carried a heading the robot had to match on arrival (goal checker: within 0.25 rad).
  - Saved places used the heading the robot had when the place was saved.
  - Real robot: nothing turns it to that heading at the end (the Rotation Shim's `rotate_to_goal_heading` and RPP's
    `use_rotate_to_heading` are both off). So it reached the spot, fiddled there, and the progress checker gave up.
  - Sim: the Hybrid-A* planner plans to the exact heading, so the robot looped round to arrive facing the saved
    direction. MPPI's `GoalAngleCritic` also twisted it toward that heading over the last 0.5 m.
- **Change**:
  - Goal checker, real and sim: `yaw_goal_tolerance` 0.25 -> 3.15. A heading difference is at most pi, so any
    direction counts. "Arrived" now means within `xy_goal_tolerance` (0.25 m) of the goal's position.
  - `navigation_nodes/places_node.py`: a saved place's goal heading is now the direction from the robot to the place
    (the way it naturally arrives), not the saved yaw. Places are still saved with their yaw, but only the RViz arrow
    uses it. Points and objects already used the direction of travel.
  - Sim MPPI: `GoalAngleCritic` off.
  - Docs updated to match: `TOPICS.md`, `README.md`, `navigation_scenarios.md`, `design.md`.
- **Why**: voice commands can't ask for a direction, and a guide robot only needs to get the person to the place.
- **Later changed in H**: RViz goals keep their heading again. Only places_node's goals are position-only now.
- **Limits**:
  - The sim's Hybrid-A* still needs a heading, and the installed Nav2 (1.3.13) has no "any heading" mode (newer Nav2
    has `goal_heading_mode`). It gets the straight-line direction, so if the route arrives from another side the robot
    may still curve at the end. Smac 2D in sim (like the real robot) would remove that, but would lose the start that
    curves from the robot's current heading.
  - The arrival radius is `xy_goal_tolerance`. RPP slows over the last 0.6 m, so 0.3-0.4 m would end routes sooner.
  - The 0.25 m is measured from the end of the planned path (Nav2's controller compares the robot to the path's last
    pose). That's the goal itself unless the goal is blocked, e.g. a person or a chair on the spot. Then the planner
    ends the path at the nearest free spot within its `tolerance` (0.5 m), so the robot can report "arrived" up to
    ~0.75 m from the requested point instead of failing.
- **Offline check**: with the robot at (0, 0) and a place at (0, 2) saved facing 3.14 rad, the goal went out with
  1.571 rad, straight at the place. Without a robot position it falls back to the saved yaw.

### H. RViz goals keep their heading, voice goals stay position-only: changed, tested offline only

- **Problem with E**: E made every goal position-only, including RViz's 2D Goal Pose. Then there was no way left to
  just turn the robot on the spot by giving it a goal where it already stands with a new heading.
- **Change**:
  - Two goal checkers in both param files: `precise_goal_checker` (heading within 0.25 rad) and `general_goal_checker`
    (any heading, as in E). The behaviour tree picks one per goal through FollowPath's `goal_checker_id`.
  - The default trees (`navigate_to_pose_no_spin.xml`, `navigate_through_poses_no_spin.xml`) use
    `precise_goal_checker`. RViz goals use these.
  - New `behavior_trees/navigate_to_pose_position_only.xml`: the same tree with `general_goal_checker`. `places_node`
    asks for it in every goal it sends (the goal's `behavior_tree` field, parameter `goal_behavior_tree`), so voice,
    saved places, objects and points stay position-only.
  - Something has to do the final turn. On the real robot, the Rotation Shim's `rotate_to_goal_heading` is now on
    (before, nothing turned the robot to the heading at the end). In sim, MPPI's `GoalAngleCritic` is back on (E had
    turned it off). Position-only goals finish as soon as the position is reached, before any of this turns them.
  - Docs: `TOPICS.md`, `README.md` and `design.md` say RViz goals keep their heading.
- **Side effect**: other goals that use Nav2's default tree keep their heading too, i.e. the GPS goal sender and person
  following with `follow_drive:=true`. At the end of a GPS trip the robot turns to the route's direction.
- **Offline check**: a `places_node` goal went out with `behavior_tree` set to the position-only tree.

### I. Wristband buzzes for anyone near the robot, driving or not, out to 2 m: changed, not tested yet

- **Before**: `feedback_node` only sent the wristband a value while the robot was driving (faster than ~5 cm/s), and
  only for a person within 1.2 m. A parked robot never buzzed, and the range felt short.
- **Change** (`navigation_nodes/feedback_node.py` defaults): `only_when_moving` True -> False, `warn_distance`
  1.2 -> 2.0 m. `min_distance` stays 0.5 m.
  - Strength, linear: 0 at 2 m, 85 at 1.5 m, 136 at 1.2 m, 170 at 1 m, 255 at 0.5 m or closer, on the person's side.
  - Docs updated: `README.md`, `design.md`, `navigation_scenarios.md`.
- **Watch for**: the wristband doesn't skip people right next to the robot (the social layer skips anyone within
  0.6 m). If the person holding the handle ever shows up in the camera's view, it will buzz all the time.

### F. Floor marked as obstacles in the local costmap (camera only): tested on the robot, works

**Result after the fix** (robot relaunched with the new camera joint, same read-only checks):
- The floor fit now gives the camera at 0.608 m and 4.4° down. The model says 0.610 m and 4.6°, so they agree within
  2 mm and 0.2°.
- The floor now sits around z = 0. Of the points inside the local costmap, 36805 are just below 0 and 12861 are within
  0-5 cm; only ~500 are at 5-10 cm (noise).
- The local costmap's lethal cells are real things now: all 76 held current points, 71 of them above 0.30 m (walls,
  furniture, people), 4 low objects at 0.10-0.30 m, and only 1 floor-only cell.

- **Seen**: in camera-only mode the local costmap filled with lethal cells on plain floor, while RTAB-Map's map showed
  the floor as free.
- **Measured** on the robot, from live data (read-only scripts, nothing changed):
  - Every depth point inside the local costmap was below z = 0 (-0.11 to -0.065 m). None were above
    `min_obstacle_height` (0.05 m), yet 120 cells were lethal, and the 87 the camera could see held only floor points.
    So the marks were left over from moments when the floor looked higher (the robot or camera rocking while
    driving, depth noise), and they never got cleared.
  - In the robot model the floor isn't at z = 0: it sits ~11 cm low at 1 m and rises ~7 cm per metre.
  - A plane fit to the floor (93% inliers, 4 mm rms, same result on two clouds) gives the camera's real pose:
    `camera_link` is 0.61 m above the floor (model: 0.434 m), pitched 4.6° down (model: level), rolled -1.7°.
- **Conclusion**: raising `min_obstacle_height` wouldn't help, because the marked floor is already below it. It would
  also hide real obstacles, which with the wrong pose look ~10 cm shorter than they are near the robot. RTAB-Map's
  map looked fine only because it drops small clusters and needs repeated hits.
- **Change**: `top_plate_camera_joint` in `bringup/description/pioneer3at_lidar.xacro` ->
  xyz `0.20 0 0.336`, rpy `-0.030 0.080 0` (was `0.20 0 0.160`, level). A tape measure gave ~0.59 m to the camera's
  centre, 2 cm under the fit. We kept the fitted value because it's the one that puts the depth points' floor at z = 0.
  - The forward offset (0.20 m) can't be measured from the floor, so it is still a guess.
  - Maps made with the old camera pose should be rebuilt.
  - No rebuild needed (the launch reads the xacro from the source tree), but relaunch.
  - Check after relaunch: the same plane fit should give ~0.61 m and ~0° pitch in the model, and the floor should
    stop showing up in the local costmap.

### G. Option to run with people only in the local costmap: changed, not tested yet

- **Why**: to test navigation and social navigation without the live sensor obstacles (e.g. the depth camera's floor
  marks from F) getting in the way.
- **Change**: new launch argument `local_obstacles` (default `true`) in `navigation_robot.launch.py`. With
  `local_obstacles:=false` the local costmap's voxel layer gets no observation sources at all, so it doesn't subscribe
  to the lidar or camera clouds and spends no CPU on them. The local costmap then only has the social layer (people)
  and inflation. SLAM still uses the sensors, and the global costmap is unchanged (map + people). It passes through
  `ros2 launch bringup launch.py` too. Documented in the navigation `README.md`.
- **Risk**: the robot won't stop for anything that isn't on the map, only for people and the map itself. Tests only.
- **Checked**: the generated params for every combination of `use_lidar` / `use_depth_camera` / `local_obstacles`
  have the right sources, and the social layer, inflation and the no-spin trees stay in.

### J. Enclosure footprint, and false obstacles in the local costmap: changed, not tested yet (2026-12-05)

- **Problem 1, the enclosure**: the robot now has enclosure blocks beside the wheels, 9 cm wide, reaching
  y = +-0.3245 m (Max's `pioneer3at_lidar.xacro`, commit b1e1de2), and the camera now sits further forward, its front
  edge at x ~0.30 m. The footprint was still the bare Pioneer (0.52 x 0.52 m), so Nav2 let the sides and the camera
  hit things.
- **Problem 2, false obstacles**: the local costmap kept marking obstacles that weren't there and blocked the robot
  (worked around with `local_obstacles:=false`). Measured on the robot with the lidar:
  - every scan had 7-37 points within 0.45 m of the centre, almost all behind it, 0.55-0.8 m high: the handle, the
    person holding it, or the enclosure. With `obstacle_min_range` 0 and `mark_threshold` 0, each one was marked.
  - the camera marked a band of returns 5-16 cm high about 1 m ahead: floor or a real low object, not separable from
    the data. `min_obstacle_height` was 0.05 m.
  - the camera's `expected_update_rate` was back at 0.5 s (the earlier 2.0 had been lost), so in camera mode the
    costmap went "not current" and the controller aborted (`Costmap timed out waiting for update`).
- **Change**:
  - `footprint` in both costmaps: `[[0.31, 0.305], [-0.26, 0.305], [-0.26, -0.305], [0.31, -0.305]]`: the enclosure
    blocks (+-0.2945), the camera at the front (~0.30) and the Pioneer's back (-0.25), plus ~1 cm. The blocks were
    first 9 cm wide in the URDF (sides +-0.335); measured again they're 6 cm, and the URDF blocks were narrowed to
    match. The voxel layer
    clears everything inside the footprint (`footprint_clearing_enabled`, on by default), so returns from the robot's
    own body stop being obstacles.
  - Depth camera source: `min_obstacle_height` 0.05 -> 0.10 m, `expected_update_rate` 0.5 -> 2.0 s.
- **Mistake on the way**: the enclosure's size was first misunderstood as 90 cm to each side (it's 9 cm), and the
  footprint was set to 1.82 x 0.55 m for one test run. In that run the controller logged
  `RegulatedPurePursuitController detected collision ahead!` 80 times and aborted 10 goals with
  `Controller patience exceeded`: RPP checks the whole footprint along the path, Smac 2D only plans for the robot's
  centre, so with 0.9 m "wings" almost every path looked blocked. The local costmap window had also been widened to
  4 m for it (K), which put the controller loop down to 5-9 Hz instead of 20. Both were put back the same day.
- **To watch**:
  - Smac 2D only checks the robot's centre, not the footprint. The footprint is close to square now (0.26-0.31 m to
    the front and back, 0.305 m to the sides), so this matters much less than with the 1.82 m mistake.
  - Returns behind the robot but outside the footprint (the person holding the handle) are still obstacles.
  - Max's URDF change also reset the camera's pose to `0.28 0 0.18`, level, without the floor-fit tilt from F
    (4.6 deg down, -1.7 deg roll). If the camera is still tilted on the robot, the floor will show up as obstacles
    again further ahead: redo the floor fit from F.

### K. Faster costmaps and replanning, wider local costmap: changed, not tested yet (2026-12-05)

- **Problem**: RViz showed the global costmap once a second and the local one twice a second, while the planner only
  replanned once a second, so people and new obstacles reached the path late.
- **Change** (`config/nav2_params.yaml`, `behavior_trees/`):
  - local costmap: `publish_frequency` 2 -> 5 Hz (it already updated at 5 Hz). (`width`/`height` were briefly 4 m
    for the 1.82 m footprint mistake in J; back to 3 m.)
  - global costmap: `update_frequency` 3 -> 5 Hz, `publish_frequency` 1 -> 5 Hz. Both costmaps send the whole map on
    each publish (`always_send_full_costmap`), so this is more traffic to RViz over the cable.
  - replanning: the `RateController` in `navigate_to_pose_no_spin.xml` and `navigate_to_pose_position_only.xml`
    1.0 -> 2.0 Hz. (`navigate_through_poses_no_spin.xml` stays at 0.333 Hz.)
- **To watch**: CPU of `planner_server` and `controller_server` on the Jetson. If it's too much, the publish rates only
  matter for RViz and can go back down without changing how the robot drives.

### L. People kept while out of the camera's view: changed, tested offline only (2026-12-05)

- **Problem**: going around someone, the path turned back into them as soon as they were beside the robot. With RPP,
  only the planner steers, on the global costmap, and people only get there through `/people`. The camera sees
  ~+-40 deg in front, so once the robot starts going around someone they leave its view, and `people_node` dropped
  them after 0.5 s (walking, `track_timeout`) or 3 s (standing, `remember_for`). The next replan then went straight
  through them. The local costmap can't fix that: with RPP it can only make the robot stop, not steer around.
- **Change** (`navigation_nodes/people_node.py`): someone not seen lately is only forgotten on the usual timeouts if
  the camera is looking at where they were (then they've probably gone) or they're far away. If that spot is out of
  the camera's view and within `out_of_view_distance` (2.5 m) of the camera, they're kept for
  `out_of_view_standing` (10 s) or `out_of_view_walking` (2 s; a walker's position gets unreliable fast, so they're
  kept at their last position with their speed). The camera's view is `camera_half_fov_deg` (40) and
  `camera_view_range` (4 m). Without TF, the old timeouts apply. All of these are parameters.
- **Why not "never forget"**: in a crowd, people in front are still dropped as soon as the camera sees they've gone,
  and only the few beside or just behind the robot are kept, for seconds. They can't build up into walls.
- **Cost**: if someone beside the robot walks off while out of view, the robot keeps avoiding the empty spot for a
  few seconds.
- **Offline check**: camera at the map origin facing +x, eight cases: standing 5 s in front -> dropped; standing 5 s
  1.5 m to the side -> kept; standing 5 s 5 m to the side -> dropped; standing 12 s to the side -> dropped; walking
  1.5 s to the side -> kept; walking 1.5 s in front -> dropped; walking 2.5 s to the side -> dropped; standing 2 s in
  front (tracker dropout) -> kept. All as intended.

### M. Local costmap ignores the handle behind the robot: changed, tested offline only (2026-12-05)

- **Problem**: with the correct footprint (J), the robot still wouldn't start on short, clear paths (a gentle curve
  in front of it). Every goal: `RegulatedPurePursuitController detected collision ahead!`, then `Controller patience
  exceeded`. The local costmap had 110 lethal cells within 0.8 m of the robot, all from the sensors (nobody on
  `/people`). The closest sat right against the back edge of the footprint, 0.29-0.39 m behind the centre and at the
  back-left corner, 0.75-1.05 m high: the handle and the hand on it, seen by the lidar in every scan. Footprint
  clearing only erases marks inside the footprint, and the handle sticks out behind it. On a curve the robot turns,
  its back corners swing through those cells, and RPP refuses to move.
- **Not the cause**: the blue/purple inflation. RPP only stops for lethal cells under the footprint; near obstacles it
  only slows down (`use_cost_regulated_linear_velocity_scaling`), never below `regulated_linear_scaling_min_speed`
  0.1 m/s.
- **Change**:
  - `navigation_robot.launch.py` runs a second copy of the map's rear filter (`slam/rear_cloud_filter.py`, from
    `filter:=rear`), `rear_cloud_filter_nav`: the deskewed cloud without the wedge straight behind the robot, on
    `/unilidar/cloud_nav`. The local costmap's `lidar` source reads it. `lidar_clearing` still uses the full cloud.
  - `rear_cloud_filter.py` takes the wedge as a parameter, `rear_half_angle_deg` (default 45, the map's rear 90 deg as
    before). Navigation uses `nav_rear_filter_deg:=65` by default: the marks sat up to ~60 deg off straight back. `0`
    turns it off.
- **Cost**: the local costmap no longer sees lidar returns in that wedge behind the robot. The robot never reverses,
  and that's where the handle and the person holding it are. The camera only looks forward anyway.
- **Offline check**: points straight behind and 30 deg behind-right dropped at 45 and 65 deg; a point at the back-left
  corner (55 deg) kept at 45 and dropped at 65; beside and in front always kept. The node with the launch's remaps
  read `/unilidar/cloud/deskewed` and published `/unilidar/cloud_nav`.

### N. The camera no longer freezes the local costmap: changed, not tested yet (2026-12-05)

- **Problem**: the robot still got stuck very easily. One run (lidar + camera + social nav, mapping): 5 goals, 1
  succeeded, 4 failed. The controller log: 8 x `Costmap timed out waiting for update`, 10 x `collision ahead!`, and
  344 x `The /camera/depth/points observation buffer has not been updated for N s, and it should be updated every
  2.00 seconds`. The Femto cloud came at 0.6 Hz, with gaps up to 4.4 s (4 gaps over 2 s in 20 s): the camera driver
  used ~90-110% of a core on a full Jetson. Each gap over 2 s made the local costmap "not current" and the
  controller stop. Most failures were this, not obstacles.
- **Not the cause**: the blue inflation (RPP only stops for lethal cells under a polygon footprint, and only slows
  down near obstacles), and reversing (`allow_reversing: false`, no BackUp in our trees).
- **Change** (`config/nav2_params.yaml`):
  - depth camera source: `expected_update_rate` 2.0 -> 0.0 (no staleness check). The lidar, at 10 Hz all round, is
    the main live sensor; the camera's marks just update whenever a frame comes.
- **Cost**: if the camera stops completely, its marks in front stay as they were last seen (low obstacles that
  appear later aren't added) until it comes back. The lidar still sees everything above ~0.66 m.
- **Next**: a lighter Femto cloud (lower resolution or frame rate) would make the camera useful again at this load.

### O. A short back-up when stuck: changed, tested in simulation (2026-12-05)

- **Problem**: the robot never reversed, even where a little reversing was clearly the better choice. RPP has
  `allow_reversing: false` (it never drives backwards along a path), and A took BackUp out of the recoveries, so when
  stuck it only cleared the costmaps, waited and retried.
- **Change** (all three trees in `behavior_trees/`): the recovery now starts with a short, slow `BackUp`
  (`backup_dist` 0.2 m, `backup_speed` 0.05 m/s, so the person holding the handle can follow), then clears the
  costmaps, waits 3 s and retries. It's before the clearing, so its collision check still has the obstacles. It's
  wrapped in a `Fallback` with `AlwaysSuccess`: if the back-up is blocked, it's skipped instead of failing the goal.
  RPP still doesn't reverse in normal driving.
- **Bounded**: only as a recovery, a fixed 20 cm each time, at most `number_of_retries` (3) per goal, so at most
  ~60 cm per goal; then the goal fails and the robot stays stopped as before.
- **Known limit**: the back-up's collision check uses the local costmap, which doesn't see the wedge behind the robot
  (M, the handle filter), so it won't notice something right behind it. Hence short and slow.
- **Simulation check** (laptop, indoor world, goal inside the box so planning fails): 3 back-ups of 4.4 s each at
  0.05 m/s, 0.62 m in total, then the goal aborted after 40 s and the robot stayed stopped. Nav2 loaded the trees
  without errors.
- **Side effect**: a goal that can never be reached (e.g. inside an obstacle) now costs up to ~60 cm of reversing
  before it fails.

### P. Shorter paths, and no braking in blue: changed, not tested yet (2026-12-05)

- **Problem 1**: paths made little sense: the robot turned a lot where a nearly straight line was possible. The
  inflation rounds the cost off around every corner, and Smac 2D's `cost_travel_multiplier` (2.0) made a cell's cost
  count so much against the path length that the cheapest path wound through the low-cost valleys between them.
- **Problem 2**: the robot drove up to a blue (inflation) area, nearly stopped, and then went another way. RPP's
  cost-regulated speed (`use_cost_regulated_linear_velocity_scaling`) braked it close to obstacles' inflation, and
  the next replan (2 Hz) then sent it elsewhere.
- **Change** (`config/nav2_params.yaml`):
  - Smac 2D `cost_travel_multiplier` 2.0 -> 0.5: length counts much more, paths still keep off walls (0 would hug
    them).
  - RPP `use_cost_regulated_linear_velocity_scaling` true -> false: no braking in blue. Still stops for lethal cells
    (`use_collision_detection`), still slows in tight turns (`use_regulated_linear_velocity_scaling`) and over the
    last 0.6 m to the goal.
- **Cost**: paths pass closer to furniture and walls (through light blue), and the robot keeps its speed there. The
  person behind is a bit closer to obstacles at corners.
- **If paths are still wiggly**: lower it further (0.2-0.3); if the robot now cuts corners too tightly, 1.0.

## Ideas not tried yet

### MPPI on the real robot again

- **For**:
  - It steers around obstacles in the local costmap at 20 Hz. RPP only stops and waits for the planner.
  - It reacts to people much faster.
  - The local costmap is in the odom frame, so the localisation offset that made us remove the global obstacle layer
    doesn't affect it.
  - We left MPPI because it wandered off the path. That may have come from the noisy costmaps and the inflation cliff
    (B).
- **Against**:
  - CPU on the Jetson. The real config runs 2000 samples x 56 steps at 20 Hz; it would need to come down to about
    1000 x 40.
  - The real MPPI config has `vx_min: -0.35`, so it can reverse into the person on the handle. RPP has
    `allow_reversing: false` for exactly that reason.
- **Test**: load both controllers and switch between them with `/controller_selector`, then drive the same route with
  each and compare stuck events and CPU.

### People tracker in the odom frame

Transform the detections into odom before the Kalman filter, so tracks don't lag or drift while the robot turns.
(This is Enid's tracker, `perception/social_perception/femto_id_velocity_tracker`.)

### Depth camera / RTAB-Map (`slam/config/rtabmap_hardware.yaml`)

- **Small obstacles missed**: `Grid/NormalsSegmentation` is on by default there (the sim turns it off). With it on,
  `Grid/MinClusterSize: 10` drops small objects after the 5 cm voxel filter. Try `Grid/MinClusterSize: 3`, or turn
  segmentation off.
- **Table forgotten**: RTAB-Map's 2D grid is a vote per cell. Close to the table the top is out of view, and the floor
  under it keeps voting "free" until it wins (`GridGlobal/OccupancyThr` 0.5, `ProbHit` 0.7, `ProbMiss` 0.4).
  - Stickier settings: `ProbMiss` 0.45 and `OccupancyThr` ~0.35. Moving people would then leave trails for longer.
  - Or map with the lidar instead, which looks upward and sees tabletops.
- **Camera pose** in `bringup/description/pioneer3at_lidar.xacro` is still a guess. A 2° pitch error is 10 cm at 3 m,
  which is all of `Grid/MaxGroundHeight`. Measure it.
- **Point cloud**: thin out `/camera/depth/points` before the voxel layer, because the full cloud is heavy for the
  Jetson. Black, shiny or thin objects are hard for a ToF camera whatever the settings.

### Groups never seen on the real robot

The layer's logic looks right: any two people 2.2 m apart or closer get a 0.6 m wide strip at cost 220 between them.
To test, have two people stand 1.5 m apart and run `ros2 topic echo /people`:
- **One entry**: it's a detection problem. YOLO at 320 px merges people standing side by side, and the tracker's
  1.0 m gate can merge two tracks into one.
- **Two entries but no strip**: it's a problem in the layer.

Live check on the robot (2026-11-20, over the cable): `/social_perception/tracks` came in at ~6 Hz, but every message
for 8 s had **one** confirmed track (3.4 m ahead, 0.6 m left). With only one person in `/people`, the layer has no
pair to draw a strip for, so the problem is upstream of the costmap. Next: two people side by side, ~1.5 m apart and
2-3 m from the camera, without overlapping in the image. If the tracker still shows one, try a larger YOLO image
(`--imgsz` 320 -> 480 or 640 in `pete.launch.py`, at more GPU cost). Below ~1.1 m apart the strip can't show anyway:
the gap is already blocked by the two people's lethal discs and their inflation, which is the intended effect.

Second live check (2026-11-20): two people tracked, **0.75 m apart**, 1.3 m and 1.9 m from the robot. The global
costmap along the line between them read 99-100 (inscribed/lethal) the whole way, so the gap was fully blocked by the
people themselves and the 220 strip had nothing to add. The group rule works; it only shows as its own band for
people ~1.2-2.2 m apart. The tracker was down to ~1.3 messages/s then (~6/s earlier), probably because YOLO is shared
with Pete's object search or the GPU was busy. That alone makes people lag in the costmaps.

Third live check (2026-11-19, two people standing in front of the robot, 15 s, `social:=true`, camera only):
- Tracker at 8 messages/s, but it saw **0 people in 38%** of them, 1 in 28%, and 2 only in 33%.
- **7 different track ids** for the two people in 15 s: the tracker kept losing them and starting new tracks.
- `/people` had 2 entries half the time, and 3 in 13% (an old remembered copy plus the new id).
- The distance between the two people on the map jumped between 0.62 and 3.68 m, so they were less than 2.2 m apart
  only some of the time.
- So the strip can only flicker, and the global costmap was then shown in RViz once a second (raised to 5 in K), so it
  was mostly missed. The causes are in the tracker (dropouts, id switches, position noise), not the layer.
- Also: the person within 0.6 m of the robot (`ignore_radius`) never counts, so someone standing next to the robot
  can't form a group with a friend. That's intended (the person holding the handle).
- For the demo: a test person clicked with RViz's Publish Point never flickers.

## Trials

**Rules for every attempt**
- Same route, same start pose and same speed, so only the params change.
- The route passes a table and a few small obstacles (a box, a bag, chair legs).
- If we can, record the route once as a rosbag and replay it for each attempt.
- Pictures go in `design_log/images/`. Take each one from the same RViz view.

### 1. RTAB-Map, camera only: params vs map

**How to run an attempt**
- Launch with `use_lidar:=false use_depth_camera:=true`.
- Use a **new database file every time** (e.g. `database_path:=.../cam_03.db`). RTAB-Map reloads the params saved in an
  existing database.
- The params are in `slam/config/rtabmap_hardware.yaml`, which the lidar mode uses too. Put it back after the trials,
  or give the camera its own file.

**Baseline (#0)**: the camera-only values right now.

| param | value | set in |
|---|---|---|
| `Grid/Sensor` / `Reg/Strategy` | 1 (depth) / 0 (visual) | `slam.launch.py`, camera only |
| `Grid/3D` | true | `rtabmap.yaml` |
| `Grid/NormalsSegmentation` | true | RTAB-Map default |
| `Grid/MinClusterSize` / `Grid/ClusterRadius` | 10 / 0.1 m | default |
| `Grid/MaxGroundAngle` / `Grid/NormalK` | 45° / 20 | `rtabmap_hardware.yaml` |
| `Grid/MinGroundHeight` / `Grid/MaxGroundHeight` | -0.3 / 0.1 m | `rtabmap_hardware.yaml` |
| `Grid/MaxObstacleHeight` | 1.5 m | `rtabmap_hardware.yaml` |
| `Grid/RayTracing` | true | `rtabmap_hardware.yaml` |
| `Grid/NoiseFilteringRadius` | 0 (off) | `rtabmap_hardware.yaml` |
| `Grid/RangeMax` | 5.0 m | default |
| `Grid/DepthDecimation` / `Grid/CellSize` | 4 / 0.05 m | default |
| `GridGlobal/OccupancyThr` / `ProbHit` / `ProbMiss` | 0.5 / 0.7 / 0.4 | default |

**Results**

| # | date | params changed (vs #0) | map | table kept? | small obstacles seen | walls / noise | score /5 | notes |
|---|---|---|---|---|---|---|---|---|
| 0 | | baseline | | | | | | |
| 1 | | `Grid/MinClusterSize: 3` | | | | | | planned |
| 2 | | `Grid/NormalsSegmentation: false` | | | | | | planned |
| 3 | | `GridGlobal/ProbMiss: 0.45`, `GridGlobal/OccupancyThr: 0.35` | | | | | | planned |
| 4 | | `Grid/RangeMax: 3.0` | | | | | | planned |
| 5 | | `Grid/MaxGroundHeight: 0.05` | | | | | | planned, only after measuring the camera pose |
| 6 | | best of 1-5 combined | | | | | | |

To fill the map cell: `<img src="images/cam_01.png" width="300">`

### 2. Controller: RPP vs MPPI

Run on the map we pick from table 1, with the same route and goals. To switch controller, swap the names `FollowPath`
and `FollowPathMPPI` in `config/nav2_params.yaml`.

| # | date | controller + key params | route | time to goal | stuck / stops | spins / reversals | CPU of `controller_server` | smooth? /5 | notes |
|---|---|---|---|---|---|---|---|---|---|
| 1 | | RPP + Rotation Shim (current, 0.3 m/s) | | | | | | | |
| 2 | | MPPI: sim critics, `batch_size` 1000, `time_steps` 40, `vx_min` 0 | | | | | | | planned |

To read the CPU: open `htop`, filter on `controller_server`, and note a rough average while the robot drives.

## Measurements and setup issues on the robot (2026-11-19 to 2026-12-05)

**Compute** (2026-11-19, camera-only navigation, no social nav, MAXN_SUPER, 6 cores at 1.73 GHz):
- About 50% CPU in total (3 of 6 cores), 2.8 of 7.5 GB RAM, GPU idle, ~55 °C.
- Per process (% of one core): Femto camera driver 108, `controller_server` 43, RTAB-Map 36 (100 earlier, while
  mapping), depth registration 27, `rgbd_sync` 12, our three nodes ~11 each, the rest small.
- The camera chain (driver + registration + sync) takes ~1.5 cores and is the largest cost. Its point cloud comes in
  bursts (2.2 Hz average, gaps up to 1.6 s), which is what made the local costmap go stale (problem 6).
- Social nav (YOLO + tracker on the GPU) wasn't measured. The Jetson's CPU and GPU share the same 7.5 GB. To get the
  peak since a container started: `cat /sys/fs/cgroup/system.slice/docker-<id>.scope/memory.peak`; for a run,
  `sudo tegrastats --interval 1000 --logfile ~/tegrastats.log`.

**Wristband stayed at `[0, 0]`** (2026-11-19, before I): the robot was standing still (feedback only while moving
then) and the camera saw nobody. People closer than ~1 m are rarely detected: they fill the image or only part of the
body is visible, and the camera only sees in front. A test person clicked in RViz is the reliable way to test it.

**Lidar**:
- 2026-11-19: no data at all (0 bytes on the serial port, `Serial port timeout!`) although the lidar spun with green
  lights. Cause: the resoldered data wires, first TX/RX swapped, then TX and RX shorted together on the lidar side.
- 2026-12-05: the lidar now runs through an FTDI cable (`usb-FTDI_TTL-234X-3V3_FT4IZOFC-if00-port0`). The launch still
  looks for the old CP2104 adapter by name, so the lidar only works with
  `lidar_port:=/dev/serial/by-id/usb-FTDI_TTL-234X-3V3_FT4IZOFC-if00-port0`. Open: update `LIDAR_BY_ID` in
  `navigation_robot.launch.py` and the ports table in the SLAM README.
- 2026-12-05: the lidar through the FTDI cable came in at only **1.7 clouds/s** (instead of ~10) and its IMU topic
  was missing, so RViz and the local costmap looked slow. Cause: the FTDI adapter's `latency_timer` was the default
  16 ms, which breaks the 2 Mbaud stream into late bursts and loses packets. Set to 1 ms
  (`/sys/bus/usb-serial/devices/ttyUSB0/latency_timer`): **9.6 clouds/s** (gaps at most 0.12 s), IMU at 245 Hz,
  deskewed cloud at 10 Hz. The setting resets when the cable is unplugged; a udev rule on the Jetson makes it
  permanent: `ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"` in
  `/etc/udev/rules.d/99-ftdi-low-latency.rules`.
- Same day, with the lidar fixed: the costmaps still ran below their 5 Hz (local 3.6 Hz, global 2.9 Hz), because the
  Jetson was full (load ~6 on 6 cores): RTAB-Map mapping with lidar + camera ~110% of a core, the camera driver ~110%,
  people detection ~55%.
- With the lidar on but not sending (wrong port), RTAB-Map gets nothing at all, even with the camera working
  (`Did not receive data since 5 seconds!`): it waits for both. Use `use_lidar:=false` when the lidar is off.

**Setup mistakes that looked like navigation bugs**:
- The Jetson has no working clock battery: after a reboot it starts at 1 January 1970. Laptop RViz then drops all its
  messages as too old and looks empty. Set it from the laptop before starting:
  `ssh -t navigoat@192.168.55.1 "sudo date -u -s '$(date -u '+%Y-%m-%d %H:%M:%S')'"`.
- The container must be started from `~/naviGoat`. Started from `~`, `/workspace` is the home folder and the README's
  paths don't exist; `navigation.launch.py` (our three nodes only) then got started instead of
  `navigation_robot.launch.py`, so there was no base, camera, map or robot model.
- The camera needs the container with `--privileged -v /dev:/dev`. With only `--device /dev/video0`, the Femto driver
  fails with `Failed to create usb pal!` / `libusb_init failed`.
- Laptop RViz must be started after `source install/setup.bash`, or it can't find the robot's meshes and shows no
  robot.
- `ros2 topic echo` without the message type often fails on the busy Jetson with `Could not determine the type`. The
  README's commands now give the type.

## Earlier attempts (from git history, config comments and sim tests)

| date | change | why / result |
|---|---|---|
| 2026-11-16 | Sim: MPPI with `vx_min` -0.4 | reversed whole routes -> set `vx_min` to 0 |
| 2026-11-16 | Sim: MPPI DiffDrive + Smac Hybrid-A* Dubins (r 0.4 m) | curves while driving, forward U-turns instead of spinning or reversing. Worked in sim |
| 2026-11-16 | Sim, rejected: NavFn | straight-line paths ignore the robot's heading, so it spun on the spot |
| 2026-11-16 | Sim, rejected: Reeds-Shepp planner | near the goal it reversed 1.5 m instead of turning around |
| 2026-11-16 | Sim, rejected: MPPI Ackermann | no on-the-spot turns: stuck on tight bends near walls, overshot the goal heading, looped |
| 2026-11-16 | Sim measurement | Gazebo's skid-steer turns at ~40% of the commanded rate on the spot, ~60-73% in arcs |
| 2026-11-18 | Real: local inflation 3.0 / 0.70 -> 5.0 / 0.45 m | narrow corridors were costly from wall to wall |
| 2026-11-18 | Real: collision monitor off | its source was `/scan`, which the robot doesn't have, so it zeroed every command |
| 2026-11-18 | Real: NavFn -> Smac 2D | NavFn treated unknown space as free floor, so paths cut through unmapped areas |
| 2026-11-18 | Real: MPPI -> Rotation Shim + RPP | MPPI wandered off the path; RPP drives the drawn line and is lighter on the CPU |
| 2026-11-19 | Real: global obstacle layer removed | localisation offsets stamped walls into free corridors, so the planner found no path |
| 2026-11-19 | Real: option to use the depth camera for navigation | the lidar only sees from ~0.54 m up, so low obstacles were invisible |

## Undo

- Default recoveries: remove `BT_REWRITES` / the `RewrittenYaml` from the two launch files.
- B and C: the old values are in the table above and in the comments next to each change.
- E: set `yaw_goal_tolerance` back to 0.25 in both files, `go_to_place` back to `place['yaw']`, and turn
  `GoalAngleCritic` back on in sim.
- F: put `top_plate_camera_joint` back to xyz `0.20 0 0.160`, rpy `0 0 0`.
- G: just leave `local_obstacles` at its default (`true`); to remove it, take the `sources` rewrites and the argument
  out of `navigation_robot.launch.py`.
- I: `warn_distance` back to 1.2 and `only_when_moving` back to True in `feedback_node.py` (or set them as parameters).
- J: footprint back to `[[0.26, 0.26], [-0.26, 0.26], [-0.26, -0.26], [0.26, -0.26]]` in both costmaps, the depth
  camera's `min_obstacle_height` back to 0.05.
- K: local `publish_frequency` back to 2.0; global `update_frequency` back to 3.0 and
  `publish_frequency` to 1.0; `RateController hz` back to 1.0 in the two navigate_to_pose trees.
- L: set `out_of_view_distance:=0.0` on people_node: nobody counts as close, so the old timeouts apply everywhere.
- M: `nav_rear_filter_deg:=0` at launch (keeps everything), or point the local costmap's `lidar` source back to
  `/unilidar/cloud/deskewed`.
- N: depth camera `expected_update_rate` back to 2.0.
- O: remove the `ShortBackUp` `Fallback` from the three trees (and put the "without the Spin and BackUp recoveries"
  header back).
- P: `cost_travel_multiplier` back to 2.0, `use_cost_regulated_linear_velocity_scaling` back to true.
- H: back to E (everything position-only): set `goal_behavior_tree:=''` on places_node and make the default trees use
  `general_goal_checker`. Back to before E: `goal_checker_plugins: ["precise_goal_checker"]` and drop
  `goal_checker_id` from the trees.
