# SLAM

RTAB-Map uses the Unitree L1 lidar, the Orbbec Femto Bolt depth camera and the Pioneer 3-AT’s wheel odometry to build a map while tracking the robot’s position. You can watch the map build in RViz and reuse the saved map for navigation.

## Run it

Follow the [repository setup](../../../../README.md#setup) to build and start the ROS 2 container. Run from `/workspace`. The launch starts the camera and uses its colour and depth images by default. The default device paths inside the container are `/dev/unilidar` for the lidar and `/dev/pioneer` for the Pioneer.

```bash
source install/setup.bash
ros2 launch ros/src/autonomy/slam/launch/mapping.launch.py database_path:=/workspace/map/room.db
```

- Add `rviz:=false` to run without RViz.
- Add `subscribe_scan_cloud:=false` to map with the Femto Bolt and wheel odometry. This also skips starting the lidar driver by default.
- For a bench test with only the lidar, run `ros2 launch ros/src/autonomy/slam/launch/lidar_test.launch.py`. The test assumes the lidar is stationary. Add `odometry:=icp` to estimate motion from successive lidar scans.

## How it works

RTAB-Map combines the filtered lidar scans, synchronised colour and depth images and wheel odometry to build an occupancy grid of free and occupied space. When it recognises a place it has already mapped, it can correct accumulated drift. See the [Femto Bolt setup](../../hardware/camera/README.md) for how depth is aligned to colour.

### Lidar filters

Choose a filter with the `filter` launch argument.

- `filter:=rear` (default) removes the 90° sector directly behind the robot so the person holding the guide stick and the stick itself do not appear as obstacles in the map. It then corrects the remaining points for robot motion during the scan.
- `filter:=object` corrects for motion during the scan, then compares ranges across scans to remove transient returns from nearby moving objects such as people. Returns beyond 3 m are kept.
- `filter:=deskew` uses wheel odometry to correct for motion during the scan while keeping the full field of view.
- `filter:=none` sends the raw lidar scans to RTAB-Map.
