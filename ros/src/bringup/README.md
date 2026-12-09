# Bringup

How Jetson 1 starts. [jetson1_navigation.launch.py](launch/jetson1_navigation.launch.py) starts everything Jetson 1
runs: the base, lidar, RTAB-Map, Nav2, the navigation nodes, the handle, the wristband, and the drive-mode and map
managers. [base.launch.py](launch/base.launch.py) starts only the base. [description/](description/) is the robot's
model (URDF).

The managed launch routes the base's velocity input to `/cmd_vel_selected`.
`mode_manager.py` selects Nav2 (`/cmd_vel`), manual input (`/cmd_vel_teleop`) or
the active velocity-following session. This prevents the sources competing.
Standalone `base.launch.py` keeps its original `/cmd_vel` input. Update/rebuild
the launch files on Jetson 1 as well as the following code on Jetson 2 when
using `follow_backend:=velocity`; see the
[following guide](../autonomy/person_following/README.md#robot-side-integration).

## By hand

In the container on Jetson 1 (the `docker run` is in the [navigation README](../autonomy/navigation/README.md#start-it-on-jetson-1)):
```bash
source install/setup.bash
ros2 launch bringup jetson1_navigation.launch.py   # everything
ros2 launch bringup base.launch.py                 # only the base, to drive with the keyboard
```

## At boot

[autostart/](autostart/) starts `jetson1_navigation.launch.py` by itself at every boot, in the same container. Install
it once on Jetson 1, after building the image and the workspace:
```bash
sudo ~/naviGoat/ros/src/bringup/autostart/install.sh
journalctl -u navigoat-jetson1 -f                  # its output
sudo systemctl stop navigoat-jetson1               # stop it (the map is saved), e.g. to start things by hand
sudo systemctl disable --now navigoat-jetson1      # no more autostart
```
Not tried on the Jetson yet. Still to set up with Jetson 2: the same clock on both (they start at 1970 after a
reboot), and the same `ROS_DOMAIN_ID`.
