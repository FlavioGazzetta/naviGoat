# Bringup

How Jetson 1 starts. [jetson1_navigation.launch.py](launch/jetson1_navigation.launch.py) starts everything Jetson 1
runs: the base, lidar, RTAB-Map, Nav2, the navigation nodes, the handle, the wristband, and the drive-mode and map
managers. [base.launch.py](launch/base.launch.py) starts only the base. [description/](description/) is the robot's
model (URDF).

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
Not tried on the Jetson yet. Still to set up with Jetson 2: the same `ROS_DOMAIN_ID`.

## The same clock on both Jetsons

A Jetson starts in 1970 after a reboot and only gets the right time from the internet, so with one of them offline their
clocks are years apart, and anything stamped on one Jetson and checked on the other fails (person following said "There
is a problem with person tracking"). [autostart/time_sync.sh](autostart/time_sync.sh) swaps Ubuntu's time service for
chrony on both, and each asks the other over the cable: one with the internet passes its time on, and with neither
online Jetson 2 takes Jetson 1's clock. Run it once on each, it needs no internet if chrony's package file is next to it:
```bash
apt-get download chrony                 # on a Jetson with the internet, in the script's folder (or copy the file there)
sudo ./time_sync.sh jetson1             # on Jetson 1
sudo ./time_sync.sh jetson2             # on Jetson 2
chronyc sources                         # where the time comes from: '^*' is the one in use
date -u                                 # on both: the same to the second
```
`wait_for_jetson2.sh` then waits (at most a minute) for chrony to have the real time, from the internet or from Jetson 2.
