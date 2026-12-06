# External design

*Benoit Ben Moubamba (02225687)*

The enclosure around the Pioneer 3-AT.

![Photo or CAD render to add: the enclosure on the robot](../../assets/external_design.png)

Navigation plans with the robot's outline, so if the enclosure changes, update both:
- the enclosure blocks in [pioneer3at_lidar.xacro](../../ros/src/bringup/description/pioneer3at_lidar.xacro): beside
  the wheels, out to y = ±0.2945 m;
- the `footprint` in both costmaps of [nav2_params.yaml](../../ros/src/autonomy/navigation/config/nav2_params.yaml):
  now x -0.26 to 0.31 m, y ±0.305 m (0.57 × 0.61 m).
