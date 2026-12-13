# External design

*Benoit Ben Moubamba (02225687)*

The shell that turns the Pioneer 3-AT into Pete: a dog-shaped body with a head, ears and a face at the front, two side walls, a roof, and four legs that move with the wheels. The shell also carries the robot's two sensors: the Femto Bolt depth camera sits in the forehead and the L1 LiDAR stands on a mast above the roof.

<p align="center"><img src="../../assets/external_design.png" alt="Pete, full CAD"></p>

## Files

`cad/` holds the SolidWorks files and `stl/` the print files. Open `cad/pete_assembly.SLDASM` for the whole robot.

Large parts don't fit on the printer, so they were split in two. The split parts are derived from the whole part, so a change to the whole part carries into its halves. The STLs are the halves that were printed.

| Part | Whole part | Printed as |
|---|---|---|
| Head | `head` | `head_front_left`, `head_front_right` (from `head_front`), `head_back_left`, `head_back_right` |
| Head top | `head_top` | `head_top_left`, `head_top_right` |
| Roof | `roof` | `roof_left`, `roof_right` |
| Right wall | `wall_right` | `wall_right_front`, `wall_right_back` |
| Left wall | `wall_left_v3` (mirror of the right wall) | `wall_left_front`, `wall_left_back` |
| Face, eyes, ears | `face`, `eyes`, `ear_left`, `ear_right` | printed whole |
| Leg housing | `leg_housing` | `leg_housing_shell`, `leg_housing_back` |
| Leg stick | `leg_stick` | `leg_stick` and `leg_stick_hollow` |
| Stick insert | `stick_insert` | printed whole |
| Crank plate | `crank_disc` | printed whole |
| Leg bracket | `leg_bracket` | printed whole, 4 off |

Other files in `cad/`:

| File | What it is |
|---|---|
| `pete_assembly.SLDASM` | The whole robot |
| `leg_assembly.SLDASM` | One leg: housing, stick, pivot pin and crank plate |
| `mounting_plate` | Plate on top of the P3-AT that the shell is built on |
| `lidar_mast` | 100 mm mast that holds the LiDAR above the roof |
| `rod_6mm_m3` | 6 mm aluminium rod with an M3 tapped hole in each end, used for the leg pivots and the leg guide rods |
| `p3at_reference` | A simple model of the Pioneer 3-AT, for reference only |
| `femto_bolt`, `lidar_l1` | The camera and LiDAR, from the makers' STEP files |

## Body

<p align="center"><img src="../../assets/external_design_front.png" alt="Front"></p>

The head is the front half of the body, with the face, eyes and ears printed as separate parts. The Femto Bolt sits in the forehead, looking forward.

The back half is two flat side walls and a roof. Everything stands on the mounting plate on top of the P3-AT. The LiDAR mast goes through a hole in the roof, so the L1 sees over the top of the head.

<p align="center"><img src="../../assets/external_design_shell.png" alt="Shell without the legs"></p>

## Legs

<p align="center"><img src="../../assets/external_design_side.png" alt="Side view"></p>

Each leg is a slider-crank, the same linkage as a piston engine, driven by its wheel. The crank plate is the crank, the stick is the connecting rod and the leg housing is the slider: as the wheel turns, the housing moves up and down on its guide rod and the stick swings under it.

<p align="center"><img src="https://upload.wikimedia.org/wikipedia/commons/5/57/Slider-Crank_Mechanism.gif" alt="Slider-crank animation"></p>

<p align="center"><em>Slider-crank, lying on its side. Animation by Waffles Crazy Peanut, <a href="https://commons.wikimedia.org/wiki/File:Slider-Crank_Mechanism.gif">Wikimedia Commons</a>, <a href="https://creativecommons.org/licenses/by-sa/3.0/">CC BY-SA 3.0</a>.</em></p>

The parts, from the bottom up:

- The **crank plate** sits inside the wheel's rim and turns with the wheel.
- The **stick** is pinned to the crank plate off-centre, so its bottom end goes round in a circle as the wheel turns.
- Higher up, the stick goes through a **pivot pin** fixed across the leg housing. The pin is a 6 mm metal rod with M3 threaded holes in its ends, screwed through both sides of the housing. The stick's hollow section, where the pin goes through, is printed separately (`leg_stick_hollow`) at higher quality than the rest. The **stick insert** goes inside it; its lobed shape makes the stick stiffer so it bends less.
- At the top, another 6 mm aluminium rod is screwed into the top of the housing and slides through the hole in a **leg bracket**. The brackets slot into the groove at the top of each side wall.

The legs only hang from the brackets and don't touch the walls. Each rod was placed where the leg hangs straight when its crank plate is in the wheel.

<p align="center"><img src="../../assets/external_design_leg.png" alt="One leg, housing see-through"></p>

In the first version, a dovetail rib on the back of each housing slid in the groove of the wall. The brackets and rods replaced it; the rib is still on `leg_housing_back` but no longer touches anything.

## Future work

The legs work, but they were fixed up on the robot rather than designed in one go. Next steps:

- **Design the rod position into the leg.** The guide rod's hole was placed on the robot, wherever the leg hung straight. Putting the hole in `leg_housing` at the right place would make the four legs the same and easier to rebuild.
- **Clean up the housing.** The dovetail rib on `leg_housing_back` is no longer used and can be removed.
- **Stiffer stick.** The printed stick needs the insert so it doesn't bend. A metal tube or a stick printed in a stiffer material would remove the need for it.
- **Better motion.** A slider-crank only moves the leg up and down while the stick swings. A different linkage could give a more natural walking motion.

## Navigation footprint

Navigation plans with the robot's outline, so if the enclosure changes, update both:
- the enclosure blocks in [pioneer3at_lidar.xacro](../../ros/src/bringup/description/pioneer3at_lidar.xacro): beside
  the wheels, out to y = ±0.297 m;
- the `footprint` in both costmaps of [nav2_params.yaml](../../ros/src/autonomy/navigation/config/nav2_params.yaml):
  now x -0.26 to 0.31 m, y ±0.307 m (0.57 × 0.614 m).
