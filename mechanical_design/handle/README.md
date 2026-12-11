# Handle

*Nabiha Saqib (CID: 02404454)*

What the user holds while Pete guides them. The handle clamps onto the top of the guide pole and carries:

- **4 vibration motors** (2 per side) for left / right turn cues, each in a TPU sleeve so the two sides feel distinct
- a **capacitive touch sensor** that reports whether the user is holding the handle
- an **HW-504 joystick** for manual mode, with its button cycling the speed
- a **XIAO ESP32-C3**, connected to Jetson 1 by one USB cable routed through the pole

Firmware, wiring and the serial protocol are in [`firmware/handle`](../../firmware/handle/).

![The handle](../../assets/handle.png)

## Files

Each part has its Fusion 360 file (`.f3d`, editable) and its meshes (`.stl`, ready to slice). The final parts are **grip v5**, **motor mount v2** and **TPU sleeve v3**; earlier versions show how the design developed. Grip v1 was a single half, made to test the shape; from v2 on, the grip is printed in two halves.

| Part | Files | Material | Qty |
|---|---|---|---|
| Grip (final) | `grip_v5.f3d`, `grip_v5_half1.stl`, `grip_v5_half2.stl` | PLA | 1 of each half |
| Motor mount (final) | `motor_mount_v2.f3d`, `motor_mount_v2.stl` | PLA | 4 |
| TPU sleeve (final) | `tpu_sleeve_v3.stl` (in `motor_mount_v2.f3d`) | TPU 95A | 4 |

## Design history

## Design history

| Version | What changed, and why |
|---|---|
| Grip v1 | A single open half-shell, straight and box-shaped, with screw bosses and internal standoffs for the electronics. Made to test the size and the layout of the parts inside; no pole mount or grip shaping yet. |
| Grip v2 | First closed two-part shell, angled (L-shaped) with a round socket for the pole at the bend and a cut-out in the side. Tested how the handle attaches to the pole and how the halves join. |
| Grip v3 | Straight grip with finger grooves along the underside and a square block at the end, with a bore that clamps onto the pole. The grooves locate the hand so it sits in the same place every time. |
| Grip v4 | Two windows cut into the side of each half for the vibration motors, plus internal ribs. Moving the motors into the wall put them against the hand instead of inside a closed shell. |
| Grip v5 (final) | Larger motor windows sized for the TPU sleeves, simplified inside, and cut-outs along the top edge for the joystick and touch sensor. The final version used on the robot. |
| Motor mount | A rigid plate with two screw lugs and a raised pad that the motor is fixed to. It sits inside the TPU sleeve, which fits into the grip's window. |
| TPU sleeve v1 to v3 | The sleeve's shape was changed from a single-walled cup to one with two walls. The gap between the walls gives the sleeve more room to flex, so the motor can vibrate freely inside it while less of the vibration reaches the rigid shell, keeping each cue on its own side. v3 is the final version. |
## Design notes

- **Grip:** finger grooves along the underside locate the hand; the motor pads sit under the palm and fingers and the joystick falls under the thumb. The two halves are joined with screws (TODO: size, e.g. M3), and the block at the end clamps onto the guide pole.
- **Vibration isolation:** a single rigid shell carried the vibration of one side through the whole handle, so left and right felt the same. Each motor now sits in a thin TPU sleeve fitted into a window in the shell, which absorbs the vibration before it reaches the rigid frame while keeping the motor against the hand on its own side.
- **Wiring:** one USB cable runs down inside the pole to Jetson 1 and carries power and data, so the handle has no battery.

## Printing

TODO: layer height, infill, supports and orientation for the shell; TPU print settings (e.g. slow speed, no retraction) for the sleeves.

## Assembly

1. Press each vibration module into its TPU sleeve, then fit the sleeves into the windows of the grip halves.
2. Mount the joystick and the touch sensor (TODO: where / how).
3. Wire everything to the XIAO ESP32-C3 as in [`firmware/handle`](../../firmware/handle/README.md#wiring).
4. Route the USB cable down through the pole, close the two halves with the screws and clamp the handle onto the pole.
