# Handle firmware

*Nabiha Saqib*

Firmware for the handle's Seeed XIAO ESP32-C3. The handle is described in
[`mechanical_design/handle`](../../mechanical_design/handle/) and talks to ROS through
`handle_combined` in [`ros/src/interaction/handle_nodes`](../../ros/src/interaction/handle_nodes/).

| Sketch | What it is |
|---|---|
| [`handle_combined`](handle_combined/handle_combined.ino) | **The one to use.** Vibration cues, touch sensor and joystick on one ESP32. |
| [`joystick_drive`](joystick_drive/joystick_drive.ino) | Joystick only (the first manual-mode version). Use with `joystick_manualmode`. |

## Wiring

| Part | Wire | XIAO pin | GPIO |
|---|---|---|---|
| Left vibration modules (2, DFRobot DFR0440) | signal (green), both joined | D3 | 5 |
| Right vibration modules (2, DFRobot DFR0440) | signal (green), both joined | D7 | 20 |
| All 4 vibration modules | VCC (red) / GND (black) | 5V / GND | |
| Touch sensor (TTP223) | I/O | D10 | 10 |
| | VCC / GND | **3V3** / GND | |
| Joystick (HW-504) | VRx / VRy / SW | D1 / D2 / D9 | 3 / 4 / 9 |
| | +5V / GND | **3V3** / GND | |

- Power the touch sensor and joystick from **3V3**, not 5V: their outputs go straight into the ESP32's pins.
- Each vibration module has its own driver transistor, so both modules of a side can share one pin.
- Don't hold the joystick pressed, or touch the touch sensor, while the board powers up: D9 is also the BOOT pin, and both sensors calibrate at start-up.
- Pins left free: D4 / D5 (I2C, for an IMU later). Avoid D0 and D8 (strapping pins).

## Serial protocol

115200 baud over the XIAO's USB. Each message is a short text frame.

| Direction | Frame | Meaning |
|---|---|---|
| to the ESP32 | `<l:0-255>` / `<r:0-255>` | turn cue, left / right; stronger = sharper turn |
| from the ESP32 | `<t:1>` / `<t:0>` | hand on / off the touch sensor (sent on change) |
| from the ESP32 | `<j:x,y>` | joystick, x and y from -255 to 255, 20 times a second |
| from the ESP32 | `<b:1>` / `<b:0>` | joystick button pressed / released |

## Vibration cues

Navigation's feedback node sends the next turn 10 times a second as `255 x angle / 90 deg` (turns under 25 deg are not sent).
The firmware:

- ignores values under 60 (small steering corrections)
- maps 60-255 to 47-100 % motor power, so sharper turns are felt more strongly
- buzzes for 3 s when a turn starts, instead of the whole turn (continuous vibration was tiring and easy to tune out)
- only updates the strength for repeated messages of the same turn; a new turn is recognised after 1 s without a cue
- switches side immediately, and stops at once on a weak cue for the active side

Settings (`threshold`, `min_strength`, `max_strength`, `buzz_time`, `idle_time`) are at the top of the sketch.

## Uploading

Arduino IDE 2 with **esp32 by Espressif Systems 3.x**:

1. Board: **XIAO_ESP32C3** (or ESP32C3 Dev Module).
2. **Tools > USB CDC On Boot > Enabled**, otherwise nothing comes out of the USB port.
3. Close anything using the port (Serial Monitor, ROS), then upload. If it won't connect: hold BOOT, tap RESET, release BOOT, upload, then press RESET.

## Testing

In the Serial Monitor (115200, no line ending): moving the stick prints `<j:..>`, pressing it `<b:1>`, touching the sensor `<t:1>`, and typing `<l:70>`, then `<l:255>` buzzes the left side gently, then strongly.

From ROS, with `ros2 run handle_nodes handle_combined` running:

```bash
ros2 topic pub --once /handle/vibration std_msgs/msg/UInt8MultiArray "{data: [0, 200]}"   # left; [1, 200] right
ros2 topic echo /handle/held       # touch: true / false
ros2 topic echo /cmd_vel_teleop    # joystick speeds
```
