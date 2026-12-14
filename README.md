# BlockPicker

BlockPicker uses a fixed webcam to find 25 mm red, green, or blue cubes. Python and OpenCV locate the selected cube. An Arduino Mega and PCA9685 move the arm to pick it up and place it in a drop zone.

## Setup

1. In Arduino IDE, install **Adafruit PWM Servo Driver** and **Adafruit BusIO**. Select **Arduino Mega or Mega 2560** and upload [BlockPicker.ino](BlockPicker/BlockPicker.ino).
2. Connect the PCA9685 at address `0x40` and use a separate servo power supply with a shared ground. The arm uses channels 10–13 and the gripper uses channel 15.
3. In PowerShell, from this project folder, install the Python dependencies.

```powershell
python -m pip install -r requirements.txt
```

## Calibrate the camera

Keep the camera fixed. Measure from the robot base axis on the table, with +X to the right and +Y forward. Place the same cube at each mark and click the center of its **top face**, in this order.

| Click | Location | X (mm) | Y (mm) |
| --- | --- | ---: | ---: |
| 1 | Near left | -110 | 60 |
| 2 | Near right | 180 | 60 |
| 3 | Far right | 180 | 260 |
| 4 | Far left | -110 | 260 |
| 5 | Check point | 35 | 160 |

```powershell
python picker.py --calibrate
python picker.py --mask
```

The first four points map camera pixels to millimeters. The fifth checks the map and must be within 3 mm. Recalibrate if you move the camera or robot base. Use the same `--camera` and `--backend` options to calibrate and run.

## Pick and place

Close Arduino Serial Monitor, then run the command below with your Mega’s COM port.

```powershell
python picker.py --port COM6 --mask
```

| Key | Action |
| --- | --- |
| `A` / `O` | Arm at the verified start pose, then open the gripper |
| `1` / `2` / `3` | Select red, green, or blue |
| Click | Choose one cube if several match |
| `K` / `H` | Check the path without moving, then preview the hover positions |
| `P` | Pick one cube and place it in the drop zone |
| `!` / `Esc` | Request a stop and exit |

`A` immediately commands the configured start pose. Verify the arm matches it first. Keep the drop zone clear and remove each cube after placement.

Edit camera, color, start pose, and drop settings in [settings.json](settings.json). Pickup offsets are in [Cycle.h](BlockPicker/Cycle.h). Detected cubes can still be out of reach, so use `K` before picking.
