# BlockPicker | 25 mm cubes
Fixed webcam → Python → USB serial → Mega 2560 → PCA9685. One cube per P keypress.
No MATLAB, external calibration pattern or camera angle measurement required.

## 1. Prepare the arm
Keep your tested Mega/PCA9685 wiring (0x40; channels 10–13, 15). Supply servo
power separately with common ground. Support the arm during reset: the sketch
disables outputs on startup and opening the USB serial connection may reset the Mega.
Do not let an unsupported arm fall. Have the servo power switch accessible.

Open the inner BlockPicker/BlockPicker.ino with all headers beside it.
Use the Adafruit PWM Servo Driver Library and Adafruit BusIO. Select Arduino
Mega or Mega 2560, verify and upload. Close Serial Monitor before starting Python.
The startup banner is BLOCKPICKER 1 READY, not ARM IK v6. Keep the old sketch
as a separate manual tool. You do not need to run green_detection.py.

The proposed start/return pulses are C10–13 = 1690 1810 2520 1220.
Base forward, upper arm upright, forearm forward horizontally, wrist aligned.
This is a proposed clearance pose, not a measured homing routine. In the model
the tool extends 217 mm forward at Z=214. It may obscure the central strip.
If needed, use another verified pose in settings.json home_us. Only press A
when the physical pose already matches. A commands those pulses immediately.
Use a clear table and keep the camera mount above the whole arm sweep.

## 2. Install on Windows
In PowerShell inside the extracted folder containing picker.py:

    python -m pip install -r requirements.txt
    python picker.py --calibrate

Default is camera 0 / DirectShow. If needed append --camera 1 or --backend auto
to every run. Keep the camera fixed. Avoid autofocus changes, glare, and a
background or gripper with the chosen color.

## 3. Teach the camera where the robot is
Origin is the center of the base rotation axis projected onto the table.
X positive right, Y positive forward from the robot, in mm. Lay out five
small marks with a ruler or grid, measuring to the CENTER of the cube.
Use the same 25 mm cube at each mark in turn; align its footprint center
and click the center of its TOP face in the live image, not a corner or
a mark on the table. Do not rotate the preview or click by screen order.

| Click | X | Y | Location in robot frame |
|---|---:|---:|---|
| 1 | -110 | 60 | near left |
| 2 | 180 | 60 | near right |
| 3 | 180 | 260 | far right |
| 4 | -110 | 260 | far left |
| 5 | 35 | 160 | independent check |

This rectangle is 290 mm wide and 200 mm deep. Its center is 35 mm
to the right of the robot centerline. Run calibration on each new setup.
The generated camera_map.json is local to that setup and ignored by Git.
The preview includes a 20 mm border for viewing the edges of a 25 mm cube.
Only centers inside the calibration rectangle are used (1 mm rounding allowance).
The camera itself still needs to see the entire top of the cube.

Right-click undoes a click before the fifth. Four corners determine a
perspective transform on the 25 mm top plane. The fifth must agree within
3 mm. On failure repeat calibration; an earlier camera_map.json is not
overwritten. If the center is hidden, change check_mm to another interior
coordinate such as [-80,150] before calibration. If corners are outside
the image adjust rectangle_mm = [left,near,right,far] in settings.json.
These are camera references; some corners are outside pickup reach.
Recalibrate after changes to camera, zoom, mount, base or reference points.
Lens distortion and colored side faces can bias detection. One check point
does not establish accuracy everywhere.

## 4. Inspect without a robot connection
    python picker.py --mask

The view is now aligned to the robot with forward at the top. Test a cube
centered at (-80,150) and another at (60,140) mm. Compare displayed XY to
the ruler. Resolve errors of more than a few mm before moving. Try all three
colors under the final lighting. Aim for a white cube on black in the mask.
settings.json colors lists [Hmin,Hmax,Smin,Vmin] in OpenCV HSV units,
H 0–179 and S/V 0–255. Red uses two bands. Restart after editing.
The green band includes pale mint. If gray is included, raise Smin.
If a pale cube is missing, lower Smin slightly. The size filter accepts
roughly 16–36 mm per side, excluding clipped objects. Separate touching cubes.
Q exits. This step requires no Arduino.

## 5. First cycle
Remove everything but one cube. Keep the orange drop circle empty.
The gripper has no wrist roll. Align one pair of cube faces perpendicular
to the line from base to cube, so fingers can close on flat faces.
Close Serial Monitor, support the arm and use your actual Mega COM port:

    python picker.py --port COM6 --mask

Focus the BlockPicker image. Use one key at a time and wait for responses.

| Key | Action |
|---|---|
| A | Command verified start pulses once after connection |
| O | Open empty fingers (960 us) and wait one second |
| 1 / 2 / 3 | Red / green / blue |
| Click cube | Select if more than one matches. One eligible cube selects itself |
| K | Check whole route with no motion. Look for PLAN OK in PowerShell |
| H | Visit both hover points for 2.5 seconds each, then return, no grip |
| P | Pick once, place to right, release, lift, return |
| ! or Esc | Request stop and exit; current grip stays commanded |
| Q | Quit; also requests stop if busy |

After H, wait for CYCLE DONE, check the crosshair again and reselect if needed.
Use P only after checking both clearances. The arm could hide targets during
motion; coordinates are frozen for the cycle. A stable box is required for
eight frames. Targets within 55 mm of the drop are excluded. The program
does not sense whether a cube was actually held, or whether the destination
is empty. Remove each placed cube before another cycle. No obstacle avoidance
or automatic stacking. Serial stop is not a hardware emergency stop. After
an interruption inspect and support the arm, re-establish a known pose
and restart. Do not send another pickup while holding a cube.

## 6. Geometry and adjustments
Default drop center: (+135,+100) mm, change drop_mm in settings.json.
The first pickup to try is (-80,150). The arm checks both columns and transfer
before moving. PLAN failures can mean excessive radius, low starting pose,
wrong elbow limits, or no continuous near-vertical approach. Try moving the
cube toward the example. The picking workspace is smaller than free MOVE.
A home pose must keep the modeled tool at least 45 mm above the table.
The planner tries vertical first, then up to 35 degrees either side.
Approach and withdrawal use six steps per column with constant pitch and joint
interpolation between steps. The carry path uses synchronized joint motion.
It samples table, pedestal axis, pulse limits and tool height; it does not
model full link thickness, camera, cables, base width or other obstacles.

The nominal 12.5 mm grasp height includes a -10 mm pickup correction,
so the corrected grasp target is 2.5 mm. Release height is 14.5 mm.
The pickup and drop hover heights are 72.5 mm and 74.5 mm. The 8 mm
closed-tip correction in ArmConfig.h is applied during planning.

The demo uses pickup offsets of +10 mm X and +20 mm Y. An additional
rightward X correction ramps from 0 mm at X=0 to 12.5 mm at X=88 mm
and is capped beyond that. These are setup-specific values in Cycle.h.
The drop target is set separately in settings.json.
The same joints are used just before closing; the jaws shorten on opening.
Open-jaw geometry and how far the cube seats between the fingers need a
physical test. If it misses, record cube XY, actual finger clearance before
CLOSE, and printed pick/drop pitch. Do not change the camera map for a Z error.
C15 close=1340 us. Arduino changes require re-upload; Python settings require
restart. The pose readout is commanded, not encoder feedback.

Manual diagnostics at 115200 baud, Newline (Python disconnected):
PING, STATUS, HELP, ARM, OPEN, CLOSE, MOVE, CHECK remain available.
PLAN -80 150 135 100 checks from the current pose. Before ARM, PLAN assumes
the upright reference, not the configured Python home. HOVER and PICK take
the same four coordinates and require ARM and OPEN. During an automatic cycle
only ! is accepted. Do not paste multiple commands at once.
