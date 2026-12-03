# Final diagonal-only sketch

Extract the folder and open `quadruped_diagonal_final.ino`. Keep both `.h` files beside it. Install **Adafruit PWM Servo Driver Library** and its dependencies. Select **Arduino Uno**. Set Serial Monitor to **9600 baud**. Newline, CR or no-line-ending settings are accepted.

This version includes runnable assembly defaults; no dimensions are left unset and there is no manual confirmation required to run. It does not establish that the unmeasured assembly defaults match your robot. A sampled foot-workspace check runs automatically before motor outputs may be enabled. Normal startup leaves the eight outputs disabled until D, U or a leg test is requested.

## Commands

| Command | Action |
|---|---|
| `D` | Activate calibrated home, or controlled stop: lower feet then return home |
| `U` | Alternate LEFT_FRONT+RIGHT_REAR, then RIGHT_FRONT+LEFT_REAR |
| `0` | One complete LEFT_REAR leg test |
| `1` | One complete LEFT_FRONT leg test |
| `2` | One complete RIGHT_FRONT leg test |
| `3` | One complete RIGHT_REAR leg test |

No crawl, sitting, handshake, all-90 command or separate joint gestures are included. Each leg test lifts and swings forward, makes a backward stance stroke, then lifts and returns home. The other three legs retain their home commands. Wait for completion before the next test. D can interrupt a test or walking and returns toward home. U sent repeatedly during walking does not restart it. Commands are case sensitive.

## Your preserved home calibration

Order is LEFT_REAR, LEFT_FRONT, RIGHT_FRONT, RIGHT_REAR.

```cpp
HOME_HIP_SERVO_DEGREES  = {130, 130, 68, 35};
HOME_KNEE_SERVO_DEGREES = {90, 100, 95, 68};
HIP_CHANNEL           = {9, 10, 11, 6};
KNEE_CHANNEL          = {3, 5, 7, 8};
```

At home, the output pulse widths match the old integer 544–2400 microsecond mapping. Actual initial shaft positions are not measured, so first activation can jump to home. If the shorter coupler was installed after these home values were calibrated, the same commands may correspond to a different physical pose.

## Geometry used

| Setting | Value | Basis |
|---|---:|---|
| Thigh length | 132 mm | Your reported measurement |
| Shin length | 120 mm | Your reported measurement |
| Home foot forward/down | 2 / 195 mm | Your approximate reported standing position |
| Servo crank radius AB | 25 mm | Your reported measurement |
| Knee rocker radius DC | 30.5 mm | Midpoint of reported 30–31 mm |
| Fixed pivot distance AD | 104.5 mm | Midpoint of reported 104–105 mm |
| Coupler pin spacing BC | 84.5 mm | Midpoint of reported 84–85 mm |
| Rocker side offset | 3 mm in-plane, positive angular side | Assumed midpoint and direction, not confirmed |
| Input assembly branch | -1 | Assumed crank solution, not confirmed |

The thigh direction and the servo-shaft-to-knee-hinge direction are treated as parallel and pointing the same way. The output rocker points opposite the shin with the specified offset. Both leg joint axes are modeled as parallel pitch axes in one vertical plane, with positive knee-bend branch on each leg. Mirrored electrical directions retain the earlier signs. The nominal pulse-to-shaft angular scale remains unmeasured.

Home geometric knee angle comes from leg IK. Linkage rocker home angle is calculated as `home knee angle - 180 degrees + asin(3/30.5)`. The four-bar solver converts each required rocker angle into the servo crank rotation, relative to that home reference. It does not directly equate servo rotation and knee rotation.

These explicit assumptions resolve the remaining unknowns for a runnable implementation, not for a verified physical model. The variables `ROCKER_SIDE_OFFSET_MM`, `ROCKER_OFFSET_SIDE`, `DEFAULT_INPUT_ASSEMBLY_BRANCH`, the per-leg linkage entries and signed command gains are the adjustment points if measured geometry differs. A 3 mm sideways/out-of-plane offset would need a different geometric treatment.

## Timing and coordination

```cpp
HALF_STEP_DISTANCE_MM = 6.0f;         // total span 12 mm
FOOT_CLEARANCE_MM = 3.0f;             // small modeled lift for the shortened linkage
DIAGONAL_STEP_DURATION_MS = 1400;
FOUR_FEET_CONTACT_PAUSE_MS = 150;
SERVO_UPDATE_INTERVAL_MS = 20;
INDIVIDUAL_TEST_DURATION_MS = 1600;   // per stroke; complete test about 4.8 s
```

The swing pair follows a smooth lifted foot path; the other pair moves backward relative to the hips at modeled floor height. IK coordinates the hip and physical knee; four-bar geometry then coordinates the knee servo. Every leg shares the same time fraction. The first half-step starts from neutral with half the normal span; there is no separate staggered-stance preparation. The motion is intended as smooth bursts separated by all-feet-down pauses, not continuous constant body speed.

The small clearance was chosen because shortening the coupler limits feasible knee travel. Increasing it can make the linkage unreachable or near a toggle. Startup samples the requested envelope, and each frame is validated before any target from that frame is written. This does not measure force, grip or balance. The 0–180 software bounds are not established mechanical clearances.

## First use

Support the chassis with feet clear. Upload, open Serial Monitor at 9600, and check for `CHECK PASS` and `READY`. Send D and wait for `HOME COMPLETE`. Run 0,1,2,3 individually before U. If a leg moves in an unexpected direction, stop with D; the assumed branch, signed mapping or plane does not match the assembly. D is a controlled pose command, not an immediate power cut. Returning all feet home while they are commanded down can cause foot sliding or body adjustment; no additional repositioning footsteps are included.

Even with correct kinematics, alternating two-foot support can tip a robot. Actual operation, loaded servo tracking and balance are not verified here. Bluetooth disconnect does not stop U automatically.

## Wiring

PCA9685 SDA=A4, SCL=A5, logic VCC=5V; external suitable servo supply on V+, with common grounds. Optional HC-05 TXD=D10; D11 goes through a divider/level shift to HC-05 RXD. Both UART links use 9600 baud. Serial Monitor does not require the HC-05 to be connected.

## Verification

Independent numerical checks passed on 23,432 four-leg frames covering 100 diagonal cycles, all individual-leg tests and sampled controlled-stop paths. IK/FK recovery, linkage closure, configured angle bounds, preserved home pulses and pair synchronization passed. An additional 448 closure checks passed at reported length/offset-range corners under the same assumed in-plane alignment. These are mathematical checks, not execution of compiled firmware or physical robot tests.

An Arduino Uno compile was attempted. Windows refused to launch the AVR compiler with `Illegal System DLL Relocation` before compilation ran. Compilation is therefore not verified in this environment. See `verification.txt` for the full check record.
