# Team 38161: BIOBUZZ code roadmap

Updated December 26, 2026. "Built" means it compiles. Nothing is "done" until it has been
tested on the robot.

## What matters most
An analysis of 8,000+ matches on FTCScout (November 2026) found that about 97% of the gap
between top and average alliances comes from the HIVE: https://youtu.be/qs1QseTQ1W4
Top alliances averaged 22.5 auto points from HIVE scoring against 4.4, and 97 against 32 in
TeleOp. Parking is about equal for both, and flowers averaged almost nothing.
So: **shoot accurately, then shoot faster.** Check the current Competition Manual and Team
Updates before relying on any rule here.

## Phases
Do them in order. Move on only when the "ready when" line is true.

| # | Work | Code | Status | Ready when |
|---|------|------|--------|------------|
| 1 | Camera works and reads the HIVE tilt | `HiveReader`, `HiveMath`, `Camera Check` | Built, needs calibration | Right verdict 20/20, up and down, from HOME |
| 2 | Drive accurately | `AutoDrive`, `Drive Calibration` | Built, needs calibration | Ends within a few inches, 10/10 |
| 3 | Shoot the 4 preloads in auto | `BiobuzzAuto` FIRST_SHOT, `Launcher PIDF Tuner` | Built, needs tuning | 4/4 POLLEN in the CELL, 9 runs of 10 |
| 4 | Pre-match check and clean OpMode list | new `PreMatchCheck`: battery, motors, servos, camera | Not started | Run before every match |
| 5 | Faster TeleOp cycles | cycle timer on telemetry, one-button aim + spin up + feed | Not started | Cycle time measured and falling |
| 6 | Faster launcher recovery | bang-bang spin-up plus feedforward, if PIDF is not enough | Not started | No slowdown between the 4 shots |
| 7 | Never carry more than 4 | distance/color sensor or intake motor current | Needs hardware decision | Intake stops itself |
| 8 | Longer auto (more TIPS) | odometry (goBILDA Pinpoint), then path following | Needs hardware decision | FLOWER_CYCLE works 8 runs of 10 |
| 9 | Endgame | PARK every match; FLOWER/GARDEN only if practice shows time | Partly built (rumbles) | Park 10/10 |

## Phase 1 calibration (do this first)
1. Mount the camera firmly. Measure lens height and upward tilt; enter
   `CAMERA_HEIGHT_INCHES` and `CAMERA_PITCH_DEGREES` in `HiveReader`.
2. Put the robot at HOME. Run `Camera Check`.
3. With our near CELL up press D-pad up; tip it down and press D-pad down.
4. Enter the suggested number in `CELL_UP_HEIGHT_INCHES`.
5. Tip the HIVE 20 times and count correct verdicts. Also try it from a few inches off the spot.

The code assumes the camera is upright and faces the same way as the launcher.

## Before every match
- Charged battery, camera cable seated, `Camera Check` shows STREAMING.
- Correct OpMode, alliance, start side and plan selected. Auto defaults to `LEAVE_ONLY` with
  the camera off.
- Driver knows: D-pad right overrides the feed lock.

## What strong teams do
From a BIOBUZZ interview with team 16010, a top-ranked team (https://youtu.be/FqK4_qYN9fA):
a sensor to avoid over-possession, combined with intake current in a state machine;
bang-bang plus feedforward launcher control; odometry with straight-line auto paths; a turret.
A turret and new paths are big changes. Reliability comes first.

## Known limits of the current code
- Auto is dead reckoning; only optional gyro and encoders correct it.
- There is no sensor to count POLLEN or detect a jam.
- Auto assumes this side's CELL is up if the camera cannot tell.
