# Test checklist for when we're back

None of the new code has run on the robot yet. Go in order: later tests depend on earlier
ones. Tick a box only after seeing it work. Write failures in the notes at the bottom.

## 1. Setup
- [ ] Get the latest `Testing` branch and install it on the robot (no build errors)
- [ ] Charge all batteries
- [ ] Robot configuration names: `frontLeft`, `frontRight` (servos), `backLeft`, `backRight`,
      `intake`, `launcher`, `guider`, `Webcam 1`, `imu`
- [ ] Encoder cables plugged in for both drive motors and the launcher
- [ ] Camera mounted firmly, upright, facing the same way as the launcher

## 2. Parts, with the wheels off the ground
- [ ] `Back Wheels Test` and `Drive Forward Test`: wheels turn the correct way
- [ ] `Intake Test`: pulls pieces in
- [ ] `Servo Test`: front servos move correctly and do not strain
- [ ] `Guider Test`: feeds toward the launcher
- [ ] `Launcher Test`: spins the correct way and shows a speed (not 0)

- [ ] `Pre-Match Check`: no missing parts; with wheels off the ground, A shows OK for both
      drive motors and the launcher, and the intake and feeder move
- [ ] Unplug one encoder cable: `Pre-Match Check` reports it. Plug it back in

## 3. Camera (`Camera Check`)
- [ ] Shows STREAMING and FPS above 0
- [ ] Sees our cell with the RED setting and again with BLUE
- [ ] D-pad up (cell up) or down (cell down) shows a camera angle; enter it in
      `HiveReader.CAMERA_PITCH_DEGREES` and reinstall
- [ ] Cell reads near 59.5 in. when up and 36.6 in. when down (lens height is assumed 12 in.;
      if off by more than 5 in., measure it, enter it and calibrate again)
- [ ] Correct verdict 20 of 20 tips, also from a few inches off the usual spot
- [ ] Unplug the camera and reopen: it says the camera is not found. Plug it back in.

## 4. Driving (`Drive Calibration`)
- [ ] A: drive 1 second, measure inches, note ticks. Set `INCHES_PER_SECOND` and
      `TICKS_PER_INCH` (ticks divided by inches) in `AutoDrive`
- [ ] B: turn 1 second, measure degrees. Set `DEGREES_PER_SECOND`
- [ ] Turning the robot left by hand makes "Heading" go up by the same angle

## 5. Launcher
- [ ] Find the speed that scores from the usual spot
      (`RobotHardware.LAUNCHER_VELOCITY`)
- [ ] 4 shots in a row: write down the speed of each and where it lands
- [ ] If speed swings or recovers slowly: `Launcher PIDF Tuner`, copy the numbers into
      `RobotHardware` and set `USE_CUSTOM_PIDF = true`
- [ ] Repeat on a used battery

## 6. TeleOp (each driver tests their own)
- [ ] `Basic TeleOp`, `Tank TeleOp`, `Denver TeleOp`: every button does what the driver expects
- [ ] Feeding is blocked until the launcher is at speed, and the controller rumbles when ready
- [ ] Holding D-pad right overrides the block
- [ ] D-pad up/down changes launcher speed by 25
- [ ] Cycle time on the screen counts one cycle per group of shots; note each driver's average
- [ ] Rumbles at 60 s (flowers open) and 100 s (go park)
- [ ] Denver only: choose alliance before start, hold B to aim at the upward cell, Y slow mode
- [ ] Denver only: aiming does not undo the driver's speed change

## 7. Autonomous (`BIOBUZZ Auto`), one step at a time
Every menu choice must be set again each run. Camera, gyro and encoders start off.
- [ ] Menu: each button changes its line; the camera check line shows a verdict
- [ ] `LEAVE_ONLY`, 10 runs
- [ ] `LEAVE_AND_PARK`: ends in our loading zone
- [ ] Repeat with gyro on, then encoders on; keep whichever is more accurate
- [ ] `FIRST_SHOT`, camera off: 4 of 4 pieces score
- [ ] `FIRST_SHOT`, camera on, cell up and then cell down
- [ ] Both alliances and both start sides
- [ ] `FLOWER_CYCLE` and `FULL_PLAN` only after `FIRST_SHOT` works 9 of 10. Their distances
      are guesses; check the intake can reach into a flower
- [ ] Finishes inside 30 seconds and never crosses into the other side

## 8. Before the qualifier (January 10)
- [ ] Full practice matches with each driver
- [ ] Choose the auto plan we trust (at least 9 of 10)
- [ ] Spare battery, camera cable and parts packed
- [ ] No code changes after January 8

## Notes
| Date | Test | What happened | Fixed? |
|------|------|---------------|--------|
|      |      |               |        |
