# Offline turret lab

Double-click **Run.cmd** with JDK 21 on PATH. It compiles the desktop model and the real TeamCode TurretTracker. No Android SDK, network connection or robot is required.

| Input | Effect |
|---|---|
| W A S D | Field-relative motion |
| Q E | Chassis rotation |
| Click or drag | Move a single synthetic tag |
| 1 through 4 | Choose a red or blue example tag |
| C / T | Cover camera / toggle tracking |
| L | Cycle 0, 60, 120 and 180 ms of simulated camera delay |
| Space / R | Pause or resume / reset |

The lab pauses on focus loss. The yellow bar marks chassis forward. The mint line shows turret direction. The dashed line points to a visible tag.

## Three experiments

1. Let the default target settle. Strafe with A and D until the travel limit appears. Turn the chassis toward the target to recover.
2. Press C and move the target. After the delayed frames clear, the command should hold. Press C again with the tag in view to recover.
3. Repeat with L at different delays. Compare measured error with the direction line while moving.

## Model boundaries

The square practice field and movable markers are illustrative. No official field coordinates, tag decoding, full TeleOp, odometry, camera pitch, physical servo calibration or ball physics are simulated. The model uses a 20 ms step, 60 degree horizontal view, 8 inch minimum range and an assumed linear mapping from 0.4–0.6 to ±10 degrees. The controller runs independently of the real robot enable flag. The displayed distance is ground truth.

[TeamCode map](../../TeamCode/README.md)
