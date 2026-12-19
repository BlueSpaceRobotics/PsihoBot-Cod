# Byebye release candidate

Run `./TeamCode/checks/Verify.ps1` from the repository root in PowerShell with JDK 21 on PATH. The script builds locally and runs AimChecks against the compiled classes. It never installs the APK.

The simulated turret uses a linear model. It cannot verify the actual servos, cable clearance, vision latency or Pinpoint calibration.

## Field checks before release

1. Gearbox + Odometry Check. Wait stationary for READY. Verify both pod counts change on their respective axes. Reset the display with A before each measured move. Compare 100 cm forward, 50 cm left and a 90 degree counterclockwise turn with telemetry. Check distance readings at 100 and 300 mm. Investigate I2C warnings before using intake auto-stop.
2. Aim Preview. Verify pipeline 0, correct alliance IDs, horizontal error sign and measured ranges. Cover the camera to confirm the virtual command holds. Verify camera pitch and the tag-to-goal offset against real field measurements.
3. Byebye. With the robot unloaded and clear, verify controls and current telemetry. Confirm intake stops on a ball and invalid samples. A finite out-of-range reading can look like empty space. Use Y to cancel intake. LT can rotate the chassis and start the flywheel.
4. Keep ENABLE_TURRET false until the two drives have measured matching poses and cable-safe travel. Never arm single-servo calibration while mechanically coupled. Confirm ticks per flywheel revolution and tune shot table before relying on RPM or readiness.
5. Autonomous is outside this TeleOp release. Both path tests still depend on a null follower factory. Do not run them.
