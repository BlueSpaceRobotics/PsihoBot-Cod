# ByeBye · Team 24155

[Launch the simulator](../tools/simulator/README.md) · [Verification and field tests](checks/README.md) · [SDK documentation](../README.md)

## Competition TeleOp

| Area | Source |
|---|---|
| Entry point and controls | [ByebyeTeleOp](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/ByebyeTeleOp.java) · [ButtonEdge](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/ButtonEdge.java) |
| Parameters | [ByebyeConfig](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/ByebyeConfig.java) |
| Drivetrain | [MecanumDrivePetru](src/main/java/org/firstinspires/ftc/teamcode/subsystems/MecanumDrivePetru.java) |
| Camera and targeting | [GoalVision](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/GoalVision.java) · [TurretTracker](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/TurretTracker.java) |
| Shooter | [FlywheelController](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/FlywheelController.java) · [PidfController](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/PidfController.java) · [ShotInterpolator](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/ShotInterpolator.java) |
| Sensors | [PinpointOdometry](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/PinpointOdometry.java) · [IntakeMonitor](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/IntakeMonitor.java) |
| Shared helpers | [Hardware wrappers](src/main/java/org/firstinspires/ftc/teamcode/util/) |

## Driver Station tools

| Purpose | OpMode | Hardware behavior |
|---|---|---|
| Preview tag tracking | [Aim Preview](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/AimPreview.java) | Simulates turret commands |
| Check sensors | [Gearbox + Odometry Check](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/GearboxOdometryCheck.java) | Resets Pinpoint and reads sensors |
| Measure gearbox poses | [Gearbox Calibration](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/GearboxCalibration.java) | Can move servos. Never arm single mode with coupled gears. |
| Measure shooter response | [Outtake Tuner](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/OuttakeTuner.java) | Can spin flywheel |

## Separate projects and experiments

[Older Byebye](src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye/ByebyeOld.java) · [Other TeleOps](src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/) · [Pedro tuning](src/main/java/org/firstinspires/ftc/teamcode/pedro/) · [Path experiments](src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/)

The path experiments currently use a null follower factory. Keep them off the robot until repaired.
