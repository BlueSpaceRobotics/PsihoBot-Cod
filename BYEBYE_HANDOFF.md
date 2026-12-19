## Current update � odometry replaces vision in Byebye

This supersedes the older targeting, testing and LT notes below. See [current setup and controls](TeamCode/checks/README.md). Local uncommitted changes include BasketAim.java, ByebyeTeleOp, ByebyeConfig, AimChecks and the BEE generator. Keep the new class when transferring changes. The main TeleOp uses a fixed basket relative to the START pose for each alliance. Limelight remains available separately. Manual shooting only. Physical turret outputs remain disabled pending paired calibration and Pinpoint validation. Android build, 80 checks and desktop lab suite passed. No deployment or physical verification.

---

# ByeBye handoff • Team 24155 • 19 December 2026

**Paused at the user's request.** The team will test the physical robot later. Resume offline only when requested. No new deployment, drive attempt or hardware tuning at handoff. The current branch is a release candidate. The 3D adapter compiles. Driving, tracking and shooting in BEE still need runtime verification.

## Where to resume

- Work in `C:\Users\BS-Robotics\StudioProjects\ByebyeFinal`, branch `byebye-final`, HEAD `f61a233` at handoff. Keep the original `Quickstart` checkout separate. Leave `PsihoBot.java` unchanged. The team paused broad refactoring and prefers step-by-step reports after each task.
- Start with the [TeamCode index](TeamCode/README.md), [verification guide](TeamCode/checks/README.md) and [desktop controls and assumptions](tools/simulator/README.md). Robot code is under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Byebye`. Check the live Git status before changing anything.
- **Local only** — this handoff, [BEE generator](tools/bee/generate.py) and `tools/bee/.gitignore` are uncommitted. Generated `tools/bee/teamcode/` is ignored. A fresh clone will lack the adapter unless the generator and ignore file are included. No push performed at handoff.
- Local evidence folder is `C:\Users\BS-Robotics\Documents\Codex\2026-12-19\new-chat\work`. It includes `teamcode-before`, `baseline.log`, `build.log`, `pre.log`, `post.log`, `rc.txt`, simulator screenshots and BEE compile outputs. Keep device logs private. The saved Android build log reports success for an earlier build. It does not identify what is installed now. No fresh suite run at handoff.

## Work already in the branch

| Commit | Scope |
|---|---|
| fc8b2ae | Snapshot of Quickstart TeamCode and build settings |
| e3d2999 | Sensor diagnostics, intake validation and offline tracking checks |
| 1e5b1b6 | Drivable desktop lab using the TeamCode tracker |
| 3126df8 | TeamCode navigation by function and desktop simulations in offline checks |
| f61a233 | BIOBUZZ cluster layout, wider simulated turret, pod drift, flight and RPM model |

`ByebyeTeleOp` is the main entry. Follow `GoalVision` → `TurretTracker` for aiming, `ShotInterpolator` → `FlywheelController` for speed, and `PinpointOdometry` and `IntakeMonitor` for sensor behavior. Use `ByebyeConfig` to check the actual defaults. Keep the old experiments separate. Both autonomous path tests have a null follower factory.

### Offline lab available now

From the repository root with JDK 21, run `.\TeamCode\checks\Verify.ps1` for the offline build and checks, or `.\tools\simulator\Run.cmd` to drive. Neither requires the robot. WASD moves, Q/E turns, 1–4 select tag clusters 30–33 through 42–45, T toggles tracking, Z/X search manually, C covers the camera, L cycles latency, O rebases odometry, G toggles drift, V changes range source and F fires. H tips the selected HIVE. Space pauses and R resets.

The 2D field is approximate. Vision uses delayed visibility with simulated true range. Odometry integrates modeled pods with optional drift. The flight solver estimates RPM and angle with gravity, assumed wheel transfer and chassis velocity. No real calibration, drag, spin, obstacles or official scoring. ±150° is simulated travel only. Do not copy virtual limits or RPM into hardware.

## BEE 3D status and next steps

Installed at `C:\Users\BS-Robotics\Downloads\BEE-windows\BEE`. The app and Garage were inspected. The Garage pointed at another project with zero Java TeleOps. The saved demo profile has multiple mechanisms. The Java bridge currently targets one launcher and intake. The demo has its own aiming logic. No working ByeBye Garage profile or end-to-end match was confirmed.

The Python generator copies ten supporting Java classes and adapts `ByebyeTeleOp` into `ByebyeBee.java`. It strips unavailable dashboard/hub features, changes drive names, maps launcher, intake, optional feeder and sensor_distance, starts blue vision, and leaves hood and turret to BEE. It disables chassis aim assist. Java reads tag telemetry. **Seeing BEE auto-aim does not prove Java drives the turret.** Edit the generator, since rerunning it replaces generated sources. The bundled compiler succeeded and `ByebyeBee.class` was found in the work folder.

Reproduce from the branch root in PowerShell with Python and Java available.

```powershell
$bee = "$HOME/Downloads/BEE-windows/BEE"
$work = "$HOME/Documents/Codex/2026-12-19/new-chat/work/bee-byebye"
python tools/bee/generate.py
if ($LASTEXITCODE) { throw "Generator failed" }
java "$bee/java/RunOpMode.java" --compile-only --home "$bee/java" --work "$work" --teamcode "$PWD/tools/bee/teamcode"
```

When asked to resume, do these in order.

1. Preserve existing profiles. Inspect `%APPDATA%\Godot\app_userdata\ftc_project\data\robots\robot_demo.json`. Duplicate the demo under a distinct name in Garage. Point the copy at the generated teamcode directory and confirm the Java TeleOp is selectable. Verify actual drive names, intake, launcher, feeder, camera, odometry and distance roles against the generated Java. B currently requests the optional feeder. Check whether BEE instead feeds by intake and whether missing range readings inhibit intake.
2. Run on the 3D field. Verify drive signs, stopping, selected alliance and visible IDs, pod changes, launcher spin and actual ball release. Check the app's last_run.log and logs/godot.log if available. Determine whether BEE exposes a Java-controllable yaw actuator and whether the camera follows the turret. Chassis-fixed and turret-mounted cameras need different error calculations. Label native aiming honestly if Java cannot control it.
3. **Pending speed request** — the user wants continuous tracking with at most one second delay. No speed change or timing validation was completed. Measure first response and settling separately from first usable frame. Test both directions, large offsets, near limits, moving robot, lost tag and reacquisition. Log timestamps, error and overshoot. For a repeatable proposed settling criterion use ±2° sustained for 100 ms. Report unreachable or invisible targets separately. Check the desktop tracker rate cap as well as camera latency. Tune simulation independently of the real paired servos.

## Physical evidence and tests for the team

Driver Station photos show configured ports. Physical wiring and servo alignment still need confirmation.

| Device | Evidence and open question |
|---|---|
| gearboxl | Expansion Hub module 2 servo 2, horizontal left |
| gearboxr | Control Hub module 173 servo 0, horizontal right |
| UnghiServo | Vertical outtake angle only. The horizontal pair likely shares one ring. |
| pinpoint | Module 2 I2C bus 0 in post.log. Driver Station showed FAULT_BAD_READ. |
| senzorDistanta | REV 2M, module 173 I2C bus 2 in post.log. Driver Station reported communication errors. |
| Limelight 3A | Mounted on outtake, upside-down stream, pipeline 0, 36h11, Full 3D enabled in photo. Preview once showed no fresh tags and frame age -1. |
| Flywheel | Encoder reported connected. 28 ticks per flywheel revolution is an unverified default. Gear ratio unknown. |

SDK device creation alone does not establish healthy I2C reads. The two sensors appear on different hubs and buses. No common cause established. One photo showed an OpModeRegistrar error. If it returns, save the full SDKOpModeRegistrar exception and its cause. Record the installed revision before comparing results.

1. **Power off before touching wiring.** Check actual hub ports, plugs and active configuration. Then run Byebye Gearbox + Odometry Check stationary until READY. If warnings persist, capture exact messages and stop relying on those sensors. When healthy, zero with A before each measured move. Check 100 cm forward, 50 cm left, 90° counterclockwise and distance targets at 100 and 300 mm. Record both raw pod counts and measured pose.
2. **Byebye Aim Preview first.** Select the correct alliance with X or B. Verify IDs, fresh frame ages, left/right sign, distance against a tape measure and hold on camera loss. One camera screenshot warned of 80.550 mm versus 165.100 mm map size. Verify the actual field tag and matching map before trusting distance. Check mount pitch and near/far visibility. The preview's assumed 30° needs measurement.
3. **Keep ENABLE_TURRET false.** No safe paired center, sign or travel has been established. Never arm a single servo against the coupled ring. A first command of 0.500 can jump. Follow the calibration OpMode's mechanical disengagement warnings. Verify both drives independently when disengaged, then matched poses and cable slack before enabling paired movement. If disengagement is unavailable, stay in preview.
4. **Unloaded Byebye test in a clear area.** Check drive and stop, then Y intake cancellation, ball detection and invalid samples. LT can turn the chassis and start the flywheel. Verify ticks per actual wheel revolution before tuning. Only after calibration test measured RPM, recovery and shot table at marked distances. Record video or telemetry with battery voltage, range, target and actual RPM, and landing error.

The user will handle real-world tests. No automatic deployment or live driving is requested while paused.

