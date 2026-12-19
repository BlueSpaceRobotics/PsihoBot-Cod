# ByeBye BIOBUZZ flight lab

Double-click **Run.cmd** with JDK 21 on PATH. The desktop app uses TeamCode TurretTracker, with the input gain adapted to the wider virtual range. No robot connection or Android SDK is needed. The simulation pauses on focus loss.

| Key | Action |
|---|---|
| WASD, Q/E | Drive field-relative and turn |
| 1 to 4, or click a CELL | Select clusters 30–33, 34–37, 38–41 or 42–45 |
| H | Toggle which CELL is raised on the selected HIVE |
| Z/X, T | Sweep turret or toggle tracking |
| C, L, [ and ] | Cover camera, cycle delay, adjust pitch |
| O, G | Rebase odometry at current pose, toggle drift |
| V, F | Switch shot range source, fire one simulated ball |
| Space, R | Pause/resume, reset |

## Experiments

1. Wait until actual RPM matches target and the camera reports On target. Press F. Strafe while firing again to see the effect of inherited velocity.
2. Hold Q or E and watch the turret compensate until it reaches its limit. Use Z/X to search if the chosen cluster leaves view.
3. Press C. After the queued frames clear, the turret holds. V selects odometry range even without vision. This does not restore visual steering.
4. Drive a square. Compare the amber estimated outline against the chassis, then O to zero the error. G disables new drift.
5. Tip a HIVE with H and choose the raised CELL. Try different lens angles and latencies.

## Scope and assumptions

The [FIRST manual](https://ftc-resources.firstinspires.org/ftc/game/manual?fid=71b3f40c-229b-4af1-a51a-08adafb29597#page=69) supplies nominal frame footprint, HIVE spacing and opening heights. FTC SDK 12 AprilTagGameDatabase supplies the four local lateral offsets. This overhead practice layout places CELL centers symmetrically around the pivot. It omits structural collisions, occlusion, other scoring elements and official scoring. Tipping is manual. Symbols are not printable tags. Visibility uses a 60 by 46 degree camera, estimated tag heights and ideal geometry to recover cluster center. Vision range is ground truth gated by a delayed detection.

Coordinates are inches right/down from the upper left. Clockwise heading starts at screen up. Two virtual wheel increments use Byebye offsets and optional synthetic scale and heading errors. The model assumes a 300 degree sweep and uses no physical servo settings.

The side view uses gravity only and a 59.55 inch horizontal goal plane. The ideal solver chooses an apex and solves stationary launch speed and angle. The ball inherits chassis velocity without lead compensation. A descending pass within 6 inches counts as inside. The BEE demo defaults of 14.5 inch release height, 3.78 inch wheel and assumed 0.5 speed transfer are illustrative. No drag, spin, bouncing or real RPM calibration. Never copy these setpoints into a real robot without measurements.

[TeamCode map](../../TeamCode/README.md)
