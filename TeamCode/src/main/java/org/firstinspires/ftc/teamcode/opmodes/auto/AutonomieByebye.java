package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.ByebyeConfig;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.FieldMath;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.GoalVision;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.ShootingMechanism;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.ShootingMechanism.TransferMode;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Autonom: mergi la poziția de tragere, aruncă preload-ul, apoi repetă
 * (colectează -> întoarce-te -> aruncă) cu pozitiile și timpii din ByebyeConfig.
 * <p>
 * Alianța se alege în init: X = BLUE, B = RED. Coordonatele din ByebyeConfig
 * sunt pentru BLUE și se oglindesc pentru RED.
 */
@Autonomous(name = "Byebye Auto", group = "Autonomous")
public class AutonomieByebye extends LinearOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private List<LynxModule> hubs;
    private Follower follower;
    private ShootingMechanism shoot;
    private GoalVision vision;

    private boolean red = false;
    private double goalDistanceIn = Double.NaN;

    @Override
    public void runOpMode() {
        this.initHardware();

        while (!isStarted() && !isStopRequested()) {
            this.initLoop();
        }

        if (isStopRequested()) return;

        red = this.isRed();
        follower.setPose(this.startPose());
        Scheduler.reset();
        schedule(this.createRoutine());

        while (opModeIsActive()) {
            this.clearCaches();
            vision.update();
            this.updateGoalDistance();
            follower.update();
            Scheduler.execute();
            shoot.update();
            this.sendTelemetry();
        }

        shoot.stop();
        vision.stop();
        follower.stop();
    }

    // ---------- Init ----------

    private void initHardware() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        telemetry.setMsTransmissionInterval(100);

        shoot = new ShootingMechanism(hardwareMap);
        vision = new GoalVision(hardwareMap);
        vision.start();
        follower = Constants.create(hardwareMap);
        Scheduler.reset();
    }

    // Alegerea alianței și afișarea pozei de start
    private void initLoop() {
        this.clearCaches();
        if (gamepad1.x) vision.setAlliance(GoalVision.Alliance.BLUE);
        if (gamepad1.b) vision.setAlliance(GoalVision.Alliance.RED);
        vision.update();
        red = this.isRed();
        follower.setPose(this.startPose());

        telemetry.addData("Alliance (X = BLUE, B = RED)", vision.getAlliance());
        telemetry.addData("Start pose (in, deg)", "%.1f, %.1f, %.1f", ByebyeConfig.startX(red), ByebyeConfig.startY(red), ByebyeConfig.startHeadingDeg(red));
        telemetry.addData("Limelight", !vision.isConnected() ? "MISSING" : vision.goalVisible ? this.goalText(", dist ") : "no alliance tags");
        telemetry.addData("Preload balls", ByebyeConfig.AUTO_PRELOAD_BALLS);
        telemetry.addData("Cycles / balls per cycle", "%d / %d", ByebyeConfig.AUTO_CYCLES, ByebyeConfig.AUTO_CYCLE_BALLS);
        telemetry.update();

        sleep(20);
    }

    // ---------- Rutina ----------

    private Command createRoutine() {
        List<Command> steps = new ArrayList<>();
        Pose start = this.startPose();
        Pose shootPose = this.mirroredPose(ByebyeConfig.AUTO_SHOOT_X, ByebyeConfig.AUTO_SHOOT_Y, ByebyeConfig.AUTO_SHOOT_HEADING_DEG);

        // Preload: mergi la poziția de tragere (dacă nu ești deja acolo) și aruncă
        if (Math.hypot(start.x() - shootPose.x(), start.y() - shootPose.y()) >= 1.0) {
            steps.add(follow(follower, this.path(start, shootPose)));
        }
        steps.add(this.shootCommand(ByebyeConfig.AUTO_PRELOAD_BALLS));

        // Cicluri: colectează, întoarce-te, aruncă
        int spots = Math.min(ByebyeConfig.AUTO_BALL_X.length, Math.min(ByebyeConfig.AUTO_BALL_Y.length, ByebyeConfig.AUTO_BALL_HEADING_DEG.length));

        for (int cycle = 0; cycle < ByebyeConfig.AUTO_CYCLES && spots > 0; cycle++) {
            int i = cycle % spots;
            Pose ballPose = this.mirroredPose(ByebyeConfig.AUTO_BALL_X[i], ByebyeConfig.AUTO_BALL_Y[i], ByebyeConfig.AUTO_BALL_HEADING_DEG[i]);

            steps.add(this.followWithIntake(this.path(shootPose, ballPose)));
            steps.add(follow(follower, this.path(ballPose, shootPose)));
            steps.add(this.shootCommand(ByebyeConfig.AUTO_CYCLE_BALLS));
        }

        // La final oprește volanta și transferul
        steps.add(new CommandBuilder().setStart(() -> {
            shoot.setTargetRpm(0);
            shoot.setTransferMode(TransferMode.OFF);
        }));

        return sequential(steps.toArray(new Command[0]));
    }

    // Așteaptă turația; dacă encoderul dă fault, folosește fallback-ul open-loop.
    private Command shootCommand(int balls) {
        return sequential(this.spinUpCommand(),
                Commands.conditional(() -> shoot.isAtSpeed() || shoot.hasEncoderFault(),
                        this.feedCommand(balls), Commands.instant(() -> {
                })));
    }

    // Gata când volanta e la turație sau când expiră timpul
    private Command spinUpCommand() {
        ElapsedTime timer = new ElapsedTime();
        return new CommandBuilder()
                .setStart(() -> {
                    timer.reset();
                    shoot.setTransferMode(TransferMode.OFF);
                })
                .setExecute(() -> shoot.setShotForDistance(Double.isNaN(goalDistanceIn) ? ByebyeConfig.AUTO_FALLBACK_DISTANCE_IN : goalDistanceIn, true))
                .setDone(() -> shoot.isAtSpeed() || shoot.hasEncoderFault()
                        || timer.milliseconds() >= ByebyeConfig.AUTO_SPINUP_TIMEOUT_MS);
    }

    // Rulează transferul un timp proporțional cu numărul de bile
    private Command feedCommand(int balls) {
        ElapsedTime timer = new ElapsedTime();
        return new CommandBuilder()
                .setStart(() -> {
                    timer.reset();
                    shoot.setTransferMode(TransferMode.FEED);
                })
                .setDone(() -> timer.milliseconds() >= Math.max(1, balls) * ByebyeConfig.AUTO_FEED_PER_BALL_MS)
                .setEnd(end -> shoot.setTransferMode(TransferMode.OFF));
    }

    // Urmează traseul cu intake-ul pornit; îl oprește cât timp senzorul vede o bilă
    private Command followWithIntake(Path path) {
        return new CommandBuilder()
                .setStart(() -> {
                    // RAMP_POS_B is the lowered position used to collect game pieces.
                    shoot.setRampDeployed(true);
                    shoot.setTransferMode(TransferMode.INTAKE);
                    follower.follow(path);
                })
                .setExecute(() -> {
                    boolean loaded = false;
                    if (ByebyeConfig.TRANSFER_SENSOR_AUTO_STOP) {
                        double distanceMm = shoot.getDistanceMm();
                        loaded = !Double.isNaN(distanceMm) && distanceMm > 0
                                && distanceMm < ByebyeConfig.SENSOR_STOP_MM;
                    }
                    shoot.setTransferMode(loaded ? TransferMode.OFF : TransferMode.INTAKE);
                })
                .setDone(follower::atParametricEnd)
                .setEnd(end -> {
                    shoot.setTransferMode(TransferMode.OFF);
                    shoot.setRampDeployed(false);
                });
    }

    // ---------- Poze ----------

    private Pose startPose() {
        return poseFactory.of(ByebyeConfig.startX(red), ByebyeConfig.startY(red), ByebyeConfig.startHeadingDeg(red));
    }

    // Primește coordonate BLUE și le oglindește dacă suntem RED
    private Pose mirroredPose(double x, double y, double headingDeg) {
        return poseFactory.of(FieldMath.mirrorX(x, red), FieldMath.mirrorY(y, red), FieldMath.mirrorHeadingDeg(headingDeg, red));
    }

    // Linie dreaptă, cu heading-ul constant al destinației
    private Path path(Pose from, Pose to) {
        return Paths.line(from, to).constant(to);
    }

    // ---------- Senzori și telemetrie ----------

    private boolean isRed() {
        return vision.getAlliance() == GoalVision.Alliance.RED;
    }

    private void clearCaches() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    // Filtrează distanța până la țintă
    private void updateGoalDistance() {
        if (!vision.goalVisible) {
            goalDistanceIn = Double.NaN;
        } else if (!Double.isNaN(vision.goalDistanceIn)) {
            goalDistanceIn = Double.isNaN(goalDistanceIn) ? vision.goalDistanceIn : goalDistanceIn + ByebyeConfig.DISTANCE_FILTER_ALPHA * (vision.goalDistanceIn - goalDistanceIn);
        }
    }

    private String goalText(String separator) {
        String distance = vision.has3d ? String.format(Locale.US, "%.1f in", vision.goalDistanceIn) : "no 3D";

        return String.format(Locale.US, "CELL %d (%d tags)%s%s",
                vision.goalCell, vision.goalTagCount, separator, distance);
    }

    private void sendTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Alliance", vision.getAlliance());
        telemetry.addData("Pose (in, deg)", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Following path", follower.following());
        telemetry.addData("Goal distance (in)", "%.1f", goalDistanceIn);
        telemetry.addData("Limelight", vision.goalVisible ? this.goalText(" ") : "no tags");
        telemetry.addData("Flywheel", "target %.0f / actual %.0f rpm  at speed %s",
                shoot.getTargetRpm(), shoot.getMeasuredRpm(), shoot.isAtSpeed());
        telemetry.addData("Flywheel encoder fault", shoot.hasEncoderFault());
        telemetry.addData("Transfer", shoot.getTransferMode());
        telemetry.addData("Hood", "%.2f", shoot.getHood());
        telemetry.addData("Ramp", "%.2f", shoot.getRampPos());
        telemetry.addData("Battery (V)", "%.2f", shoot.getVoltage());
//        telemetry.addData("Algo debug", follower.debug().algorithm()); // Debug pentru informatii multiple
        telemetry.addData("Drivetrain debug", follower.debug().drivetrain());
        telemetry.update();
    }
}
