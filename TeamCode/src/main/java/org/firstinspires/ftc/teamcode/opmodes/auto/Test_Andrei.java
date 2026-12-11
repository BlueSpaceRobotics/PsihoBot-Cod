package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath2", group = "Autonomous2")
public class Test_Andrei extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(56.1211, 22.8006, 180);
    private final Pose point2 = poseFactory.of(21.9203, 110.9447, -83.4389);
    private final Pose point2Control1 = poseFactory.of(6.045, 72.3563, 0);
    private final Pose point2Control2 = poseFactory.of(0.0409, 0, 0);
    private final Pose point2Control3 = poseFactory.of(33.8311, 7.3868, 0);
    private final Pose point3 = poseFactory.of(118.9584, 126.286, -148.9732);
    private final Pose point3Control1 = poseFactory.of(101.6282, 133.9921, 0);
    private final Pose point3Control2 = poseFactory.of(5.2139, 137.9849, 0);
    private final Pose point3Control3 = poseFactory.of(59.3492, 90.4312, 0);
    private final Pose point4 = poseFactory.of(126.6955, 20.1235, 105.5756);
    private final Pose point4Control1 = poseFactory.of(134.6537, 9.0083, 0);
    private final Pose point4Control2 = poseFactory.of(127.1075, 16.0342, 0);
    private final Pose point4Control3 = poseFactory.of(101.5624, 110.2884, 0);
    private final Pose point5 = poseFactory.of(55.9817, 7.7303, -0.8157);
    private final Pose point5Control1 = poseFactory.of(74.0313, 40.6881, 0);
    private final Pose point5Control2 = poseFactory.of(137.0207, 95.5453, 0);
    private final Pose point5Control3 = poseFactory.of(127.4415, 6.7129, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2Control2, point2Control3, point2).reverseTangent();
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3Control2, point3Control3, point3).reverseTangent();
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4Control2, point4Control3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5Control2, point5Control3, point5).reverseTangent();
    }
}

