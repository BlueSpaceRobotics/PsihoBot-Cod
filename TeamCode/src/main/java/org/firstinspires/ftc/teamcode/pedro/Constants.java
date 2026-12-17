package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.ByebyeConfig;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(ByebyeConfig.FRONT_LEFT_MOTOR);
        c.frontRightName.set(ByebyeConfig.FRONT_RIGHT_MOTOR);
        c.backLeftName.set(ByebyeConfig.BACK_LEFT_MOTOR);
        c.backRightName.set(ByebyeConfig.BACK_RIGHT_MOTOR);
        c.frontLeftDirection.set(ByebyeConfig.FRONT_LEFT_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(ByebyeConfig.FRONT_RIGHT_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(ByebyeConfig.BACK_LEFT_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(ByebyeConfig.BACK_RIGHT_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(ByebyeConfig.PINPOINT);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(ByebyeConfig.PINPOINT_X_POD_OFFSET_IN);
        c.yPodOffset.set(ByebyeConfig.PINPOINT_Y_POD_OFFSET_IN);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.19805303183500192);
                Controller secondaryTranslationalForward = Controller.proportional(0.07317530318855704);
                Controller primaryTranslationalLateral = Controller.proportional(0.2528846641325726);
                Controller secondaryTranslationalLateral = Controller.proportional(0.09343412619431077);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017916194839317237));
                c.brake.set(Controller.proportionalFeedforward(0.015228765613419652));

                c.headingFeedback.set(Controller.proportional(3.6964577451507674));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04037464417525386, 0.010043895347881285));

                c.linearBrakeCoefficients.set(Matrix.diag(0.014703539437243151, 0.08582092067294333));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.003809575569925633, 0.0015644712349803728));

                c.maxAchievableForwardVelocity.set(59.903316784409654);
                c.maxAchievableStrafeVelocity.set(47.911612597659165);
                c.naturalForwardDeceleration.set(39.377221213630186);
                c.naturalStrafeDeceleration.set(52.86629966355855);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
