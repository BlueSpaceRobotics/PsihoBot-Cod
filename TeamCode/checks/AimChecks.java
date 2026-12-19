import org.firstinspires.ftc.teamcode.subsystems.Byebye.*;

public class AimChecks {
    private static int passed;
    private static void check(boolean ok) {
        if (!ok) throw new AssertionError("Failed check " + (passed + 1));
        passed++;
    }

    public static void main(String[] args) {
        for (double yaw : new double[]{0, Math.PI}) {
            BasketAim a = new BasketAim();
            a.start(true, 0, 0, yaw, 60, 0);
            double sign = Math.cos(yaw);
            a.update(1000,true,0,0,yaw,false,10,20);
            check(a.update(1020,true,0,0,yaw,false,10,20) && a.command == 0);
            check(a.update(1040,true,0,-5*sign,yaw,false,10,20) && a.command > 0);
            check(a.output(new double[]{.3,.5,.7},10) < .5);
            check(a.output(new double[]{.7,.5,.3},10) > .5);
            double held = a.command;
            check(!a.update(1060,true,0,5*sign,yaw,true,10,20) && a.command == held);
            check(a.update(1080,true,0,30*sign,yaw,false,10,20) && a.command > held-1 && a.command <= 10 && a.command >= -10 && "Clamped at limit".equals(a.status));
            check(a.update(1120,true,0,5*sign,yaw,false,10,20) && a.command < 0);
            check(a.update(1140,true,0,0,yaw+.1,false,10,20) && a.bearing < -5);
            held = a.command;
            check(!a.update(1160,false,0,0,yaw,false,10,20) && a.command == held);
            check(!a.update(1180,true,0,0,yaw,false,10,20));
            a.start(true,0,0,yaw,0,0);
            check(!a.update(1200,true,0,0,yaw,false,10,20));
        }
        // Behind-robot hold (|bearing| > 150 deg) and turret pivot offset + slewRateDegS
        BasketAim bf = new BasketAim();
        bf.startField(true, 60.0, 0.0);
        check(bf.isReferenced() && bf.isFieldMode());
        bf.update(1000, true, 0, 0, Math.PI, false, 10, 20);
        double heldBehind = bf.command;
        check(!bf.update(1020, true, 0, 0, Math.PI, false, 10, 20)
                && "Hold - behind robot".equals(bf.status) && bf.command == heldBehind);
        // Pinpoint fault clears referenced; recoverFieldReference restores it in field mode
        check(!bf.update(1040, false, 0, 0, 0, false, 10, 20) && !bf.isReferenced());
        bf.recoverFieldReference(true);
        check(bf.isReferenced() && bf.update(1060, true, 0, 0, 0, false, 10, 20));
        // Turret pivot offset: robot at (0,0) heading 0, target at (0, 60), pivot at (+6 forward, +0 left)
        BasketAim piv = new BasketAim();
        piv.startField(true, 0.0, 60.0);
        piv.update(1000, true, 0, 0, 0, 6.0, 0.0, false, 120, 40);
        check(piv.update(1020, true, 0, 0, 0, 6.0, 0.0, false, 120, 40));
        check(Math.abs(piv.range - Math.hypot(-6.0, 60.0)) < 1e-6);
        check(Math.abs(piv.bearing - Math.toDegrees(Math.atan2(60.0, -6.0))) < 1e-6);
        check(Math.abs(piv.slewRateDegS - 40.0) < 1e-6);
        // Relative target re-anchoring preserves robot-frame bearing & range
        BasketAim re = new BasketAim();
        re.start(true, 0, 0, 0, 60, 10);
        re.reanchorTarget(0, 0, 0, 12, -24, Math.PI / 2);
        re.update(1000, true, 12, -24, Math.PI / 2, false, 90, 40);
        check(re.update(1020, true, 12, -24, Math.PI / 2, false, 90, 40));
        check(Math.abs(re.range - Math.hypot(60, 10)) < 1e-6);
        check(Math.abs(re.bearing - Math.toDegrees(Math.atan2(10, 60))) < 1e-6);
        // Starting at -180 deg heading behaves cleanly for forward/strafe
        BasketAim h180 = new BasketAim();
        h180.start(true, 0, 0, -Math.PI, 60, 0);
        h180.update(1000, true, 0, 0, -Math.PI, false, 15, 20);
        check(h180.update(1020, true, 0, 0, -Math.PI, false, 15, 20) && Math.abs(h180.bearing) < 1e-6 && h180.command == 0);
        check(h180.update(1040, true, 0, 5, -Math.PI, false, 15, 20) && h180.bearing > 0 && h180.command > 0);
        // turretZeroOffsetDeg = 180 maps a target behind the chassis (-60, 0 at heading 0) to 0 deg
        BasketAim z180 = new BasketAim();
        z180.startField(true, -60.0, 0.0);
        z180.update(1000, true, 0, 0, 0, 0, 0, 180.0, false, 15, 20);
        check(z180.update(1020, true, 0, 0, 0, 0, 0, 180.0, false, 15, 20) && Math.abs(z180.bearing) < 1e-6);
        // Rear-facing turret (turretZeroOffsetDeg = 180): target 60 in in front of outtake is (-60, 0)
        BasketAim rear = new BasketAim();
        rear.start(true, 0, 0, 0, 180.0, 60, 0);
        check(Math.abs(rear.getTargetX() + 60.0) < 1e-6 && Math.abs(rear.getTargetY()) < 1e-6);
        rear.update(1000, true, 0, 0, 0, 0, 0, 180.0, false, 90, 120);
        check(rear.update(1020, true, 0, 0, 0, 0, 0, 180.0, false, 90, 120)
                && Math.abs(rear.bearing) < 1e-6 && Math.abs(rear.range - 60.0) < 1e-6);
        check(rear.update(1040, true, 10, 0, 0, 0, 0, 180.0, false, 90, 120)
                && Math.abs(rear.bearing) < 1e-6 && Math.abs(rear.range - 70.0) < 1e-6);
        check(rear.update(1060, true, 10, 0, 0.1, 0, 0, 180.0, false, 90, 120)
                && rear.bearing < -5.0 && rear.command < 0.0);
        // Full 180 deg rotation mode tracks a 170 deg target without behind-robot hold
        BasketAim full = new BasketAim();
        double[] fullPoses = {0.0, 0.5, 1.0};
        full.startField(true, -60.0, 10.5);
        long tFull = 1000;
        full.update(tFull, true, 0, 0, 0, false, 180.0, 180.0);
        boolean fullOk = false;
        for (int i = 0; i < 60; i++) fullOk = full.update(tFull += 20, true, 0, 0, 0, false, 180.0, 180.0);
        check(fullOk && "Tracking".equals(full.status) && full.command > 165.0 && full.output(fullPoses, 180.0) < 0.05);
        full.startField(true, -60.0, -10.5);
        for (int i = 0; i < 120; i++) fullOk = full.update(tFull += 20, true, 0, 0, 0, false, 180.0, 180.0);
        check(fullOk && "Tracking".equals(full.status) && full.command < -165.0 && full.output(fullPoses, 180.0) > 0.95);

        // FieldLocalizer forward/inverse kinematics with non-zero turret and camera offsets
        double[] anglesRad = {0, Math.PI / 2, -Math.PI / 2, 0.7};
        double[] turretRad = {0, Math.toRadians(15), Math.toRadians(-22)};
        double tf = 3.5, tl = -2.0, cf = 5.0, cl = 1.5, cm = Math.toRadians(8);
        for (double ry : anglesRad) {
            for (double ty : turretRad) {
                double rx = -18.0, ryPos = 27.0;
                double px = rx + tf * Math.cos(ry) - tl * Math.sin(ry);
                double py = ryPos + tf * Math.sin(ry) + tl * Math.cos(ry);
                double tfy = ry + ty;
                double cx = px + cf * Math.cos(tfy) - cl * Math.sin(tfy);
                double cy = py + cf * Math.sin(tfy) + cl * Math.cos(tfy);
                double camYaw = FieldLocalizer.wrapRad(tfy + cm);
                double camYawDeg = FieldLocalizer.cameraFieldYawDeg(ry, ty, cm);
                check(Math.abs(FieldLocalizer.wrapDeg(camYawDeg - Math.toDegrees(camYaw))) < 1e-6);
                double[] inv = FieldLocalizer.cameraPoseToRobotPose(cx, cy, camYaw, ty, tf, tl, cf, cl, cm);
                check(Math.abs(inv[0] - rx) < 1e-6 && Math.abs(inv[1] - ryPos) < 1e-6
                        && Math.abs(FieldLocalizer.wrapRad(inv[2] - ry)) < 1e-6);
            }
        }

        // FieldLocalizer init preview, MT1 anchor, MT2 verify/drift/blend/snap/manual sync & rejections
        FieldLocalizer.Config cfg = new FieldLocalizer.Config();
        FieldLocalizer loc = new FieldLocalizer();
        // INIT preview rejects out-of-field and accepts valid MT1
        check(!loc.previewInit(true, 2, 48, 0.5, 90, 0, 0, cfg));
        check(loc.previewInit(true, 2, 48, 0.5, -20, 30, Math.PI / 2, cfg));
        check(loc.hasInitFix() && Math.abs(loc.initX + 20) < 1e-6 && Math.abs(loc.initY - 30) < 1e-6);
        // INIT preview with turretZeroOffsetDeg = 180: camera yaw 0 => robot heading +/-180 deg
        FieldLocalizer.Config rearCfg = new FieldLocalizer.Config();
        rearCfg.turretZeroOffsetDeg = 180.0;
        check(loc.previewInit(true, 2, 48, 0.5, 10, -20, 0.0, rearCfg)
                && Math.abs(Math.abs(loc.initHeadingRad) - Math.PI) < 1e-6);
        // Unanchored: MT1 anchors after confirmFrames and requests target shift
        loc.reset();
        loc.update(100, true, 0, 0, 0, 0, 0, 0, 0, true, 2, 48, 0.5, true, -10, 20, 0.2, false, 0, 0, false, cfg);
        check(!loc.poseCorrectionReady && !loc.fieldAnchored && "UNVERIFIED".equals(loc.verifyStatus));
        loc.update(150, true, 0, 0, 0, 0, 0, 0, 0, true, 2, 48, 0.5, true, -10, 20, 0.2, false, 0, 0, false, cfg);
        check(!loc.poseCorrectionReady && !loc.fieldAnchored);
        loc.update(200, true, 0, 0, 0, 0, 0, 0, 0, true, 2, 48, 0.5, true, -10, 20, 0.2, false, 0, 0, false, cfg);
        check(loc.poseCorrectionReady && loc.needsTargetShift && loc.fieldAnchored && "ANCHORED".equals(loc.verifyStatus));
        // Inside deadband -> VERIFIED, no I2C correction write
        loc.update(300, true, -10, 20, 0.2, 0, 0, 0, 0, true, 1, 48, 0.5, false, 0, 0, 0, true, -10.2, 20.1, false, cfg);
        check("VERIFIED".equals(loc.verifyStatus) && !loc.poseCorrectionReady && !loc.headingVerified);
        // Moderate drift -> blended correction after confirmFrames & interval; 1-tag preserves odom heading
        loc.update(350, true, -10, 20, 0.2, 0, 0, 0, 0, true, 1, 48, 0.5, true, -15, 25, 0.8, true, -14, 20, false, cfg);
        check("DRIFT".equals(loc.verifyStatus) && !loc.poseCorrectionReady);
        loc.update(400, true, -10, 20, 0.2, 0, 0, 0, 0, true, 1, 48, 0.5, true, -15, 25, 0.8, true, -14, 20, false, cfg);
        check(!loc.poseCorrectionReady); // only 2 consistent frames
        loc.update(500, true, -10, 20, 0.2, 0, 0, 0, 0, true, 1, 48, 0.5, true, -15, 25, 0.8, true, -14, 20, false, cfg);
        check(loc.poseCorrectionReady && !loc.needsTargetShift && "CORRECTED".equals(loc.verifyStatus));
        check(Math.abs(loc.correctedX - (-10 + cfg.blendSingleTag * -4)) < 1e-6);
        check(Math.abs(loc.correctedHeadingRad - 0.2) < 1e-6); // 1-tag does not overwrite heading
        // Verify-only mode never auto-corrects
        cfg.autoCorrect = false;
        loc.update(900, true, -10, 20, 0.2, 0, 0, 0, 0, true, 2, 48, 0.5, true, -15, 20, 0.35, true, -15, 20, false, cfg);
        loc.update(950, true, -10, 20, 0.2, 0, 0, 0, 0, true, 2, 48, 0.5, true, -15, 20, 0.35, true, -15, 20, false, cfg);
        loc.update(1000, true, -10, 20, 0.2, 0, 0, 0, 0, true, 2, 48, 0.5, true, -15, 20, 0.35, true, -15, 20, false, cfg);
        check("DRIFT".equals(loc.verifyStatus) && !loc.poseCorrectionReady && loc.headingVerified);
        // Manual forceSync snaps immediately even in verify-only mode, updating heading from 2+ tags
        loc.update(1050, true, -10, 20, 0.2, 0, 0, 0, 0, true, 2, 48, 0.5, true, -15, 20, 0.35, true, -15, 20, true, cfg);
        check(loc.poseCorrectionReady && Math.abs(loc.correctedX + 15) < 1e-6 && Math.abs(loc.correctedHeadingRad - 0.35) < 1e-6);
        // Large error (> snapThresholdIn) requires snapConfirmFrames
        cfg.autoCorrect = true;
        loc.update(1500, true, 0, 0, 0, 0, 0, 0, 0, true, 2, 48, 0.5, true, 25, 0, 0, true, 25, 0, false, cfg);
        loc.update(1550, true, 0, 0, 0, 0, 0, 0, 0, true, 2, 48, 0.5, true, 25, 0, 0, true, 25, 0, false, cfg);
        loc.update(1600, true, 0, 0, 0, 0, 0, 0, 0, true, 2, 48, 0.5, true, 25, 0, 0, true, 25, 0, false, cfg);
        check(!loc.poseCorrectionReady); // 3 frames < 5
        loc.update(1650, true, 0, 0, 0, 0, 0, 0, 0, true, 2, 48, 0.5, true, 25, 0, 0, true, 25, 0, false, cfg);
        check(!loc.poseCorrectionReady); // 4 frames < 5
        loc.update(1700, true, 0, 0, 0, 0, 0, 0, 0, true, 2, 48, 0.5, true, 25, 0, 0, true, 25, 0, false, cfg);
        check(loc.poseCorrectionReady && Math.abs(loc.correctedX - 25) < 1e-6);
        // Quality gate rejections
        loc.update(1800, true, 0, 0, 0, 0, 0, 0, 0, false, 0, 0, 0, false, 0, 0, 0, false, 0, 0, false, cfg);
        check(!loc.hasFix && loc.visionStatus.startsWith("No field tags"));
        loc.update(1850, true, 0, 0, 0, 0, 0, 0, 0, true, 1, 120, 0.5, true, 0, 0, 0, true, 0, 0, false, cfg);
        check(!loc.hasFix && loc.visionStatus.contains("1-tag"));
        loc.update(1900, true, 0, 0, 0, 0, 0, 0, 0, true, 2, 48, 0.5, true, 0, 0, 0, true, 0, 0, false, cfg);
        check(loc.hasFix);
        loc.update(1950, true, 0, 0, 0, 0, 120, 0, 0, true, 2, 48, 0.5, true, 0, 0, 0, true, 0, 0, false, cfg);
        check(!loc.hasFix && loc.visionStatus.contains("spinning"));
        loc.update(2000, true, 0, 0, 0, 80, 0, 0, 0, true, 2, 48, 0.5, true, 0, 0, 0, true, 0, 0, false, cfg);
        check(!loc.hasFix && loc.visionStatus.contains("too fast"));
        loc.update(2050, true, 0, 0, 0, 0, 0, 0, 45, true, 2, 48, 0.5, true, 0, 0, 0, true, 0, 0, false, cfg);
        check(!loc.hasFix && loc.visionStatus.contains("turret moving"));
        loc.update(2100, true, 0, 0, 0, 0, 0, 0, 0, true, 2, 48, 0.5, true, 90, 0, 0, true, 90, 0, false, cfg);
        check(!loc.hasFix && loc.visionStatus.contains("out of field"));
        // Verify timeout marks UNVERIFIED
        loc.update(5000, true, 0, 0, 0, 0, 0, 0, 0, false, 0, 0, 0, false, 0, 0, 0, false, 0, 0, false, cfg);
        check("UNVERIFIED".equals(loc.verifyStatus));
        TurretTracker t = new TurretTracker(.4, .5, .6, 1);
        t.update(1000, false, 0);
        check(t.update(1020, true, 20) == .503);
        check(t.update(1040, false, -20) == .503);
        check(t.update(1060, true, Double.NaN) == .503);
        check(t.update(1080, true, .5) == .503);
        check(t.update(2000, true, 20) == .503);
        for (int i=1; i<=100; i++) t.update(2000+20*i, true, 20);
        check(t.position() == .6);
        for (int i=1; i<=100; i++) t.update(4000+20*i, true, -20);
        check(t.position() == .4);
        TurretTracker reversed = new TurretTracker(.4,.5,.6,-1);
        reversed.update(1000,false,0);
        check(reversed.update(1020,true,10) < .5);
        try {
            new TurretTracker(.5,.5,.5,1);
            throw new AssertionError("Uncalibrated limits accepted");
        } catch (IllegalArgumentException expected) { passed++; }
        check(!ShotInterpolator.inRange(Double.NaN));
        check(!ShotInterpolator.inRange(35) && !ShotInterpolator.inRange(109));
        check(ShotInterpolator.inRange(36) && ShotInterpolator.inRange(108));
        check(ShotInterpolator.rpmFor(48) == 3150);
        check(Math.abs(ShotInterpolator.powerFor(48) - .71) < 1e-8);
        check(ByebyeConfig.validVoltage(Double.POSITIVE_INFINITY) == 12);
        check(ByebyeConfig.validVoltage(0) == 12);
        check(ByebyeConfig.validVoltage(13.2) == 13.2);
        check(ShotInterpolator.canUse(true,true,0,60,61));
        check(!ShotInterpolator.canUse(false,true,0,60,61));
        check(!ShotInterpolator.canUse(true,false,0,60,61));
        check(!ShotInterpolator.canUse(true,true,Double.NaN,60,61));
        check(!ShotInterpolator.canUse(true,true,0,60,120));
        check(!ShotInterpolator.canUse(true,true,0,20,60));
        IntakeMonitor intake = new IntakeMonitor();
        check(!intake.stop(12,20,2));
        check(!intake.stop(80,20,2));
        check(!intake.stop(13,20,2));
        check(intake.stop(13,20,2) && !intake.fault);
        check(intake.stop(Double.NaN,20,2) && intake.fault);
        check(intake.stop(0,20,2) && intake.fault);
        check(intake.stop(100,20,0) && intake.fault);
        check(!intake.stop(100,20,2) && !intake.fault);
        // Synthetic plant assumes a linear 100 degrees per unit of virtual command.
        for (int sign : new int[]{-1,1}) {
            TurretTracker sim = TurretTracker.smallWindow(sign);
            long now = 1000;
            sim.update(now,false,0);
            for (double target : new double[]{7,-6,0}) {
                for (int k=0;k<200;k++) {
                    double error = target - (sim.position()-.5)*100;
                    sim.update(now+=20,true,error*sign);
                }
                check(Math.abs(target-(sim.position()-.5)*100) <= .76);
                double hold = sim.position();
                for (int k=0;k<50;k++) sim.update(now+=20,false,20);
                check(sim.position() == hold);
            }
        }
        ByebyeConfig.SHOT_DIST_IN[1] = 36;
        check(!ShotInterpolator.inRange(60));
        double[] left = {.45,.5,.56}, right = {.7,.65,.59};
        check(TurretTracker.calibrated(left) && TurretTracker.calibrated(right));
        check(!TurretTracker.calibrated(new double[]{-1,-1,-1}));
        check(!TurretTracker.calibrated(new double[]{.3,.5,.4}));
        TurretTracker pair = TurretTracker.smallWindow(1);
        check(pair.output(left) == .5 && pair.output(right) == .65);
        for (int i=1;i<=100;i++) pair.update(20*i,true,30);
        check(Math.abs(pair.output(left)-.56)<1e-8 && Math.abs(pair.output(right)-.59)<1e-8);
        for (int i=101;i<=200;i++) pair.update(20*i,true,-30);
        check(Math.abs(pair.output(left)-.45)<1e-8 && Math.abs(pair.output(right)-.7)<1e-8);
        check(GearboxSteps.next(-25,false) == -25 && GearboxSteps.next(25,true) == 25);
        check(GearboxSteps.single(-25) == .475 && GearboxSteps.single(25) == .525);
        check(GearboxSteps.single(0) == .5);
        check(!GearboxSteps.valid(new double[]{-1,-1,-1}));
        check(!GearboxSteps.valid(new double[]{.48,.5,.53}));
        double[] a = {.49,.5,.52}, b = {.51,.5,.48};
        check(GearboxSteps.pair(a,0) == .5 && GearboxSteps.pair(b,0) == .5);
        check(GearboxSteps.pair(a,-25) == .49 && GearboxSteps.pair(b,-25) == .51);
        check(GearboxSteps.pair(a,25) == .52 && GearboxSteps.pair(b,25) == .48);
        System.out.println(passed + " checks passed");
    }
}
