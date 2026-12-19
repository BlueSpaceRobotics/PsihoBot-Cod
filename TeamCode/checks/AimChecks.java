import org.firstinspires.ftc.teamcode.subsystems.Byebye.*;

public class AimChecks {
    private static int passed;
    private static void check(boolean ok) {
        if (!ok) throw new AssertionError("Failed check " + (passed + 1));
        passed++;
    }

    public static void main(String[] args) {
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
