package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.ArrayList;
import java.util.List;

public class LimelightVision {
    private final Limelight3A limelight;
    private LLResult result = null;
    private final List<Integer> tagIds = new ArrayList<>();

    public LimelightVision(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, ByebyeConfig.LIMELIGHT);
        if (limelight != null) {
            limelight.setPollRateHz(ByebyeConfig.LIMELIGHT_POLL_HZ);
            limelight.pipelineSwitch(ByebyeConfig.LIMELIGHT_PIPELINE);
            limelight.start();
        }
    }

    public void update(double robotYawDegrees) {
        tagIds.clear();
        result = null;
        if (limelight == null) return;

        limelight.updateRobotOrientation(robotYawDegrees);
        LLResult latest = limelight.getLatestResult();
        if (latest == null || !latest.isValid()) return;

        result = latest;
        List<LLResultTypes.FiducialResult> fiducials = latest.getFiducialResults();
        if (fiducials != null) {
            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                tagIds.add(fiducial.getFiducialId());
            }
        }
    }

    public boolean isConnected() {
        return limelight != null;
    }

    public boolean hasTarget() {
        return result != null;
    }

    public double getTx() {
        return result != null ? result.getTx() : 0.0;
    }

    public double getTy() {
        return result != null ? result.getTy() : 0.0;
    }

    public double getTa() {
        return result != null ? result.getTa() : 0.0;
    }

    public List<Integer> getTagIds() {
        return tagIds;
    }

    public Pose3D getBotposeMT2() {
        return result != null ? result.getBotpose_MT2() : null;
    }

    public long getStalenessMs() {
        return result != null ? result.getStaleness() : -1;
    }

    public void stop() {
        if (limelight != null) limelight.stop();
    }
}
