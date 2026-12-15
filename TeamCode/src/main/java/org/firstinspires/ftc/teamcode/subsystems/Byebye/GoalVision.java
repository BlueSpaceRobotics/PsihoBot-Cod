package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

public class GoalVision {
    public enum Alliance { RED, BLUE }

    static final String DEVICE_NAME = "limelight";
    static final int TAG_PIPELINE = 0;
    static final int POLL_HZ = 100;

    static final int RED_FIRST_ID = 30, RED_LAST_ID = 37;
    static final int BLUE_FIRST_ID = 38, BLUE_LAST_ID = 45;
    static final int TAGS_PER_CELL = 4;

    static final double CAMERA_PITCH_DEG = 30.0;
    static final double DISTANCE_OFFSET_IN = 0.0;
    static final long MAX_STALENESS_MS = 120;
    static final double TX_FILTER_ALPHA = 0.7;

    private final Limelight3A limelight;
    private final boolean connected;
    private Alliance alliance = Alliance.RED;
    private boolean txFilterInit = false;

    public boolean goalVisible = false;
    public double goalTx = 0;
    public double goalTxFiltered = 0;
    public double goalDistanceIn = Double.NaN;
    public boolean has3d = false;
    public int goalCell = -1;
    public int goalTagCount = 0;
    public String idsSeen = "none";
    public long staleness = -1;

    public GoalVision(HardwareMap hw) {
        limelight = hw.tryGet(Limelight3A.class, DEVICE_NAME);
        connected = limelight != null;
        if (connected) {
            limelight.setPollRateHz(POLL_HZ);
            limelight.pipelineSwitch(TAG_PIPELINE);
        }
    }

    public boolean isConnected() { return connected; }
    public Alliance getAlliance() { return alliance; }
    public void setAlliance(Alliance a) { alliance = a; }

    public void start() {
        if (connected) limelight.start();
    }

    public void stop() {
        if (connected) limelight.stop();
    }

    public void update() {
        goalVisible = false;
        goalDistanceIn = Double.NaN;
        has3d = false;
        goalCell = -1;
        goalTagCount = 0;
        idsSeen = "none";
        if (!connected) return;

        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid()) {
            txFilterInit = false;
            return;
        }
        staleness = r.getStaleness();
        if (staleness > MAX_STALENESS_MS) {
            txFilterInit = false;
            return;
        }

        List<LLResultTypes.FiducialResult> tags = r.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            txFilterInit = false;
            return;
        }

        int first = alliance == Alliance.RED ? RED_FIRST_ID : BLUE_FIRST_ID;
        int last = alliance == Alliance.RED ? RED_LAST_ID : BLUE_LAST_ID;
        int cells = (last - first + 1) / TAGS_PER_CELL;
        int[] count = new int[cells];
        double[] area = new double[cells];
        double[] txSum = new double[cells];
        double[] distSum = new double[cells];
        int[] distCount = new int[cells];

        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult t : tags) {
            int id = t.getFiducialId();
            if (ids.length() > 0) ids.append(' ');
            ids.append(id);
            if (id < first || id > last) continue;
            int c = (id - first) / TAGS_PER_CELL;
            count[c]++;
            area[c] += t.getTargetArea();
            txSum[c] += t.getTargetXDegrees();
            Pose3D pose = t.getTargetPoseCameraSpace();
            if (pose != null) {
                double d = horizontalDistance(pose.getPosition().toUnit(DistanceUnit.INCH));
                if (d > 1 && !Double.isNaN(d) && !Double.isInfinite(d)) {
                    distSum[c] += d;
                    distCount[c]++;
                }
            }
        }
        idsSeen = ids.toString();

        int best = -1;
        for (int c = 0; c < cells; c++) {
            if (count[c] == 0) continue;
            if (best < 0 || count[c] > count[best] || (count[c] == count[best] && area[c] > area[best])) best = c;
        }
        if (best < 0) {
            txFilterInit = false;
            return;
        }

        goalVisible = true;
        goalCell = best;
        goalTagCount = count[best];
        goalTx = txSum[best] / count[best];
        if (!txFilterInit) {
            goalTxFiltered = goalTx;
            txFilterInit = true;
        } else {
            goalTxFiltered += TX_FILTER_ALPHA * (goalTx - goalTxFiltered);
        }
        if (distCount[best] > 0) {
            goalDistanceIn = distSum[best] / distCount[best] + DISTANCE_OFFSET_IN;
            has3d = true;
        }
    }

    private static double horizontalDistance(Position p) {
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        double forward = p.z * Math.cos(pitch) + p.y * Math.sin(pitch);
        return Math.hypot(p.x, forward);
    }
}
