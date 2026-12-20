package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import java.util.Locale;

/**
 * Pure-Java Limelight 3A field localization and Pinpoint odometry verifier.
 * All positions are in FTC field coordinates (inches, CCW heading positive).
 */
public final class FieldLocalizer {

    public static final class Config {
        public double turretForwardIn;
        public double turretLeftIn;
        public double turretZeroOffsetDeg;
        public double camForwardIn;
        public double camLeftIn;
        public double camYawOffsetDeg;
        public boolean autoCorrect = true;
        public int initMinTags = 1;
        public int minTagsForHeading = 2;
        public double maxDistIn = 144.0;
        public double singleTagMaxDistIn = 96.0;
        public double minArea = 0.08;
        public double singleTagMinArea = 0.25;
        public double maxOmegaDegS = 90.0;
        public double maxSpeedInS = 60.0;
        public double maxTurretSlewDegS = 30.0;
        public double fieldHalfLimitIn = 78.0;
        public double verifyPosTolIn = 2.0;
        public double verifyHeadingTolDeg = 3.0;
        public double correctDeadbandIn = 0.5;
        public double correctHeadingDeadbandDeg = 1.0;
        public double blendSingleTag = 0.30;
        public double blendMultiTag = 0.55;
        public double snapThresholdIn = 18.0;
        public int confirmFrames = 3;
        public int snapConfirmFrames = 5;
        public long correctIntervalMs = 250;
        public long verifyTimeoutMs = 2000;

        public static Config fromByebyeConfig() {
            Config c = new Config();
            c.turretForwardIn = ByebyeConfig.TURRET_OFFSET_FORWARD_IN;
            c.turretLeftIn = ByebyeConfig.TURRET_OFFSET_LEFT_IN;
            c.turretZeroOffsetDeg = ByebyeConfig.TURRET_ZERO_OFFSET_DEG;
            c.camForwardIn = ByebyeConfig.CAMERA_OFFSET_FORWARD_IN;
            c.camLeftIn = ByebyeConfig.CAMERA_OFFSET_LEFT_IN;
            c.camYawOffsetDeg = ByebyeConfig.CAMERA_YAW_OFFSET_DEG;
            c.autoCorrect = ByebyeConfig.LIMELIGHT_AUTO_CORRECT_ODOM;
            c.initMinTags = ByebyeConfig.LIMELIGHT_INIT_MIN_TAGS;
            c.minTagsForHeading = ByebyeConfig.LIMELIGHT_MIN_TAGS_FOR_HEADING;
            c.maxDistIn = ByebyeConfig.LIMELIGHT_MAX_DIST_IN;
            c.singleTagMaxDistIn = ByebyeConfig.LIMELIGHT_SINGLE_TAG_MAX_DIST_IN;
            c.minArea = ByebyeConfig.LIMELIGHT_MIN_AREA;
            c.singleTagMinArea = ByebyeConfig.LIMELIGHT_SINGLE_TAG_MIN_AREA;
            c.maxOmegaDegS = ByebyeConfig.LIMELIGHT_MAX_OMEGA_DEG_S;
            c.maxSpeedInS = ByebyeConfig.LIMELIGHT_MAX_SPEED_IN_S;
            c.maxTurretSlewDegS = ByebyeConfig.LIMELIGHT_MAX_TURRET_SLEW_DEG_S;
            c.fieldHalfLimitIn = ByebyeConfig.LIMELIGHT_FIELD_HALF_LIMIT_IN;
            c.verifyPosTolIn = ByebyeConfig.ODOM_VERIFY_TOLERANCE_IN;
            c.verifyHeadingTolDeg = ByebyeConfig.ODOM_VERIFY_HEADING_DEG;
            c.correctDeadbandIn = ByebyeConfig.LIMELIGHT_CORRECT_DEADBAND_IN;
            c.correctHeadingDeadbandDeg = ByebyeConfig.LIMELIGHT_CORRECT_HEADING_DEADBAND_DEG;
            c.blendSingleTag = ByebyeConfig.LIMELIGHT_BLEND_SINGLE_TAG;
            c.blendMultiTag = ByebyeConfig.LIMELIGHT_BLEND_MULTI_TAG;
            c.snapThresholdIn = ByebyeConfig.LIMELIGHT_SNAP_THRESHOLD_IN;
            c.confirmFrames = ByebyeConfig.LIMELIGHT_CONFIRM_FRAMES;
            c.snapConfirmFrames = ByebyeConfig.LIMELIGHT_SNAP_CONFIRM_FRAMES;
            c.correctIntervalMs = ByebyeConfig.LIMELIGHT_CORRECT_INTERVAL_MS;
            c.verifyTimeoutMs = ByebyeConfig.LIMELIGHT_VERIFY_TIMEOUT_MS;
            return c;
        }
    }

    public static double wrapRad(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }

    public static double wrapDeg(double deg) {
        return Math.toDegrees(wrapRad(Math.toRadians(deg)));
    }

    public static double cameraFieldYawDeg(double robotYawRad, double turretYawRad, double camMountYawRad) {
        return Math.toDegrees(wrapRad(robotYawRad + turretYawRad + camMountYawRad));
    }

    public static double[] cameraPoseToRobotPose(
            double camXIn, double camYIn, double camYawRad,
            double turretYawRad,
            double turretForwardIn, double turretLeftIn,
            double camForwardIn, double camLeftIn, double camMountYawRad) {
        double robotYaw = wrapRad(camYawRad - turretYawRad - camMountYawRad);
        double turretFieldYaw = robotYaw + turretYawRad;
        double ct = Math.cos(turretFieldYaw), st = Math.sin(turretFieldYaw);
        double pivotX = camXIn - (camForwardIn * ct - camLeftIn * st);
        double pivotY = camYIn - (camForwardIn * st + camLeftIn * ct);
        double cr = Math.cos(robotYaw), sr = Math.sin(robotYaw);
        double robotX = pivotX - (turretForwardIn * cr - turretLeftIn * sr);
        double robotY = pivotY - (turretForwardIn * sr + turretLeftIn * cr);
        return new double[]{robotX, robotY, robotYaw};
    }

    // Init preview state
    public double initX = Double.NaN, initY = Double.NaN, initHeadingRad = Double.NaN;
    public int initTagCount;
    public double initAvgDistIn = Double.NaN;
    private boolean initFixValid;

    // Runtime state
    public boolean fieldAnchored;
    public boolean hasFix;
    public boolean headingVerified;
    public double visionX = Double.NaN, visionY = Double.NaN, visionHeadingRad = Double.NaN;
    public double posErrorIn = Double.NaN, headingErrorDeg = Double.NaN;
    public String verifyStatus = "UNVERIFIED";
    public String visionStatus = "Waiting";
    public int correctionCount;
    public long lastFixAgeMs = -1;

    // Per-tick correction output
    public boolean poseCorrectionReady;
    public boolean needsTargetShift;
    public double correctedX = Double.NaN, correctedY = Double.NaN, correctedHeadingRad = Double.NaN;

    private long lastFixMs = -1;
    private long lastCorrectionMs = -1;
    private int consistentFrames;
    private double prevVisionX = Double.NaN, prevVisionY = Double.NaN;

    public boolean hasInitFix() { return initFixValid; }

    public void reset() {
        initX = initY = initHeadingRad = initAvgDistIn = Double.NaN;
        initTagCount = 0;
        initFixValid = false;
        fieldAnchored = false;
        hasFix = false;
        headingVerified = false;
        visionX = visionY = visionHeadingRad = Double.NaN;
        posErrorIn = headingErrorDeg = Double.NaN;
        verifyStatus = "UNVERIFIED";
        visionStatus = "Waiting";
        correctionCount = 0;
        lastFixAgeMs = -1;
        poseCorrectionReady = false;
        needsTargetShift = false;
        correctedX = correctedY = correctedHeadingRad = Double.NaN;
        lastFixMs = -1;
        lastCorrectionMs = -1;
        consistentFrames = 0;
        prevVisionX = prevVisionY = Double.NaN;
    }

    public void markFieldAnchored(boolean anchored) {
        fieldAnchored = anchored;
        consistentFrames = 0;
    }

    public boolean previewInit(boolean visionValid, int tagCount, double avgDistIn, double avgArea,
                               double mt1XIn, double mt1YIn, double mt1YawRad, Config cfg) {
        initFixValid = false;
        initTagCount = 0;
        initAvgDistIn = Double.NaN;
        if (!visionValid || tagCount <= 0) {
            visionStatus = "No field tags";
            return false;
        }
        if (tagCount < cfg.initMinTags) {
            visionStatus = "Rejected: need " + cfg.initMinTags + "+ tags";
            return false;
        }
        String qualityReject = checkQuality(tagCount, avgDistIn, avgArea, cfg);
        if (qualityReject != null) {
            visionStatus = qualityReject;
            return false;
        }
        double[] robot = cameraPoseToRobotPose(
                mt1XIn, mt1YIn, mt1YawRad,
                Math.toRadians(cfg.turretZeroOffsetDeg),
                cfg.turretForwardIn, cfg.turretLeftIn,
                cfg.camForwardIn, cfg.camLeftIn, Math.toRadians(cfg.camYawOffsetDeg));
        if (!inField(robot[0], robot[1], robot[2], cfg.fieldHalfLimitIn)) {
            visionStatus = "Rejected: out of field";
            return false;
        }
        initX = robot[0];
        initY = robot[1];
        initHeadingRad = robot[2];
        initTagCount = tagCount;
        initAvgDistIn = avgDistIn;
        initFixValid = true;
        visionStatus = String.format(Locale.US, "MT1 %d tag%s (%.0f in)",
                tagCount, tagCount == 1 ? "" : "s", avgDistIn);
        return true;
    }

    public void update(long nowMs,
                       boolean odomReady, double odomX, double odomY, double odomHeadingRad,
                       double odomSpeedInS, double odomOmegaDegS,
                       double turretYawDeg, double turretSlewDegS,
                       boolean visionValid, int tagCount, double avgDistIn, double avgArea,
                       boolean hasMt1, double mt1XIn, double mt1YIn, double mt1YawRad,
                       boolean hasMt2, double mt2XIn, double mt2YIn,
                       boolean forceSync, Config cfg) {
        poseCorrectionReady = false;
        needsTargetShift = false;
        hasFix = false;
        headingVerified = false;
        correctedX = correctedY = correctedHeadingRad = Double.NaN;

        lastFixAgeMs = lastFixMs >= 0 ? Math.max(0, nowMs - lastFixMs) : -1;
        if (lastFixMs >= 0 && nowMs - lastFixMs > cfg.verifyTimeoutMs) {
            verifyStatus = "UNVERIFIED";
            posErrorIn = Double.NaN;
            headingErrorDeg = Double.NaN;
        }

        // 1. Fresh valid tag check
        if (!visionValid || tagCount <= 0) {
            visionStatus = "No field tags";
            consistentFrames = 0;
            return;
        }

        // 2. Distance / area gate
        String qualityReject = checkQuality(tagCount, avgDistIn, avgArea, cfg);
        if (qualityReject != null) {
            visionStatus = qualityReject;
            consistentFrames = 0;
            return;
        }

        // 3. Motion gates (when odometry is ready)
        if (odomReady) {
            if (Double.isFinite(odomOmegaDegS) && Math.abs(odomOmegaDegS) > cfg.maxOmegaDegS) {
                visionStatus = "Rejected: robot spinning";
                consistentFrames = 0;
                return;
            }
            if (Double.isFinite(odomSpeedInS) && odomSpeedInS > cfg.maxSpeedInS) {
                visionStatus = "Rejected: robot too fast";
                consistentFrames = 0;
                return;
            }
            if (Math.abs(turretSlewDegS) > cfg.maxTurretSlewDegS) {
                visionStatus = "Rejected: turret moving";
                consistentFrames = 0;
                return;
            }
        }

        // 4. Select pose estimate (MT2 when anchored & available, else MT1) and transform camera -> robot
        double turretRad = Math.toRadians(turretYawDeg);
        double camMountRad = Math.toRadians(cfg.camYawOffsetDeg);
        double robotX, robotY, robotYaw;
        if (fieldAnchored && odomReady && hasMt2) {
            double camYawFed = wrapRad(odomHeadingRad + turretRad + camMountRad);
            double[] mt2Robot = cameraPoseToRobotPose(
                    mt2XIn, mt2YIn, camYawFed,
                    turretRad,
                    cfg.turretForwardIn, cfg.turretLeftIn,
                    cfg.camForwardIn, cfg.camLeftIn, camMountRad);
            robotX = mt2Robot[0];
            robotY = mt2Robot[1];
            robotYaw = odomHeadingRad;
            if (hasMt1 && tagCount >= cfg.minTagsForHeading) {
                double[] mt1Robot = cameraPoseToRobotPose(
                        mt1XIn, mt1YIn, mt1YawRad,
                        turretRad,
                        cfg.turretForwardIn, cfg.turretLeftIn,
                        cfg.camForwardIn, cfg.camLeftIn, camMountRad);
                if (inField(mt1Robot[0], mt1Robot[1], mt1Robot[2], cfg.fieldHalfLimitIn)) {
                    robotYaw = mt1Robot[2];
                    headingVerified = true;
                }
            }
            visionStatus = String.format(Locale.US, "MT2 %d tag%s (%.0f in)%s",
                    tagCount, tagCount == 1 ? "" : "s", avgDistIn, headingVerified ? " +H" : "");
        } else {
            if (!hasMt1 || tagCount < cfg.initMinTags) {
                visionStatus = "Rejected: need MT1 tags";
                consistentFrames = 0;
                return;
            }
            double[] mt1Robot = cameraPoseToRobotPose(
                    mt1XIn, mt1YIn, mt1YawRad,
                    turretRad,
                    cfg.turretForwardIn, cfg.turretLeftIn,
                    cfg.camForwardIn, cfg.camLeftIn, camMountRad);
            robotX = mt1Robot[0];
            robotY = mt1Robot[1];
            robotYaw = mt1Robot[2];
            headingVerified = true;
            visionStatus = String.format(Locale.US, "MT1 %d tag%s (%.0f in)",
                    tagCount, tagCount == 1 ? "" : "s", avgDistIn);
        }

        // 5. Field bounds check
        if (!inField(robotX, robotY, robotYaw, cfg.fieldHalfLimitIn)) {
            visionStatus = "Rejected: out of field";
            consistentFrames = 0;
            return;
        }

        // Frame accepted
        hasFix = true;
        visionX = robotX;
        visionY = robotY;
        visionHeadingRad = robotYaw;

        if (lastFixMs >= 0 && nowMs - lastFixMs <= 400
                && Double.isFinite(prevVisionX) && Double.isFinite(prevVisionY)
                && Math.hypot(visionX - prevVisionX, visionY - prevVisionY) <= 6.0) {
            consistentFrames++;
        } else {
            consistentFrames = 1;
        }
        prevVisionX = visionX;
        prevVisionY = visionY;
        lastFixMs = nowMs;
        lastFixAgeMs = 0;

        if (!fieldAnchored) {
            posErrorIn = Double.NaN;
            headingErrorDeg = Double.NaN;
            if (odomReady && headingVerified && (forceSync || consistentFrames >= cfg.confirmFrames)) {
                fieldAnchored = true;
                poseCorrectionReady = true;
                needsTargetShift = true;
                correctedX = visionX;
                correctedY = visionY;
                correctedHeadingRad = visionHeadingRad;
                lastCorrectionMs = nowMs;
                correctionCount++;
                verifyStatus = "ANCHORED";
            } else {
                verifyStatus = "UNVERIFIED";
            }
            return;
        }

        if (!odomReady || !Double.isFinite(odomX) || !Double.isFinite(odomY) || !Double.isFinite(odomHeadingRad)) {
            posErrorIn = Double.NaN;
            headingErrorDeg = Double.NaN;
            verifyStatus = "UNVERIFIED";
            return;
        }

        posErrorIn = Math.hypot(visionX - odomX, visionY - odomY);
        headingErrorDeg = headingVerified ? wrapDeg(Math.toDegrees(visionHeadingRad - odomHeadingRad)) : Double.NaN;
        boolean posOk = posErrorIn <= cfg.verifyPosTolIn;
        boolean headingOk = !headingVerified || Math.abs(headingErrorDeg) <= cfg.verifyHeadingTolDeg;
        verifyStatus = (posOk && headingOk) ? "VERIFIED" : "DRIFT";

        if (cfg.autoCorrect || forceSync) {
            boolean readyToCorrect = forceSync || (consistentFrames >= cfg.confirmFrames
                    && (lastCorrectionMs < 0 || nowMs - lastCorrectionMs >= cfg.correctIntervalMs));
            boolean outsideDeadband = forceSync || posErrorIn >= cfg.correctDeadbandIn
                    || (headingVerified && Math.abs(headingErrorDeg) >= cfg.correctHeadingDeadbandDeg);
            if (readyToCorrect && outsideDeadband) {
                double alpha;
                if (forceSync || (posErrorIn > cfg.snapThresholdIn && consistentFrames >= cfg.snapConfirmFrames)) {
                    alpha = 1.0;
                } else if (posErrorIn > cfg.snapThresholdIn) {
                    return; // wait for more consecutive frames before snapping a large jump
                } else {
                    alpha = tagCount >= 2 ? cfg.blendMultiTag : cfg.blendSingleTag;
                }
                correctedX = odomX + alpha * (visionX - odomX);
                correctedY = odomY + alpha * (visionY - odomY);
                correctedHeadingRad = headingVerified
                        ? wrapRad(odomHeadingRad + alpha * wrapRad(visionHeadingRad - odomHeadingRad))
                        : odomHeadingRad;
                poseCorrectionReady = true;
                needsTargetShift = false;
                lastCorrectionMs = nowMs;
                correctionCount++;
                verifyStatus = "CORRECTED";
            }
        }
    }

    private static String checkQuality(int tagCount, double avgDistIn, double avgArea, Config cfg) {
        if (tagCount == 1) {
            if (!Double.isFinite(avgDistIn) || avgDistIn <= 0 || avgDistIn > cfg.singleTagMaxDistIn
                    || !Double.isFinite(avgArea) || avgArea < cfg.singleTagMinArea) {
                return "Rejected: 1-tag too far/small";
            }
        } else {
            if (!Double.isFinite(avgDistIn) || avgDistIn <= 0 || avgDistIn > cfg.maxDistIn
                    || !Double.isFinite(avgArea) || avgArea < cfg.minArea) {
                return "Rejected: tags too far/small";
            }
        }
        return null;
    }

    private static boolean inField(double x, double y, double yaw, double halfLimitIn) {
        return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(yaw)
                && Math.abs(x) <= halfLimitIn && Math.abs(y) <= halfLimitIn;
    }
}
