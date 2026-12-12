package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.config.MatchSession;
import org.firstinspires.ftc.teamcode.config.SensorConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.kodikas.ftclib.command.Subsystem;
import org.kodikas.ftclib.localization.PoseEstimator;
import org.kodikas.ftclib.math.ChassisSpeeds;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Pose2d;

public final class LocalizationSubsystem implements Subsystem {

    public static final int SUBSYSTEM_ID = 0;

    private static final double ZERO = 0.0;
    private static final double HALF = 0.5;
    private static final double ONE = 1.0;
    private static final double MAX_SAFE_DT_SEC = 0.10;
    private static final double INIT_STATIONARY_MAX_POD_SPEED_M_PER_S = 0.003;
    private static final double INIT_STATIONARY_MAX_OMEGA_RAD_PER_SEC = 0.015;
    private static final double INIT_STATIONARY_MAX_DISPLACEMENT_M = 0.001;
    private static final double INIT_REPIN_INTERVAL_SEC = 10.0;
    private static final double INIT_REPIN_HEADING_DRIFT_RAD = Math.toRadians(0.15);
    private static final double INIT_RECAL_OMEGA_THRESHOLD_RAD_PER_SEC = 0.008;
    private static final double INIT_RECAL_PERSIST_SEC = 1.0;
    private static final double INIT_BIAS_EMA_TAU_SEC = 1.0;
    private static final double INIT_MAX_LOCKED_BIAS_RAD_PER_SEC = 0.015;

    private final GoBildaPinpointDriver pinpoint;
    private final PoseEstimator poseEstimator;
    private final RobotState robotState;
    private final Pose2d scratchInitialPose = new Pose2d();

    private double initAnchorX = ZERO;
    private double initAnchorY = ZERO;
    private double initAnchorHeadingRad = ZERO;
    private boolean initAnchorValid = false;
    private double initStationaryElapsedSec = ZERO;
    private double initHighBiasElapsedSec = ZERO;
    private double initGyroBiasEmaRadPerSec = ZERO;
    private boolean initGyroBiasSeeded = false;
    private boolean initRecalTriggered = false;
    private boolean awaitingRecalReadyRestore = false;
    private double lastRawOmegaRadPerSec = ZERO;
    private boolean lastRawOmegaValid = false;

    public LocalizationSubsystem(
            GoBildaPinpointDriver pinpoint,
            RobotState robotState,
            MatchSession.SessionData sessionData) {
        this.pinpoint = pinpoint;
        this.robotState = robotState;
        this.poseEstimator = new PoseEstimator();

        poseEstimator.setMaxStepMetersPerTick(SensorConfig.PINPOINT_ESD_MAX_STEP_M_PER_TICK);
        poseEstimator.setVisionParameters(
                SensorConfig.VISION_ADVISORY_ALPHA,
                SensorConfig.VISION_MAX_NUDGE_M,
                SensorConfig.VISION_MAX_OUTLIER_M,
                SensorConfig.VISION_PITCH_BLANKOUT_SEC,
                SensorConfig.VISION_MAX_OMEGA_DEG_PER_SEC);
        poseEstimator.setParallaxOffsets(
                SensorConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_M,
                SensorConfig.LIMELIGHT_CAMERA_SIDEWAYS_OFFSET_M,
                TurretConfig.TURRET_PIVOT_OFFSET_X_M,
                TurretConfig.TURRET_PIVOT_OFFSET_Y_M);
        poseEstimator.setPodSkewAnglesRad(
                SensorConfig.PINPOINT_POD_SKEW_FWD_RAD,
                SensorConfig.PINPOINT_POD_SKEW_STR_RAD);

        MatchSession.resolveInitialPoseInto(sessionData, scratchInitialPose);
        configureHardware(scratchInitialPose);
        poseEstimator.resetPose(scratchInitialPose);
        captureInitAnchor(scratchInitialPose.x, scratchInitialPose.y, scratchInitialPose.heading);
        syncRobotStateFromEstimator();
    }

    public LocalizationSubsystem(
            RobotState robotState,
            MatchSession.SessionData sessionData) {
        this(null, robotState, sessionData);
    }

    private void configureHardware(Pose2d initialPose) {
        if (pinpoint == null) {
            return;
        }
        pinpoint.setOffsets(
                SensorConfig.PINPOINT_FORWARD_POD_SIDEWAYS_OFFSET_MM,
                SensorConfig.PINPOINT_STRAFE_POD_FORWARD_OFFSET_MM,
                DistanceUnit.MM);
        if (SensorConfig.PINPOINT_USE_CUSTOM_TICKS_PER_MM) {
            pinpoint.setEncoderResolution(SensorConfig.PINPOINT_CUSTOM_TICKS_PER_MM, DistanceUnit.MM);
        } else {
            pinpoint.setEncoderResolution(SensorConfig.PINPOINT_POD_TYPE);
        }
        pinpoint.setEncoderDirections(
                SensorConfig.PINPOINT_FORWARD_DIRECTION,
                SensorConfig.PINPOINT_STRAFE_DIRECTION);
        pinpoint.setYawScalar(SensorConfig.PINPOINT_DEFAULT_YAW_SCALAR);
        pinpoint.setPosX(initialPose.x, DistanceUnit.METER);
        pinpoint.setPosY(initialPose.y, DistanceUnit.METER);
        pinpoint.setHeading(initialPose.heading, AngleUnit.RADIANS);
    }

    @Override
    public int subsystemId() {
        return SUBSYSTEM_ID;
    }

    @Override
    public void readSensors(double dtSeconds) {
        if (pinpoint == null) {
            syncRobotStateFromEstimator();
            return;
        }
        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        if (awaitingRecalReadyRestore) {
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                awaitingRecalReadyRestore = false;
                repinToInitAnchor();
                poseEstimator.clearVisionHeadingReanchor();
                initStationaryElapsedSec = ZERO;
                initHighBiasElapsedSec = ZERO;
                initGyroBiasEmaRadPerSec = ZERO;
                initGyroBiasSeeded = false;
                robotState.pinpointHealthy = true;
                return;
            }
            robotState.pinpointHealthy = false;
            syncRobotStateFromEstimator();
            return;
        }
        if (status != null) {
            robotState.pinpointHealthy = (status == GoBildaPinpointDriver.DeviceStatus.READY);
            if (!robotState.pinpointHealthy) {
                poseEstimator.requestVisionHeadingReanchor();
            }
        }
        double rawX = pinpoint.getPosX(DistanceUnit.METER);
        double rawY = pinpoint.getPosY(DistanceUnit.METER);
        double rawHeading = pinpoint.getHeading(AngleUnit.RADIANS);
        double vx = pinpoint.getVelX(DistanceUnit.METER);
        double vy = pinpoint.getVelY(DistanceUnit.METER);
        double omega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        processOdometrySample(rawX, rawY, rawHeading, vx, vy, omega, dtSeconds);
    }

    @Override
    public void compute(double dtSeconds) {
        if (robotState.visionMeasurementFresh) {
            poseEstimator.fuseVision(
                    robotState.visionMeasurement,
                    robotState.robotVelocity.omega,
                    robotState.timeSinceCameraPitchMoveSec);
            robotState.visionMeasurementFresh = false;
            robotState.visionAcceptedCount = poseEstimator.getVisionAcceptedCount();
            robotState.visionRejectedCount = poseEstimator.getVisionRejectedCount();
        }
        syncRobotStateFromEstimator();
    }

    public boolean injectSimulatedOdometry(
            double rawX,
            double rawY,
            double rawHeadingRad,
            double rawVxFieldOrRobot,
            double rawVyFieldOrRobot,
            double rawOmega,
            double dtSeconds) {
        return processOdometrySample(
                rawX,
                rawY,
                rawHeadingRad,
                rawVxFieldOrRobot,
                rawVyFieldOrRobot,
                rawOmega,
                dtSeconds);
    }

    public void resetPose(Pose2d newPose) {
        if (newPose == null) {
            return;
        }
        resetPose(newPose.x, newPose.y, newPose.heading);
    }

    public void resetPose(double x, double y, double headingRad) {
        poseEstimator.resetPose(x, y, headingRad);
        if (pinpoint != null) {
            pinpoint.setPosX(x, DistanceUnit.METER);
            pinpoint.setPosY(y, DistanceUnit.METER);
            pinpoint.setHeading(headingRad, AngleUnit.RADIANS);
        }
        captureInitAnchor(x, y, headingRad);
        syncRobotStateFromEstimator();
    }

    public void updateInitStationaryGyroMonitor(double dtSeconds) {
        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > ZERO)
                ? Math.min(dtSeconds, MAX_SAFE_DT_SEC)
                : ZERO;
        if (safeDt <= ZERO || !initAnchorValid || awaitingRecalReadyRestore) {
            return;
        }
        Pose2d estPose = poseEstimator.getEstimatedPose();
        ChassisSpeeds vel = poseEstimator.getLastValidRobotVelocity();
        double podSpeed = Math.hypot(vel.vx, vel.vy);
        double omegaMeas = lastRawOmegaValid ? lastRawOmegaRadPerSec : vel.omega;
        double dispFromAnchor = Math.hypot(estPose.x - initAnchorX, estPose.y - initAnchorY);
        double headingDriftRad = Math.abs(MathUtil.angleDiffRad(estPose.heading, initAnchorHeadingRad));

        boolean podsFrozen = Double.isFinite(podSpeed)
                && podSpeed < INIT_STATIONARY_MAX_POD_SPEED_M_PER_S
                && Double.isFinite(dispFromAnchor)
                && dispFromAnchor < INIT_STATIONARY_MAX_DISPLACEMENT_M;
        boolean omegaQuiet = Double.isFinite(omegaMeas)
                && Math.abs(omegaMeas) < INIT_STATIONARY_MAX_OMEGA_RAD_PER_SEC;

        if (podsFrozen && omegaQuiet) {
            if (!initGyroBiasSeeded) {
                initGyroBiasEmaRadPerSec = omegaMeas;
                initGyroBiasSeeded = true;
            } else {
                double alpha = ONE - Math.exp(-safeDt / INIT_BIAS_EMA_TAU_SEC);
                initGyroBiasEmaRadPerSec += alpha * (omegaMeas - initGyroBiasEmaRadPerSec);
            }
            initStationaryElapsedSec += safeDt;
            if (Math.abs(omegaMeas) > INIT_RECAL_OMEGA_THRESHOLD_RAD_PER_SEC) {
                initHighBiasElapsedSec += safeDt;
                if (pinpoint != null
                        && !initRecalTriggered
                        && initHighBiasElapsedSec >= INIT_RECAL_PERSIST_SEC) {
                    initRecalTriggered = true;
                    awaitingRecalReadyRestore = true;
                    initHighBiasElapsedSec = ZERO;
                    initStationaryElapsedSec = ZERO;
                    pinpoint.recalibrateIMU();
                    return;
                }
            } else {
                initHighBiasElapsedSec = ZERO;
            }
            if (initStationaryElapsedSec >= INIT_REPIN_INTERVAL_SEC
                    || headingDriftRad > INIT_REPIN_HEADING_DRIFT_RAD) {
                repinToInitAnchor();
                initStationaryElapsedSec = ZERO;
            }
        } else {
            initStationaryElapsedSec = ZERO;
            initHighBiasElapsedSec = ZERO;
        }
    }

    public void lockInitGyroBiasOnStart() {
        if (awaitingRecalReadyRestore) {
            repinToInitAnchor();
            poseEstimator.clearVisionHeadingReanchor();
            awaitingRecalReadyRestore = false;
        }
        if (initGyroBiasSeeded && Double.isFinite(initGyroBiasEmaRadPerSec)) {
            double clampedBias = MathUtil.clamp(
                    initGyroBiasEmaRadPerSec,
                    -INIT_MAX_LOCKED_BIAS_RAD_PER_SEC,
                    INIT_MAX_LOCKED_BIAS_RAD_PER_SEC);
            poseEstimator.setGyroBiasRadPerSec(clampedBias);
        } else {
            poseEstimator.setGyroBiasRadPerSec(ZERO);
        }
    }

    public double getInitGyroBiasEstimateRadPerSec() {
        return initGyroBiasEmaRadPerSec;
    }

    public void recalibrateImu() {
        if (pinpoint != null) {
            pinpoint.recalibrateIMU();
        }
    }

    public PoseEstimator getPoseEstimator() {
        return poseEstimator;
    }

    private boolean processOdometrySample(
            double rawX,
            double rawY,
            double rawHeadingRad,
            double rawVxFieldOrRobot,
            double rawVyFieldOrRobot,
            double rawOmega,
            double dtSeconds) {
        if (Double.isFinite(rawOmega)) {
            lastRawOmegaRadPerSec = rawOmega;
            lastRawOmegaValid = true;
        } else {
            lastRawOmegaValid = false;
        }
        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > ZERO)
                ? Math.min(dtSeconds, MAX_SAFE_DT_SEC)
                : ZERO;
        double vxRobot = rawVxFieldOrRobot;
        double vyRobot = rawVyFieldOrRobot;
        if (SensorConfig.PINPOINT_VELOCITIES_ARE_FIELD_FRAME
                && Double.isFinite(rawHeadingRad)
                && Double.isFinite(rawVxFieldOrRobot)
                && Double.isFinite(rawVyFieldOrRobot)) {
            double safeOmega = Double.isFinite(rawOmega) ? rawOmega : ZERO;
            double midHeadingRad = MathUtil.wrapAngleRad(rawHeadingRad - HALF * safeOmega * safeDt);
            double cos = Math.cos(midHeadingRad);
            double sin = Math.sin(midHeadingRad);
            vxRobot = rawVxFieldOrRobot * cos + rawVyFieldOrRobot * sin;
            vyRobot = -rawVxFieldOrRobot * sin + rawVyFieldOrRobot * cos;
        }
        boolean accepted = poseEstimator.updateOdometry(
                rawX,
                rawY,
                rawHeadingRad,
                vxRobot,
                vyRobot,
                rawOmega,
                dtSeconds);
        syncRobotStateFromEstimator();
        return accepted;
    }

    private void captureInitAnchor(double x, double y, double headingRad) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(headingRad)) {
            return;
        }
        initAnchorX = x;
        initAnchorY = y;
        initAnchorHeadingRad = MathUtil.wrapAngleRad(headingRad);
        initAnchorValid = true;
        initStationaryElapsedSec = ZERO;
        initHighBiasElapsedSec = ZERO;
        initGyroBiasEmaRadPerSec = ZERO;
        initGyroBiasSeeded = false;
        initRecalTriggered = false;
        awaitingRecalReadyRestore = false;
    }

    private void repinToInitAnchor() {
        if (!initAnchorValid) {
            return;
        }
        if (pinpoint != null) {
            poseEstimator.resetPose(initAnchorX, initAnchorY, initAnchorHeadingRad);
            pinpoint.setPosX(initAnchorX, DistanceUnit.METER);
            pinpoint.setPosY(initAnchorY, DistanceUnit.METER);
            pinpoint.setHeading(initAnchorHeadingRad, AngleUnit.RADIANS);
        } else {
            scratchInitialPose.set(initAnchorX, initAnchorY, initAnchorHeadingRad);
            poseEstimator.resetPose(scratchInitialPose, poseEstimator.getLastRawPinpointPose());
        }
        syncRobotStateFromEstimator();
    }

    private void syncRobotStateFromEstimator() {
        poseEstimator.getEstimatedPoseInto(robotState.pose);
        robotState.rawPinpointPose.copyFrom(poseEstimator.getLastRawPinpointPose());
        robotState.robotVelocity.copyFrom(poseEstimator.getLastValidRobotVelocity());
        robotState.fieldVelocity.copyFrom(poseEstimator.getLastValidFieldVelocity());
        robotState.esdGlitchCount = poseEstimator.getEsdGlitchCount();
        robotState.visionAcceptedCount = poseEstimator.getVisionAcceptedCount();
        robotState.visionRejectedCount = poseEstimator.getVisionRejectedCount();
    }
}
