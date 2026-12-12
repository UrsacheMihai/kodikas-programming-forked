package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.List;
import java.util.concurrent.locks.LockSupport;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.SensorConfig;
import org.kodikas.ftclib.command.Subsystem;
import org.kodikas.ftclib.hardware.CachedServo;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Vec2d;

public final class VisionSubsystem implements Subsystem {

    public static final int SUBSYSTEM_ID = 1;

    public enum VisionMode {
        APRILTAG_HORIZON,
        POLLEN_FLOOR
    }

    private static final String IO_WORKER_THREAD_NAME = "VisionLimelightIoWorker";
    private static final double ZERO = 0.0;
    private static final double ROUND_HALF = 0.5;
    private static final double VALID_FLAG_THRESHOLD = 0.5;
    private static final double CAL_TRIGGER_ON = 1.0;
    private static final double CAL_TRIGGER_OFF = 0.0;
    private static final double MILLIS_TO_SECONDS = 1.0e-3;
    private static final double MILLIS_PER_SECOND = 1000.0;
    private static final double MAX_DT_SECONDS = 0.10;
    private static final double MAX_PITCH_AGE_CAP_SEC = 10.0;
    private static final double PITCH_CHANGE_EPSILON_DEG = 1.0e-4;
    private static final double HSV_DELTA_EPSILON = 1.0e-3;
    private static final double PYTHON_INPUT_CHANGE_EPSILON = 1.0e-6;
    private static final double ORIENTATION_UPDATE_INTERVAL_SEC = 0.050;
    private static final double ORIENTATION_DEADBAND_DEG = 0.5;
    private static final double PYTHON_POSE_DEADBAND_M = 0.01;
    private static final double PYTHON_POSE_DEADBAND_RAD = 0.01;
    private static final double HSV_HUE_MAX = 179.0;
    private static final double HSV_SV_MAX = 255.0;
    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final int MIN_MULTI_TAG_COUNT = 2;
    private static final int INVALID_TAG_ID = -1;
    private static final int PIPELINE_UNSET = -1;
    private static final long ZERO_LONG = 0L;
    private static final long WORKER_RETRY_PARK_NANOS = 50_000_000L;

    private final Limelight3A limelight;
    private final CachedServo limelightServo;
    private final RobotState robotState;
    private final double[] pythonInputs = new double[SensorConfig.LLROBOT_LENGTH];
    private final double[] lastQueuedPythonInputs = new double[SensorConfig.LLROBOT_LENGTH];
    private final double[] stagedPythonInputs = new double[SensorConfig.LLROBOT_LENGTH];
    private final double[] workerPythonInputs = new double[SensorConfig.LLROBOT_LENGTH];
    private final Object pythonInputsLock = new Object();
    private final Thread ioWorkerThread;
    private final Vec2d scratchTagFieldPos = new Vec2d();

    private VisionMode mode = VisionMode.APRILTAG_HORIZON;
    private volatile int desiredPipelineIndex = SensorConfig.LIMELIGHT_PIPELINE_APRILTAG;
    private volatile int confirmedPipelineIndex = PIPELINE_UNSET;
    private volatile boolean pipelineDirty = false;
    private volatile boolean pythonInputsDirty = false;
    private volatile boolean orientationDirty = false;
    private volatile double pendingOrientationDeg = ZERO;
    private volatile boolean workerRunning = false;
    private volatile boolean hsvCalibrationSentToCamera = false;

    private double camOffsetXM = SensorConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_M;
    private double camOffsetYM = SensorConfig.LIMELIGHT_CAMERA_SIDEWAYS_OFFSET_M;
    private double camHeightM = SensorConfig.LIMELIGHT_CAMERA_HEIGHT_M;
    private double floorCamOffsetXM = SensorConfig.LIMELIGHT_FLOOR_CAMERA_FORWARD_OFFSET_M;
    private double floorCamHeightM = SensorConfig.LIMELIGHT_FLOOR_CAMERA_HEIGHT_M;
    private boolean allianceFilterEnabled = true;
    private boolean manualPitchOverrideActive = false;

    private double currentPitchDeg;
    private double targetServoNormalized;
    private double timeSincePitchMoveSec = Double.POSITIVE_INFINITY;
    private double orientationUpdateTimerSec = ORIENTATION_UPDATE_INTERVAL_SEC;
    private double pythonPoseUpdateTimerSec = ORIENTATION_UPDATE_INTERVAL_SEC;
    private double lastQueuedOrientationRad = Double.NaN;
    private boolean initialHiveCheckEnabled = false;
    private FieldConfig.HiveCell confirmedUpHiveCell = null;
    private double confirmedUpHiveCellAgeSec = Double.POSITIVE_INFINITY;
    private int consecutiveAudienceUpFrames = ZERO_INT;
    private int consecutiveScoringUpFrames = ZERO_INT;
    private boolean hsvCalibrationRequested = false;
    private double hsvCalibrationPulseSec = ZERO;
    private long lastProcessedResultTimestampNs = ZERO_LONG;
    private double timeSinceFreshResultSec = ZERO;
    private long pythonInputsQueueCount = ZERO_LONG;
    private long orientationQueueCount = ZERO_LONG;

    public VisionSubsystem(
            Limelight3A limelight,
            Servo limelightServo,
            RobotState robotState) {
        this(
                limelight,
                createServoWrapper(limelightServo),
                robotState);
    }

    public VisionSubsystem(
            Limelight3A limelight,
            CachedServo limelightServo,
            RobotState robotState) {
        this.limelight = limelight;
        this.robotState = (robotState != null) ? robotState : new RobotState();
        this.limelightServo = (limelightServo != null)
                ? limelightServo
                : createServoWrapper(null);
        this.limelightServo.setPwmRangeUs(
                SensorConfig.LIMELIGHT_SERVO_MIN_US,
                SensorConfig.LIMELIGHT_SERVO_MAX_US);

        invalidateLastQueuedPythonInputs();

        this.robotState.calibratedHMin = SensorConfig.POLLEN_DEFAULT_H_MIN;
        this.robotState.calibratedHMax = SensorConfig.POLLEN_DEFAULT_H_MAX;
        this.robotState.calibratedSMin = SensorConfig.POLLEN_DEFAULT_S_MIN;
        this.robotState.calibratedVMin = SensorConfig.POLLEN_DEFAULT_V_MIN;
        this.robotState.hsvCalibrationUpdated = false;

        this.mode = VisionMode.APRILTAG_HORIZON;
        this.desiredPipelineIndex = SensorConfig.LIMELIGHT_PIPELINE_APRILTAG;
        this.currentPitchDeg = SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG;
        this.targetServoNormalized = resolveModeServoNormalized(this.mode);
        this.limelightServo.setTargetPosition(this.targetServoNormalized);
        this.timeSincePitchMoveSec = Double.POSITIVE_INFINITY;

        this.robotState.currentCameraPitchDeg = this.currentPitchDeg;
        this.robotState.timeSinceCameraPitchMoveSec = this.timeSincePitchMoveSec;
        this.robotState.visionPitchBlankoutActive = false;

        populatePythonInputs();

        if (this.limelight != null) {
            this.limelight.setPollRateHz(SensorConfig.LIMELIGHT_POLL_RATE_HZ);
            this.limelight.start();
            this.pipelineDirty = true;
            this.workerRunning = true;
            this.ioWorkerThread = new Thread(this::runIoWorkerLoop, IO_WORKER_THREAD_NAME);
            this.ioWorkerThread.setDaemon(true);
            this.ioWorkerThread.start();
            LockSupport.unpark(this.ioWorkerThread);
        } else {
            this.ioWorkerThread = null;
        }
    }

    private static CachedServo createServoWrapper(Servo rawServo) {
        return new CachedServo(
                rawServo,
                SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_REVERSED,
                ZERO);
    }

    @Override
    public int subsystemId() {
        return SUBSYSTEM_ID;
    }

    @Override
    public void readSensors(double dtSeconds) {
        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > ZERO)
                ? Math.min(dtSeconds, MAX_DT_SECONDS)
                : ZERO;
        if (Double.isFinite(timeSincePitchMoveSec)) {
            timeSincePitchMoveSec = Math.min(MAX_PITCH_AGE_CAP_SEC, timeSincePitchMoveSec + safeDt);
        }
        if (Double.isFinite(confirmedUpHiveCellAgeSec)) {
            confirmedUpHiveCellAgeSec = Math.min(
                    MAX_PITCH_AGE_CAP_SEC,
                    confirmedUpHiveCellAgeSec + safeDt);
        }
        orientationUpdateTimerSec = Math.min(
                MAX_PITCH_AGE_CAP_SEC,
                orientationUpdateTimerSec + safeDt);
        pythonPoseUpdateTimerSec = Math.min(
                MAX_PITCH_AGE_CAP_SEC,
                pythonPoseUpdateTimerSec + safeDt);

        boolean blankoutActive = isBlankoutActive();
        robotState.timeSinceCameraPitchMoveSec = timeSincePitchMoveSec;
        robotState.currentCameraPitchDeg = currentPitchDeg;
        robotState.visionPitchBlankoutActive = blankoutActive;

        if (hsvCalibrationRequested && hsvCalibrationSentToCamera && !blankoutActive) {
            hsvCalibrationPulseSec += safeDt;
        }

        if (blankoutActive || mode != VisionMode.APRILTAG_HORIZON) {
            robotState.visionMeasurementFresh = false;
        }

        if (limelight == null) {
            return;
        }

        robotState.visionMeasurementFresh = false;
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            timeSinceFreshResultSec = ZERO;
            if (mode == VisionMode.APRILTAG_HORIZON) {
                robotState.visionMeasurement.clear();
            } else {
                clearPollenState();
            }
            return;
        }

        long timestampNs = result.getControlHubTimeStampNanos();
        if (timestampNs != ZERO_LONG && timestampNs == lastProcessedResultTimestampNs) {
            timeSinceFreshResultSec += safeDt;
            if (mode == VisionMode.POLLEN_FLOOR
                    && timeSinceFreshResultSec * MILLIS_PER_SECOND > SensorConfig.VISION_MAX_STALENESS_MS) {
                clearPollenState();
            }
            return;
        }
        lastProcessedResultTimestampNs = timestampNs;
        timeSinceFreshResultSec = ZERO;

        if (mode == VisionMode.APRILTAG_HORIZON) {
            if (!result.isValid()) {
                robotState.visionMeasurement.clear();
                return;
            }
            readAprilTagResult(result, blankoutActive);
        } else {
            readPollenResult(result);
        }
    }

    @Override
    public void compute(double dtSeconds) {
        targetServoNormalized = resolveModeServoNormalized(mode);
        limelightServo.setTargetPosition(targetServoNormalized);
        populatePythonInputs();
    }

    @Override
    public void writeActuators() {
        limelightServo.flush();

        boolean shouldWakeWorker = false;
        if (desiredPipelineIndex != confirmedPipelineIndex) {
            pipelineDirty = true;
            shouldWakeWorker = true;
        }

        if (mode == VisionMode.POLLEN_FLOOR) {
            boolean needsCalSend = hsvCalibrationRequested
                    && !isBlankoutActive()
                    && !hsvCalibrationSentToCamera;
            boolean staticOrFilterChanged = haveStaticOrFilterPythonInputsChanged();
            boolean poseOnlyDue = !staticOrFilterChanged
                    && (pythonPoseUpdateTimerSec >= ORIENTATION_UPDATE_INTERVAL_SEC)
                    && hasPythonPoseMovedPastDeadband();
            if (staticOrFilterChanged || poseOnlyDue || needsCalSend) {
                copyArray(pythonInputs, lastQueuedPythonInputs);
                synchronized (pythonInputsLock) {
                    copyArray(pythonInputs, stagedPythonInputs);
                }
                pythonInputsQueueCount++;
                pythonInputsDirty = true;
                pythonPoseUpdateTimerSec = ZERO;
                shouldWakeWorker = true;
                if (limelight == null && needsCalSend) {
                    hsvCalibrationSentToCamera = true;
                }
            }
        } else {
            boolean connectedOrSim = (limelight == null) || limelight.isConnected();
            if (connectedOrSim && orientationUpdateTimerSec >= ORIENTATION_UPDATE_INTERVAL_SEC) {
                double wrappedHeadingRad = MathUtil.wrapAngleRad(robotState.pose.heading);
                if (Double.isFinite(wrappedHeadingRad)) {
                    boolean firstOrientation = Double.isNaN(lastQueuedOrientationRad);
                    double deltaDeg = firstOrientation
                            ? ORIENTATION_DEADBAND_DEG
                            : Math.abs(Math.toDegrees(
                                    MathUtil.angleDiffRad(
                                            wrappedHeadingRad,
                                            lastQueuedOrientationRad)));
                    if (firstOrientation || deltaDeg >= ORIENTATION_DEADBAND_DEG) {
                        lastQueuedOrientationRad = wrappedHeadingRad;
                        pendingOrientationDeg = Math.toDegrees(wrappedHeadingRad);
                        orientationDirty = true;
                        orientationUpdateTimerSec = ZERO;
                        orientationQueueCount++;
                        shouldWakeWorker = true;
                    }
                }
            }
        }

        if (shouldWakeWorker && ioWorkerThread != null) {
            LockSupport.unpark(ioWorkerThread);
        }
    }

    public void setMode(VisionMode newMode) {
        if (newMode == null) {
            return;
        }
        if (mode == newMode) {
            if (manualPitchOverrideActive) {
                return;
            }
            double modePitchDeg = (newMode == VisionMode.POLLEN_FLOOR)
                    ? SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG
                    : SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG;
            if (Math.abs(modePitchDeg - currentPitchDeg) <= PITCH_CHANGE_EPSILON_DEG) {
                return;
            }
        } else {
            manualPitchOverrideActive = false;
        }

        double desiredPitchDeg = (newMode == VisionMode.POLLEN_FLOOR)
                ? SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG
                : SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG;
        int nextPipeline = (newMode == VisionMode.POLLEN_FLOOR)
                ? SensorConfig.LIMELIGHT_PIPELINE_POLLEN
                : SensorConfig.LIMELIGHT_PIPELINE_APRILTAG;

        boolean pitchChanged = Math.abs(desiredPitchDeg - currentPitchDeg) > PITCH_CHANGE_EPSILON_DEG;

        mode = newMode;
        desiredPipelineIndex = nextPipeline;
        lastProcessedResultTimestampNs = ZERO_LONG;
        timeSinceFreshResultSec = ZERO;

        if (pitchChanged) {
            currentPitchDeg = desiredPitchDeg;
            targetServoNormalized = resolveModeServoNormalized(newMode);
            limelightServo.setTargetPosition(targetServoNormalized);
            timeSincePitchMoveSec = ZERO;
            robotState.timeSinceCameraPitchMoveSec = ZERO;
            robotState.currentCameraPitchDeg = currentPitchDeg;
            robotState.visionPitchBlankoutActive = true;
        }

        if (newMode == VisionMode.POLLEN_FLOOR) {
            robotState.visionMeasurementFresh = false;
            robotState.visionMeasurement.clear();
            orientationDirty = false;
            invalidateLastQueuedPythonInputs();
            pythonPoseUpdateTimerSec = ORIENTATION_UPDATE_INTERVAL_SEC;
        } else {
            clearPollenState();
            pythonInputsDirty = false;
            hsvCalibrationRequested = false;
            hsvCalibrationSentToCamera = false;
            hsvCalibrationPulseSec = ZERO;
            lastQueuedOrientationRad = Double.NaN;
            orientationUpdateTimerSec = ORIENTATION_UPDATE_INTERVAL_SEC;
        }
        populatePythonInputs();
    }

    public void setAllianceFilterEnabled(boolean enabled) {
        this.allianceFilterEnabled = enabled;
        populatePythonInputs();
    }

    public boolean isAllianceFilterEnabled() {
        return allianceFilterEnabled;
    }

    public void setManualPitchOverrideDeg(double pitchDeg) {
        if (!Double.isFinite(pitchDeg)) {
            return;
        }
        boolean pitchChanged = !manualPitchOverrideActive
                || Math.abs(pitchDeg - currentPitchDeg) > PITCH_CHANGE_EPSILON_DEG;
        manualPitchOverrideActive = true;
        currentPitchDeg = pitchDeg;
        targetServoNormalized = computeServoNormalized(pitchDeg);
        limelightServo.setTargetPosition(targetServoNormalized);
        if (pitchChanged) {
            timeSincePitchMoveSec = ZERO;
            robotState.timeSinceCameraPitchMoveSec = ZERO;
            robotState.currentCameraPitchDeg = currentPitchDeg;
            robotState.visionPitchBlankoutActive = true;
        }
        populatePythonInputs();
    }

    public void clearManualPitchOverride() {
        manualPitchOverrideActive = false;
        double modePitchDeg = (mode == VisionMode.POLLEN_FLOOR)
                ? SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG
                : SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG;
        boolean pitchChanged = Math.abs(modePitchDeg - currentPitchDeg) > PITCH_CHANGE_EPSILON_DEG;
        currentPitchDeg = modePitchDeg;
        targetServoNormalized = computeServoNormalized(currentPitchDeg);
        limelightServo.setTargetPosition(targetServoNormalized);
        if (pitchChanged) {
            timeSincePitchMoveSec = ZERO;
            robotState.timeSinceCameraPitchMoveSec = ZERO;
            robotState.currentCameraPitchDeg = currentPitchDeg;
            robotState.visionPitchBlankoutActive = true;
        }
        populatePythonInputs();
    }

    public boolean isManualPitchOverrideActive() {
        return manualPitchOverrideActive;
    }

    public void setCameraExtrinsicsOverride(
            double camForwardOffsetM,
            double camSidewaysOffsetM,
            double camHeightM) {
        if (Double.isFinite(camForwardOffsetM)) {
            this.camOffsetXM = camForwardOffsetM;
            this.floorCamOffsetXM = camForwardOffsetM;
        }
        if (Double.isFinite(camSidewaysOffsetM)) {
            this.camOffsetYM = camSidewaysOffsetM;
        }
        if (Double.isFinite(camHeightM) && camHeightM > ZERO) {
            this.camHeightM = camHeightM;
            this.floorCamHeightM = camHeightM;
        }
        populatePythonInputs();
    }

    public void setFloorCameraExtrinsicsOverride(
            double floorCamForwardOffsetM,
            double floorCamHeightM) {
        if (Double.isFinite(floorCamForwardOffsetM)) {
            this.floorCamOffsetXM = floorCamForwardOffsetM;
        }
        if (Double.isFinite(floorCamHeightM) && floorCamHeightM > ZERO) {
            this.floorCamHeightM = floorCamHeightM;
        }
        populatePythonInputs();
    }

    public double getCamOffsetXM() {
        return camOffsetXM;
    }

    public double getCamOffsetYM() {
        return camOffsetYM;
    }

    public double getCamHeightM() {
        return camHeightM;
    }

    public double getFloorCamOffsetXM() {
        return floorCamOffsetXM;
    }

    public double getFloorCamHeightM() {
        return floorCamHeightM;
    }

    public VisionMode getMode() {
        return mode;
    }

    public void requestHsvCalibration() {
        setMode(VisionMode.POLLEN_FLOOR);
        hsvCalibrationRequested = true;
        hsvCalibrationSentToCamera = false;
        hsvCalibrationPulseSec = ZERO;
        robotState.hsvCalibrationUpdated = false;
        populatePythonInputs();
    }

    public void enableInitialHiveCheck(boolean enabled) {
        initialHiveCheckEnabled = enabled;
    }

    public boolean isInitialHiveCheckEnabled() {
        return initialHiveCheckEnabled;
    }

    public boolean isHiveCellConfirmedUp(FieldConfig.HiveCell expectedCell) {
        return expectedCell != null
                && expectedCell == confirmedUpHiveCell
                && confirmedUpHiveCellAgeSec <= SensorConfig.HIVE_UP_CONFIRM_MAX_AGE_SEC;
    }

    public FieldConfig.HiveCell getConfirmedUpHiveCell() {
        return (confirmedUpHiveCellAgeSec <= SensorConfig.HIVE_UP_CONFIRM_MAX_AGE_SEC)
                ? confirmedUpHiveCell
                : null;
    }

    public void resetHiveUpConfirmation() {
        confirmedUpHiveCell = null;
        confirmedUpHiveCellAgeSec = Double.POSITIVE_INFINITY;
        consecutiveAudienceUpFrames = ZERO_INT;
        consecutiveScoringUpFrames = ZERO_INT;
    }

    public boolean observeHiveTagElevation(int tagId, double tagFloorZM, double tagAreaPercent) {
        if (isBlankoutActive()
                || !Double.isFinite(tagFloorZM)
                || !Double.isFinite(tagAreaPercent)
                || tagAreaPercent < SensorConfig.VISION_MIN_TAG_AREA_PERCENT) {
            return false;
        }
        FieldConfig.HiveCell ownCell = FieldConfig.classifyHiveTagCell(robotState.alliance, tagId);
        if (ownCell == null) {
            return false;
        }
        updateCellElevationConfirmation(ownCell, true, tagFloorZM);
        return isHiveCellConfirmedUp(ownCell);
    }

    public boolean isBlankoutActive() {
        return timeSincePitchMoveSec < SensorConfig.VISION_PITCH_BLANKOUT_SEC;
    }

    public double getTargetServoNormalized() {
        return targetServoNormalized;
    }

    public double getCurrentPitchDeg() {
        return currentPitchDeg;
    }

    public double getPythonInput(int index) {
        if (index < ZERO_INT || index >= pythonInputs.length) {
            return ZERO;
        }
        return pythonInputs[index];
    }

    public long getPythonInputsQueueCount() {
        return pythonInputsQueueCount;
    }

    public long getOrientationQueueCount() {
        return orientationQueueCount;
    }

    public int getDesiredPipelineIndex() {
        return desiredPipelineIndex;
    }

    public int getConfirmedPipelineIndex() {
        return confirmedPipelineIndex;
    }

    public boolean isPipelineDirty() {
        return pipelineDirty;
    }

    public boolean isPythonInputsDirty() {
        return pythonInputsDirty;
    }

    public boolean isOrientationDirty() {
        return orientationDirty;
    }

    public CachedServo getLimelightServo() {
        return limelightServo;
    }

    public void stop() {
        workerRunning = false;
        if (ioWorkerThread != null) {
            LockSupport.unpark(ioWorkerThread);
            ioWorkerThread.interrupt();
        }
        if (limelight != null) {
            limelight.stop();
        }
    }

    public boolean processAprilTagObservation(
            double rawBotposeX,
            double rawBotposeY,
            double rawHeadingRad,
            double latencyMs,
            long stalenessMs,
            double tagAreaPercent,
            double tagDistM,
            int primaryTagId) {
        return processAprilTagObservation(
                rawBotposeX,
                rawBotposeY,
                rawHeadingRad,
                latencyMs,
                stalenessMs,
                tagAreaPercent,
                tagDistM,
                primaryTagId,
                ONE_INT);
    }

    public boolean processAprilTagObservation(
            double rawBotposeX,
            double rawBotposeY,
            double rawHeadingRad,
            double latencyMs,
            long stalenessMs,
            double tagAreaPercent,
            double tagDistM,
            int primaryTagId,
            int confirmedTagCount) {
        return processAprilTagObservation(
                rawBotposeX,
                rawBotposeY,
                rawHeadingRad,
                latencyMs,
                stalenessMs,
                tagAreaPercent,
                tagDistM,
                primaryTagId,
                confirmedTagCount,
                Double.NaN);
    }

    public boolean processAprilTagObservation(
            double rawBotposeX,
            double rawBotposeY,
            double rawHeadingRad,
            double latencyMs,
            long stalenessMs,
            double tagAreaPercent,
            double tagDistM,
            int primaryTagId,
            int confirmedTagCount,
            double mt1HeadingRad) {
        robotState.visionMeasurementFresh = false;
        robotState.visionMeasurement.clear();

        if (mode != VisionMode.APRILTAG_HORIZON) {
            return false;
        }
        if (isBlankoutActive() || robotState.isHiveSeesawInTransit()) {
            return false;
        }
        double omegaRadPerSec = robotState.robotVelocity.omega;
        if (!Double.isFinite(omegaRadPerSec)
                || Math.abs(omegaRadPerSec) > SensorConfig.VISION_MAX_OMEGA_RAD_PER_SEC) {
            return false;
        }
        if (stalenessMs < ZERO_LONG || stalenessMs > SensorConfig.VISION_MAX_STALENESS_MS) {
            return false;
        }
        if (!Double.isFinite(latencyMs)
                || latencyMs < ZERO
                || latencyMs > SensorConfig.VISION_MAX_LATENCY_MS) {
            return false;
        }
        if (!Double.isFinite(tagAreaPercent)
                || tagAreaPercent < SensorConfig.VISION_MIN_TAG_AREA_PERCENT) {
            return false;
        }
        if (!Double.isFinite(rawBotposeX)
                || !Double.isFinite(rawBotposeY)
                || !Double.isFinite(rawHeadingRad)
                || !Double.isFinite(tagDistM)) {
            return false;
        }

        double fieldX = SensorConfig.LIMELIGHT_BOTPOSE_CENTER_ORIGIN
                ? rawBotposeX + FieldConfig.FIELD_HALF_METERS
                : rawBotposeX;
        double fieldY = SensorConfig.LIMELIGHT_BOTPOSE_CENTER_ORIGIN
                ? rawBotposeY + FieldConfig.FIELD_HALF_METERS
                : rawBotposeY;
        if (!FieldConfig.isInsideFieldBounds(fieldX, fieldY)) {
            return false;
        }

        if (!FieldConfig.isActiveAllianceUpTag(
                robotState.alliance,
                robotState.activeHiveCell,
                primaryTagId)) {
            return false;
        }

        if (initialHiveCheckEnabled
                && !robotState.initialHiveTagConfirmed
                && robotState.activeHiveCell != null) {
            robotState.detectedInitialHiveCell = robotState.activeHiveCell;
            robotState.initialHiveTagConfirmed = true;
        }

        double wrappedHeadingRad = MathUtil.wrapAngleRad(rawHeadingRad);
        double safeDistM = Math.max(ZERO, tagDistM);
        int safeTagCount = Math.max(ONE_INT, confirmedTagCount);
        double combinedLatencySec = (latencyMs + (double) stalenessMs) * MILLIS_TO_SECONDS;
        double validMt1HeadingRad = (safeTagCount >= MIN_MULTI_TAG_COUNT && Double.isFinite(mt1HeadingRad))
                ? MathUtil.wrapAngleRad(mt1HeadingRad)
                : Double.NaN;
        robotState.visionMeasurement.set(
                fieldX,
                fieldY,
                wrappedHeadingRad,
                combinedLatencySec,
                tagAreaPercent,
                safeDistM,
                primaryTagId,
                safeTagCount,
                validMt1HeadingRad,
                true);
        robotState.visionMeasurementFresh = true;
        return true;
    }

    public boolean processPollenPythonOutput(double[] llpython) {
        if (mode != VisionMode.POLLEN_FLOOR || isBlankoutActive()) {
            clearPollenState();
            return false;
        }
        if (llpython == null || llpython.length < SensorConfig.LLPYTHON_LENGTH) {
            clearPollenState();
            return false;
        }

        double validFlag = llpython[SensorConfig.LLPYTHON_IDX_VALID];
        double dxFwdM = llpython[SensorConfig.LLPYTHON_IDX_DX_FWD];
        double dyLeftM = llpython[SensorConfig.LLPYTHON_IDX_DY_LEFT];
        double countVal = llpython[SensorConfig.LLPYTHON_IDX_COUNT];
        double hMin = llpython[SensorConfig.LLPYTHON_IDX_H_MIN];
        double hMax = llpython[SensorConfig.LLPYTHON_IDX_H_MAX];
        double sMin = llpython[SensorConfig.LLPYTHON_IDX_S_MIN];
        double vMin = llpython[SensorConfig.LLPYTHON_IDX_V_MIN];

        if (hsvCalibrationRequested && isValidHsvTuple(hMin, hMax, sMin, vMin)) {
            boolean changedFromCurrent =
                    Math.abs(hMin - robotState.calibratedHMin) > HSV_DELTA_EPSILON
                            || Math.abs(hMax - robotState.calibratedHMax) > HSV_DELTA_EPSILON
                            || Math.abs(sMin - robotState.calibratedSMin) > HSV_DELTA_EPSILON
                            || Math.abs(vMin - robotState.calibratedVMin) > HSV_DELTA_EPSILON;
            boolean readyToCommit = (limelight == null)
                    || (hsvCalibrationSentToCamera
                            && (changedFromCurrent
                                    || hsvCalibrationPulseSec >= SensorConfig.VISION_PITCH_BLANKOUT_SEC));
            if (readyToCommit) {
                robotState.calibratedHMin = hMin;
                robotState.calibratedHMax = hMax;
                robotState.calibratedSMin = sMin;
                robotState.calibratedVMin = vMin;
                robotState.hsvCalibrationUpdated = true;
                hsvCalibrationRequested = false;
                hsvCalibrationSentToCamera = false;
                hsvCalibrationPulseSec = ZERO;
                populatePythonInputs();
            }
        }

        boolean detected = Double.isFinite(validFlag)
                && validFlag > VALID_FLAG_THRESHOLD
                && Double.isFinite(dxFwdM)
                && Double.isFinite(dyLeftM);
        if (detected) {
            robotState.pollenVisible = true;
            robotState.pollenRobotRelative.set(dxFwdM, dyLeftM);
            int parsedCount = Double.isFinite(countVal)
                    ? Math.max(ZERO_INT, (int) Math.floor(countVal + ROUND_HALF))
                    : ZERO_INT;
            robotState.pollenVisibleCount = parsedCount;
            return true;
        }

        clearPollenState();
        return false;
    }

    private void runIoWorkerLoop() {
        while (workerRunning) {
            boolean hasWork = pipelineDirty || pythonInputsDirty || orientationDirty;
            if (!hasWork) {
                LockSupport.park();
                continue;
            }

            boolean anyFailure = false;

            if (pipelineDirty) {
                int targetPipeline = desiredPipelineIndex;
                pipelineDirty = false;
                if (limelight.isConnected() && limelight.pipelineSwitch(targetPipeline)) {
                    confirmedPipelineIndex = targetPipeline;
                    if (desiredPipelineIndex != confirmedPipelineIndex) {
                        pipelineDirty = true;
                    }
                } else {
                    pipelineDirty = true;
                    anyFailure = true;
                }
            }

            if (pythonInputsDirty) {
                if (desiredPipelineIndex != SensorConfig.LIMELIGHT_PIPELINE_POLLEN) {
                    pythonInputsDirty = false;
                } else if (confirmedPipelineIndex != SensorConfig.LIMELIGHT_PIPELINE_POLLEN) {
                    anyFailure = true;
                } else {
                    pythonInputsDirty = false;
                    synchronized (pythonInputsLock) {
                        copyArray(stagedPythonInputs, workerPythonInputs);
                    }
                    if (limelight.isConnected() && limelight.updatePythonInputs(workerPythonInputs)) {
                        if (workerPythonInputs[SensorConfig.LLROBOT_IDX_CAL_TRIGGER]
                                > VALID_FLAG_THRESHOLD) {
                            hsvCalibrationSentToCamera = true;
                        }
                    } else {
                        pythonInputsDirty = true;
                        anyFailure = true;
                    }
                }
            }

            if (orientationDirty) {
                if (desiredPipelineIndex != SensorConfig.LIMELIGHT_PIPELINE_APRILTAG) {
                    orientationDirty = false;
                } else {
                    double orientationDeg = pendingOrientationDeg;
                    orientationDirty = false;
                    if (limelight.isConnected()) {
                        if (!limelight.updateRobotOrientation(orientationDeg)) {
                            orientationDirty = true;
                            anyFailure = true;
                        }
                    } else {
                        orientationDirty = true;
                        anyFailure = true;
                    }
                }
            }

            if (anyFailure && workerRunning) {
                LockSupport.parkNanos(WORKER_RETRY_PARK_NANOS);
            }
        }
    }

    private void readAprilTagResult(LLResult result, boolean blankoutActive) {
        if (result.getPipelineIndex() != SensorConfig.LIMELIGHT_PIPELINE_APRILTAG) {
            robotState.visionMeasurement.clear();
            return;
        }

        double totalLatencyMs = result.getCaptureLatency()
                + result.getTargetingLatency()
                + result.getParseLatency();
        long stalenessMs = result.getStaleness();

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        int fiducialCount = (fiducials != null) ? fiducials.size() : ZERO_INT;
        if (fiducialCount <= ZERO_INT) {
            robotState.visionMeasurement.clear();
            return;
        }

        double omegaRadPerSec = robotState.robotVelocity.omega;
        boolean omegaValid = Double.isFinite(omegaRadPerSec)
                && Math.abs(omegaRadPerSec) <= SensorConfig.VISION_MAX_OMEGA_RAD_PER_SEC;
        boolean timingValid = !blankoutActive
                && omegaValid
                && stalenessMs >= ZERO_LONG
                && stalenessMs <= SensorConfig.VISION_MAX_STALENESS_MS
                && totalLatencyMs >= ZERO
                && totalLatencyMs <= SensorConfig.VISION_MAX_LATENCY_MS;

        double pitchRad = Math.toRadians(currentPitchDeg);
        double cosPitch = Math.cos(pitchRad);
        double sinPitch = Math.sin(pitchRad);

        boolean sawOwnDownCellTag = false;
        boolean multiTagCorrupted = false;
        int confirmedOwnUpCount = ZERO_INT;
        int bestUpTagId = INVALID_TAG_ID;
        double bestUpTagArea = ZERO;
        boolean bestUpHasCamPos = false;
        double bestUpCx = ZERO;
        double bestUpCy = ZERO;
        double bestUpCz = ZERO;
        double bestUpCamDistM = ZERO;

        for (int i = ZERO_INT; i < fiducialCount; i++) {
            LLResultTypes.FiducialResult fiducial = fiducials.get(i);
            if (fiducial == null) {
                continue;
            }
            int fidId = fiducial.getFiducialId();
            double area = fiducial.getTargetArea();
            boolean hasCamPos = false;
            double cx = ZERO;
            double cy = ZERO;
            double cz = ZERO;
            double camDistM = ZERO;
            double estTagFloorZ = Double.NaN;

            Pose3D camPose = fiducial.getTargetPoseCameraSpace();
            Position camPos = (camPose != null) ? camPose.getPosition() : null;
            if (camPos != null) {
                cx = (camPos.unit != null) ? camPos.unit.toMeters(camPos.x) : camPos.x;
                cy = (camPos.unit != null) ? camPos.unit.toMeters(camPos.y) : camPos.y;
                cz = (camPos.unit != null) ? camPos.unit.toMeters(camPos.z) : camPos.z;
                if (Double.isFinite(cx) && Double.isFinite(cy) && Double.isFinite(cz) && cz > ZERO) {
                    hasCamPos = true;
                    camDistM = Math.hypot(cx, Math.hypot(cy, cz));
                    double camToTagVertZ = cz * sinPitch - cy * cosPitch;
                    estTagFloorZ = camHeightM + camToTagVertZ;
                }
            }

            FieldConfig.Alliance fidAlliance = FieldConfig.classifyHiveTagAlliance(fidId);
            FieldConfig.HiveCell fidOwnCell = FieldConfig.classifyHiveTagCell(robotState.alliance, fidId);

            if (timingValid && area >= SensorConfig.VISION_MIN_TAG_AREA_PERCENT && fidOwnCell != null) {
                updateCellElevationConfirmation(fidOwnCell, hasCamPos, estTagFloorZ);
            }

            boolean elevationMatchesUp = !hasCamPos
                    || estTagFloorZ >= FieldConfig.HIVE_TAG_UP_CONFIRM_MIN_Z_M;
            boolean isExpectedOwnUp = fidOwnCell != null
                    && (robotState.activeHiveCell == null || fidOwnCell == robotState.activeHiveCell)
                    && elevationMatchesUp;

            if (!isExpectedOwnUp) {
                multiTagCorrupted = true;
                if (fidAlliance == robotState.alliance && fidOwnCell != null) {
                    sawOwnDownCellTag = true;
                }
            } else {
                confirmedOwnUpCount += ONE_INT;
                if (area >= bestUpTagArea) {
                    bestUpTagArea = area;
                    bestUpTagId = fidId;
                    bestUpHasCamPos = hasCamPos;
                    bestUpCx = cx;
                    bestUpCy = cy;
                    bestUpCz = cz;
                    bestUpCamDistM = camDistM;
                }
            }
        }

        if (sawOwnDownCellTag || bestUpTagId == INVALID_TAG_ID) {
            robotState.visionMeasurement.clear();
            return;
        }

        if (multiTagCorrupted) {
            if (!bestUpHasCamPos
                    || !FieldConfig.getHiveTagFieldPositionInto(bestUpTagId, scratchTagFieldPos)) {
                robotState.visionMeasurement.clear();
                return;
            }
            double camToTagFwd = bestUpCz * cosPitch + bestUpCy * sinPitch;
            double camToTagLeft = -bestUpCx;
            double robotToTagFwd = camOffsetXM + camToTagFwd;
            double robotToTagLeft = camOffsetYM + camToTagLeft;
            double headingRad = robotState.pose.heading;
            double cosH = Math.cos(headingRad);
            double sinH = Math.sin(headingRad);
            double reconFieldX = scratchTagFieldPos.x - (robotToTagFwd * cosH - robotToTagLeft * sinH);
            double reconFieldY = scratchTagFieldPos.y - (robotToTagFwd * sinH + robotToTagLeft * cosH);
            double rawReconX = SensorConfig.LIMELIGHT_BOTPOSE_CENTER_ORIGIN
                    ? reconFieldX - FieldConfig.FIELD_HALF_METERS
                    : reconFieldX;
            double rawReconY = SensorConfig.LIMELIGHT_BOTPOSE_CENTER_ORIGIN
                    ? reconFieldY - FieldConfig.FIELD_HALF_METERS
                    : reconFieldY;
            processAprilTagObservation(
                    rawReconX,
                    rawReconY,
                    headingRad,
                    totalLatencyMs,
                    stalenessMs,
                    bestUpTagArea,
                    bestUpCamDistM,
                    bestUpTagId,
                    ONE_INT);
            return;
        }

        Pose3D mt2Pose = result.getBotpose_MT2();
        Pose3D mt1Pose = result.getBotpose();
        Pose3D botpose = isPosePopulated(mt2Pose) ? mt2Pose : mt1Pose;
        if (!isPosePopulated(botpose)) {
            robotState.visionMeasurement.clear();
            return;
        }
        if (result.getBotposeTagCount() <= ZERO_INT) {
            robotState.visionMeasurement.clear();
            return;
        }

        Position pos = botpose.getPosition();
        YawPitchRollAngles orient = botpose.getOrientation();
        double rawX = (pos.unit != null) ? pos.unit.toMeters(pos.x) : pos.x;
        double rawY = (pos.unit != null) ? pos.unit.toMeters(pos.y) : pos.y;
        double rawHeadingRad = orient.getYaw(AngleUnit.RADIANS);
        double tagAreaPercent = (bestUpTagArea > ZERO) ? bestUpTagArea : result.getBotposeAvgArea();
        if (tagAreaPercent <= ZERO) {
            tagAreaPercent = result.getTa();
        }
        double tagDistM = result.getBotposeAvgDist();
        if (tagDistM <= ZERO && bestUpCamDistM > ZERO) {
            tagDistM = bestUpCamDistM;
        }
        int effectiveTagCount = Math.max(
                ONE_INT,
                Math.min(confirmedOwnUpCount, result.getBotposeTagCount()));
        double mt1HeadingRad = Double.NaN;
        if (effectiveTagCount >= MIN_MULTI_TAG_COUNT && isPosePopulated(mt1Pose)) {
            YawPitchRollAngles mt1Orient = mt1Pose.getOrientation();
            double rawMt1YawRad = mt1Orient.getYaw(AngleUnit.RADIANS);
            if (Double.isFinite(rawMt1YawRad)) {
                mt1HeadingRad = MathUtil.wrapAngleRad(rawMt1YawRad);
            }
        }

        processAprilTagObservation(
                rawX,
                rawY,
                rawHeadingRad,
                totalLatencyMs,
                stalenessMs,
                tagAreaPercent,
                tagDistM,
                bestUpTagId,
                effectiveTagCount,
                mt1HeadingRad);
    }

    private void readPollenResult(LLResult result) {
        if (result.getPipelineIndex() != SensorConfig.LIMELIGHT_PIPELINE_POLLEN) {
            clearPollenState();
            return;
        }
        long stalenessMs = result.getStaleness();
        if (stalenessMs < ZERO_LONG || stalenessMs > SensorConfig.VISION_MAX_STALENESS_MS) {
            clearPollenState();
            return;
        }
        processPollenPythonOutput(result.getPythonOutput());
    }

    private void updateCellElevationConfirmation(
            FieldConfig.HiveCell cell,
            boolean hasCamPos,
            double estTagFloorZ) {
        boolean confirmedElevated = !hasCamPos
                || estTagFloorZ >= FieldConfig.HIVE_TAG_UP_CONFIRM_MIN_Z_M;
        if (!confirmedElevated) {
            if (cell == FieldConfig.HiveCell.AUDIENCE) {
                consecutiveAudienceUpFrames = ZERO_INT;
            } else {
                consecutiveScoringUpFrames = ZERO_INT;
            }
            return;
        }
        if (cell == FieldConfig.HiveCell.AUDIENCE) {
            consecutiveAudienceUpFrames += ONE_INT;
            consecutiveScoringUpFrames = ZERO_INT;
            if (consecutiveAudienceUpFrames >= SensorConfig.HIVE_UP_CONFIRM_MIN_CONSECUTIVE_FRAMES) {
                confirmedUpHiveCell = FieldConfig.HiveCell.AUDIENCE;
                confirmedUpHiveCellAgeSec = ZERO;
                if (initialHiveCheckEnabled && !robotState.initialHiveTagConfirmed) {
                    robotState.detectedInitialHiveCell = cell;
                    robotState.initialHiveTagConfirmed = true;
                }
            }
        } else {
            consecutiveScoringUpFrames += ONE_INT;
            consecutiveAudienceUpFrames = ZERO_INT;
            if (consecutiveScoringUpFrames >= SensorConfig.HIVE_UP_CONFIRM_MIN_CONSECUTIVE_FRAMES) {
                confirmedUpHiveCell = FieldConfig.HiveCell.SCORING;
                confirmedUpHiveCellAgeSec = ZERO;
                if (initialHiveCheckEnabled && !robotState.initialHiveTagConfirmed) {
                    robotState.detectedInitialHiveCell = cell;
                    robotState.initialHiveTagConfirmed = true;
                }
            }
        }
    }

    private void clearPollenState() {
        robotState.pollenVisible = false;
        robotState.pollenRobotRelative.set(ZERO, ZERO);
        robotState.pollenVisibleCount = ZERO_INT;
    }

    private static boolean isPosePopulated(Pose3D pose) {
        if (pose == null || pose.getPosition() == null || pose.getOrientation() == null) {
            return false;
        }
        Position p = pose.getPosition();
        return Math.abs(p.x) > PITCH_CHANGE_EPSILON_DEG
                || Math.abs(p.y) > PITCH_CHANGE_EPSILON_DEG
                || Math.abs(p.z) > PITCH_CHANGE_EPSILON_DEG;
    }

    private double resolveModeServoNormalized(VisionMode targetMode) {
        if (manualPitchOverrideActive) {
            return computeServoNormalized(currentPitchDeg);
        }
        double modePitchDeg = (targetMode == VisionMode.POLLEN_FLOOR)
                ? SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG
                : SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG;
        if (Math.abs(currentPitchDeg - modePitchDeg) <= PITCH_CHANGE_EPSILON_DEG) {
            return computeServoNormalized(modePitchDeg);
        }
        return computeServoNormalized(currentPitchDeg);
    }

    private double computeServoNormalized(double pitchDeg) {
        return SensorConfig.pitchDegToServoNormalized(pitchDeg);
    }

    private void populatePythonInputs() {
        double triggerValue = (hsvCalibrationRequested && !isBlankoutActive())
                ? CAL_TRIGGER_ON
                : CAL_TRIGGER_OFF;
        double roundedS = Math.floor(
                MathUtil.clamp(robotState.calibratedSMin, ZERO, HSV_SV_MAX) + ROUND_HALF);
        double roundedV = Math.floor(
                MathUtil.clamp(robotState.calibratedVMin, ZERO, HSV_SV_MAX) + ROUND_HALF);
        double packedSV = roundedS * SensorConfig.LLROBOT_SV_PACK_SCALE + roundedV;

        double safePoseX = Double.isFinite(robotState.pose.x) ? robotState.pose.x : ZERO;
        double safePoseY = Double.isFinite(robotState.pose.y) ? robotState.pose.y : ZERO;
        double safeHeading = Double.isFinite(robotState.pose.heading)
                ? MathUtil.wrapAngleRad(robotState.pose.heading)
                : ZERO;
        double allianceSign;
        if (!allianceFilterEnabled) {
            allianceSign = SensorConfig.LLROBOT_ALLIANCE_UNFILTERED_SIGN;
        } else if (robotState.alliance == FieldConfig.Alliance.BLUE) {
            allianceSign = SensorConfig.LLROBOT_ALLIANCE_BLUE_SIGN;
        } else {
            allianceSign = SensorConfig.LLROBOT_ALLIANCE_RED_SIGN;
        }

        double activeCamFwdM = (mode == VisionMode.POLLEN_FLOOR) ? floorCamOffsetXM : camOffsetXM;
        double activeCamHeightM = (mode == VisionMode.POLLEN_FLOOR) ? floorCamHeightM : camHeightM;
        pythonInputs[SensorConfig.LLROBOT_IDX_PITCH_DEG] = currentPitchDeg;
        pythonInputs[SensorConfig.LLROBOT_IDX_CAM_HEIGHT_M] = activeCamHeightM;
        pythonInputs[SensorConfig.LLROBOT_IDX_CAM_FWD_M] = activeCamFwdM;
        pythonInputs[SensorConfig.LLROBOT_IDX_CAM_SIDE_M] = camOffsetYM;
        pythonInputs[SensorConfig.LLROBOT_IDX_CAL_TRIGGER] = triggerValue;
        pythonInputs[SensorConfig.LLROBOT_IDX_H_MIN] = robotState.calibratedHMin;
        pythonInputs[SensorConfig.LLROBOT_IDX_H_MAX] = robotState.calibratedHMax;
        pythonInputs[SensorConfig.LLROBOT_IDX_SV_PACKED] = packedSV;
        pythonInputs[SensorConfig.LLROBOT_IDX_POSE_X_M] = safePoseX;
        pythonInputs[SensorConfig.LLROBOT_IDX_POSE_Y_M] = safePoseY;
        pythonInputs[SensorConfig.LLROBOT_IDX_HEADING_RAD] = safeHeading;
        pythonInputs[SensorConfig.LLROBOT_IDX_ALLIANCE_SIGN] = allianceSign;
    }

    private boolean haveStaticOrFilterPythonInputsChanged() {
        for (int i = ZERO_INT; i <= SensorConfig.LLROBOT_IDX_SV_PACKED; i++) {
            double prev = lastQueuedPythonInputs[i];
            double curr = pythonInputs[i];
            if (Double.isNaN(prev) || Math.abs(curr - prev) >= PYTHON_INPUT_CHANGE_EPSILON) {
                return true;
            }
        }
        double prevAlliance = lastQueuedPythonInputs[SensorConfig.LLROBOT_IDX_ALLIANCE_SIGN];
        double currAlliance = pythonInputs[SensorConfig.LLROBOT_IDX_ALLIANCE_SIGN];
        return Double.isNaN(prevAlliance)
                || Math.abs(currAlliance - prevAlliance) >= PYTHON_INPUT_CHANGE_EPSILON;
    }

    private boolean hasPythonPoseMovedPastDeadband() {
        double prevX = lastQueuedPythonInputs[SensorConfig.LLROBOT_IDX_POSE_X_M];
        double prevY = lastQueuedPythonInputs[SensorConfig.LLROBOT_IDX_POSE_Y_M];
        double prevH = lastQueuedPythonInputs[SensorConfig.LLROBOT_IDX_HEADING_RAD];
        if (Double.isNaN(prevX) || Double.isNaN(prevY) || Double.isNaN(prevH)) {
            return true;
        }
        double dx = pythonInputs[SensorConfig.LLROBOT_IDX_POSE_X_M] - prevX;
        double dy = pythonInputs[SensorConfig.LLROBOT_IDX_POSE_Y_M] - prevY;
        double dHeading = Math.abs(MathUtil.angleDiffRad(
                pythonInputs[SensorConfig.LLROBOT_IDX_HEADING_RAD],
                prevH));
        return Math.hypot(dx, dy) >= PYTHON_POSE_DEADBAND_M
                || dHeading >= PYTHON_POSE_DEADBAND_RAD;
    }

    private void invalidateLastQueuedPythonInputs() {
        for (int i = ZERO_INT; i < SensorConfig.LLROBOT_LENGTH; i++) {
            lastQueuedPythonInputs[i] = Double.NaN;
        }
    }

    private static void copyArray(double[] src, double[] dst) {
        for (int i = ZERO_INT; i < SensorConfig.LLROBOT_LENGTH; i++) {
            dst[i] = src[i];
        }
    }

    private static boolean isValidHsvTuple(double hMin, double hMax, double sMin, double vMin) {
        return Double.isFinite(hMin)
                && Double.isFinite(hMax)
                && Double.isFinite(sMin)
                && Double.isFinite(vMin)
                && hMin >= ZERO
                && hMax <= HSV_HUE_MAX
                && hMax > hMin
                && sMin >= ZERO
                && sMin <= HSV_SV_MAX
                && vMin >= ZERO
                && vMin <= HSV_SV_MAX;
    }
}
