package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.HardwarePorts;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.SensorConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.kodikas.ftclib.ballistics.ShotSolution;
import org.kodikas.ftclib.localization.VisionMeasurement;
import org.kodikas.ftclib.math.ChassisSpeeds;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

public final class RobotState {

    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final long ZERO_LONG = 0L;
    private static final double ZERO_DOUBLE = 0.0;

    public FieldConfig.Alliance alliance = FieldConfig.Alliance.RED;
    public int poseNumber = FieldConfig.POSE_NUMBER_GARDEN;
    public FieldConfig.HiveCell activeHiveCell = FieldConfig.HiveCell.AUDIENCE;
    public final Vec2d activeHiveTarget = new Vec2d();
    public int scoredPollenCount = ZERO_INT;
    public int currentCellPollenCount = ZERO_INT;
    public int hiveTipCount = ZERO_INT;
    public int pendingHiveFlipCount = ZERO_INT;
    public double hiveFlipSettleTimerSec = ZERO_DOUBLE;
    public boolean hiveTipped = false;
    public boolean autoMode = false;

    public final Pose2d pose = new Pose2d();
    public final Pose2d rawPinpointPose = new Pose2d();
    public final ChassisSpeeds robotVelocity = new ChassisSpeeds();
    public final ChassisSpeeds fieldVelocity = new ChassisSpeeds();
    public int esdGlitchCount = ZERO_INT;
    public int visionAcceptedCount = ZERO_INT;
    public int visionRejectedCount = ZERO_INT;

    public final VisionMeasurement visionMeasurement = new VisionMeasurement();
    public boolean visionMeasurementFresh = false;
    public double timeSinceCameraPitchMoveSec = Double.POSITIVE_INFINITY;
    public double currentCameraPitchDeg = SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG;
    public boolean visionPitchBlankoutActive = false;
    public boolean initialHiveTagConfirmed = false;
    public FieldConfig.HiveCell detectedInitialHiveCell = null;
    public boolean pollenVisible = false;
    public final Vec2d pollenRobotRelative = new Vec2d();
    public int pollenVisibleCount = ZERO_INT;
    public double calibratedHMin = SensorConfig.POLLEN_DEFAULT_H_MIN;
    public double calibratedHMax = SensorConfig.POLLEN_DEFAULT_H_MAX;
    public double calibratedSMin = SensorConfig.POLLEN_DEFAULT_S_MIN;
    public double calibratedVMin = SensorConfig.POLLEN_DEFAULT_V_MIN;
    public boolean hsvCalibrationUpdated = false;

    public boolean shootRequested = false;
    public boolean turretForceStow = false;
    public final ShotSolution shotSolution = new ShotSolution();
    public double estimatedTurretYawRad = ZERO_DOUBLE;
    public double commandedFlywheelPower = ZERO_DOUBLE;
    public double commandedHoodPitch = TurretConfig.HOOD_MIN_CLAMP;
    public double leftFlywheelRpm = ZERO_DOUBLE;
    public double rightFlywheelRpm = ZERO_DOUBLE;
    public boolean leftFlywheelPolarityReversed = false;
    public boolean rightFlywheelPolarityReversed = false;
    public boolean flywheelFaultDetected = false;
    public boolean flywheelAtScoringSpeed = false;
    public boolean hiveEntranceReachable = true;
    public boolean underHiveCanopy = false;
    public boolean readyToFire = false;

    public final ChassisSpeeds desiredDriveInput = new ChassisSpeeds();
    public boolean driveInputIsNormalized = true;
    public ChassisConfig.DriveCentricity driveCentricity = ChassisConfig.ACTIVE_DRIVE_CENTRICITY;
    public boolean slowModeActive = false;
    public boolean turretAssistEnabled = true;
    public double wheelPowerFL = ZERO_DOUBLE;
    public double wheelPowerFR = ZERO_DOUBLE;
    public double wheelPowerBL = ZERO_DOUBLE;
    public double wheelPowerBR = ZERO_DOUBLE;

    public IntakeState intakeState = IntakeState.IDLE;
    public int pollenCount = ZERO_INT;
    public boolean plowDeployed = false;
    public double outtakeFeedDisplacementM = ZERO_DOUBLE;
    public double lastColorDistanceMm = Double.POSITIVE_INFINITY;
    public long colorSensorPollCount = ZERO_LONG;

    public double batteryVoltage = IntakeConfig.NOMINAL_BATTERY_VOLTAGE;
    public boolean loadShedActive = false;
    public boolean pinpointHealthy = true;
    public double matchElapsedSec = ZERO_DOUBLE;
    public double loopHz = ZERO_DOUBLE;
    public int missingHardwareCount = ZERO_INT;
    public String missingHardwareSummary = HardwarePorts.NONE_MISSING;

    public RobotState() {
        resetForMatch(FieldConfig.Alliance.RED, FieldConfig.POSE_NUMBER_GARDEN, false);
    }

    public void refreshActiveHiveTarget() {
        FieldConfig.getHiveTargetInto(alliance, activeHiveCell, activeHiveTarget);
    }

    public void restoreHiveStateFromSession(
            FieldConfig.HiveCell cell,
            int tipCount,
            int cellPollenCount) {
        this.activeHiveCell = (cell != null)
                ? cell
                : FieldConfig.getDefaultInitialHiveCell(this.alliance);
        this.hiveTipCount = Math.max(ZERO_INT, tipCount);
        this.currentCellPollenCount = Math.max(ZERO_INT, cellPollenCount);
        this.pendingHiveFlipCount = ZERO_INT;
        this.hiveFlipSettleTimerSec = ZERO_DOUBLE;
        this.hiveTipped = (this.hiveTipCount > ZERO_INT);
        refreshActiveHiveTarget();
    }

    public void recordScoredPollen(int count) {
        recordScoredPollen(count, false, ZERO_DOUBLE);
    }

    public void recordScoredPollen(int count, boolean deferCellFlip, double flightTofSec) {
        if (count <= ZERO_INT) {
            return;
        }
        scoredPollenCount += count;
        double safeTof = (Double.isFinite(flightTofSec) && flightTofSec > ZERO_DOUBLE)
                ? flightTofSec
                : ZERO_DOUBLE;
        if (count <= FieldConfig.MAX_POLLEN_COUNT) {
            if (deferCellFlip && pendingHiveFlipCount > ZERO_INT) {
                hiveFlipSettleTimerSec = Math.max(
                        hiveFlipSettleTimerSec,
                        safeTof + FieldConfig.HIVE_SEESAW_TIP_SETTLE_SEC);
                return;
            }
            currentCellPollenCount += count;
            int effectiveTipCount = hiveTipCount + pendingHiveFlipCount;
            int threshold = FieldConfig.getHiveTipPollenThreshold(effectiveTipCount);
            if (currentCellPollenCount >= threshold) {
                currentCellPollenCount = ZERO_INT;
                if (deferCellFlip) {
                    pendingHiveFlipCount += ONE_INT;
                    hiveFlipSettleTimerSec = Math.max(
                            hiveFlipSettleTimerSec,
                            safeTof + FieldConfig.HIVE_SEESAW_TIP_SETTLE_SEC);
                } else {
                    hiveTipCount += ONE_INT;
                    hiveTipped = true;
                    activeHiveCell = FieldConfig.getOppositeHiveCell(activeHiveCell);
                    refreshActiveHiveTarget();
                }
            }
            return;
        }
        currentCellPollenCount += count;
        int effectiveTipCount = hiveTipCount + pendingHiveFlipCount;
        int threshold = FieldConfig.getHiveTipPollenThreshold(effectiveTipCount);
        while (currentCellPollenCount >= threshold) {
            currentCellPollenCount -= threshold;
            if (deferCellFlip) {
                pendingHiveFlipCount += ONE_INT;
                hiveFlipSettleTimerSec = Math.max(
                        hiveFlipSettleTimerSec,
                        safeTof + FieldConfig.HIVE_SEESAW_TIP_SETTLE_SEC);
            } else {
                hiveTipCount += ONE_INT;
                hiveTipped = true;
                activeHiveCell = FieldConfig.getOppositeHiveCell(activeHiveCell);
                refreshActiveHiveTarget();
            }
            effectiveTipCount = hiveTipCount + pendingHiveFlipCount;
            threshold = FieldConfig.getHiveTipPollenThreshold(effectiveTipCount);
        }
    }

    public void commitPendingHiveFlips() {
        while (pendingHiveFlipCount > ZERO_INT) {
            pendingHiveFlipCount -= ONE_INT;
            hiveTipCount += ONE_INT;
            hiveTipped = true;
            activeHiveCell = FieldConfig.getOppositeHiveCell(activeHiveCell);
        }
        refreshActiveHiveTarget();
    }

    public void stepHiveSettleTimer(double dtSeconds) {
        if (Double.isFinite(dtSeconds) && dtSeconds > ZERO_DOUBLE && hiveFlipSettleTimerSec > ZERO_DOUBLE) {
            hiveFlipSettleTimerSec = Math.max(ZERO_DOUBLE, hiveFlipSettleTimerSec - dtSeconds);
        }
    }

    public boolean isHiveSeesawInTransit() {
        return pendingHiveFlipCount > ZERO_INT || hiveFlipSettleTimerSec > ZERO_DOUBLE;
    }

    public void confirmExternalHiveTipToCell(FieldConfig.HiveCell targetCell) {
        if (targetCell == null) {
            return;
        }
        pendingHiveFlipCount = ZERO_INT;
        hiveFlipSettleTimerSec = ZERO_DOUBLE;
        if (activeHiveCell != targetCell) {
            activeHiveCell = targetCell;
            hiveTipCount = Math.max(ONE_INT, hiveTipCount + ONE_INT);
            currentCellPollenCount = ZERO_INT;
            hiveTipped = true;
            refreshActiveHiveTarget();
        }
    }

    public void resetForMatch(FieldConfig.Alliance alliance, int poseNumber, boolean autoMode) {
        this.alliance = (alliance != null) ? alliance : FieldConfig.Alliance.RED;
        this.poseNumber = (poseNumber == FieldConfig.POSE_NUMBER_SCORING)
                ? FieldConfig.POSE_NUMBER_SCORING
                : FieldConfig.POSE_NUMBER_GARDEN;
        this.autoMode = autoMode;
        this.activeHiveCell = FieldConfig.getDefaultInitialHiveCell(this.alliance, this.poseNumber);
        refreshActiveHiveTarget();
        this.scoredPollenCount = ZERO_INT;
        this.currentCellPollenCount = ZERO_INT;
        this.hiveTipCount = ZERO_INT;
        this.pendingHiveFlipCount = ZERO_INT;
        this.hiveFlipSettleTimerSec = ZERO_DOUBLE;
        this.hiveTipped = false;

        FieldConfig.getStartingPoseInto(this.alliance, this.poseNumber, this.pose);
        this.rawPinpointPose.copyFrom(this.pose);
        this.robotVelocity.clear();
        this.fieldVelocity.clear();
        this.esdGlitchCount = ZERO_INT;
        this.visionAcceptedCount = ZERO_INT;
        this.visionRejectedCount = ZERO_INT;

        this.visionMeasurement.clear();
        this.visionMeasurementFresh = false;
        this.timeSinceCameraPitchMoveSec = Double.POSITIVE_INFINITY;
        this.currentCameraPitchDeg = SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG;
        this.visionPitchBlankoutActive = false;
        this.initialHiveTagConfirmed = false;
        this.detectedInitialHiveCell = null;
        this.pollenVisible = false;
        this.pollenRobotRelative.set(ZERO_DOUBLE, ZERO_DOUBLE);
        this.pollenVisibleCount = ZERO_INT;
        this.hsvCalibrationUpdated = false;

        this.shootRequested = false;
        this.turretForceStow = false;
        this.shotSolution.clear();
        this.estimatedTurretYawRad = ZERO_DOUBLE;
        this.commandedFlywheelPower = ZERO_DOUBLE;
        this.commandedHoodPitch = TurretConfig.HOOD_MIN_CLAMP;
        this.leftFlywheelRpm = ZERO_DOUBLE;
        this.rightFlywheelRpm = ZERO_DOUBLE;
        this.leftFlywheelPolarityReversed = false;
        this.rightFlywheelPolarityReversed = false;
        this.flywheelFaultDetected = false;
        this.flywheelAtScoringSpeed = false;
        this.hiveEntranceReachable = true;
        this.underHiveCanopy = false;
        this.readyToFire = false;

        this.desiredDriveInput.clear();
        this.driveInputIsNormalized = true;
        this.driveCentricity = ChassisConfig.ACTIVE_DRIVE_CENTRICITY;
        this.slowModeActive = false;
        this.turretAssistEnabled = true;
        this.wheelPowerFL = ZERO_DOUBLE;
        this.wheelPowerFR = ZERO_DOUBLE;
        this.wheelPowerBL = ZERO_DOUBLE;
        this.wheelPowerBR = ZERO_DOUBLE;

        this.intakeState = IntakeState.IDLE;
        this.pollenCount = ZERO_INT;
        this.plowDeployed = false;
        this.outtakeFeedDisplacementM = ZERO_DOUBLE;
        this.lastColorDistanceMm = Double.POSITIVE_INFINITY;
        this.colorSensorPollCount = ZERO_LONG;

        this.batteryVoltage = IntakeConfig.NOMINAL_BATTERY_VOLTAGE;
        this.loadShedActive = false;
        this.pinpointHealthy = true;
        this.matchElapsedSec = ZERO_DOUBLE;
        this.loopHz = ZERO_DOUBLE;
    }
}
