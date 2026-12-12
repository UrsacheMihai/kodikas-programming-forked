package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import java.io.File;
import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.HardwarePorts;
import org.firstinspires.ftc.teamcode.config.MatchSession;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.kodikas.ftclib.command.KodiScheduler;
import org.kodikas.ftclib.hardware.CachedServo;
import org.kodikas.ftclib.hardware.LynxHubManager;
import org.kodikas.ftclib.hardware.PowerBudgeter;

public final class BioBuzzRobot {

    private static final int ZERO_INDEX = 0;
    private static final int ONE_INT = 1;
    private static final double ZERO_DOUBLE = 0.0;
    private static final double ONE_DOUBLE = 1.0;
    private static final String MISSING_DELIMITER = ",";

    private final LynxHubManager hubManager;
    private final PowerBudgeter powerBudgeter;
    private final MatchSession.SessionData sessionData;
    private final RobotState robotState;
    private final KodiScheduler scheduler;

    private final LocalizationSubsystem localization;
    private final VisionSubsystem vision;
    private final TurretSubsystem turret;
    private final DrivetrainSubsystem drivetrain;
    private final IntakeTransferSubsystem intakeTransfer;

    public BioBuzzRobot(
            HardwareMap hardwareMap,
            FieldConfig.Alliance alliance,
            int poseNumber,
            boolean autoMode) {
        this(hardwareMap, alliance, poseNumber, autoMode, null);
    }

    public BioBuzzRobot(
            HardwareMap hardwareMap,
            FieldConfig.Alliance alliance,
            int poseNumber,
            boolean autoMode,
            KodiScheduler externalScheduler) {
        this.sessionData = resolveSessionData(alliance, poseNumber, autoMode);

        FieldConfig.Alliance resolvedAlliance = this.sessionData.resolveAlliance();
        int resolvedPoseNumber = this.sessionData.getPoseNumber();

        this.hubManager = new LynxHubManager(
                hardwareMap,
                ChassisConfig.HAS_EXTERNAL_SERVO_POWER_INJECTOR);
        this.powerBudgeter = new PowerBudgeter(ChassisConfig.HAS_EXTERNAL_SERVO_POWER_INJECTOR);
        this.powerBudgeter.setDrivetrainVoltageNormalizationEnabled(true);
        this.robotState = new RobotState();
        this.robotState.resetForMatch(resolvedAlliance, resolvedPoseNumber, autoMode);
        this.robotState.batteryVoltage = this.hubManager.getLatestBatteryVoltage();

        String flPort = ChassisConfig.resolveDriveMotorPort(HardwarePorts.FL_MOTOR);
        String frPort = ChassisConfig.resolveDriveMotorPort(HardwarePorts.FR_MOTOR);
        String blPort = ChassisConfig.resolveDriveMotorPort(HardwarePorts.BL_MOTOR);
        String brPort = ChassisConfig.resolveDriveMotorPort(HardwarePorts.BR_MOTOR);
        DcMotorEx flMotor = HardwarePorts.resolveDevice(
                hardwareMap, DcMotorEx.class, flPort);
        DcMotorEx frMotor = HardwarePorts.resolveDevice(
                hardwareMap, DcMotorEx.class, frPort);
        DcMotorEx blMotor = HardwarePorts.resolveDevice(
                hardwareMap, DcMotorEx.class, blPort);
        DcMotorEx brMotor = HardwarePorts.resolveDevice(
                hardwareMap, DcMotorEx.class, brPort);
        DcMotorEx transferMotor = HardwarePorts.resolveDevice(
                hardwareMap, DcMotorEx.class, HardwarePorts.TRANSFER_MOTOR);
        DcMotorEx outtakeMotor = HardwarePorts.resolveDevice(
                hardwareMap, DcMotorEx.class, HardwarePorts.OUTTAKE_MOTOR);
        DcMotorEx lTurretMotor = HardwarePorts.resolveDevice(
                hardwareMap, DcMotorEx.class, HardwarePorts.L_TURRET_MOTOR);
        DcMotorEx rTurretMotor = HardwarePorts.resolveDevice(
                hardwareMap, DcMotorEx.class, HardwarePorts.R_TURRET_MOTOR);

        Servo plowServo = HardwarePorts.resolveDevice(
                hardwareMap, Servo.class, HardwarePorts.PLOW_SERVO);
        Servo turretServo = HardwarePorts.resolveDevice(
                hardwareMap, Servo.class, HardwarePorts.TURRET_SERVO);
        Servo hoodServo = HardwarePorts.resolveDevice(
                hardwareMap, Servo.class, HardwarePorts.HOOD_SERVO);
        Servo limelightServo = HardwarePorts.resolveDevice(
                hardwareMap, Servo.class, HardwarePorts.LIMELIGHT_SERVO);

        GoBildaPinpointDriver pinpoint = HardwarePorts.resolveDevice(
                hardwareMap, GoBildaPinpointDriver.class, HardwarePorts.PINPOINT);
        Limelight3A limelight = HardwarePorts.resolveDevice(
                hardwareMap, Limelight3A.class, HardwarePorts.LIMELIGHT);
        RevColorSensorV3 colorSensor = HardwarePorts.resolveDevice(
                hardwareMap, RevColorSensorV3.class, HardwarePorts.COLOR_SENSOR);

        if (hardwareMap != null) {
            StringBuilder missingBuilder = new StringBuilder();
            int missingCount = ZERO_INDEX;
            missingCount += appendIfMissing(missingBuilder, flPort, flMotor);
            missingCount += appendIfMissing(missingBuilder, frPort, frMotor);
            missingCount += appendIfMissing(missingBuilder, blPort, blMotor);
            missingCount += appendIfMissing(missingBuilder, brPort, brMotor);
            missingCount += appendIfMissing(
                    missingBuilder, HardwarePorts.TRANSFER_MOTOR, transferMotor);
            missingCount += appendIfMissing(
                    missingBuilder, HardwarePorts.OUTTAKE_MOTOR, outtakeMotor);
            missingCount += appendIfMissing(
                    missingBuilder, HardwarePorts.L_TURRET_MOTOR, lTurretMotor);
            missingCount += appendIfMissing(
                    missingBuilder, HardwarePorts.R_TURRET_MOTOR, rTurretMotor);
            missingCount += appendIfMissing(missingBuilder, HardwarePorts.PLOW_SERVO, plowServo);
            missingCount += appendIfMissing(
                    missingBuilder, HardwarePorts.TURRET_SERVO, turretServo);
            missingCount += appendIfMissing(missingBuilder, HardwarePorts.HOOD_SERVO, hoodServo);
            missingCount += appendIfMissing(
                    missingBuilder, HardwarePorts.LIMELIGHT_SERVO, limelightServo);
            missingCount += appendIfMissing(missingBuilder, HardwarePorts.PINPOINT, pinpoint);
            missingCount += appendIfMissing(missingBuilder, HardwarePorts.LIMELIGHT, limelight);
            missingCount += appendIfMissing(
                    missingBuilder, HardwarePorts.COLOR_SENSOR, colorSensor);
            this.robotState.missingHardwareCount = missingCount;
            this.robotState.missingHardwareSummary = (missingCount > ZERO_INDEX)
                    ? missingBuilder.toString()
                    : HardwarePorts.NONE_MISSING;
        } else {
            this.robotState.missingHardwareCount = ZERO_INDEX;
            this.robotState.missingHardwareSummary = HardwarePorts.NONE_MISSING;
        }

        this.localization = new LocalizationSubsystem(
                pinpoint,
                this.robotState,
                this.sessionData);
        this.vision = new VisionSubsystem(
                limelight,
                limelightServo,
                this.robotState);
        this.turret = new TurretSubsystem(
                lTurretMotor,
                rTurretMotor,
                turretServo,
                hoodServo,
                this.powerBudgeter,
                this.hubManager,
                this.robotState);
        this.drivetrain = new DrivetrainSubsystem(
                flMotor,
                frMotor,
                blMotor,
                brMotor,
                this.powerBudgeter,
                this.robotState);
        this.intakeTransfer = new IntakeTransferSubsystem(
                transferMotor,
                outtakeMotor,
                plowServo,
                colorSensor,
                this.powerBudgeter,
                this.robotState);

        this.scheduler = (externalScheduler != null) ? externalScheduler : new KodiScheduler();
        wireScheduler();
    }

    public BioBuzzRobot(
            MatchSession.SessionData sessionData,
            IntakeTransferSubsystem.ColorProximityProbe colorProbe,
            FieldConfig.Alliance alliance,
            int poseNumber,
            boolean autoMode) {
        this(sessionData, colorProbe, alliance, poseNumber, autoMode, null);
    }

    public BioBuzzRobot(
            MatchSession.SessionData sessionData,
            IntakeTransferSubsystem.ColorProximityProbe colorProbe,
            FieldConfig.Alliance alliance,
            int poseNumber,
            boolean autoMode,
            KodiScheduler externalScheduler) {
        this(
                sessionData,
                colorProbe,
                null,
                null,
                alliance,
                poseNumber,
                autoMode,
                externalScheduler);
    }

    public BioBuzzRobot(
            MatchSession.SessionData sessionData,
            IntakeTransferSubsystem.ColorProximityProbe colorProbe,
            DcMotorEx leftFlywheelMotor,
            DcMotorEx rightFlywheelMotor,
            FieldConfig.Alliance alliance,
            int poseNumber,
            boolean autoMode,
            KodiScheduler externalScheduler) {
        if (sessionData != null) {
            this.sessionData = sessionData;
            this.sessionData.sanitize();
        } else {
            this.sessionData = MatchSession.createForAllianceAndPose(alliance, poseNumber);
        }

        FieldConfig.Alliance resolvedAlliance = (alliance != null)
                ? alliance
                : this.sessionData.resolveAlliance();
        int resolvedPoseNumber = (poseNumber == FieldConfig.POSE_NUMBER_SCORING
                || poseNumber == FieldConfig.POSE_NUMBER_GARDEN)
                ? poseNumber
                : this.sessionData.getPoseNumber();

        this.hubManager = new LynxHubManager(ChassisConfig.HAS_EXTERNAL_SERVO_POWER_INJECTOR);
        this.powerBudgeter = new PowerBudgeter(ChassisConfig.HAS_EXTERNAL_SERVO_POWER_INJECTOR);
        this.powerBudgeter.setDrivetrainVoltageNormalizationEnabled(true);
        this.robotState = new RobotState();
        this.robotState.resetForMatch(resolvedAlliance, resolvedPoseNumber, autoMode);
        this.robotState.missingHardwareCount = ZERO_INDEX;
        this.robotState.missingHardwareSummary = HardwarePorts.NONE_MISSING;
        this.robotState.batteryVoltage = this.hubManager.getLatestBatteryVoltage();

        this.localization = new LocalizationSubsystem(
                null,
                this.robotState,
                this.sessionData);
        this.vision = new VisionSubsystem(
                (Limelight3A) null,
                (Servo) null,
                this.robotState);
        this.turret = new TurretSubsystem(
                leftFlywheelMotor,
                rightFlywheelMotor,
                null,
                null,
                this.powerBudgeter,
                this.hubManager,
                this.robotState);
        this.drivetrain = new DrivetrainSubsystem(
                this.powerBudgeter,
                this.robotState);
        this.intakeTransfer = new IntakeTransferSubsystem(
                colorProbe,
                this.powerBudgeter,
                this.robotState);

        this.scheduler = (externalScheduler != null) ? externalScheduler : new KodiScheduler();
        wireScheduler();
    }

    public BioBuzzRobot(FieldConfig.Alliance alliance, int poseNumber, boolean autoMode) {
        this(null, null, null, null, alliance, poseNumber, autoMode, null);
    }

    private static int appendIfMissing(StringBuilder builder, String portName, Object device) {
        if (device != null) {
            return ZERO_INDEX;
        }
        if (builder.length() > ZERO_INDEX) {
            builder.append(MISSING_DELIMITER);
        }
        builder.append(portName);
        return ONE_INT;
    }

    private void wireScheduler() {
        registerOnScheduler(this.scheduler);
    }

    public void registerOnScheduler(KodiScheduler targetScheduler) {
        if (targetScheduler == null) {
            return;
        }
        targetScheduler.setBulkCacheHook(hubManager::clearBulkCaches);
        targetScheduler.setPowerBudgetHook(this::updatePowerBudget);
        targetScheduler.registerSubsystems(
                localization,
                vision,
                turret,
                drivetrain,
                intakeTransfer);
    }

    private void updatePowerBudget(double dtSeconds) {
        powerBudgeter.update(hubManager);
        robotState.batteryVoltage = powerBudgeter.getCurrentBatteryVoltage();
        robotState.loadShedActive = powerBudgeter.isLoadShedActive();
    }

    private static MatchSession.SessionData resolveSessionData(
            FieldConfig.Alliance alliance,
            int poseNumber,
            boolean autoMode) {
        if (autoMode) {
            return MatchSession.createForAllianceAndPose(alliance, poseNumber);
        }
        MatchSession.SessionData loaded = MatchSession.loadDefault();
        if (!loaded.hasAutoEndPose() && alliance != null) {
            return MatchSession.createForAllianceAndPose(alliance, poseNumber);
        }
        return loaded;
    }

    public void tick(double dtSeconds) {
        if (Double.isFinite(dtSeconds) && dtSeconds > ZERO_DOUBLE) {
            robotState.loopHz = ONE_DOUBLE / dtSeconds;
        }
        scheduler.tick(dtSeconds);
    }

    public void stop() {
        scheduler.cancelAll();
        drivetrain.stop();
        drivetrain.writeActuators();
        turret.getLeftFlywheel().setTargetPower(ZERO_DOUBLE);
        turret.getRightFlywheel().setTargetPower(ZERO_DOUBLE);
        turret.writeActuators();
        intakeTransfer.requestState(IntakeState.IDLE);
        intakeTransfer.writeActuators();
        vision.stop();
    }

    public void beginServoSoftStart() {
        turret.getTurretServo().beginSoftStart();
        turret.getHoodServo().beginSoftStart();
        intakeTransfer.getPlowServo().beginSoftStart();
        vision.getLimelightServo().beginSoftStart();
    }

    public void stepServoSoftStart(double dtSeconds) {
        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > ZERO_DOUBLE)
                ? dtSeconds
                : CachedServo.DEFAULT_SOFT_START_DT_SEC;
        long nowNs = System.nanoTime();
        turret.getTurretServo().flush(nowNs, safeDt);
        turret.getHoodServo().flush(nowNs, safeDt);
        intakeTransfer.getPlowServo().flush(nowNs, safeDt);
        vision.getLimelightServo().flush(nowNs, safeDt);
    }

    public void completeServoSoftStart() {
        turret.getTurretServo().completeSoftStart();
        turret.getHoodServo().completeSoftStart();
        intakeTransfer.getPlowServo().completeSoftStart();
        vision.getLimelightServo().completeSoftStart();
    }

    public void energizeLegalStartingStow() {
        intakeTransfer.setPlowDeployed(false);
        turret.getTurretServo().setTargetPosition(TurretConfig.TURRET_CENTER_PWM);
        double stowedHoodPitch = TurretConfig.DEFAULT_LUT_HOOD_PITCHES[ZERO_INDEX];
        turret.getHoodServo().setTargetPosition(stowedHoodPitch);
        vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
        beginServoSoftStart();
        completeServoSoftStart();
        long nowNs = System.nanoTime();
        intakeTransfer.getPlowServo().flush(nowNs, CachedServo.DEFAULT_SOFT_START_DT_SEC);
        turret.getTurretServo().flush(nowNs, CachedServo.DEFAULT_SOFT_START_DT_SEC);
        turret.getHoodServo().flush(nowNs, CachedServo.DEFAULT_SOFT_START_DT_SEC);
        vision.getLimelightServo().flush(nowNs, CachedServo.DEFAULT_SOFT_START_DT_SEC);
    }

    public boolean saveAutoEndPose(File sessionFile) {
        robotState.commitPendingHiveFlips();
        return MatchSession.saveAutoEndPose(
                sessionFile,
                robotState.alliance,
                robotState.poseNumber,
                robotState.pose);
    }

    public LynxHubManager getHubManager() {
        return hubManager;
    }

    public PowerBudgeter getPowerBudgeter() {
        return powerBudgeter;
    }

    public MatchSession.SessionData getSessionData() {
        return sessionData;
    }

    public RobotState getRobotState() {
        return robotState;
    }

    public KodiScheduler getScheduler() {
        return scheduler;
    }

    public LocalizationSubsystem getLocalization() {
        return localization;
    }

    public VisionSubsystem getVision() {
        return vision;
    }

    public TurretSubsystem getTurret() {
        return turret;
    }

    public DrivetrainSubsystem getDrivetrain() {
        return drivetrain;
    }

    public IntakeTransferSubsystem getIntakeTransfer() {
        return intakeTransfer;
    }
}
