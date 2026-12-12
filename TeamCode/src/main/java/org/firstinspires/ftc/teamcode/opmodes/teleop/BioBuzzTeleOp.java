package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.io.File;
import org.firstinspires.ftc.teamcode.commands.ShootVolleyCommand;
import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.ControlsConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.MatchSession;
import org.firstinspires.ftc.teamcode.subsystems.BioBuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.kodikas.ftclib.command.Command;
import org.kodikas.ftclib.command.Commands;
import org.kodikas.ftclib.command.KodiScheduler;
import org.kodikas.ftclib.command.Trigger;
import org.kodikas.ftclib.hardware.KodiOpMode;

@TeleOp(name = "BioBuzz TeleOp", group = "BIOBUZZ")
public final class BioBuzzTeleOp extends KodiOpMode {

    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final int ONE_DECIMAL = 1;
    private static final int TWO_DECIMALS = 2;
    private static final double ZERO_DOUBLE = 0.0;
    private static final String TELEMETRY_ALLIANCE = "Alliance";
    private static final String TELEMETRY_MISSING_HW = "MissingHw";
    private static final String TELEMETRY_POSE = "Pose";
    private static final String TELEMETRY_INTAKE = "Intake";
    private static final String TELEMETRY_HIVE = "Hive";
    private static final String TELEMETRY_TURRET = "Turret";
    private static final String TELEMETRY_BATT = "Batt";
    private static final String TELEMETRY_LOOP_HZ = "LoopHz";

    private BioBuzzRobot injectedRobot;
    private File sessionFileOverride;
    private BioBuzzRobot robot;
    private RobotState robotState;
    private IntakeTransferSubsystem intakeTransfer;

    private Command toggleIntakeCommand;
    private Command reverseIntakeCommand;
    private Command togglePlowCommand;
    private Command retractPlowCommand;
    private Command shootVolleyCommand;
    private Command toggleHiveCellCommand;

    private Trigger crossTrigger;
    private Trigger circleTrigger;
    private Trigger shootTrigger;
    private Trigger hiveToggleTrigger;
    private boolean prevInitDpadLeft = false;
    private boolean prevInitDpadRight = false;

    @Override
    protected void onInit() {
        KodiScheduler scheduler = getScheduler();
        if (injectedRobot != null) {
            robot = injectedRobot;
            robot.registerOnScheduler(scheduler);
        } else if (hardwareMap != null) {
            robot = new BioBuzzRobot(
                    hardwareMap,
                    FieldConfig.Alliance.RED,
                    FieldConfig.POSE_NUMBER_GARDEN,
                    false,
                    scheduler);
        } else {
            robot = new BioBuzzRobot(
                    null,
                    null,
                    FieldConfig.Alliance.RED,
                    FieldConfig.POSE_NUMBER_GARDEN,
                    false,
                    scheduler);
        }

        robotState = robot.getRobotState();
        intakeTransfer = robot.getIntakeTransfer();

        robotState.driveCentricity = ChassisConfig.ACTIVE_DRIVE_CENTRICITY;
        robotState.turretAssistEnabled = !ControlsConfig.TURRET_ASSIST_ONLY_WHEN_SHOOTING;

        int intakeMask = ONE_INT << IntakeTransferSubsystem.SUBSYSTEM_ID;
        toggleIntakeCommand = Commands.runOnce(intakeTransfer::toggleIntake, intakeMask);
        reverseIntakeCommand = new ReverseIntakeCommand(intakeTransfer);
        togglePlowCommand = Commands.runOnce(intakeTransfer::togglePlow);
        retractPlowCommand = Commands.runOnce(() -> intakeTransfer.setPlowDeployed(false));
        shootVolleyCommand = new ShootVolleyCommand(intakeTransfer, robotState);
        toggleHiveCellCommand = Commands.runOnce(() -> {
            robotState.pendingHiveFlipCount = ZERO_INT;
            robotState.hiveFlipSettleTimerSec = ZERO_DOUBLE;
            robotState.activeHiveCell = FieldConfig.getOppositeHiveCell(robotState.activeHiveCell);
            robotState.refreshActiveHiveTarget();
        });

        crossTrigger = scheduler.registerTrigger(new Trigger())
                .onTap(toggleIntakeCommand, ControlsConfig.TAP_HOLD_THRESHOLD_SEC)
                .whileHeldAfter(reverseIntakeCommand, ControlsConfig.TAP_HOLD_THRESHOLD_SEC);
        circleTrigger = scheduler.registerTrigger(new Trigger())
                .onTap(togglePlowCommand, ControlsConfig.TAP_HOLD_THRESHOLD_SEC)
                .whileHeldAfter(retractPlowCommand, ControlsConfig.TAP_HOLD_THRESHOLD_SEC);
        shootTrigger = scheduler.registerTrigger(new Trigger())
                .whileTrue(shootVolleyCommand);
        hiveToggleTrigger = scheduler.registerTrigger(new Trigger())
                .onTrue(toggleHiveCellCommand);

        prevInitDpadLeft = false;
        prevInitDpadRight = false;
    }

    @Override
    protected void onInitLoop() {
        if (robot == null) {
            return;
        }
        robot.getHubManager().clearBulkCaches();
        robot.getPowerBudgeter().update(robot.getHubManager());
        robotState.batteryVoltage = robot.getPowerBudgeter().getCurrentBatteryVoltage();

        boolean dpadLeftNow = ControlsConfig.isAllianceRedSelected(gamepad1);
        boolean dpadRightNow = ControlsConfig.isAllianceBlueSelected(gamepad1);
        boolean dpadLeftRising = dpadLeftNow && !prevInitDpadLeft;
        boolean dpadRightRising = dpadRightNow && !prevInitDpadRight;
        if (dpadLeftRising) {
            applyManualInitAllianceSelection(FieldConfig.Alliance.RED);
        } else if (dpadRightRising) {
            applyManualInitAllianceSelection(FieldConfig.Alliance.BLUE);
        }
        prevInitDpadLeft = dpadLeftNow;
        prevInitDpadRight = dpadRightNow;

        double initDt = getLastInitDtSeconds();
        LocalizationSubsystem localization = robot.getLocalization();
        if (localization != null) {
            localization.readSensors(initDt);
            localization.updateInitStationaryGyroMonitor(initDt);
        }

        if (telemetryCompact != null && telemetryCompact.beginTick()) {
            telemetryCompact.addData(TELEMETRY_ALLIANCE, robotState.alliance);
            telemetryCompact.addData(TELEMETRY_HIVE, robotState.activeHiveCell);
            telemetryCompact.addDouble(
                    TELEMETRY_BATT,
                    robotState.batteryVoltage,
                    TWO_DECIMALS);
            telemetryCompact.addData(TELEMETRY_MISSING_HW, robotState.missingHardwareSummary);
            telemetryCompact.commitTick();
        }
    }

    private void applyManualInitAllianceSelection(FieldConfig.Alliance targetAlliance) {
        double savedHMin = robotState.calibratedHMin;
        double savedHMax = robotState.calibratedHMax;
        double savedSMin = robotState.calibratedSMin;
        double savedVMin = robotState.calibratedVMin;
        robotState.resetForMatch(targetAlliance, robotState.poseNumber, false);
        robotState.calibratedHMin = savedHMin;
        robotState.calibratedHMax = savedHMax;
        robotState.calibratedSMin = savedSMin;
        robotState.calibratedVMin = savedVMin;
        MatchSession.SessionData updated =
                MatchSession.createForAllianceAndPose(targetAlliance, robotState.poseNumber);
        MatchSession.SessionData session = robot.getSessionData();
        session.alliance = updated.alliance;
        session.beginningPose.poseNumber = updated.beginningPose.poseNumber;
        session.beginningPose.x = updated.beginningPose.x;
        session.beginningPose.y = updated.beginningPose.y;
        session.beginningPose.headingRad = updated.beginningPose.headingRad;
        session.endPose.hasEndPose = false;
        session.endPose.x = updated.endPose.x;
        session.endPose.y = updated.endPose.y;
        session.endPose.headingRad = updated.endPose.headingRad;
        session.sanitize();
        robot.getLocalization().resetPose(robotState.pose);
        if (sessionFileOverride != null) {
            MatchSession.saveToFile(sessionFileOverride, session);
        } else if (hardwareMap != null) {
            MatchSession.saveDefault(session);
        }
    }

    @Override
    protected void onStart() {
        if (robot != null) {
            LocalizationSubsystem localization = robot.getLocalization();
            if (localization != null) {
                localization.lockInitGyroBiasOnStart();
            }
            robot.completeServoSoftStart();
        }
    }

    @Override
    protected void onLoop(double dtSeconds) {
        double vx = ZERO_DOUBLE;
        double vy = ZERO_DOUBLE;
        double omega = ZERO_DOUBLE;
        boolean slowActive = false;
        boolean crossActive = false;
        boolean circleActive = false;
        boolean shootActive = false;
        boolean hiveToggleActive = false;

        if (gamepad1 != null) {
            vx = ControlsConfig.readForward(gamepad1);
            vy = ControlsConfig.readStrafe(gamepad1);
            omega = ControlsConfig.readTurn(gamepad1);
            slowActive = ControlsConfig.isSlowModePressed(gamepad1);
            crossActive = ControlsConfig.isIntakePressed(gamepad1);
            circleActive = ControlsConfig.isPlowPressed(gamepad1);
            shootActive = ControlsConfig.isShootPressed(gamepad1);
            hiveToggleActive = ControlsConfig.isHiveTogglePressed(gamepad1);
        }

        robot.getDrivetrain().setDriveCommand(vx, vy, omega, true);
        robotState.slowModeActive = slowActive;
        robotState.turretAssistEnabled =
                !ControlsConfig.TURRET_ASSIST_ONLY_WHEN_SHOOTING || shootActive;
        robotState.loopHz = getSmoothedLoopHz();

        crossTrigger.setState(crossActive);
        circleTrigger.setState(circleActive);
        shootTrigger.setState(shootActive);
        hiveToggleTrigger.setState(hiveToggleActive);

        if (telemetryCompact.beginTick(dtSeconds)) {
            telemetryCompact.addPose2d(TELEMETRY_POSE, robotState.pose);
            telemetryCompact.addData(TELEMETRY_INTAKE, robotState.intakeState);
            telemetryCompact.addData(TELEMETRY_HIVE, robotState.activeHiveCell);
            telemetryCompact.addDouble(
                    TELEMETRY_TURRET,
                    Math.toDegrees(robotState.estimatedTurretYawRad),
                    ONE_DECIMAL);
            telemetryCompact.addDouble(
                    TELEMETRY_BATT,
                    robotState.batteryVoltage,
                    TWO_DECIMALS);
            telemetryCompact.addDouble(
                    TELEMETRY_LOOP_HZ,
                    robotState.loopHz,
                    ONE_DECIMAL);
            telemetryCompact.commitTick();
        }
    }

    @Override
    protected void onStop() {
        if (robot != null) {
            robot.stop();
        }
    }

    public void setRobotForTest(BioBuzzRobot testRobot) {
        this.injectedRobot = testRobot;
    }

    public void setGamepadForTest(Gamepad testGamepad) {
        this.gamepad1 = testGamepad;
    }

    public void setSessionFileForTest(File sessionFile) {
        this.sessionFileOverride = sessionFile;
    }

    public BioBuzzRobot getRobot() {
        return robot;
    }

    private static final class ReverseIntakeCommand implements Command {

        private final IntakeTransferSubsystem intakeTransfer;
        private final int reqMask;

        private ReverseIntakeCommand(IntakeTransferSubsystem intakeTransfer) {
            this.intakeTransfer = intakeTransfer;
            this.reqMask = ONE_INT << IntakeTransferSubsystem.SUBSYSTEM_ID;
        }

        @Override
        public void init() {
            intakeTransfer.requestState(IntakeState.REVERSING);
        }

        @Override
        public void end(boolean interrupted) {
            if (intakeTransfer.getState() == IntakeState.REVERSING) {
                intakeTransfer.requestState(IntakeState.IDLE);
            }
        }

        @Override
        public int requirementsMask() {
            return reqMask;
        }
    }
}
