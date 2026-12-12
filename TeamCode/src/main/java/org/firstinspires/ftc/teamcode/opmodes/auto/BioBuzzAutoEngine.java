package org.firstinspires.ftc.teamcode.opmodes.auto;

import java.io.File;
import org.firstinspires.ftc.teamcode.commands.AutoTrajectories;
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.commands.PlowDislodgeAndSweepCommand;
import org.firstinspires.ftc.teamcode.commands.ShootVolleyCommand;
import org.firstinspires.ftc.teamcode.commands.VisionForageAndScoreCommand;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.BioBuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.kodikas.ftclib.command.Command;
import org.kodikas.ftclib.command.Commands;
import org.kodikas.ftclib.command.KodiScheduler;
import org.kodikas.ftclib.hardware.KodiOpMode;
import org.kodikas.ftclib.kodipursuit.KodiPathChain;

public abstract class BioBuzzAutoEngine extends KodiOpMode {

    public enum AutoRoutine {
        SOLO,
        PARTNER
    }

    private static final int ONE_INT = 1;
    private static final int ONE_DECIMAL = 1;
    private static final int TWO_DECIMALS = 2;
    private static final double ZERO_DOUBLE = 0.0;
    private static final String TELEMETRY_ALLIANCE = "Alliance";
    private static final String TELEMETRY_ROUTINE = "Routine";
    private static final String TELEMETRY_HIVE = "Hive";
    private static final String TELEMETRY_TAG_CONFIRMED = "TagConfirmed";
    private static final String TELEMETRY_POSE = "Pose";
    private static final String TELEMETRY_INTAKE = "Intake";
    private static final String TELEMETRY_TURRET = "Turret";
    private static final String TELEMETRY_BATT = "Batt";
    private static final String TELEMETRY_MISSING_HW = "MissingHw";
    private static final String TELEMETRY_LOOP_HZ = "LoopHz";

    private final FieldConfig.Alliance alliance;
    private final AutoRoutine routine;
    private final int startPoseNumber;

    private BioBuzzRobot injectedRobot;
    private File sessionFileOverride;
    private BioBuzzRobot robot;
    private RobotState robotState;
    private Command autoCommand;
    private boolean autoPoseSaved = false;

    protected BioBuzzAutoEngine(
            FieldConfig.Alliance alliance,
            AutoRoutine routine,
            int startPoseNumber) {
        this.alliance = (alliance != null) ? alliance : FieldConfig.Alliance.RED;
        this.routine = (routine != null) ? routine : AutoRoutine.SOLO;
        this.startPoseNumber = (startPoseNumber == FieldConfig.POSE_NUMBER_SCORING)
                ? FieldConfig.POSE_NUMBER_SCORING
                : FieldConfig.POSE_NUMBER_GARDEN;
    }

    @Override
    protected void onInit() {
        KodiScheduler scheduler = getScheduler();
        if (injectedRobot != null) {
            robot = injectedRobot;
            robot.registerOnScheduler(scheduler);
        } else if (hardwareMap != null) {
            robot = new BioBuzzRobot(
                    hardwareMap,
                    alliance,
                    startPoseNumber,
                    true,
                    scheduler);
        } else {
            robot = new BioBuzzRobot(
                    null,
                    null,
                    alliance,
                    startPoseNumber,
                    true,
                    scheduler);
        }

        robotState = robot.getRobotState();
        robot.getIntakeTransfer().setPollenCount(FieldConfig.AUTO_PRELOAD_POLLEN_COUNT);
        robot.getVision().enableInitialHiveCheck(true);
        robot.getVision().setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
        robot.energizeLegalStartingStow();

        autoCommand = (routine == AutoRoutine.PARTNER)
                ? buildPartnerRoutine(robot, scheduler)
                : buildSoloRoutine(robot, scheduler);
    }

    private Command buildSoloRoutine(BioBuzzRobot targetRobot, KodiScheduler scheduler) {
        DrivetrainSubsystem drivetrain = targetRobot.getDrivetrain();
        IntakeTransferSubsystem intake = targetRobot.getIntakeTransfer();
        VisionSubsystem vision = targetRobot.getVision();
        RobotState state = targetRobot.getRobotState();
        AutoTrajectories.SoloTrajectorySet solo =
                AutoTrajectories.buildSolo(alliance, targetRobot);

        return Commands.sequence(
                buildResilientPreloadShot(intake, state),
                buildIntakeSweepPhase(
                        solo.gardenSweep,
                        drivetrain,
                        intake,
                        vision,
                        state,
                        scheduler),
                new FollowPathCommand(
                        solo.transitToScoreSide,
                        drivetrain,
                        state,
                        scheduler),
                new ShootVolleyCommand(intake, state, TurretConfig.AUTO_SHOOT_TIMEOUT_SEC),
                new FollowPathCommand(
                        solo.approachScoringFlower,
                        drivetrain,
                        state,
                        scheduler),
                new PlowDislodgeAndSweepCommand(
                        solo.enterScoringFlower,
                        solo.reverseScoringFlower,
                        solo.sweepScoringFlower,
                        drivetrain,
                        intake,
                        vision,
                        state,
                        scheduler),
                new FollowPathCommand(
                        solo.scoringFlowerToShot,
                        drivetrain,
                        state,
                        scheduler),
                new ShootVolleyCommand(intake, state, TurretConfig.AUTO_SHOOT_TIMEOUT_SEC),
                new FollowPathCommand(
                        solo.approachAudienceFlower,
                        drivetrain,
                        state,
                        scheduler),
                new PlowDislodgeAndSweepCommand(
                        solo.enterAudienceFlower,
                        solo.reverseAudienceFlower,
                        solo.sweepAudienceFlower,
                        drivetrain,
                        intake,
                        vision,
                        state,
                        scheduler),
                new FollowPathCommand(
                        solo.audienceFlowerToShot,
                        drivetrain,
                        state,
                        scheduler),
                new ShootVolleyCommand(intake, state, TurretConfig.AUTO_SHOOT_TIMEOUT_SEC),
                new VisionForageAndScoreCommand(drivetrain, intake, vision, state, false),
                new FollowPathCommand(
                        solo.soloParkInLoadingZone,
                        drivetrain,
                        state,
                        scheduler));
    }

    private Command buildPartnerRoutine(BioBuzzRobot targetRobot, KodiScheduler scheduler) {
        DrivetrainSubsystem drivetrain = targetRobot.getDrivetrain();
        IntakeTransferSubsystem intake = targetRobot.getIntakeTransfer();
        VisionSubsystem vision = targetRobot.getVision();
        RobotState state = targetRobot.getRobotState();
        AutoTrajectories.PartnerTrajectorySet partner =
                AutoTrajectories.buildPartner(alliance, targetRobot);

        FieldConfig.HiveCell initialCell = FieldConfig.getDefaultInitialHiveCell(alliance);
        FieldConfig.HiveCell partnerTargetCell = FieldConfig.getOppositeHiveCell(initialCell);

        Command syncedScoreAndPark = Commands.sequence(
                new ShootVolleyCommand(intake, state, TurretConfig.AUTO_SHOOT_TIMEOUT_SEC),
                new FollowPathCommand(
                        partner.approachScoringFlower,
                        drivetrain,
                        state,
                        scheduler),
                new PlowDislodgeAndSweepCommand(
                        partner.enterScoringFlower,
                        partner.reverseScoringFlower,
                        partner.sweepScoringFlower,
                        drivetrain,
                        intake,
                        vision,
                        state,
                        scheduler,
                        true),
                new FollowPathCommand(
                        partner.scoringFlowerToShot,
                        drivetrain,
                        state,
                        scheduler),
                new ShootVolleyCommand(intake, state, TurretConfig.AUTO_SHOOT_TIMEOUT_SEC),
                new FollowPathCommand(
                        partner.finalPartnerPark,
                        drivetrain,
                        state,
                        scheduler));

        Command timeoutPreDislodgeAndPark = Commands.sequence(
                new FollowPathCommand(
                        partner.approachScoringFlower,
                        drivetrain,
                        state,
                        scheduler),
                new PlowDislodgeAndSweepCommand(
                        partner.enterScoringFlower,
                        partner.reverseScoringFlower,
                        null,
                        drivetrain,
                        intake,
                        vision,
                        state,
                        scheduler,
                        false),
                new FollowPathCommand(
                        partner.fallbackParkFromFlower,
                        drivetrain,
                        state,
                        scheduler));

        return Commands.sequence(
                new FollowPathCommand(
                        partner.moveToWaitPose,
                        drivetrain,
                        state,
                        scheduler),
                new PartnerTipSyncOrFallbackCommand(
                        partnerTargetCell,
                        drivetrain,
                        vision,
                        state,
                        syncedScoreAndPark,
                        timeoutPreDislodgeAndPark));
    }

    private static Command buildResilientPreloadShot(
            IntakeTransferSubsystem intake,
            RobotState state) {
        Command shootCommand = new ShootVolleyCommand(
                intake,
                state,
                TurretConfig.AUTO_SHOOT_TIMEOUT_SEC);
        Command wrongSideBailout = Commands.waitUntil(
                () -> intake.getState() != IntakeState.FEEDINGTOTURRET
                        && !FieldConfig.isOnHiveCellEntranceSide(state.activeHiveCell, state.pose.y));
        return Commands.race(shootCommand, wrongSideBailout);
    }

    private static Command buildIntakeSweepPhase(
            KodiPathChain sweepPath,
            DrivetrainSubsystem drivetrain,
            IntakeTransferSubsystem intake,
            VisionSubsystem vision,
            RobotState state,
            KodiScheduler scheduler) {
        Command startSweep = Commands.runOnce(() -> {
            if (vision != null) {
                vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
            }
            intake.requestState(IntakeState.INTAKE);
        });
        Command driveSweep = new FollowPathCommand(sweepPath, drivetrain, state, scheduler);
        Command beltSettle = Commands.race(
                new BeltSettleWaitCommand(IntakeConfig.SWEEP_BELT_SETTLE_SEC),
                Commands.waitUntil(() -> state.intakeState == IntakeState.FULL
                        || state.pollenCount >= FieldConfig.MAX_POLLEN_COUNT));
        Command finishSweep = Commands.runOnce(() -> {
            if (vision != null) {
                vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
            }
            if (intake.getState() == IntakeState.INTAKE) {
                intake.requestState(IntakeState.IDLE);
            }
        });
        return Commands.sequence(startSweep, driveSweep, beltSettle, finishSweep);
    }

    @Override
    protected void onInitLoop() {
        if (robot == null) {
            return;
        }
        robot.getHubManager().clearBulkCaches();
        robot.getPowerBudgeter().update(robot.getHubManager());
        robotState.batteryVoltage = robot.getPowerBudgeter().getCurrentBatteryVoltage();
        double initDt = getLastInitDtSeconds();
        LocalizationSubsystem localization = robot.getLocalization();
        if (localization != null) {
            localization.readSensors(initDt);
            localization.updateInitStationaryGyroMonitor(initDt);
        }
        VisionSubsystem vision = robot.getVision();
        vision.readSensors(initDt);
        vision.compute(initDt);

        if (telemetryCompact != null && telemetryCompact.beginTick()) {
            telemetryCompact.addData(TELEMETRY_ALLIANCE, robotState.alliance);
            telemetryCompact.addData(TELEMETRY_ROUTINE, routine);
            telemetryCompact.addData(TELEMETRY_HIVE, robotState.activeHiveCell);
            telemetryCompact.addBoolean(TELEMETRY_TAG_CONFIRMED, robotState.initialHiveTagConfirmed);
            telemetryCompact.addPose2d(TELEMETRY_POSE, robotState.pose);
            telemetryCompact.addDouble(
                    TELEMETRY_BATT,
                    robotState.batteryVoltage,
                    TWO_DECIMALS);
            telemetryCompact.addData(TELEMETRY_MISSING_HW, robotState.missingHardwareSummary);
            telemetryCompact.commitTick();
        }
    }

    @Override
    protected void onStart() {
        autoPoseSaved = false;
        if (robotState != null) {
            robotState.matchElapsedSec = ZERO_DOUBLE;
        }
        if (robot != null) {
            LocalizationSubsystem localization = robot.getLocalization();
            if (localization != null) {
                localization.lockInitGyroBiasOnStart();
            }
            robot.completeServoSoftStart();
        }
        getScheduler().schedule(autoCommand);
    }

    @Override
    protected void onLoop(double dtSeconds) {
        if (Double.isFinite(dtSeconds) && dtSeconds > ZERO_DOUBLE) {
            robotState.matchElapsedSec += dtSeconds;
        }
        robotState.loopHz = getSmoothedLoopHz();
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
            autoPoseSaved = robot.saveAutoEndPose(sessionFileOverride);
            robot.stop();
        }
    }

    public void setRobotForTest(BioBuzzRobot testRobot) {
        this.injectedRobot = testRobot;
    }

    public void setSessionFileForTest(File sessionFile) {
        this.sessionFileOverride = sessionFile;
    }

    public BioBuzzRobot getRobot() {
        return robot;
    }

    public Command getAutoCommand() {
        return autoCommand;
    }

    public FieldConfig.Alliance getAlliance() {
        return alliance;
    }

    public AutoRoutine getRoutine() {
        return routine;
    }

    public int getStartPoseNumber() {
        return startPoseNumber;
    }

    public boolean isAutoFinished() {
        return autoCommand != null && autoCommand.isFinished();
    }

    public boolean isAutoPoseSaved() {
        return autoPoseSaved;
    }

    private static final class PartnerTipSyncOrFallbackCommand implements Command {

        private enum BranchState {
            WAITING_FOR_PARTNER_TIP,
            RUNNING_SYNCED,
            RUNNING_FALLBACK,
            COMPLETE
        }

        private final FieldConfig.HiveCell targetCell;
        private final DrivetrainSubsystem drivetrain;
        private final VisionSubsystem vision;
        private final RobotState robotState;
        private final Command syncedCommand;
        private final Command fallbackCommand;
        private final int reqMask;
        private BranchState branchState = BranchState.WAITING_FOR_PARTNER_TIP;

        private PartnerTipSyncOrFallbackCommand(
                FieldConfig.HiveCell targetCell,
                DrivetrainSubsystem drivetrain,
                VisionSubsystem vision,
                RobotState robotState,
                Command syncedCommand,
                Command fallbackCommand) {
            this.targetCell = targetCell;
            this.drivetrain = drivetrain;
            this.vision = vision;
            this.robotState = robotState;
            this.syncedCommand = syncedCommand;
            this.fallbackCommand = fallbackCommand;
            this.reqMask = (ONE_INT << DrivetrainSubsystem.SUBSYSTEM_ID)
                    | (ONE_INT << IntakeTransferSubsystem.SUBSYSTEM_ID)
                    | (ONE_INT << TurretSubsystem.SUBSYSTEM_ID)
                    | (ONE_INT << VisionSubsystem.SUBSYSTEM_ID);
        }

        @Override
        public int requirementsMask() {
            return reqMask;
        }

        @Override
        public void init() {
            branchState = BranchState.WAITING_FOR_PARTNER_TIP;
            drivetrain.stop();
            robotState.shootRequested = false;
            robotState.turretForceStow = false;
            if (vision != null) {
                vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
            }
        }

        @Override
        public void execute(double dtSeconds) {
            if (branchState == BranchState.WAITING_FOR_PARTNER_TIP) {
                boolean tipConfirmed = (robotState.activeHiveCell == targetCell)
                        || (vision != null && vision.isHiveCellConfirmedUp(targetCell));
                if (tipConfirmed) {
                    robotState.confirmExternalHiveTipToCell(targetCell);
                    branchState = BranchState.RUNNING_SYNCED;
                    syncedCommand.init();
                    syncedCommand.execute(dtSeconds);
                } else if (robotState.matchElapsedSec >= FieldConfig.PARTNER_WAIT_FOR_TIP_TIMEOUT_SEC) {
                    branchState = BranchState.RUNNING_FALLBACK;
                    fallbackCommand.init();
                    fallbackCommand.execute(dtSeconds);
                } else {
                    drivetrain.stop();
                }
            } else if (branchState == BranchState.RUNNING_SYNCED) {
                syncedCommand.execute(dtSeconds);
                if (syncedCommand.isFinished()) {
                    syncedCommand.end(false);
                    branchState = BranchState.COMPLETE;
                }
            } else if (branchState == BranchState.RUNNING_FALLBACK) {
                fallbackCommand.execute(dtSeconds);
                if (fallbackCommand.isFinished()) {
                    fallbackCommand.end(false);
                    branchState = BranchState.COMPLETE;
                }
            }
        }

        @Override
        public boolean isFinished() {
            return branchState == BranchState.COMPLETE;
        }

        @Override
        public void end(boolean interrupted) {
            if (branchState == BranchState.RUNNING_SYNCED) {
                syncedCommand.end(interrupted);
            } else if (branchState == BranchState.RUNNING_FALLBACK) {
                fallbackCommand.end(interrupted);
            }
            drivetrain.stop();
            robotState.shootRequested = false;
        }
    }

    private static final class BeltSettleWaitCommand implements Command {

        private static final int NO_REQUIREMENTS = 0;

        private final double durationSec;
        private double elapsedSec = ZERO_DOUBLE;

        private BeltSettleWaitCommand(double durationSec) {
            this.durationSec = durationSec;
        }

        @Override
        public int requirementsMask() {
            return NO_REQUIREMENTS;
        }

        @Override
        public void init() {
            elapsedSec = ZERO_DOUBLE;
        }

        @Override
        public void execute(double dtSeconds) {
            if (Double.isFinite(dtSeconds) && dtSeconds > ZERO_DOUBLE) {
                elapsedSec += dtSeconds;
            }
        }

        @Override
        public boolean isFinished() {
            return elapsedSec >= durationSec;
        }
    }
}
