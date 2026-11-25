package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.kodikas.ftclib.command.Command;
import org.kodikas.ftclib.command.Commands;
import org.kodikas.ftclib.command.KodiScheduler;
import org.kodikas.ftclib.kodipursuit.KodiPathChain;

public final class PlowDislodgeAndSweepCommand implements Command {

    private static final int ONE_INT = 1;

    private final DrivetrainSubsystem drivetrain;
    private final IntakeTransferSubsystem intakeTransfer;
    private final VisionSubsystem vision;
    private final RobotState robotState;
    private final Command sequenceCommand;
    private final int reqMask;

    public PlowDislodgeAndSweepCommand(
            KodiPathChain enterFlowerPath,
            KodiPathChain reverseOutPath,
            KodiPathChain sweepIntakePath,
            DrivetrainSubsystem drivetrain,
            IntakeTransferSubsystem intakeTransfer,
            VisionSubsystem vision,
            RobotState robotState,
            KodiScheduler scheduler) {
        this(
                enterFlowerPath,
                reverseOutPath,
                sweepIntakePath,
                drivetrain,
                intakeTransfer,
                vision,
                robotState,
                scheduler,
                true);
    }

    public PlowDislodgeAndSweepCommand(
            KodiPathChain enterFlowerPath,
            KodiPathChain reverseOutPath,
            KodiPathChain sweepIntakePath,
            DrivetrainSubsystem drivetrain,
            IntakeTransferSubsystem intakeTransfer,
            VisionSubsystem vision,
            RobotState robotState,
            KodiScheduler scheduler,
            boolean sweepAndIntakeAfterDislodge) {
        this.drivetrain = drivetrain;
        this.intakeTransfer = intakeTransfer;
        this.vision = vision;
        this.robotState = robotState;
        this.reqMask = (ONE_INT << DrivetrainSubsystem.SUBSYSTEM_ID)
                | (ONE_INT << IntakeTransferSubsystem.SUBSYSTEM_ID)
                | (ONE_INT << TurretSubsystem.SUBSYSTEM_ID)
                | (ONE_INT << VisionSubsystem.SUBSYSTEM_ID);

        Command stowCommand = Commands.runOnce(() -> {
            robotState.shootRequested = false;
            robotState.turretForceStow = true;
            if (!sweepAndIntakeAfterDislodge) {
                intakeTransfer.requestState(IntakeState.IDLE);
            }
        });
        Command waitStowCondition = Commands.waitUntil(() -> robotState.shotSolution.stowed
                && Math.abs(robotState.estimatedTurretYawRad) <= TurretConfig.TURRET_STOW_TOLERANCE_RAD);
        Command waitStowGate = Commands.race(
                waitStowCondition,
                new ServoTransitWaitCommand(TurretConfig.TURRET_STOW_WATCHDOG_SEC));
        Command deployPlowCommand = Commands.runOnce(() -> intakeTransfer.setPlowDeployed(true));
        Command waitPlowDeployCommand = new ServoTransitWaitCommand(IntakeConfig.PLOW_TRANSIT_WAIT_SEC);
        Command enterFlowerCommand = new FollowPathCommand(
                enterFlowerPath, drivetrain, robotState, scheduler, false);
        Command reverseOutCommand = new FollowPathCommand(
                reverseOutPath, drivetrain, robotState, scheduler, false);

        if (sweepAndIntakeAfterDislodge && sweepIntakePath != null) {
            Command liftAndArmIntakeCommand = Commands.runOnce(() -> {
                intakeTransfer.setPlowDeployed(false);
                robotState.turretForceStow = false;
                if (vision != null) {
                    vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
                }
                intakeTransfer.requestState(IntakeState.INTAKE);
            });
            Command waitPlowLiftCommand = new ServoTransitWaitCommand(IntakeConfig.PLOW_TRANSIT_WAIT_SEC);
            Command sweepCommand = new FollowPathCommand(
                    sweepIntakePath, drivetrain, robotState, scheduler, false);
            Command fullGate = Commands.waitUntil(() -> robotState.intakeState == IntakeState.FULL
                    || robotState.pollenCount >= FieldConfig.MAX_POLLEN_COUNT);
            Command raceSweep = Commands.race(sweepCommand, fullGate);
            Command beltSettleGate = Commands.race(
                    new ServoTransitWaitCommand(IntakeConfig.SWEEP_BELT_SETTLE_SEC),
                    Commands.waitUntil(() -> robotState.intakeState == IntakeState.FULL
                            || robotState.pollenCount >= FieldConfig.MAX_POLLEN_COUNT));
            this.sequenceCommand = Commands.sequence(
                    stowCommand,
                    waitStowGate,
                    deployPlowCommand,
                    waitPlowDeployCommand,
                    enterFlowerCommand,
                    reverseOutCommand,
                    liftAndArmIntakeCommand,
                    waitPlowLiftCommand,
                    raceSweep,
                    beltSettleGate);
        } else {
            Command liftWithoutIntakeCommand = Commands.runOnce(() -> {
                intakeTransfer.setPlowDeployed(false);
                robotState.turretForceStow = false;
                if (vision != null) {
                    vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
                }
                intakeTransfer.requestState(IntakeState.IDLE);
            });
            Command waitPlowLiftCommand = new ServoTransitWaitCommand(IntakeConfig.PLOW_TRANSIT_WAIT_SEC);
            this.sequenceCommand = Commands.sequence(
                    stowCommand,
                    waitStowGate,
                    deployPlowCommand,
                    waitPlowDeployCommand,
                    enterFlowerCommand,
                    reverseOutCommand,
                    liftWithoutIntakeCommand,
                    waitPlowLiftCommand);
        }
    }

    @Override
    public int requirementsMask() {
        return reqMask;
    }

    @Override
    public void init() {
        sequenceCommand.init();
    }

    @Override
    public void execute(double dtSeconds) {
        sequenceCommand.execute(dtSeconds);
    }

    @Override
    public boolean isFinished() {
        return sequenceCommand.isFinished();
    }

    @Override
    public void end(boolean interrupted) {
        sequenceCommand.end(interrupted);
        drivetrain.stop();
        intakeTransfer.setPlowDeployed(false);
        robotState.turretForceStow = false;
        robotState.turretAssistEnabled = true;
        if (vision != null) {
            vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
        }
        if (intakeTransfer.getState() == IntakeState.INTAKE) {
            intakeTransfer.requestState(IntakeState.IDLE);
        }
    }

    private static final class ServoTransitWaitCommand implements Command {

        private static final int NO_REQUIREMENTS = 0;
        private static final double ZERO_DOUBLE = 0.0;

        private final double durationSec;
        private double elapsedSec = ZERO_DOUBLE;

        private ServoTransitWaitCommand(double durationSec) {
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
