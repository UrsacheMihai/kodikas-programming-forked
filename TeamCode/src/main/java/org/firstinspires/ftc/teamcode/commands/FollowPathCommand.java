package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.config.PursuitConfig;
import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.kodikas.ftclib.command.Command;
import org.kodikas.ftclib.command.KodiScheduler;
import org.kodikas.ftclib.kodipursuit.KodiPathChain;
import org.kodikas.ftclib.kodipursuit.KodiPursuitFollower;
import org.kodikas.ftclib.math.ChassisSpeeds;

public final class FollowPathCommand implements Command {

    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final double ZERO_DOUBLE = 0.0;

    private final KodiPathChain pathChain;
    private final DrivetrainSubsystem drivetrain;
    private final RobotState robotState;
    private final KodiScheduler scheduler;
    private final boolean allowTurretAssist;
    private final KodiPursuitFollower follower;
    private final ChassisSpeeds scratchSpeeds;
    private final int reqMask;

    private int lastTrackedSegmentIndex = ZERO_INT;
    private double segmentElapsedSec = ZERO_DOUBLE;
    private double stallWindowSec = ZERO_DOUBLE;
    private double anchorPoseX = ZERO_DOUBLE;
    private double anchorPoseY = ZERO_DOUBLE;
    private boolean watchdogAborted = false;

    public FollowPathCommand(
            KodiPathChain pathChain,
            DrivetrainSubsystem drivetrain,
            RobotState robotState,
            KodiScheduler scheduler) {
        this(pathChain, drivetrain, robotState, scheduler, false);
    }

    public FollowPathCommand(
            KodiPathChain pathChain,
            DrivetrainSubsystem drivetrain,
            RobotState robotState,
            KodiScheduler scheduler,
            boolean allowTurretAssist) {
        this.pathChain = pathChain;
        this.drivetrain = drivetrain;
        this.robotState = robotState;
        this.scheduler = scheduler;
        this.allowTurretAssist = allowTurretAssist;
        this.follower = new KodiPursuitFollower();
        this.follower.setFlyByRadiusMeters(PursuitConfig.FLY_BY_RADIUS_M);
        this.follower.setMinTranslationalSpeedMPerS(
                PursuitConfig.FOLLOWER_MIN_TRANSLATIONAL_SPEED_M_PER_S);
        this.scratchSpeeds = new ChassisSpeeds();
        this.reqMask = ONE_INT << DrivetrainSubsystem.SUBSYSTEM_ID;
    }

    @Override
    public int requirementsMask() {
        return reqMask;
    }

    @Override
    public void init() {
        follower.start(pathChain);
        robotState.turretAssistEnabled = allowTurretAssist;
        lastTrackedSegmentIndex = follower.getCurrentSegmentIndex();
        segmentElapsedSec = ZERO_DOUBLE;
        stallWindowSec = ZERO_DOUBLE;
        anchorPoseX = robotState.pose.x;
        anchorPoseY = robotState.pose.y;
        watchdogAborted = false;
    }

    @Override
    public void execute(double dtSeconds) {
        follower.update(
                robotState.pose,
                robotState.robotVelocity,
                dtSeconds,
                scheduler,
                scratchSpeeds);
        if (!follower.isFinished()) {
            double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > ZERO_DOUBLE)
                    ? dtSeconds
                    : ZERO_DOUBLE;
            int segIdx = follower.getCurrentSegmentIndex();
            if (segIdx != lastTrackedSegmentIndex) {
                lastTrackedSegmentIndex = segIdx;
                segmentElapsedSec = ZERO_DOUBLE;
                stallWindowSec = ZERO_DOUBLE;
                anchorPoseX = robotState.pose.x;
                anchorPoseY = robotState.pose.y;
            } else {
                segmentElapsedSec += safeDt;
                double progressM = Math.hypot(
                        robotState.pose.x - anchorPoseX,
                        robotState.pose.y - anchorPoseY);
                if (progressM >= PursuitConfig.PATH_STALL_MIN_PROGRESS_M) {
                    stallWindowSec = ZERO_DOUBLE;
                    anchorPoseX = robotState.pose.x;
                    anchorPoseY = robotState.pose.y;
                } else {
                    stallWindowSec += safeDt;
                }
                if (stallWindowSec >= PursuitConfig.PATH_STALL_TIMEOUT_SEC
                        || segmentElapsedSec >= PursuitConfig.PATH_MAX_SEGMENT_DURATION_SEC) {
                    watchdogAborted = true;
                    follower.cancel();
                    scratchSpeeds.clear();
                }
            }
        }
        drivetrain.setDriveCommand(scratchSpeeds.vx, scratchSpeeds.vy, scratchSpeeds.omega, false);
    }

    @Override
    public boolean isFinished() {
        return watchdogAborted || follower.isFinished();
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted) {
            follower.cancel();
        }
        drivetrain.stop();
        robotState.turretAssistEnabled = true;
    }

    public boolean isWatchdogAborted() {
        return watchdogAborted;
    }

    public KodiPursuitFollower getFollower() {
        return follower;
    }

    public KodiPathChain getPathChain() {
        return pathChain;
    }
}
