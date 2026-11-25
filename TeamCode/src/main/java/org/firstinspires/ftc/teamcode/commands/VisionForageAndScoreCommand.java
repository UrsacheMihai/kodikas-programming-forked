package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.kodikas.ftclib.command.Command;
import org.kodikas.ftclib.math.MathUtil;

public final class VisionForageAndScoreCommand implements Command {

    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final double ZERO_DOUBLE = 0.0;
    private static final double POS_ONE_DOUBLE = 1.0;
    private static final double NEG_ONE_DOUBLE = -1.0;
    private static final double HALF = 0.5;
    private static final double SQRT_HALF = 0.7071067811865476;
    private static final double EPSILON = 1.0e-6;
    private static final double MATCH_DURATION_SEC = 30.0;
    private static final double MIN_START_REMAINING_SEC = 3.5;
    private static final double PARK_RESERVE_REMAINING_SEC = 3.5;
    private static final double MIN_TRANSIT_BUFFER_SEC = 2.0;
    private static final double MAX_FORAGE_DURATION_SEC = 5.5;
    private static final double MAX_TRANSIT_DURATION_SEC = 4.5;
    private static final double HALF_SCAN_SWITCH_SEC = 0.95;
    private static final double NO_POLLEN_SCAN_TIMEOUT_SEC = 1.80;
    private static final double FORAGE_FORWARD_SPEED_M_PER_S = 0.55;
    private static final double FORAGE_SLIDE_SPEED_M_PER_S = 0.48;
    private static final double FORAGE_DIAG_SPEED_M_PER_S = FORAGE_SLIDE_SPEED_M_PER_S * SQRT_HALF;
    private static final double FORAGE_STEER_KP = 1.6;
    private static final double FORAGE_MAX_VY_M_PER_S = 0.45;
    private static final double FORAGE_MIN_FWD_LOOK_M = 0.15;
    private static final double FORAGE_MAX_OMEGA_RAD_PER_SEC = 1.5;
    private static final double FORAGE_SEARCH_OMEGA_RAD_PER_SEC = 0.75;
    private static final double TRANSIT_SPEED_M_PER_S = 0.85;
    private static final double TRANSIT_KP_POS = 2.2;
    private static final double TRANSIT_KP_HEADING = 2.5;
    private static final double TRANSIT_MAX_OMEGA_RAD_PER_SEC = 2.2;
    private static final double TRANSIT_WAYPOINT_TOL_M = 0.14;
    private static final double TRANSIT_CORRIDOR_CLEAR_TOL_M = 0.16;
    private static final double AUDIENCE_CORRIDOR_Y_M = 1.04;
    private static final double SCORING_CORRIDOR_Y_M = 2.62;
    private static final double PREDICT_STEP_HORIZON_SEC = 0.25;
    private static final double OBB_WALL_MARGIN_M = 0.02;
    private static final double OBB_MIDLINE_MARGIN_M = 0.02;
    private static final double HIVE_CORNER_CLEARANCE_M = 0.04;
    private static final double FLOWER_CORNER_CLEARANCE_M = 0.03;
    private static final double FLOWER_KEEPOUT_RADIUS_M =
            FieldConfig.FLOWER_FRONT_RADIUS_M + FLOWER_CORNER_CLEARANCE_M;
    private static final double HIVE_FRAME_MIN_X_M =
            FieldConfig.HIVE_CENTER_X_M - (FieldConfig.HIVE_WIDTH_M * HALF) - HIVE_CORNER_CLEARANCE_M;
    private static final double HIVE_FRAME_MAX_X_M =
            FieldConfig.HIVE_CENTER_X_M + (FieldConfig.HIVE_WIDTH_M * HALF) + HIVE_CORNER_CLEARANCE_M;
    private static final double HIVE_FRAME_MIN_Y_M =
            FieldConfig.HIVE_CENTER_Y_M - (FieldConfig.HIVE_DEPTH_M * HALF) - HIVE_CORNER_CLEARANCE_M;
    private static final double HIVE_FRAME_MAX_Y_M =
            FieldConfig.HIVE_CENTER_Y_M + (FieldConfig.HIVE_DEPTH_M * HALF) + HIVE_CORNER_CLEARANCE_M;
    private static final double BALL_MIDLINE_INSET_M = ChassisConfig.HALF_LENGTH_C1_M;

    public static final double PARTNER_MIN_RED_Y_M = 1.55;

    private enum Phase {
        CHECK_TIME,
        FORAGING,
        TRANSIT_AROUND_HIVE,
        AIM_AND_FEED,
        COMPLETE
    }

    private final DrivetrainSubsystem drivetrain;
    private final IntakeTransferSubsystem intakeTransfer;
    private final VisionSubsystem vision;
    private final RobotState robotState;
    private final boolean partnerMode;
    private final int reqMask;

    private Phase phase = Phase.CHECK_TIME;
    private Phase transitNextPhase = Phase.AIM_AND_FEED;
    private double transitTargetY = AUDIENCE_CORRIDOR_Y_M;
    private double forageElapsedSec = ZERO_DOUBLE;
    private double noPollenElapsedSec = ZERO_DOUBLE;
    private double transitElapsedSec = ZERO_DOUBLE;
    private double aimElapsedSec = ZERO_DOUBLE;
    private double feedElapsedSec = ZERO_DOUBLE;
    private boolean feedStarted = false;
    private boolean sideSwitchUsed = false;

    public VisionForageAndScoreCommand(
            DrivetrainSubsystem drivetrain,
            IntakeTransferSubsystem intakeTransfer,
            VisionSubsystem vision,
            RobotState robotState,
            boolean partnerMode) {
        this.drivetrain = drivetrain;
        this.intakeTransfer = intakeTransfer;
        this.vision = vision;
        this.robotState = robotState;
        this.partnerMode = partnerMode;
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
        forageElapsedSec = ZERO_DOUBLE;
        noPollenElapsedSec = ZERO_DOUBLE;
        transitElapsedSec = ZERO_DOUBLE;
        aimElapsedSec = ZERO_DOUBLE;
        feedElapsedSec = ZERO_DOUBLE;
        feedStarted = false;
        sideSwitchUsed = false;
        transitNextPhase = Phase.AIM_AND_FEED;
        double remainingSec = MATCH_DURATION_SEC - robotState.matchElapsedSec;
        if (remainingSec <= MIN_START_REMAINING_SEC) {
            phase = Phase.COMPLETE;
            return;
        }
        phase = Phase.FORAGING;
        robotState.shootRequested = false;
        robotState.turretForceStow = false;
        if (vision != null) {
            vision.setMode(VisionSubsystem.VisionMode.POLLEN_FLOOR);
        }
    }

    @Override
    public void execute(double dtSeconds) {
        if (phase == Phase.COMPLETE) {
            return;
        }
        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > ZERO_DOUBLE)
                ? dtSeconds
                : ZERO_DOUBLE;
        double remainingSec = MATCH_DURATION_SEC - robotState.matchElapsedSec;

        if (phase == Phase.FORAGING) {
            executeForaging(safeDt, remainingSec);
        } else if (phase == Phase.TRANSIT_AROUND_HIVE) {
            executeTransitAroundHive(safeDt, remainingSec);
        } else if (phase == Phase.AIM_AND_FEED) {
            executeAimAndFeed(safeDt, remainingSec);
        }
    }

    private void executeForaging(double safeDt, double remainingSec) {
        forageElapsedSec += safeDt;
        boolean cameraBlanked = (vision != null && vision.isBlankoutActive())
                || robotState.visionPitchBlankoutActive;
        boolean timeCutoff = (remainingSec <= PARK_RESERVE_REMAINING_SEC)
                || (forageElapsedSec >= MAX_FORAGE_DURATION_SEC);
        boolean full = (intakeTransfer.getState() == IntakeState.FULL)
                || (robotState.pollenCount >= FieldConfig.MAX_POLLEN_COUNT);
        if (!timeCutoff && !full && cameraBlanked) {
            drivetrain.stop();
            return;
        }
        boolean legalPollenVisible = isPollenTargetLegal();
        if (legalPollenVisible) {
            noPollenElapsedSec = ZERO_DOUBLE;
        } else {
            noPollenElapsedSec += safeDt;
        }

        boolean shouldSwitchSidesForScan = !partnerMode
                && !legalPollenVisible
                && !sideSwitchUsed
                && robotState.pollenCount == ZERO_INT
                && noPollenElapsedSec >= HALF_SCAN_SWITCH_SEC
                && remainingSec > (PARK_RESERVE_REMAINING_SEC + MIN_TRANSIT_BUFFER_SEC);
        if (shouldSwitchSidesForScan && !timeCutoff && !full) {
            sideSwitchUsed = true;
            boolean currentlyScoringSide = robotState.pose.y >= FieldConfig.HIVE_CENTER_Y_M;
            double nextSideY = currentlyScoringSide
                    ? AUDIENCE_CORRIDOR_Y_M
                    : SCORING_CORRIDOR_Y_M;
            enterTransitAroundHive(Phase.FORAGING, nextSideY);
            return;
        }

        boolean noSpilledPollen = !legalPollenVisible
                && (noPollenElapsedSec >= NO_POLLEN_SCAN_TIMEOUT_SEC);

        if (timeCutoff || full || noSpilledPollen) {
            drivetrain.stop();
            if (vision != null) {
                vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
            }
            if (intakeTransfer.getState() == IntakeState.INTAKE) {
                intakeTransfer.requestState(IntakeState.IDLE);
            }
            if (robotState.pollenCount > ZERO_INT && remainingSec > PARK_RESERVE_REMAINING_SEC) {
                if (!FieldConfig.isOnHiveCellEntranceSide(
                        robotState.activeHiveCell,
                        robotState.pose.y)) {
                    double targetSideY = (robotState.activeHiveCell == FieldConfig.HiveCell.SCORING)
                            ? SCORING_CORRIDOR_Y_M
                            : AUDIENCE_CORRIDOR_Y_M;
                    enterTransitAroundHive(Phase.AIM_AND_FEED, targetSideY);
                } else {
                    enterAimAndFeed();
                }
            } else {
                phase = Phase.COMPLETE;
            }
            return;
        }

        if (legalPollenVisible) {
            if (intakeTransfer.getState() == IntakeState.IDLE) {
                intakeTransfer.requestState(IntakeState.INTAKE);
            }
            double vx = FORAGE_FORWARD_SPEED_M_PER_S;
            double vy = MathUtil.clamp(
                    FORAGE_STEER_KP * robotState.pollenRobotRelative.y,
                    -FORAGE_MAX_VY_M_PER_S,
                    FORAGE_MAX_VY_M_PER_S);
            double headingErr = Math.atan2(
                    robotState.pollenRobotRelative.y,
                    Math.max(FORAGE_MIN_FWD_LOOK_M, robotState.pollenRobotRelative.x));
            double omega = MathUtil.clamp(
                    FORAGE_STEER_KP * headingErr,
                    -FORAGE_MAX_OMEGA_RAD_PER_SEC,
                    FORAGE_MAX_OMEGA_RAD_PER_SEC);
            if (isPredictedStepSafe(vx, vy, omega)) {
                drivetrain.setDriveCommand(vx, vy, omega, false);
            } else if (isPredictedStepBlockedByHive(vx, vy, omega)) {
                trySafeTangentialSlide(vx, vy, omega);
            } else if (!trySafeTangentialSlide(vx, vy, ZERO_DOUBLE)) {
                drivetrain.stop();
            }
        } else {
            if (isPredictedStepSafe(ZERO_DOUBLE, ZERO_DOUBLE, FORAGE_SEARCH_OMEGA_RAD_PER_SEC)) {
                drivetrain.setDriveCommand(
                        ZERO_DOUBLE,
                        ZERO_DOUBLE,
                        FORAGE_SEARCH_OMEGA_RAD_PER_SEC,
                        false);
            } else {
                drivetrain.stop();
            }
        }
    }

    private void executeTransitAroundHive(double safeDt, double remainingSec) {
        transitElapsedSec += safeDt;
        if (remainingSec <= PARK_RESERVE_REMAINING_SEC
                || transitElapsedSec >= MAX_TRANSIT_DURATION_SEC) {
            drivetrain.stop();
            if (transitNextPhase == Phase.AIM_AND_FEED
                    && robotState.pollenCount > ZERO_INT
                    && remainingSec > PARK_RESERVE_REMAINING_SEC
                    && FieldConfig.isOnHiveCellEntranceSide(
                            robotState.activeHiveCell,
                            robotState.pose.y)) {
                enterAimAndFeed();
            } else {
                phase = Phase.COMPLETE;
            }
            return;
        }

        if (transitNextPhase == Phase.AIM_AND_FEED && robotState.activeHiveCell != null) {
            transitTargetY = (robotState.activeHiveCell == FieldConfig.HiveCell.SCORING)
                    ? SCORING_CORRIDOR_Y_M
                    : AUDIENCE_CORRIDOR_Y_M;
        }

        double corridorX = resolveAllianceCorridorX();
        boolean nearHiveX = isNearHiveX(corridorX, robotState.pose.x);
        boolean onTargetY = Math.abs(robotState.pose.y - transitTargetY) <= TRANSIT_WAYPOINT_TOL_M;

        double wpX = corridorX;
        double wpY = (nearHiveX && !onTargetY) ? robotState.pose.y : transitTargetY;

        double distToTarget = Math.hypot(
                corridorX - robotState.pose.x,
                transitTargetY - robotState.pose.y);
        boolean sideSatisfied = (transitNextPhase != Phase.AIM_AND_FEED)
                || FieldConfig.isOnHiveCellEntranceSide(
                        robotState.activeHiveCell,
                        robotState.pose.y);
        if (distToTarget <= TRANSIT_WAYPOINT_TOL_M && sideSatisfied) {
            drivetrain.stop();
            if (transitNextPhase == Phase.AIM_AND_FEED) {
                enterAimAndFeed();
            } else {
                phase = Phase.FORAGING;
                noPollenElapsedSec = ZERO_DOUBLE;
                robotState.shootRequested = false;
                if (vision != null) {
                    vision.setMode(VisionSubsystem.VisionMode.POLLEN_FLOOR);
                }
            }
            return;
        }

        double hiveTargetX = (robotState.alliance == FieldConfig.Alliance.BLUE)
                ? FieldConfig.BLUE_HIVE_TARGET_X_M
                : FieldConfig.RED_HIVE_TARGET_X_M;
        double desiredHeading = Math.atan2(
                FieldConfig.HIVE_CENTER_Y_M - transitTargetY,
                hiveTargetX - corridorX);
        double headingErr = MathUtil.angleDiffRad(desiredHeading, robotState.pose.heading);
        double omega = MathUtil.clamp(
                TRANSIT_KP_HEADING * headingErr,
                -TRANSIT_MAX_OMEGA_RAD_PER_SEC,
                TRANSIT_MAX_OMEGA_RAD_PER_SEC);

        double errX = wpX - robotState.pose.x;
        double errY = wpY - robotState.pose.y;
        double distToWp = Math.hypot(errX, errY);
        double speed = Math.min(TRANSIT_SPEED_M_PER_S, TRANSIT_KP_POS * distToWp);
        double fieldVx = (distToWp > EPSILON) ? (errX / distToWp) * speed : ZERO_DOUBLE;
        double fieldVy = (distToWp > EPSILON) ? (errY / distToWp) * speed : ZERO_DOUBLE;

        double cosH = Math.cos(robotState.pose.heading);
        double sinH = Math.sin(robotState.pose.heading);
        double robotVx = fieldVx * cosH + fieldVy * sinH;
        double robotVy = -fieldVx * sinH + fieldVy * cosH;

        if (isPredictedStepSafe(robotVx, robotVy, omega)
                || isEscapingHiveKeepout(robotVx, robotVy, omega)) {
            drivetrain.setDriveCommand(robotVx, robotVy, omega, false);
        } else if (!trySafeTangentialSlide(robotVx, robotVy, omega)) {
            drivetrain.stop();
        }
    }

    private void executeAimAndFeed(double safeDt, double remainingSec) {
        aimElapsedSec += safeDt;
        robotState.shootRequested = true;
        if (!feedStarted) {
            if (robotState.readyToFire) {
                intakeTransfer.startFeeding();
                feedStarted = true;
                feedElapsedSec = ZERO_DOUBLE;
            } else if (aimElapsedSec >= TurretConfig.AUTO_SHOOT_TIMEOUT_SEC
                    || remainingSec <= PARK_RESERVE_REMAINING_SEC) {
                phase = Phase.COMPLETE;
            }
        } else {
            feedElapsedSec += safeDt;
            if (intakeTransfer.getState() == IntakeState.IDLE) {
                phase = Phase.COMPLETE;
            } else if (feedElapsedSec >= TurretConfig.AUTO_FEED_TIMEOUT_SEC
                    || remainingSec <= ZERO_DOUBLE) {
                intakeTransfer.requestState(IntakeState.IDLE);
                phase = Phase.COMPLETE;
            }
        }
    }

    private void enterTransitAroundHive(Phase nextPhase, double targetSideY) {
        drivetrain.stop();
        if (intakeTransfer.getState() == IntakeState.INTAKE) {
            intakeTransfer.requestState(IntakeState.IDLE);
        }
        if (vision != null) {
            vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
        }
        robotState.shootRequested = false;
        transitNextPhase = nextPhase;
        transitTargetY = targetSideY;
        transitElapsedSec = ZERO_DOUBLE;
        phase = Phase.TRANSIT_AROUND_HIVE;
    }

    private void enterAimAndFeed() {
        phase = Phase.AIM_AND_FEED;
        aimElapsedSec = ZERO_DOUBLE;
        feedElapsedSec = ZERO_DOUBLE;
        feedStarted = false;
        robotState.shootRequested = true;
        robotState.turretAssistEnabled = true;
        if (vision != null) {
            vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
        }
    }

    private double resolveAllianceCorridorX() {
        return (robotState.alliance == FieldConfig.Alliance.BLUE)
                ? FieldConfig.BLUE_HIVE_BYPASS_CORRIDOR_X_M
                : FieldConfig.RED_HIVE_BYPASS_CORRIDOR_X_M;
    }

    private boolean isNearHiveX(double corridorX, double poseX) {
        if (robotState.alliance == FieldConfig.Alliance.BLUE) {
            return poseX < (corridorX - TRANSIT_CORRIDOR_CLEAR_TOL_M);
        }
        return poseX > (corridorX + TRANSIT_CORRIDOR_CLEAR_TOL_M);
    }

    private boolean trySafeTangentialSlide(double desRobotVx, double desRobotVy, double omega) {
        double cosH = Math.cos(robotState.pose.heading);
        double sinH = Math.sin(robotState.pose.heading);
        double desFieldVx = desRobotVx * cosH - desRobotVy * sinH;
        double desFieldVy = desRobotVx * sinH + desRobotVy * cosH;

        double corridorDirX = (robotState.alliance == FieldConfig.Alliance.BLUE)
                ? POS_ONE_DOUBLE
                : NEG_ONE_DOUBLE;
        double awayHiveDirY = (robotState.pose.y >= FieldConfig.HIVE_CENTER_Y_M)
                ? POS_ONE_DOUBLE
                : NEG_ONE_DOUBLE;

        double slideCorridorX = corridorDirX * FORAGE_SLIDE_SPEED_M_PER_S;
        double slideAwayY = awayHiveDirY * FORAGE_SLIDE_SPEED_M_PER_S;
        double diagX = corridorDirX * FORAGE_DIAG_SPEED_M_PER_S;
        double diagY = awayHiveDirY * FORAGE_DIAG_SPEED_M_PER_S;

        if (Math.abs(desFieldVx) >= Math.abs(desFieldVy)) {
            if (tryFieldSlideCandidate(ZERO_DOUBLE, slideAwayY, omega, cosH, sinH)) {
                return true;
            }
            if (tryFieldSlideCandidate(slideCorridorX, ZERO_DOUBLE, omega, cosH, sinH)) {
                return true;
            }
        } else {
            if (tryFieldSlideCandidate(slideCorridorX, ZERO_DOUBLE, omega, cosH, sinH)) {
                return true;
            }
            if (tryFieldSlideCandidate(ZERO_DOUBLE, slideAwayY, omega, cosH, sinH)) {
                return true;
            }
        }
        if (tryFieldSlideCandidate(diagX, diagY, omega, cosH, sinH)) {
            return true;
        }
        if (tryFieldSlideCandidate(ZERO_DOUBLE, slideAwayY, ZERO_DOUBLE, cosH, sinH)) {
            return true;
        }
        return tryFieldSlideCandidate(slideCorridorX, ZERO_DOUBLE, ZERO_DOUBLE, cosH, sinH);
    }

    private boolean tryFieldSlideCandidate(
            double fieldVx,
            double fieldVy,
            double omega,
            double cosH,
            double sinH) {
        double robotVx = fieldVx * cosH + fieldVy * sinH;
        double robotVy = -fieldVx * sinH + fieldVy * cosH;
        if (!isPredictedStepSafe(robotVx, robotVy, omega)) {
            return false;
        }
        drivetrain.setDriveCommand(robotVx, robotVy, omega, false);
        return true;
    }

    private boolean isPollenTargetLegal() {
        if (!robotState.pollenVisible) {
            return false;
        }
        double cosH = Math.cos(robotState.pose.heading);
        double sinH = Math.sin(robotState.pose.heading);
        double dx = robotState.pollenRobotRelative.x;
        double dy = robotState.pollenRobotRelative.y;
        double ballX = robotState.pose.x + (dx * cosH - dy * sinH);
        double ballY = robotState.pose.y + (dx * sinH + dy * cosH);
        return isPointTargetAllowed(ballX, ballY);
    }

    private boolean isPointTargetAllowed(double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !FieldConfig.isOutsideHiveKeepout(x, y)) {
            return false;
        }
        double maxCoord = FieldConfig.FIELD_SIZE_METERS - FieldConfig.FIELD_WALL_MARGIN_M;
        if (x < FieldConfig.FIELD_WALL_MARGIN_M
                || x > maxCoord
                || y < FieldConfig.FIELD_WALL_MARGIN_M
                || y > maxCoord) {
            return false;
        }
        if (robotState.alliance == FieldConfig.Alliance.BLUE) {
            if (x < (FieldConfig.ALLIANCE_MIDLINE_X_M + BALL_MIDLINE_INSET_M)) {
                return false;
            }
        } else if (x > (FieldConfig.ALLIANCE_MIDLINE_X_M - BALL_MIDLINE_INSET_M)) {
            return false;
        }
        if (partnerMode) {
            if (robotState.alliance == FieldConfig.Alliance.BLUE) {
                return y <= (FieldConfig.FIELD_SIZE_METERS - PARTNER_MIN_RED_Y_M);
            }
            return y >= PARTNER_MIN_RED_Y_M;
        }
        return true;
    }

    private boolean isPredictedStepSafe(double vxRobot, double vyRobot, double omegaRadPerSec) {
        double heading = robotState.pose.heading;
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);
        double predX = robotState.pose.x
                + (vxRobot * cosH - vyRobot * sinH) * PREDICT_STEP_HORIZON_SEC;
        double predY = robotState.pose.y
                + (vxRobot * sinH + vyRobot * cosH) * PREDICT_STEP_HORIZON_SEC;
        double predHeading = MathUtil.wrapAngleRad(
                heading + omegaRadPerSec * PREDICT_STEP_HORIZON_SEC);
        return isRobotObbAllowed(predX, predY, predHeading);
    }

    private boolean isPredictedStepBlockedByHive(
            double vxRobot,
            double vyRobot,
            double omegaRadPerSec) {
        double heading = robotState.pose.heading;
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);
        double predX = robotState.pose.x
                + (vxRobot * cosH - vyRobot * sinH) * PREDICT_STEP_HORIZON_SEC;
        double predY = robotState.pose.y
                + (vxRobot * sinH + vyRobot * cosH) * PREDICT_STEP_HORIZON_SEC;
        double predHeading = MathUtil.wrapAngleRad(
                heading + omegaRadPerSec * PREDICT_STEP_HORIZON_SEC);
        return isHiveBlockedAtPose(predX, predY, predHeading);
    }

    private boolean isEscapingHiveKeepout(
            double vxRobot,
            double vyRobot,
            double omegaRadPerSec) {
        double heading = robotState.pose.heading;
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);
        double predX = robotState.pose.x
                + (vxRobot * cosH - vyRobot * sinH) * PREDICT_STEP_HORIZON_SEC;
        double predY = robotState.pose.y
                + (vxRobot * sinH + vyRobot * cosH) * PREDICT_STEP_HORIZON_SEC;
        double predHeading = MathUtil.wrapAngleRad(
                heading + omegaRadPerSec * PREDICT_STEP_HORIZON_SEC);
        if (!isNonHiveObbAllowed(predX, predY, predHeading)) {
            return false;
        }
        double curDist = Math.hypot(
                robotState.pose.x - FieldConfig.HIVE_CENTER_X_M,
                robotState.pose.y - FieldConfig.HIVE_CENTER_Y_M);
        double predDist = Math.hypot(
                predX - FieldConfig.HIVE_CENTER_X_M,
                predY - FieldConfig.HIVE_CENTER_Y_M);
        return isHiveBlockedAtPose(robotState.pose.x, robotState.pose.y, heading)
                && predDist > curDist;
    }

    private boolean isRobotObbAllowed(double x, double y, double heading) {
        return isNonHiveObbAllowed(x, y, heading) && !isHiveBlockedAtPose(x, y, heading);
    }

    private boolean isNonHiveObbAllowed(double x, double y, double heading) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
            return false;
        }
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);
        if (!isCornerInsideWallsAndHalf(
                x, y, cosH, sinH, ChassisConfig.HALF_LENGTH_C1_M, ChassisConfig.HALF_WIDTH_M)
                || !isCornerInsideWallsAndHalf(
                        x, y, cosH, sinH, ChassisConfig.HALF_LENGTH_C1_M, -ChassisConfig.HALF_WIDTH_M)
                || !isCornerInsideWallsAndHalf(
                        x, y, cosH, sinH, -ChassisConfig.HALF_LENGTH_C1_M, ChassisConfig.HALF_WIDTH_M)
                || !isCornerInsideWallsAndHalf(
                        x, y, cosH, sinH, -ChassisConfig.HALF_LENGTH_C1_M, -ChassisConfig.HALF_WIDTH_M)) {
            return false;
        }
        if (isFlowerCollision(x, y, cosH, sinH)) {
            return false;
        }
        if (partnerMode) {
            if (robotState.alliance == FieldConfig.Alliance.BLUE) {
                return y <= (FieldConfig.FIELD_SIZE_METERS - PARTNER_MIN_RED_Y_M);
            }
            return y >= PARTNER_MIN_RED_Y_M;
        }
        return true;
    }

    private boolean isCornerInsideWallsAndHalf(
            double x,
            double y,
            double cosH,
            double sinH,
            double localX,
            double localY) {
        double wx = x + (localX * cosH) - (localY * sinH);
        double wy = y + (localX * sinH) + (localY * cosH);
        double maxWallCoord = FieldConfig.FIELD_SIZE_METERS - OBB_WALL_MARGIN_M;
        if (wx < OBB_WALL_MARGIN_M
                || wx > maxWallCoord
                || wy < OBB_WALL_MARGIN_M
                || wy > maxWallCoord) {
            return false;
        }
        if (robotState.alliance == FieldConfig.Alliance.BLUE) {
            return wx >= (FieldConfig.ALLIANCE_MIDLINE_X_M + OBB_MIDLINE_MARGIN_M);
        }
        return wx <= (FieldConfig.ALLIANCE_MIDLINE_X_M - OBB_MIDLINE_MARGIN_M);
    }

    private boolean isHiveBlockedAtPose(double x, double y, double heading) {
        if (!FieldConfig.isOutsideHiveKeepout(x, y)) {
            return true;
        }
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);
        return isCornerInsideHiveFrame(
                        x, y, cosH, sinH, ChassisConfig.HALF_LENGTH_C1_M, ChassisConfig.HALF_WIDTH_M)
                || isCornerInsideHiveFrame(
                        x, y, cosH, sinH, ChassisConfig.HALF_LENGTH_C1_M, -ChassisConfig.HALF_WIDTH_M)
                || isCornerInsideHiveFrame(
                        x, y, cosH, sinH, -ChassisConfig.HALF_LENGTH_C1_M, ChassisConfig.HALF_WIDTH_M)
                || isCornerInsideHiveFrame(
                        x, y, cosH, sinH, -ChassisConfig.HALF_LENGTH_C1_M, -ChassisConfig.HALF_WIDTH_M);
    }

    private static boolean isCornerInsideHiveFrame(
            double x,
            double y,
            double cosH,
            double sinH,
            double localX,
            double localY) {
        double wx = x + (localX * cosH) - (localY * sinH);
        double wy = y + (localX * sinH) + (localY * cosH);
        return wx > HIVE_FRAME_MIN_X_M
                && wx < HIVE_FRAME_MAX_X_M
                && wy > HIVE_FRAME_MIN_Y_M
                && wy < HIVE_FRAME_MAX_Y_M;
    }

    private boolean isFlowerCollision(double x, double y, double cosH, double sinH) {
        if (robotState.alliance == FieldConfig.Alliance.BLUE) {
            return isObbNearCircle(
                    x, y, cosH, sinH,
                    FieldConfig.FLOWER_BLUE_AUDIENCE_X_M, FieldConfig.FLOWER_BLUE_AUDIENCE_Y_M)
                    || isObbNearCircle(
                            x, y, cosH, sinH,
                            FieldConfig.FLOWER_BLUE_SCORING_X_M, FieldConfig.FLOWER_BLUE_SCORING_Y_M);
        }
        return isObbNearCircle(
                x, y, cosH, sinH,
                FieldConfig.FLOWER_RED_AUDIENCE_X_M, FieldConfig.FLOWER_RED_AUDIENCE_Y_M)
                || isObbNearCircle(
                        x, y, cosH, sinH,
                        FieldConfig.FLOWER_RED_SCORING_X_M, FieldConfig.FLOWER_RED_SCORING_Y_M);
    }

    private static boolean isObbNearCircle(
            double x,
            double y,
            double cosH,
            double sinH,
            double cx,
            double cy) {
        double dx = cx - x;
        double dy = cy - y;
        double localX = dx * cosH + dy * sinH;
        double localY = -dx * sinH + dy * cosH;
        double clampedX = MathUtil.clamp(
                localX,
                -ChassisConfig.HALF_LENGTH_C1_M,
                ChassisConfig.HALF_LENGTH_C1_M);
        double clampedY = MathUtil.clamp(
                localY,
                -ChassisConfig.HALF_WIDTH_M,
                ChassisConfig.HALF_WIDTH_M);
        return Math.hypot(localX - clampedX, localY - clampedY) < FLOWER_KEEPOUT_RADIUS_M;
    }

    @Override
    public boolean isFinished() {
        return phase == Phase.COMPLETE;
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
        robotState.shootRequested = false;
        if (vision != null) {
            vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
        }
        if (intakeTransfer.getState() == IntakeState.INTAKE
                || (interrupted && intakeTransfer.getState() == IntakeState.FEEDINGTOTURRET)) {
            intakeTransfer.requestState(IntakeState.IDLE);
        }
    }
}
