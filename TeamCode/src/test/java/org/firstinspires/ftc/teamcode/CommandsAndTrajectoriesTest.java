package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.commands.AutoTrajectories;
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.commands.PlowDislodgeAndSweepCommand;
import org.firstinspires.ftc.teamcode.commands.ShootVolleyCommand;
import org.firstinspires.ftc.teamcode.commands.VisionForageAndScoreCommand;
import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.PursuitConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.BioBuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.junit.Test;
import org.kodikas.ftclib.command.Command;
import org.kodikas.ftclib.kodipursuit.KodiPathChain;
import org.kodikas.ftclib.kodipursuit.KodiPathSegment;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

public final class CommandsAndTrajectoriesTest {

    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final int TWO_INT = 2;
    private static final int FOUR_INT = 4;
    private static final int POLL_ENTER_TICKS = 4;
    private static final int POLL_CLEAR_TICKS = 7;
    private static final int TURRET_PRE_AIM_TICKS = 30;
    private static final int MAX_FOLLOW_TICKS = 1000;
    private static final int MAX_PLOW_SWEEP_TICKS = 1500;
    private static final int MAX_SHOOT_VOLLEY_TICKS = 800;
    private static final int TRAJECTORY_SAMPLE_COUNT = 201;
    private static final int TRAJECTORY_SAMPLE_DIVISOR = TRAJECTORY_SAMPLE_COUNT - ONE_INT;

    private static final double ZERO_DOUBLE = 0.0;
    private static final double HALF = 0.5;
    private static final double ONE_DOUBLE = 1.0;
    private static final double QUARTER = 0.25;
    private static final double EPS = 1.0e-5;
    private static final double SYMMETRY_EPS = 1.0e-6;
    private static final double DT_TEN_MS = 0.010;
    private static final double PRE_AIM_HEADING_RAD = -0.45;
    private static final double SHOOT_BLIND_SPOT_X_M = 0.84;
    private static final double SHOOT_BLIND_SPOT_Y_M = 1.4366;
    private static final double SHOOT_BLIND_SPOT_HEADING_RAD = Math.PI;
    private static final double DIST_CLEAR_MM = 65.0;
    private static final double DIST_ENTER_MM = 28.0;
    private static final float YELLOW_R = 0.90f;
    private static final float YELLOW_G = 0.70f;
    private static final float YELLOW_B = 0.10f;
    private static final int BLANKOUT_CLEAR_TICKS = 25;
    private static final int SLIDE_TEST_TICKS = 30;
    private static final int TRANSIT_SCORE_MAX_TICKS = 2000;
    private static final double MIN_DRIVE_SPEED_M_PER_S = 0.10;
    private static final double RED_MIDLINE_POSE_X_M = 1.65;
    private static final double RED_MIDLINE_POSE_Y_M = 0.70;
    private static final double LEGAL_NEAR_MIDLINE_BALL_DX_M = 0.02;
    private static final double OPPONENT_HALF_BALL_DX_M = 0.45;
    private static final double SLIDE_START_X_M = 0.91;
    private static final double SLIDE_START_Y_M = 1.40;
    private static final double SLIDE_BALL_DX_M = 0.25;
    private static final double SLIDE_BALL_DY_M = -0.35;
    private static final double RED_WRONG_SIDE_X_M = 1.05;
    private static final double RED_WRONG_SIDE_Y_M = 2.75;
    private static final double RED_WRONG_SIDE_HEADING_RAD = -0.50;
    private static final double BLUE_WRONG_SIDE_X_M = 2.60;
    private static final double BLUE_WRONG_SIDE_Y_M = 0.90;
    private static final double BLUE_WRONG_SIDE_HEADING_RAD = 2.60;
    private static final double CORRIDOR_TOL_M = 0.22;

    private static final class MockColorProbe implements IntakeTransferSubsystem.ColorProximityProbe {

        private double distanceMm = DIST_CLEAR_MM;
        private float red = YELLOW_R;
        private float green = YELLOW_G;
        private float blue = YELLOW_B;

        private void setDistanceMm(double distanceMm) {
            this.distanceMm = distanceMm;
        }

        @Override
        public double readDistanceMm() {
            return distanceMm;
        }

        @Override
        public void readNormalizedRgbInto(float[] outRgb) {
            outRgb[ZERO_INT] = red;
            outRgb[ONE_INT] = green;
            outRgb[TWO_INT] = blue;
        }
    }

    @Test
    public void verifyFollowPathCommandConvergesToSegmentEndAndStopsDrivetrain() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        AutoTrajectories.SoloTrajectorySet solo = AutoTrajectories.buildSolo(FieldConfig.Alliance.RED);
        KodiPathChain path = solo.gardenSweep;
        for (int i = ZERO_INT; i < path.size(); i++) {
            KodiPathSegment seg = path.getSegment(i);
            assertEquals(ZERO_DOUBLE, seg.constraints.minTranslationalSpeedMPerS, EPS);
            assertEquals(ZERO_DOUBLE, seg.constraints.minTurnStictionOmegaRadPerSec, EPS);
            assertEquals(PursuitConfig.SETTLE_DWELL_SEC, seg.constraints.settleDwellSec, EPS);
        }
        FollowPathCommand followCommand = new FollowPathCommand(
                path,
                robot.getDrivetrain(),
                state,
                robot.getScheduler());

        assertTrue(state.turretAssistEnabled);
        robot.getScheduler().schedule(followCommand);
        assertFalse(state.turretAssistEnabled);

        for (int tick = ZERO_INT; tick < MAX_FOLLOW_TICKS; tick++) {
            stepKinematicRobot(robot, DT_TEN_MS);
            if (followCommand.isFinished() && !robot.getScheduler().isScheduled(followCommand)) {
                break;
            }
        }

        assertTrue(followCommand.isFinished());
        assertFalse(robot.getScheduler().isScheduled(followCommand));
        assertTrue(state.turretAssistEnabled);
        assertEquals(ZERO_DOUBLE, state.desiredDriveInput.vx, EPS);
        assertEquals(ZERO_DOUBLE, state.desiredDriveInput.vy, EPS);
        assertEquals(ZERO_DOUBLE, state.desiredDriveInput.omega, EPS);

        double distToEnd = Math.hypot(
                AutoTrajectories.SOLO_GARDEN_END_X_M - state.pose.x,
                AutoTrajectories.SOLO_GARDEN_END_Y_M - state.pose.y);
        double headingErr = Math.abs(MathUtil.angleDiffRad(
                AutoTrajectories.SOLO_GARDEN_END_HEADING_RAD,
                state.pose.heading));
        assertTrue(distToEnd <= PursuitConfig.POSITION_TOLERANCE_M + EPS);
        assertTrue(headingErr <= PursuitConfig.HEADING_TOLERANCE_RAD + EPS);
    }

    @Test
    public void verifyPlowDislodgeAndSweepStowsTurretFirstThenDeploysPlowAndRacesFullEarlyExit() {
        MockColorProbe probe = new MockColorProbe();
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                probe,
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        AutoTrajectories.SoloTrajectorySet solo = AutoTrajectories.buildSolo(FieldConfig.Alliance.RED);

        robot.getLocalization().resetPose(
                AutoTrajectories.AUDIENCE_FLOWER_STAGE_X_M,
                AutoTrajectories.AUDIENCE_FLOWER_Y_M,
                PRE_AIM_HEADING_RAD);
        for (int i = ZERO_INT; i < TURRET_PRE_AIM_TICKS; i++) {
            robot.tick(DT_TEN_MS);
        }
        assertTrue(Math.abs(state.estimatedTurretYawRad) > TurretConfig.TURRET_STOW_TOLERANCE_RAD);

        PlowDislodgeAndSweepCommand command = new PlowDislodgeAndSweepCommand(
                solo.enterAudienceFlower,
                solo.reverseAudienceFlower,
                solo.sweepAudienceFlower,
                robot.getDrivetrain(),
                robot.getIntakeTransfer(),
                robot.getVision(),
                state,
                robot.getScheduler());

        robot.getScheduler().schedule(command);

        boolean observedStowGateBlockedPlow = false;
        boolean observedPlowDeployedAfterStow = false;
        boolean observedEnterReached = false;
        boolean observedReverseReached = false;
        boolean observedPollenFloorSweepArmed = false;
        boolean observedFullEarlyExit = false;
        int intakeCycleTick = ZERO_INT;

        for (int tick = ZERO_INT; tick < MAX_PLOW_SWEEP_TICKS; tick++) {
            if (Math.abs(state.estimatedTurretYawRad) > TurretConfig.TURRET_STOW_TOLERANCE_RAD) {
                assertFalse(state.plowDeployed);
                observedStowGateBlockedPlow = true;
            }

            if (state.intakeState == IntakeState.INTAKE) {
                int cyclePeriod = POLL_ENTER_TICKS + POLL_CLEAR_TICKS;
                int phase = intakeCycleTick % cyclePeriod;
                probe.setDistanceMm((phase < POLL_ENTER_TICKS) ? DIST_ENTER_MM : DIST_CLEAR_MM);
                intakeCycleTick++;
            } else {
                probe.setDistanceMm(DIST_CLEAR_MM);
                intakeCycleTick = ZERO_INT;
            }

            stepKinematicRobot(robot, DT_TEN_MS);

            if (state.plowDeployed) {
                assertTrue(Math.abs(state.estimatedTurretYawRad) <= TurretConfig.TURRET_STOW_TOLERANCE_RAD);
                observedPlowDeployedAfterStow = true;
            }
            if (observedPlowDeployedAfterStow
                    && Math.abs(state.pose.x - AutoTrajectories.AUDIENCE_FLOWER_ENTER_X_M)
                            <= PursuitConfig.POSITION_TOLERANCE_M + EPS) {
                observedEnterReached = true;
            }
            if (observedEnterReached
                    && Math.abs(state.pose.x - AutoTrajectories.AUDIENCE_FLOWER_REVERSE_X_M)
                            <= PursuitConfig.POSITION_TOLERANCE_M + EPS) {
                observedReverseReached = true;
            }
            if (observedReverseReached
                    && !state.plowDeployed
                    && robot.getVision().getMode() == VisionSubsystem.VisionMode.APRILTAG_HORIZON
                    && state.intakeState == IntakeState.INTAKE) {
                observedPollenFloorSweepArmed = true;
            }
            if (state.intakeState == IntakeState.FULL) {
                observedFullEarlyExit = true;
            }
            if (command.isFinished() && !robot.getScheduler().isScheduled(command)) {
                break;
            }
        }

        assertTrue(observedStowGateBlockedPlow);
        assertTrue(observedPlowDeployedAfterStow);
        assertTrue(observedEnterReached);
        assertTrue(observedReverseReached);
        assertTrue(observedPollenFloorSweepArmed);
        assertTrue(observedFullEarlyExit);
        assertTrue(command.isFinished());
        assertFalse(robot.getScheduler().isScheduled(command));
        assertEquals(FOUR_INT, state.pollenCount);
        assertEquals(IntakeState.FULL, state.intakeState);
        assertFalse(state.plowDeployed);
        assertEquals(VisionSubsystem.VisionMode.APRILTAG_HORIZON, robot.getVision().getMode());
        assertTrue(state.pose.x > AutoTrajectories.AUDIENCE_FLOWER_SWEEP_X_M
                + PursuitConfig.POSITION_TOLERANCE_M);
        assertEquals(ZERO_DOUBLE, state.desiredDriveInput.vx, EPS);
        assertEquals(ZERO_DOUBLE, state.desiredDriveInput.vy, EPS);
        assertEquals(ZERO_DOUBLE, state.desiredDriveInput.omega, EPS);
    }

    @Test
    public void verifyShootVolleyCommandBlindSpotTurnInSchmittLockAndOuttakeDisplacementClear() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        robot.getLocalization().resetPose(
                SHOOT_BLIND_SPOT_X_M,
                SHOOT_BLIND_SPOT_Y_M,
                SHOOT_BLIND_SPOT_HEADING_RAD);
        robot.getIntakeTransfer().setPollenCount(FOUR_INT);

        robot.tick(DT_TEN_MS);
        assertTrue(state.shotSolution.inRearBlindSpot);

        ShootVolleyCommand shootCommand = new ShootVolleyCommand(robot.getIntakeTransfer(), state);
        robot.getScheduler().schedule(shootCommand);

        boolean observedBlindSpotTurnIn = false;
        boolean observedSchmittLock = false;
        boolean observedFeeding = false;
        boolean observedFeedDisplacement = false;

        for (int tick = ZERO_INT; tick < MAX_SHOOT_VOLLEY_TICKS; tick++) {
            stepKinematicRobot(robot, DT_TEN_MS);
            if (Math.abs(state.shotSolution.headingAssistOmegaRadPerSec) > EPS) {
                observedBlindSpotTurnIn = true;
            }
            if (state.readyToFire) {
                observedSchmittLock = true;
            }
            if (state.intakeState == IntakeState.FEEDINGTOTURRET) {
                observedFeeding = true;
            }
            if (state.outtakeFeedDisplacementM > EPS) {
                observedFeedDisplacement = true;
            }
            if (shootCommand.isFinished() && !robot.getScheduler().isScheduled(shootCommand)) {
                break;
            }
        }

        assertTrue(observedBlindSpotTurnIn);
        assertTrue(observedSchmittLock);
        assertTrue(observedFeeding);
        assertTrue(observedFeedDisplacement);
        assertTrue(shootCommand.isFinished());
        assertFalse(robot.getScheduler().isScheduled(shootCommand));
        assertEquals(ZERO_INT, state.pollenCount);
        assertEquals(IntakeState.IDLE, state.intakeState);
        assertEquals(FOUR_INT, state.scoredPollenCount);
    }

    @Test
    public void verifyAutoTrajectoriesBoundsHiveKeepoutSymmetryAndPartnerSafety() {
        AutoTrajectories.SoloTrajectorySet redSolo =
                AutoTrajectories.buildSolo(FieldConfig.Alliance.RED);
        AutoTrajectories.SoloTrajectorySet blueSolo =
                AutoTrajectories.buildSolo(FieldConfig.Alliance.BLUE);
        AutoTrajectories.PartnerTrajectorySet redPartner =
                AutoTrajectories.buildPartner(FieldConfig.Alliance.RED);
        AutoTrajectories.PartnerTrajectorySet bluePartner =
                AutoTrajectories.buildPartner(FieldConfig.Alliance.BLUE);

        verifyTrajectorySetGeometryAndSymmetry(
                redSolo.allChains(),
                blueSolo.allChains(),
                false);
        verifyTrajectorySetGeometryAndSymmetry(
                redPartner.allChains(),
                bluePartner.allChains(),
                true);
    }

    @Test
    public void verifyFollowPathCommandStallWatchdogAndPlowPreDislodgeWithoutSweep() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        AutoTrajectories.SoloTrajectorySet solo = AutoTrajectories.buildSolo(FieldConfig.Alliance.RED);

        FollowPathCommand stalledCommand = new FollowPathCommand(
                solo.gardenSweep,
                robot.getDrivetrain(),
                state,
                robot.getScheduler());
        robot.getScheduler().schedule(stalledCommand);

        for (int tick = ZERO_INT; tick < MAX_FOLLOW_TICKS; tick++) {
            robot.tick(DT_TEN_MS);
            if (stalledCommand.isFinished() && !robot.getScheduler().isScheduled(stalledCommand)) {
                break;
            }
        }
        assertTrue(stalledCommand.isFinished());
        assertFalse(robot.getScheduler().isScheduled(stalledCommand));
        assertEquals(ZERO_DOUBLE, state.desiredDriveInput.vx, EPS);

        robot.getLocalization().resetPose(
                AutoTrajectories.SCORING_FLOWER_X_M,
                AutoTrajectories.SCORING_FLOWER_STAGE_Y_M,
                FieldConfig.FLOWER_RED_SCORING_ENTRY_HEADING_RAD);
        PlowDislodgeAndSweepCommand preDislodgeOnly = new PlowDislodgeAndSweepCommand(
                solo.enterScoringFlower,
                solo.reverseScoringFlower,
                solo.sweepScoringFlower,
                robot.getDrivetrain(),
                robot.getIntakeTransfer(),
                robot.getVision(),
                state,
                robot.getScheduler(),
                false);
        robot.getScheduler().schedule(preDislodgeOnly);

        boolean sawPlowDown = false;
        boolean everEnteredIntake = false;
        for (int tick = ZERO_INT; tick < MAX_PLOW_SWEEP_TICKS; tick++) {
            stepKinematicRobot(robot, DT_TEN_MS);
            if (state.plowDeployed) {
                sawPlowDown = true;
            }
            if (state.intakeState == IntakeState.INTAKE) {
                everEnteredIntake = true;
            }
            if (preDislodgeOnly.isFinished() && !robot.getScheduler().isScheduled(preDislodgeOnly)) {
                break;
            }
        }
        assertTrue(sawPlowDown);
        assertFalse(everEnteredIntake);
        assertTrue(preDislodgeOnly.isFinished());
        assertFalse(state.plowDeployed);
        assertEquals(ZERO_INT, state.pollenCount);
    }

    @Test
    public void verifySpatialTriggersExecuteAcrossCanonicalAndVisualizerPresetNames() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        int expectedIntakeMask = ONE_INT << IntakeTransferSubsystem.SUBSYSTEM_ID;

        AutoTrajectories.SoloTrajectorySet soloWithRobot =
                AutoTrajectories.buildSolo(FieldConfig.Alliance.RED, robot);
        AutoTrajectories.PartnerTrajectorySet partnerWithRobot =
                AutoTrajectories.buildPartner(FieldConfig.Alliance.RED, robot);
        assertNotNull(soloWithRobot);
        assertNotNull(partnerWithRobot);

        Command nullRobotCmd = AutoTrajectories.createSpatialTrigger("SHOOT_VOLLEY", null);
        Command nullNameCmd = AutoTrajectories.createSpatialTrigger(null, robot);
        assertNotNull(nullRobotCmd);
        assertNotNull(nullNameCmd);
        nullRobotCmd.init();
        nullNameCmd.init();
        assertTrue(nullRobotCmd.isFinished());
        assertTrue(nullNameCmd.isFinished());

        Command startIntakeCanonical = AutoTrajectories.createSpatialTrigger("START_INTAKE", robot);
        assertEquals(expectedIntakeMask, startIntakeCanonical.requirementsMask());
        robot.getScheduler().schedule(startIntakeCanonical);
        robot.tick(DT_TEN_MS);
        assertEquals(IntakeState.INTAKE, robot.getIntakeTransfer().getState());

        Command stopIntakeCanonical = AutoTrajectories.createSpatialTrigger("STOP_INTAKE", robot);
        assertEquals(expectedIntakeMask, stopIntakeCanonical.requirementsMask());
        robot.getScheduler().schedule(stopIntakeCanonical);
        robot.tick(DT_TEN_MS);
        assertEquals(IntakeState.IDLE, robot.getIntakeTransfer().getState());

        Command startIntakePreset = AutoTrajectories.createSpatialTrigger("intakeOn", robot);
        assertEquals(expectedIntakeMask, startIntakePreset.requirementsMask());
        robot.getScheduler().schedule(startIntakePreset);
        robot.tick(DT_TEN_MS);
        assertEquals(IntakeState.INTAKE, robot.getIntakeTransfer().getState());

        Command stopIntakePreset = AutoTrajectories.createSpatialTrigger("transferStop", robot);
        assertEquals(expectedIntakeMask, stopIntakePreset.requirementsMask());
        robot.getScheduler().schedule(stopIntakePreset);
        robot.tick(DT_TEN_MS);
        assertEquals(IntakeState.IDLE, robot.getIntakeTransfer().getState());

        Command plowDownPreset = AutoTrajectories.createSpatialTrigger("plowDeploy", robot);
        robot.getScheduler().schedule(plowDownPreset);
        robot.tick(DT_TEN_MS);
        assertTrue(robot.getRobotState().plowDeployed);

        Command plowUpPreset = AutoTrajectories.createSpatialTrigger("plowLift", robot);
        robot.getScheduler().schedule(plowUpPreset);
        robot.tick(DT_TEN_MS);
        assertFalse(robot.getRobotState().plowDeployed);

        Command plowDownCanonical = AutoTrajectories.createSpatialTrigger("DEPLOY_PLOW", robot);
        robot.getScheduler().schedule(plowDownCanonical);
        robot.tick(DT_TEN_MS);
        assertTrue(robot.getRobotState().plowDeployed);

        Command plowUpCanonical = AutoTrajectories.createSpatialTrigger("RETRACT_PLOW", robot);
        robot.getScheduler().schedule(plowUpCanonical);
        robot.tick(DT_TEN_MS);
        assertFalse(robot.getRobotState().plowDeployed);

        Command visionPollen = AutoTrajectories.createSpatialTrigger("VISION_POLLEN", robot);
        robot.getScheduler().schedule(visionPollen);
        robot.tick(DT_TEN_MS);
        assertEquals(VisionSubsystem.VisionMode.POLLEN_FLOOR, robot.getVision().getMode());

        Command visionAprilTag = AutoTrajectories.createSpatialTrigger("VISION_APRILTAG", robot);
        robot.getScheduler().schedule(visionAprilTag);
        robot.tick(DT_TEN_MS);
        assertEquals(VisionSubsystem.VisionMode.APRILTAG_HORIZON, robot.getVision().getMode());

        int expectedShootMask = expectedIntakeMask | (ONE_INT << TurretSubsystem.SUBSYSTEM_ID);
        Command shootCanonical = AutoTrajectories.createSpatialTrigger("SHOOT_VOLLEY", robot);
        Command shootPreset = AutoTrajectories.createSpatialTrigger("shoot", robot);
        assertTrue(shootCanonical instanceof ShootVolleyCommand);
        assertTrue(shootPreset instanceof ShootVolleyCommand);
        assertEquals(expectedShootMask, shootCanonical.requirementsMask());
        assertEquals(expectedShootMask, shootPreset.requirementsMask());
    }

    @Test
    public void verifyVisionForageG402MidlineObbGuardAndTangentialSliding() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        state.matchElapsedSec = ZERO_DOUBLE;

        VisionForageAndScoreCommand forage = new VisionForageAndScoreCommand(
                robot.getDrivetrain(),
                robot.getIntakeTransfer(),
                robot.getVision(),
                state,
                false);
        robot.getScheduler().schedule(forage);

        for (int i = ZERO_INT; i < BLANKOUT_CLEAR_TICKS; i++) {
            robot.tick(DT_TEN_MS);
        }
        assertFalse(robot.getVision().isBlankoutActive());

        robot.getLocalization().resetPose(RED_MIDLINE_POSE_X_M, RED_MIDLINE_POSE_Y_M, ZERO_DOUBLE);
        state.pollenVisible = true;
        state.pollenRobotRelative.set(OPPONENT_HALF_BALL_DX_M, ZERO_DOUBLE);
        robot.tick(DT_TEN_MS);
        assertEquals(ZERO_DOUBLE, state.desiredDriveInput.vx, EPS);

        state.pollenRobotRelative.set(LEGAL_NEAR_MIDLINE_BALL_DX_M, ZERO_DOUBLE);
        robot.tick(DT_TEN_MS);
        assertEquals(ZERO_DOUBLE, state.desiredDriveInput.vx, EPS);

        robot.getLocalization().resetPose(SLIDE_START_X_M, SLIDE_START_Y_M, ZERO_DOUBLE);
        state.pollenVisible = true;
        state.pollenRobotRelative.set(SLIDE_BALL_DX_M, SLIDE_BALL_DY_M);
        boolean observedNonZeroSlide = false;
        for (int i = ZERO_INT; i < SLIDE_TEST_TICKS; i++) {
            stepKinematicRobot(robot, DT_TEN_MS);
            assertTrue(FieldConfig.isOutsideHiveKeepout(state.pose.x, state.pose.y));
            double speed = Math.hypot(state.desiredDriveInput.vx, state.desiredDriveInput.vy);
            if (speed > MIN_DRIVE_SPEED_M_PER_S) {
                observedNonZeroSlide = true;
            }
        }
        assertTrue(observedNonZeroSlide);
    }

    @Test
    public void verifyVisionForageTransitAroundHiveRedAndBlueDynamicSideSwitch() {
        BioBuzzRobot redRobot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState redState = redRobot.getRobotState();
        redState.matchElapsedSec = ZERO_DOUBLE;
        redState.activeHiveCell = FieldConfig.HiveCell.AUDIENCE;
        redState.refreshActiveHiveTarget();
        redRobot.getIntakeTransfer().setPollenCount(FOUR_INT);
        redRobot.getLocalization().resetPose(
                RED_WRONG_SIDE_X_M,
                RED_WRONG_SIDE_Y_M,
                RED_WRONG_SIDE_HEADING_RAD);

        VisionForageAndScoreCommand redTransit = new VisionForageAndScoreCommand(
                redRobot.getDrivetrain(),
                redRobot.getIntakeTransfer(),
                redRobot.getVision(),
                redState,
                false);
        redRobot.getScheduler().schedule(redTransit);

        boolean redPassedBypassCorridor = false;
        for (int tick = ZERO_INT; tick < TRANSIT_SCORE_MAX_TICKS; tick++) {
            stepKinematicRobot(redRobot, DT_TEN_MS);
            assertTrue(FieldConfig.isOutsideHiveKeepout(redState.pose.x, redState.pose.y));
            assertTrue(redState.pose.x <= FieldConfig.ALLIANCE_MIDLINE_X_M);
            if (Math.abs(redState.pose.x - FieldConfig.RED_HIVE_BYPASS_CORRIDOR_X_M)
                    <= CORRIDOR_TOL_M) {
                redPassedBypassCorridor = true;
            }
            if (redTransit.isFinished()) {
                break;
            }
        }
        assertTrue(redPassedBypassCorridor);
        assertTrue(redTransit.isFinished());
        assertEquals(FOUR_INT, redState.scoredPollenCount);
        assertEquals(ZERO_INT, redState.pollenCount);

        BioBuzzRobot blueRobot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.BLUE,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState blueState = blueRobot.getRobotState();
        blueState.matchElapsedSec = ZERO_DOUBLE;
        blueState.activeHiveCell = FieldConfig.HiveCell.SCORING;
        blueState.refreshActiveHiveTarget();
        blueRobot.getIntakeTransfer().setPollenCount(FOUR_INT);
        blueRobot.getLocalization().resetPose(
                BLUE_WRONG_SIDE_X_M,
                BLUE_WRONG_SIDE_Y_M,
                BLUE_WRONG_SIDE_HEADING_RAD);

        VisionForageAndScoreCommand blueTransit = new VisionForageAndScoreCommand(
                blueRobot.getDrivetrain(),
                blueRobot.getIntakeTransfer(),
                blueRobot.getVision(),
                blueState,
                false);
        blueRobot.getScheduler().schedule(blueTransit);

        boolean bluePassedBypassCorridor = false;
        for (int tick = ZERO_INT; tick < TRANSIT_SCORE_MAX_TICKS; tick++) {
            stepKinematicRobot(blueRobot, DT_TEN_MS);
            assertTrue(FieldConfig.isOutsideHiveKeepout(blueState.pose.x, blueState.pose.y));
            assertTrue(blueState.pose.x >= FieldConfig.ALLIANCE_MIDLINE_X_M);
            if (Math.abs(blueState.pose.x - FieldConfig.BLUE_HIVE_BYPASS_CORRIDOR_X_M)
                    <= CORRIDOR_TOL_M) {
                bluePassedBypassCorridor = true;
            }
            if (blueTransit.isFinished()) {
                break;
            }
        }
        assertTrue(bluePassedBypassCorridor);
        assertTrue(blueTransit.isFinished());
        assertEquals(FOUR_INT, blueState.scoredPollenCount);
        assertEquals(ZERO_INT, blueState.pollenCount);
    }

    private static void verifyTrajectorySetGeometryAndSymmetry(
            KodiPathChain[] redChains,
            KodiPathChain[] blueChains,
            boolean enforcePartnerYCorridor) {
        assertEquals(redChains.length, blueChains.length);
        Vec2d redPt = new Vec2d();
        Vec2d bluePt = new Vec2d();

        for (int chainIdx = ZERO_INT; chainIdx < redChains.length; chainIdx++) {
            KodiPathChain redChain = redChains[chainIdx];
            KodiPathChain blueChain = blueChains[chainIdx];
            assertEquals(redChain.size(), blueChain.size());
            assertEquals(redChain.totalLength(), blueChain.totalLength(), SYMMETRY_EPS);

            Pose2d redStart = redChain.getStartPose();
            Pose2d blueStart = blueChain.getStartPose();
            assertEquals(FieldConfig.FIELD_SIZE_METERS, redStart.x + blueStart.x, SYMMETRY_EPS);
            assertEquals(FieldConfig.FIELD_SIZE_METERS, redStart.y + blueStart.y, SYMMETRY_EPS);

            for (int segIdx = ZERO_INT; segIdx < redChain.size(); segIdx++) {
                KodiPathSegment redSeg = redChain.getSegment(segIdx);
                KodiPathSegment blueSeg = blueChain.getSegment(segIdx);

                for (int sampleIdx = ZERO_INT; sampleIdx < TRAJECTORY_SAMPLE_COUNT; sampleIdx++) {
                    double t = (double) sampleIdx / (double) TRAJECTORY_SAMPLE_DIVISOR;
                    redSeg.curve.evalInto(t, redPt);
                    blueSeg.curve.evalInto(t, bluePt);

                    assertTrue(FieldConfig.isInsideFieldBounds(redPt.x, redPt.y));
                    assertTrue(FieldConfig.isInsideFieldBounds(bluePt.x, bluePt.y));
                    assertTrue(FieldConfig.isOutsideHiveKeepout(redPt.x, redPt.y));
                    assertTrue(FieldConfig.isOutsideHiveKeepout(bluePt.x, bluePt.y));
                    assertTrue(Double.isFinite(Math.abs(redSeg.curve.curvature(t))));
                    assertTrue(Double.isFinite(Math.abs(blueSeg.curve.curvature(t))));

                    assertEquals(FieldConfig.FIELD_SIZE_METERS, redPt.x + bluePt.x, SYMMETRY_EPS);
                    assertEquals(FieldConfig.FIELD_SIZE_METERS, redPt.y + bluePt.y, SYMMETRY_EPS);

                    if (enforcePartnerYCorridor) {
                        assertTrue(redPt.y >= FieldConfig.PARTNER_RED_MIN_Y_M - SYMMETRY_EPS);
                        assertTrue(bluePt.y <= FieldConfig.PARTNER_BLUE_MAX_Y_M + SYMMETRY_EPS);
                        double redTotalLen = redSeg.arcLengthTable.totalLength();
                        double sFrac = (redTotalLen > SYMMETRY_EPS)
                                ? (redSeg.arcLengthTable.sAtT(t) / redTotalLen)
                                : t;
                        double redHeading = MathUtil.wrapAngleRad(
                                redSeg.startHeadingRad
                                        + sFrac * MathUtil.angleDiffRad(
                                                redSeg.endHeadingRad,
                                                redSeg.startHeadingRad));
                        double halfLen = ChassisConfig.LENGTH_C1_RETRACTED_M * HALF;
                        double halfWid = ChassisConfig.CHASSIS_WIDTH_M * HALF;
                        double cornerClearance = Math.abs(halfLen * Math.sin(redHeading))
                                + Math.abs(halfWid * Math.cos(redHeading));
                        assertTrue(redPt.y - cornerClearance
                                >= FieldConfig.FIELD_HALF_METERS - SYMMETRY_EPS);
                    }
                }
            }
        }
    }

    private static void stepKinematicRobot(BioBuzzRobot robot, double dtSeconds) {
        robot.tick(dtSeconds);
        RobotState state = robot.getRobotState();

        double vxNorm = QUARTER * (state.wheelPowerFL
                + state.wheelPowerFR
                + state.wheelPowerBL
                + state.wheelPowerBR);
        double vyComp = QUARTER * (-state.wheelPowerFL
                + state.wheelPowerFR
                + state.wheelPowerBL
                - state.wheelPowerBR);
        double vyNorm = vyComp / ChassisConfig.LATERAL_MULTIPLIER;
        double omegaNorm = QUARTER * (-state.wheelPowerFL
                + state.wheelPowerFR
                - state.wheelPowerBL
                + state.wheelPowerBR);

        double vxRobot = vxNorm * ChassisConfig.MAX_FREE_SPEED_M_PER_S;
        double vyRobot = vyNorm * ChassisConfig.MAX_FREE_SPEED_M_PER_S;
        double omega = omegaNorm * ChassisConfig.MAX_OMEGA_RAD_PER_SEC;

        double cosH = Math.cos(state.pose.heading);
        double sinH = Math.sin(state.pose.heading);
        double vxField = vxRobot * cosH - vyRobot * sinH;
        double vyField = vxRobot * sinH + vyRobot * cosH;

        double nextX = state.rawPinpointPose.x + vxField * dtSeconds;
        double nextY = state.rawPinpointPose.y + vyField * dtSeconds;
        double nextHeading = MathUtil.wrapAngleRad(state.rawPinpointPose.heading + omega * dtSeconds);

        robot.getLocalization().injectSimulatedOdometry(
                nextX,
                nextY,
                nextHeading,
                vxField,
                vyField,
                omega,
                dtSeconds);
    }
}
