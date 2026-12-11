package org.firstinspires.ftc.teamcode.commands;

import java.util.Locale;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.PursuitConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.BioBuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.kodikas.ftclib.command.Command;
import org.kodikas.ftclib.command.Commands;
import org.kodikas.ftclib.kodipursuit.KodiPathChain;
import org.kodikas.ftclib.kodipursuit.PathConstraints;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

public final class AutoTrajectories {

    public static final double HALF = 0.5;
    public static final double SETTLE_END_VELOCITY_M_PER_S = 0.0;
    public static final double INTERMEDIATE_CORRIDOR_VEL_M_PER_S = 0.65;
    public static final double GARDEN_ENTRY_HANDOFF_VEL_M_PER_S = 0.35;
    public static final double GARDEN_SWEEP_MAX_VEL_M_PER_S = 0.55;
    public static final double GARDEN_SWEEP_MAX_ACCEL_M_PER_S2 = 1.40;
    public static final double GARDEN_SWEEP_MAX_DECEL_M_PER_S2 = 1.60;

    public static final double HEADING_EAST_RAD = 0.0;
    public static final double HEADING_NORTH_RAD = Math.PI * HALF;
    public static final double HEADING_SOUTH_RAD = -Math.PI * HALF;
    public static final double HEADING_WEST_RAD = Math.PI;

    public static final double SOLO_START_X_M = FieldConfig.RED_START_POSE_1_X_M;
    public static final double SOLO_START_Y_M = FieldConfig.RED_START_POSE_1_Y_M;
    public static final double SOLO_START_HEADING_RAD = FieldConfig.RED_START_POSE_1_HEADING_RAD;

    public static final double SOLO_GARDEN_WALL_CLEAR_X_M = 0.28;
    public static final double SOLO_GARDEN_STEP_OUT_X_M = 0.35;
    public static final double SOLO_GARDEN_STEP_OUT_Y_M = 0.220;
    public static final double SOLO_GARDEN_SWEEP_END_X_M = 0.168;
    public static final double SOLO_GARDEN_SWEEP_Y_M = 0.220;
    public static final double SOLO_GARDEN_EXIT_X_M = 0.36;
    public static final double SOLO_GARDEN_EXIT_Y_M = 0.34;
    public static final double SOLO_GARDEN_HEADING_RAD = HEADING_SOUTH_RAD;
    public static final double SOLO_GARDEN_END_X_M = SOLO_GARDEN_EXIT_X_M;
    public static final double SOLO_GARDEN_END_Y_M = SOLO_GARDEN_EXIT_Y_M;
    public static final double SOLO_GARDEN_END_HEADING_RAD = SOLO_GARDEN_HEADING_RAD;

    public static final double SOLO_TRANSIT_CTRL1_X_M = 0.72;
    public static final double SOLO_TRANSIT_CTRL1_Y_M = 0.90;
    public static final double SOLO_TRANSIT_CTRL2_X_M = 0.78;
    public static final double SOLO_TRANSIT_CTRL2_Y_M = 1.95;
    public static final double SOLO_SHOT_2_X_M = 0.88;
    public static final double SOLO_SHOT_2_Y_M = 2.60;
    public static final double SOLO_SHOT_2_HEADING_RAD = -0.35;

    public static final double AUDIENCE_FLOWER_Y_M = FieldConfig.FLOWER_RED_AUDIENCE_Y_M;
    public static final double AUDIENCE_FLOWER_HEADING_RAD = HEADING_WEST_RAD;
    public static final double AUDIENCE_FLOWER_STAGE_X_M = 0.65;
    public static final double AUDIENCE_FLOWER_ENTER_X_M = 0.317;
    public static final double AUDIENCE_FLOWER_REVERSE_X_M = 0.68;
    public static final double AUDIENCE_FLOWER_SWEEP_X_M = 0.39;

    public static final double SOLO_AUD_TO_SHOT_START_TAN_X_M = 0.45;
    public static final double SOLO_AUD_TO_SHOT_START_TAN_Y_M = -0.15;
    public static final double SOLO_AUD_TO_SHOT_END_TAN_X_M = 0.45;
    public static final double SOLO_AUD_TO_SHOT_END_TAN_Y_M = -0.15;
    public static final double SOLO_SHOT_4_X_M = 0.86;
    public static final double SOLO_SHOT_4_Y_M = 1.04;
    public static final double SOLO_SHOT_4_HEADING_RAD = 0.45;

    public static final double SCORING_FLOWER_X_M = FieldConfig.FLOWER_RED_SCORING_X_M;
    public static final double SCORING_FLOWER_HEADING_RAD = HEADING_NORTH_RAD;
    public static final double SCORING_FLOWER_STAGE_Y_M = 2.90;
    public static final double SCORING_FLOWER_ENTER_Y_M = 3.269;
    public static final double SCORING_FLOWER_REVERSE_Y_M = 2.86;
    public static final double SCORING_FLOWER_SWEEP_Y_M = 3.19;

    public static final double SCORING_TO_SHOT_START_TAN_X_M = -0.35;
    public static final double SCORING_TO_SHOT_START_TAN_Y_M = -0.42;
    public static final double SCORING_TO_SHOT_END_TAN_X_M = -0.25;
    public static final double SCORING_TO_SHOT_END_TAN_Y_M = -0.52;
    public static final double UPPER_SHOT_X_M = 0.88;
    public static final double UPPER_SHOT_Y_M = 2.70;
    public static final double UPPER_SHOT_HEADING_RAD = -0.55;

    public static final double SOLO_PARK_CORRIDOR_X_M = 0.74;
    public static final double SOLO_PARK_CORRIDOR_Y_M = 2.52;
    public static final double LOADING_ZONE_PARK_X_M = 0.22;
    public static final double LOADING_ZONE_PARK_Y_M = FieldConfig.RED_LOADING_ZONE_Y_M;
    public static final double LOADING_ZONE_PARK_HEADING_RAD = HEADING_EAST_RAD;
    public static final double SOLO_LOADING_SWEEP_END_X_M = LOADING_ZONE_PARK_X_M;

    public static final double PARTNER_START_X_M = FieldConfig.RED_START_POSE_2_X_M;
    public static final double PARTNER_START_Y_M = FieldConfig.RED_START_POSE_2_Y_M;
    public static final double PARTNER_START_HEADING_RAD = FieldConfig.RED_START_POSE_2_HEADING_RAD;

    public static final double PARTNER_WAIT_CTRL1_X_M = 0.36;
    public static final double PARTNER_WAIT_CTRL1_Y_M = 2.18;
    public static final double PARTNER_WAIT_CTRL2_X_M = 0.44;
    public static final double PARTNER_WAIT_CTRL2_Y_M = 2.64;
    public static final double PARTNER_WAIT_X_M = 0.44;
    public static final double PARTNER_WAIT_Y_M = 2.94;
    public static final double PARTNER_WAIT_HEADING_RAD = -0.62;

    public static final double PARTNER_FALLBACK_CORRIDOR_X_M = 0.78;
    public static final double PARTNER_FALLBACK_CORRIDOR_Y_M = 2.78;

    private static final int ONE_INT = 1;
    private static final int INTAKE_REQ_MASK = ONE_INT << IntakeTransferSubsystem.SUBSYSTEM_ID;
    private static final String TRIGGER_SHOOT = "SHOOT_VOLLEY";
    private static final String TRIGGER_INTAKE_ON = "START_INTAKE";
    private static final String TRIGGER_INTAKE_OFF = "STOP_INTAKE";
    private static final String TRIGGER_PLOW_DOWN = "DEPLOY_PLOW";
    private static final String TRIGGER_PLOW_UP = "RETRACT_PLOW";
    private static final String TRIGGER_VISION_APRILTAG = "VISION_APRILTAG";
    private static final String TRIGGER_VISION_POLLEN = "VISION_POLLEN";
    private static final String CMD_SHOOT = "shoot";
    private static final String CMD_TRANSFER_STOP = "transferstop";
    private static final String CMD_INTAKE_OFF = "intakeoff";
    private static final String CMD_STOP_INTAKE = "stopintake";
    private static final String CMD_INTAKE_ON = "intakeon";
    private static final String CMD_START_INTAKE = "startintake";
    private static final String CMD_PLOW_STOW = "plowstow";
    private static final String CMD_PLOW_LIFT = "plowlift";
    private static final String CMD_RETRACT_PLOW = "retractplow";
    private static final String CMD_PLOW_DEPLOY = "plowdeploy";
    private static final String CMD_DEPLOY_PLOW = "deployplow";

    private AutoTrajectories() {
    }

    public static final class SoloTrajectorySet {

        public final KodiPathChain gardenSweep;
        public final KodiPathChain transitToScoreSide;
        public final KodiPathChain approachScoringFlower;
        public final KodiPathChain enterScoringFlower;
        public final KodiPathChain reverseScoringFlower;
        public final KodiPathChain sweepScoringFlower;
        public final KodiPathChain scoringFlowerToShot;
        public final KodiPathChain approachAudienceFlower;
        public final KodiPathChain enterAudienceFlower;
        public final KodiPathChain reverseAudienceFlower;
        public final KodiPathChain sweepAudienceFlower;
        public final KodiPathChain audienceFlowerToShot;
        public final KodiPathChain soloParkInLoadingZone;

        private SoloTrajectorySet(
                KodiPathChain gardenSweep,
                KodiPathChain transitToScoreSide,
                KodiPathChain approachScoringFlower,
                KodiPathChain enterScoringFlower,
                KodiPathChain reverseScoringFlower,
                KodiPathChain sweepScoringFlower,
                KodiPathChain scoringFlowerToShot,
                KodiPathChain approachAudienceFlower,
                KodiPathChain enterAudienceFlower,
                KodiPathChain reverseAudienceFlower,
                KodiPathChain sweepAudienceFlower,
                KodiPathChain audienceFlowerToShot,
                KodiPathChain soloParkInLoadingZone) {
            this.gardenSweep = gardenSweep;
            this.transitToScoreSide = transitToScoreSide;
            this.approachScoringFlower = approachScoringFlower;
            this.enterScoringFlower = enterScoringFlower;
            this.reverseScoringFlower = reverseScoringFlower;
            this.sweepScoringFlower = sweepScoringFlower;
            this.scoringFlowerToShot = scoringFlowerToShot;
            this.approachAudienceFlower = approachAudienceFlower;
            this.enterAudienceFlower = enterAudienceFlower;
            this.reverseAudienceFlower = reverseAudienceFlower;
            this.sweepAudienceFlower = sweepAudienceFlower;
            this.audienceFlowerToShot = audienceFlowerToShot;
            this.soloParkInLoadingZone = soloParkInLoadingZone;
        }

        public KodiPathChain[] allChains() {
            return new KodiPathChain[] {
                gardenSweep,
                transitToScoreSide,
                approachScoringFlower,
                enterScoringFlower,
                reverseScoringFlower,
                sweepScoringFlower,
                scoringFlowerToShot,
                approachAudienceFlower,
                enterAudienceFlower,
                reverseAudienceFlower,
                sweepAudienceFlower,
                audienceFlowerToShot,
                soloParkInLoadingZone
            };
        }
    }

    public static final class PartnerTrajectorySet {

        public final KodiPathChain moveToWaitPose;
        public final KodiPathChain approachScoringFlower;
        public final KodiPathChain enterScoringFlower;
        public final KodiPathChain reverseScoringFlower;
        public final KodiPathChain sweepScoringFlower;
        public final KodiPathChain scoringFlowerToShot;
        public final KodiPathChain finalPartnerPark;
        public final KodiPathChain fallbackParkFromFlower;

        private PartnerTrajectorySet(
                KodiPathChain moveToWaitPose,
                KodiPathChain approachScoringFlower,
                KodiPathChain enterScoringFlower,
                KodiPathChain reverseScoringFlower,
                KodiPathChain sweepScoringFlower,
                KodiPathChain scoringFlowerToShot,
                KodiPathChain finalPartnerPark,
                KodiPathChain fallbackParkFromFlower) {
            this.moveToWaitPose = moveToWaitPose;
            this.approachScoringFlower = approachScoringFlower;
            this.enterScoringFlower = enterScoringFlower;
            this.reverseScoringFlower = reverseScoringFlower;
            this.sweepScoringFlower = sweepScoringFlower;
            this.scoringFlowerToShot = scoringFlowerToShot;
            this.finalPartnerPark = finalPartnerPark;
            this.fallbackParkFromFlower = fallbackParkFromFlower;
        }

        public KodiPathChain[] allChains() {
            return new KodiPathChain[] {
                moveToWaitPose,
                approachScoringFlower,
                enterScoringFlower,
                reverseScoringFlower,
                sweepScoringFlower,
                scoringFlowerToShot,
                finalPartnerPark,
                fallbackParkFromFlower
            };
        }
    }

    public static SoloTrajectorySet buildSolo(FieldConfig.Alliance alliance) {
        return buildSolo(alliance, null);
    }

    public static SoloTrajectorySet buildSolo(FieldConfig.Alliance alliance, BioBuzzRobot robot) {
        FieldConfig.Alliance resolvedAlliance = resolveAlliance(alliance);
        KodiPathChain.Alliance pathAlliance = resolvedAlliance.toPathAlliance();
        PathConstraints defaultConstraints = PursuitConfig.createDefaultConstraints();
        PathConstraints flowerConstraints = PursuitConfig.createFlowerApproachConstraints();
        PathConstraints gardenConstraints = PursuitConfig.applyTerminalPidfDefaults(new PathConstraints(
                GARDEN_SWEEP_MAX_VEL_M_PER_S,
                GARDEN_SWEEP_MAX_ACCEL_M_PER_S2,
                GARDEN_SWEEP_MAX_DECEL_M_PER_S2,
                PursuitConfig.DEFAULT_MAX_LATERAL_ACCEL_M_PER_S2,
                PursuitConfig.K_GVF,
                PursuitConfig.K_CENTRIPETAL,
                PursuitConfig.K_P_HEADING,
                PursuitConfig.K_D_HEADING,
                PursuitConfig.MAX_OMEGA_RAD_PER_SEC,
                PursuitConfig.POSITION_TOLERANCE_M,
                PursuitConfig.HEADING_TOLERANCE_RAD,
                PursuitConfig.SETTLE_VELOCITY_M_PER_S));

        KodiPathChain gardenSweep = KodiPathChain.builder(
                        Pose2d.of(SOLO_START_X_M, SOLO_START_Y_M, SOLO_START_HEADING_RAD))
                .withConstraints(gardenConstraints)
                .lineTo(Vec2d.of(SOLO_GARDEN_WALL_CLEAR_X_M, SOLO_START_Y_M))
                .withConstantHeading(SOLO_START_HEADING_RAD)
                .withEndVelocity(GARDEN_ENTRY_HANDOFF_VEL_M_PER_S)
                .lineTo(Vec2d.of(SOLO_GARDEN_STEP_OUT_X_M, SOLO_GARDEN_STEP_OUT_Y_M))
                .withLinearHeading(SOLO_GARDEN_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .lineTo(Vec2d.of(SOLO_GARDEN_SWEEP_END_X_M, SOLO_GARDEN_SWEEP_Y_M))
                .withConstantHeading(SOLO_GARDEN_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .lineTo(Vec2d.of(SOLO_GARDEN_EXIT_X_M, SOLO_GARDEN_EXIT_Y_M))
                .withConstantHeading(SOLO_GARDEN_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();

        KodiPathChain transitToScoreSide = KodiPathChain.builder(
                        Pose2d.of(
                                SOLO_GARDEN_EXIT_X_M,
                                SOLO_GARDEN_EXIT_Y_M,
                                SOLO_GARDEN_HEADING_RAD))
                .withConstraints(defaultConstraints)
                .cubicTo(
                        Vec2d.of(SOLO_TRANSIT_CTRL1_X_M, SOLO_TRANSIT_CTRL1_Y_M),
                        Vec2d.of(SOLO_TRANSIT_CTRL2_X_M, SOLO_TRANSIT_CTRL2_Y_M),
                        Vec2d.of(SOLO_SHOT_2_X_M, SOLO_SHOT_2_Y_M))
                .withLinearHeading(SOLO_SHOT_2_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();

        KodiPathChain approachScoringFlower = KodiPathChain.builder(
                        Pose2d.of(SOLO_SHOT_2_X_M, SOLO_SHOT_2_Y_M, SOLO_SHOT_2_HEADING_RAD))
                .withConstraints(defaultConstraints)
                .lineTo(Vec2d.of(SCORING_FLOWER_X_M, SCORING_FLOWER_STAGE_Y_M))
                .withLinearHeading(SCORING_FLOWER_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();

        KodiPathChain enterScoringFlower = buildEnterScoringFlower(flowerConstraints, pathAlliance);
        KodiPathChain reverseScoringFlower =
                buildReverseScoringFlower(flowerConstraints, pathAlliance);
        KodiPathChain sweepScoringFlower = buildSweepScoringFlower(flowerConstraints, pathAlliance);
        KodiPathChain scoringFlowerToShot =
                buildScoringFlowerToShot(defaultConstraints, pathAlliance);

        KodiPathChain approachAudienceFlower = KodiPathChain.builder(
                        Pose2d.of(UPPER_SHOT_X_M, UPPER_SHOT_Y_M, UPPER_SHOT_HEADING_RAD))
                .withConstraints(defaultConstraints)
                .lineTo(Vec2d.of(AUDIENCE_FLOWER_STAGE_X_M, AUDIENCE_FLOWER_Y_M))
                .withLinearHeading(AUDIENCE_FLOWER_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();

        KodiPathChain enterAudienceFlower = buildConstantHeadingLine(
                AUDIENCE_FLOWER_STAGE_X_M,
                AUDIENCE_FLOWER_Y_M,
                AUDIENCE_FLOWER_ENTER_X_M,
                AUDIENCE_FLOWER_Y_M,
                AUDIENCE_FLOWER_HEADING_RAD,
                flowerConstraints,
                pathAlliance);

        KodiPathChain reverseAudienceFlower = buildConstantHeadingLine(
                AUDIENCE_FLOWER_ENTER_X_M,
                AUDIENCE_FLOWER_Y_M,
                AUDIENCE_FLOWER_REVERSE_X_M,
                AUDIENCE_FLOWER_Y_M,
                AUDIENCE_FLOWER_HEADING_RAD,
                flowerConstraints,
                pathAlliance);

        KodiPathChain sweepAudienceFlower = buildConstantHeadingLine(
                AUDIENCE_FLOWER_REVERSE_X_M,
                AUDIENCE_FLOWER_Y_M,
                AUDIENCE_FLOWER_SWEEP_X_M,
                AUDIENCE_FLOWER_Y_M,
                AUDIENCE_FLOWER_HEADING_RAD,
                flowerConstraints,
                pathAlliance);

        KodiPathChain audienceFlowerToShot = KodiPathChain.builder(
                        Pose2d.of(
                                AUDIENCE_FLOWER_SWEEP_X_M,
                                AUDIENCE_FLOWER_Y_M,
                                AUDIENCE_FLOWER_HEADING_RAD))
                .withConstraints(defaultConstraints)
                .hermiteQuinticTo(
                        Vec2d.of(SOLO_SHOT_4_X_M, SOLO_SHOT_4_Y_M),
                        Vec2d.of(SOLO_AUD_TO_SHOT_START_TAN_X_M, SOLO_AUD_TO_SHOT_START_TAN_Y_M),
                        Vec2d.of(SOLO_AUD_TO_SHOT_END_TAN_X_M, SOLO_AUD_TO_SHOT_END_TAN_Y_M))
                .withLinearHeading(SOLO_SHOT_4_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();

        KodiPathChain soloParkInLoadingZone = KodiPathChain.builder(
                        Pose2d.of(SOLO_SHOT_4_X_M, SOLO_SHOT_4_Y_M, SOLO_SHOT_4_HEADING_RAD))
                .withConstraints(defaultConstraints)
                .lineTo(Vec2d.of(SOLO_PARK_CORRIDOR_X_M, SOLO_PARK_CORRIDOR_Y_M))
                .withLinearHeading(LOADING_ZONE_PARK_HEADING_RAD)
                .withEndVelocity(INTERMEDIATE_CORRIDOR_VEL_M_PER_S)
                .lineTo(Vec2d.of(LOADING_ZONE_PARK_X_M, LOADING_ZONE_PARK_Y_M))
                .withConstantHeading(LOADING_ZONE_PARK_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();

        return new SoloTrajectorySet(
                gardenSweep,
                transitToScoreSide,
                approachScoringFlower,
                enterScoringFlower,
                reverseScoringFlower,
                sweepScoringFlower,
                scoringFlowerToShot,
                approachAudienceFlower,
                enterAudienceFlower,
                reverseAudienceFlower,
                sweepAudienceFlower,
                audienceFlowerToShot,
                soloParkInLoadingZone);
    }

    public static PartnerTrajectorySet buildPartner(FieldConfig.Alliance alliance) {
        return buildPartner(alliance, null);
    }

    public static PartnerTrajectorySet buildPartner(FieldConfig.Alliance alliance, BioBuzzRobot robot) {
        FieldConfig.Alliance resolvedAlliance = resolveAlliance(alliance);
        KodiPathChain.Alliance pathAlliance = resolvedAlliance.toPathAlliance();
        PathConstraints defaultConstraints = PursuitConfig.createDefaultConstraints();
        PathConstraints flowerConstraints = PursuitConfig.createFlowerApproachConstraints();

        KodiPathChain moveToWaitPose = KodiPathChain.builder(
                        Pose2d.of(PARTNER_START_X_M, PARTNER_START_Y_M, PARTNER_START_HEADING_RAD))
                .withConstraints(defaultConstraints)
                .cubicTo(
                        Vec2d.of(PARTNER_WAIT_CTRL1_X_M, PARTNER_WAIT_CTRL1_Y_M),
                        Vec2d.of(PARTNER_WAIT_CTRL2_X_M, PARTNER_WAIT_CTRL2_Y_M),
                        Vec2d.of(PARTNER_WAIT_X_M, PARTNER_WAIT_Y_M))
                .withLinearHeading(PARTNER_WAIT_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();

        KodiPathChain approachScoringFlower = KodiPathChain.builder(
                        Pose2d.of(PARTNER_WAIT_X_M, PARTNER_WAIT_Y_M, PARTNER_WAIT_HEADING_RAD))
                .withConstraints(defaultConstraints)
                .lineTo(Vec2d.of(SCORING_FLOWER_X_M, SCORING_FLOWER_STAGE_Y_M))
                .withLinearHeading(SCORING_FLOWER_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();

        KodiPathChain enterScoringFlower = buildEnterScoringFlower(flowerConstraints, pathAlliance);
        KodiPathChain reverseScoringFlower =
                buildReverseScoringFlower(flowerConstraints, pathAlliance);
        KodiPathChain sweepScoringFlower = buildSweepScoringFlower(flowerConstraints, pathAlliance);
        KodiPathChain scoringFlowerToShot =
                buildScoringFlowerToShot(defaultConstraints, pathAlliance);

        KodiPathChain finalPartnerPark = KodiPathChain.builder(
                        Pose2d.of(UPPER_SHOT_X_M, UPPER_SHOT_Y_M, UPPER_SHOT_HEADING_RAD))
                .withConstraints(defaultConstraints)
                .lineTo(Vec2d.of(LOADING_ZONE_PARK_X_M, LOADING_ZONE_PARK_Y_M))
                .withLinearHeading(LOADING_ZONE_PARK_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();

        KodiPathChain fallbackParkFromFlower = KodiPathChain.builder(
                        Pose2d.of(
                                SCORING_FLOWER_X_M,
                                SCORING_FLOWER_REVERSE_Y_M,
                                SCORING_FLOWER_HEADING_RAD))
                .withConstraints(defaultConstraints)
                .lineTo(Vec2d.of(PARTNER_FALLBACK_CORRIDOR_X_M, PARTNER_FALLBACK_CORRIDOR_Y_M))
                .withLinearHeading(LOADING_ZONE_PARK_HEADING_RAD)
                .withEndVelocity(INTERMEDIATE_CORRIDOR_VEL_M_PER_S)
                .lineTo(Vec2d.of(LOADING_ZONE_PARK_X_M, LOADING_ZONE_PARK_Y_M))
                .withConstantHeading(LOADING_ZONE_PARK_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();

        return new PartnerTrajectorySet(
                moveToWaitPose,
                approachScoringFlower,
                enterScoringFlower,
                reverseScoringFlower,
                sweepScoringFlower,
                scoringFlowerToShot,
                finalPartnerPark,
                fallbackParkFromFlower);
    }

    public static Command createSpatialTrigger(String triggerName, BioBuzzRobot robot) {
        if (robot == null || triggerName == null) {
            return Commands.runOnce(() -> {});
        }
        if (TRIGGER_SHOOT.equals(triggerName)) {
            return new ShootVolleyCommand(
                    robot.getIntakeTransfer(),
                    robot.getRobotState(),
                    TurretConfig.AUTO_SHOOT_TIMEOUT_SEC);
        }
        if (TRIGGER_INTAKE_ON.equals(triggerName)) {
            return Commands.runOnce(
                    () -> robot.getIntakeTransfer().requestState(IntakeState.INTAKE),
                    INTAKE_REQ_MASK);
        }
        if (TRIGGER_INTAKE_OFF.equals(triggerName)) {
            return Commands.runOnce(
                    () -> {
                        if (robot.getIntakeTransfer().getState() == IntakeState.INTAKE) {
                            robot.getIntakeTransfer().requestState(IntakeState.IDLE);
                        }
                    },
                    INTAKE_REQ_MASK);
        }
        if (TRIGGER_PLOW_DOWN.equals(triggerName)) {
            return Commands.runOnce(() -> robot.getIntakeTransfer().setPlowDeployed(true));
        }
        if (TRIGGER_PLOW_UP.equals(triggerName)) {
            return Commands.runOnce(() -> robot.getIntakeTransfer().setPlowDeployed(false));
        }
        if (TRIGGER_VISION_APRILTAG.equals(triggerName)) {
            return Commands.runOnce(
                    () -> robot.getVision().setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON));
        }
        if (TRIGGER_VISION_POLLEN.equals(triggerName)) {
            return Commands.runOnce(
                    () -> robot.getVision().setMode(VisionSubsystem.VisionMode.POLLEN_FLOOR));
        }
        String lower = triggerName.toLowerCase(Locale.ROOT);
        if (lower.contains(CMD_SHOOT)) {
            return new ShootVolleyCommand(
                    robot.getIntakeTransfer(),
                    robot.getRobotState(),
                    TurretConfig.AUTO_SHOOT_TIMEOUT_SEC);
        }
        if (lower.equals(CMD_TRANSFER_STOP)
                || lower.equals(CMD_INTAKE_OFF)
                || lower.equals(CMD_STOP_INTAKE)) {
            return Commands.runOnce(
                    () -> robot.getIntakeTransfer().requestState(IntakeState.IDLE),
                    INTAKE_REQ_MASK);
        }
        if (lower.equals(CMD_INTAKE_ON) || lower.equals(CMD_START_INTAKE)) {
            return Commands.runOnce(
                    () -> robot.getIntakeTransfer().requestState(IntakeState.INTAKE),
                    INTAKE_REQ_MASK);
        }
        if (lower.contains(CMD_PLOW_STOW)
                || lower.contains(CMD_PLOW_LIFT)
                || lower.equals(CMD_RETRACT_PLOW)) {
            return Commands.runOnce(() -> robot.getIntakeTransfer().setPlowDeployed(false));
        }
        if (lower.contains(CMD_PLOW_DEPLOY) || lower.equals(CMD_DEPLOY_PLOW)) {
            return Commands.runOnce(() -> robot.getIntakeTransfer().setPlowDeployed(true));
        }
        return Commands.runOnce(() -> {});
    }

    private static KodiPathChain buildEnterScoringFlower(
            PathConstraints flowerConstraints,
            KodiPathChain.Alliance pathAlliance) {
        return buildConstantHeadingLine(
                SCORING_FLOWER_X_M,
                SCORING_FLOWER_STAGE_Y_M,
                SCORING_FLOWER_X_M,
                SCORING_FLOWER_ENTER_Y_M,
                SCORING_FLOWER_HEADING_RAD,
                flowerConstraints,
                pathAlliance);
    }

    private static KodiPathChain buildReverseScoringFlower(
            PathConstraints flowerConstraints,
            KodiPathChain.Alliance pathAlliance) {
        return buildConstantHeadingLine(
                SCORING_FLOWER_X_M,
                SCORING_FLOWER_ENTER_Y_M,
                SCORING_FLOWER_X_M,
                SCORING_FLOWER_REVERSE_Y_M,
                SCORING_FLOWER_HEADING_RAD,
                flowerConstraints,
                pathAlliance);
    }

    private static KodiPathChain buildSweepScoringFlower(
            PathConstraints flowerConstraints,
            KodiPathChain.Alliance pathAlliance) {
        return buildConstantHeadingLine(
                SCORING_FLOWER_X_M,
                SCORING_FLOWER_REVERSE_Y_M,
                SCORING_FLOWER_X_M,
                SCORING_FLOWER_SWEEP_Y_M,
                SCORING_FLOWER_HEADING_RAD,
                flowerConstraints,
                pathAlliance);
    }

    private static KodiPathChain buildScoringFlowerToShot(
            PathConstraints defaultConstraints,
            KodiPathChain.Alliance pathAlliance) {
        return KodiPathChain.builder(
                        Pose2d.of(
                                SCORING_FLOWER_X_M,
                                SCORING_FLOWER_SWEEP_Y_M,
                                SCORING_FLOWER_HEADING_RAD))
                .withConstraints(defaultConstraints)
                .hermiteQuinticTo(
                        Vec2d.of(UPPER_SHOT_X_M, UPPER_SHOT_Y_M),
                        Vec2d.of(SCORING_TO_SHOT_START_TAN_X_M, SCORING_TO_SHOT_START_TAN_Y_M),
                        Vec2d.of(SCORING_TO_SHOT_END_TAN_X_M, SCORING_TO_SHOT_END_TAN_Y_M))
                .withLinearHeading(UPPER_SHOT_HEADING_RAD)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();
    }

    private static KodiPathChain buildConstantHeadingLine(
            double startX,
            double startY,
            double endX,
            double endY,
            double headingRad,
            PathConstraints constraints,
            KodiPathChain.Alliance pathAlliance) {
        return KodiPathChain.builder(Pose2d.of(startX, startY, headingRad))
                .withConstraints(constraints)
                .lineTo(Vec2d.of(endX, endY))
                .withConstantHeading(headingRad)
                .withEndVelocity(SETTLE_END_VELOCITY_M_PER_S)
                .mirrorForAlliance(
                        pathAlliance,
                        FieldConfig.FIELD_SYMMETRY,
                        FieldConfig.FIELD_SIZE_METERS)
                .build();
    }

    private static FieldConfig.Alliance resolveAlliance(FieldConfig.Alliance alliance) {
        return (alliance != null) ? alliance : FieldConfig.Alliance.RED;
    }
}
