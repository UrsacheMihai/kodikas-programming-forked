package org.firstinspires.ftc.teamcode.config;

import org.kodikas.ftclib.kodipursuit.KodiPathChain;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

public final class FieldConfig {

    public enum Alliance {
        RED,
        BLUE;

        public KodiPathChain.Alliance toPathAlliance() {
            return (this == RED) ? KodiPathChain.Alliance.RED : KodiPathChain.Alliance.BLUE;
        }
    }

    public enum HiveCell {
        AUDIENCE,
        SCORING
    }

    private static final double HALF = 0.5;
    private static final double POS_ONE_DOUBLE = 1.0;
    private static final double NEG_ONE_DOUBLE = -1.0;
    private static final int ZERO_INDEX = 0;

    public static final double FIELD_SIZE_METERS = 3.5857;
    public static final double FIELD_HALF_METERS = FIELD_SIZE_METERS * HALF;
    public static final double TILE_COUNT_PER_SIDE = 6.0;
    public static final double TILE_INNER_PITCH_METERS = 0.5970;
    public static final double TILE_OUTER_TRIMMED_METERS = 0.5990;
    public static final double TILE_SIZE_METERS = FIELD_SIZE_METERS / TILE_COUNT_PER_SIDE;
    public static final double FOAM_MAT_THICKNESS_M = 0.0150;
    public static final double FIELD_WALL_MARGIN_M = 0.06;
    public static final double WALL_CONTACT_EPSILON_M = 1.0e-4;
    public static final double SAFE_WALL_MARGIN_M =
            ChassisConfig.HALF_LENGTH_C1_M - WALL_CONTACT_EPSILON_M;
    public static final double HIVE_SEESAW_TIP_SETTLE_SEC = 0.55;
    public static final double PARTNER_WAIT_FOR_TIP_TIMEOUT_SEC = 18.5;

    public static final double ALLIANCE_MIDLINE_X_M = FIELD_HALF_METERS;
    public static final double ALLIANCE_AREA_WIDTH_M = 2.4592;
    public static final double ALLIANCE_AREA_DEPTH_M = 1.3716;
    public static final double ALLIANCE_AREA_MIN_Y_M = 0.5633;
    public static final double ALLIANCE_AREA_MAX_Y_M = 3.0225;

    public static final double RED_TERRITORY_MIN_X_M = 0.06;
    public static final double RED_TERRITORY_MAX_X_M = 1.51;
    public static final double BLUE_TERRITORY_MIN_X_M = FIELD_SIZE_METERS - RED_TERRITORY_MAX_X_M;
    public static final double BLUE_TERRITORY_MAX_X_M = FIELD_SIZE_METERS - RED_TERRITORY_MIN_X_M;
    public static final KodiPathChain.FieldSymmetry FIELD_SYMMETRY =
            KodiPathChain.FieldSymmetry.ROTATIONAL_180;

    public static final double HIVE_CENTER_X_M = FIELD_HALF_METERS;
    public static final double HIVE_CENTER_Y_M = FIELD_HALF_METERS;
    public static final double HIVE_WIDTH_M = 1.2562;
    public static final double HIVE_DEPTH_M = 0.9894;
    public static final double HIVE_FOOT_BAR_HEIGHT_M = 0.0546;
    public static final double HIVE_FOOT_BAR_HALF_WIDTH_M = 0.0251;
    public static final double HIVE_AFRAME_LEG_HALF_WIDTH_M = 0.0127;
    public static final double HIVE_UNDER_TUNNEL_HALF_SPAN_X_M = 0.5028;
    public static final double HIVE_CENTER_TO_CENTER_X_M = 0.6477;
    public static final double HIVE_ASSEMBLY_LENGTH_M = 1.0899;
    public static final double HIVE_CELL_SEPARATION_M = 0.4785;
    public static final double HIVE_CELL_WIDTH_M = 0.5080;
    public static final double HIVE_CELL_OUTER_WIDTH_M = 0.5334;
    public static final double HIVE_CELL_DEPTH_M = 0.3058;
    public static final double HIVE_CELL_STRAIGHT_WALL_HEIGHT_M = 0.1933;
    public static final double HIVE_CELL_HEIGHT_M = 0.3556;
    public static final double HIVE_PIVOT_HEIGHT_M = 1.1163;
    public static final double HIVE_BOTTOM_CLEARANCE_M = 0.7786;
    public static final double HIVE_LEVEL_CLEARANCE_M = 1.0416;
    public static final double HIVE_OPENING_BOTTOM_Z_M = 1.3514;
    public static final double HIVE_OPENING_TOP_Z_M = 1.6631;
    public static final double HIVE_OPENING_CENTER_Z_M = 1.4737;
    public static final double HIVE_OPENING_DOWN_CENTER_Z_M = 0.9287;
    public static final double HIVE_TILT_ANGLE_DEG = 30.0;
    public static final double HIVE_UP_MOUTH_CENTROID_OFFSET_Y_M = 0.4230;
    public static final double HIVE_DOWN_MOUTH_CENTROID_OFFSET_Y_M = 0.5210;
    public static final double RED_HIVE_TARGET_X_M =
            HIVE_CENTER_X_M - (HIVE_CENTER_TO_CENTER_X_M * HALF);
    public static final double BLUE_HIVE_TARGET_X_M =
            HIVE_CENTER_X_M + (HIVE_CENTER_TO_CENTER_X_M * HALF);
    public static final double HIVE_AUDIENCE_CELL_Y_M =
            HIVE_CENTER_Y_M - HIVE_UP_MOUTH_CENTROID_OFFSET_Y_M;
    public static final double HIVE_SCORING_CELL_Y_M =
            HIVE_CENTER_Y_M + HIVE_UP_MOUTH_CENTROID_OFFSET_Y_M;

    public static final int FIRST_HIVE_TIP_POLLEN_THRESHOLD = 3;
    public static final int SUBSEQUENT_HIVE_TIP_POLLEN_THRESHOLD = 8;
    public static final int HIVE_TIP_THRESHOLD = SUBSEQUENT_HIVE_TIP_POLLEN_THRESHOLD;
    public static final int MAX_POLLEN_COUNT = 4;
    public static final int AUTO_PRELOAD_POLLEN_COUNT = MAX_POLLEN_COUNT;
    public static final int FLOWER_STAGED_POLLEN_COUNT = 4;
    public static final int GARDEN_STAGED_POLLEN_COUNT = 4;
    public static final int HIVE_CELL_INITIAL_NECTAR_COUNT = 3;
    public static final int ALLIANCE_AREA_INITIAL_NECTAR_COUNT = 5;
    public static final double POLLEN_DIAMETER_M = 0.07112;
    public static final double NECTAR_DIAMETER_M = 0.09195;
    public static final double APRILTAG_SIZE_M = 0.08255;

    public static final double HIVE_KEEPOUT_MARGIN_M = 0.24;
    public static final double HIVE_KEEPOUT_MIN_X_M =
            HIVE_CENTER_X_M - (HIVE_WIDTH_M * HALF) - HIVE_KEEPOUT_MARGIN_M;
    public static final double HIVE_KEEPOUT_MAX_X_M =
            HIVE_CENTER_X_M + (HIVE_WIDTH_M * HALF) + HIVE_KEEPOUT_MARGIN_M;
    public static final double HIVE_KEEPOUT_MIN_Y_M =
            HIVE_CENTER_Y_M - (HIVE_DEPTH_M * HALF) - HIVE_KEEPOUT_MARGIN_M;
    public static final double HIVE_KEEPOUT_MAX_Y_M =
            HIVE_CENTER_Y_M + (HIVE_DEPTH_M * HALF) + HIVE_KEEPOUT_MARGIN_M;
    public static final double HIVE_CANOPY_INHIBIT_MARGIN_M = 0.08;
    public static final double HIVE_CANOPY_MIN_X_M =
            HIVE_CENTER_X_M - (HIVE_WIDTH_M * HALF) - HIVE_CANOPY_INHIBIT_MARGIN_M;
    public static final double HIVE_CANOPY_MAX_X_M =
            HIVE_CENTER_X_M + (HIVE_WIDTH_M * HALF) + HIVE_CANOPY_INHIBIT_MARGIN_M;
    public static final double HIVE_CANOPY_MIN_Y_M =
            HIVE_CENTER_Y_M - (HIVE_DEPTH_M * HALF) - HIVE_CANOPY_INHIBIT_MARGIN_M;
    public static final double HIVE_CANOPY_MAX_Y_M =
            HIVE_CENTER_Y_M + (HIVE_DEPTH_M * HALF) + HIVE_CANOPY_INHIBIT_MARGIN_M;
    public static final double RED_HIVE_BYPASS_CORRIDOR_X_M = 0.72;
    public static final double BLUE_HIVE_BYPASS_CORRIDOR_X_M =
            FIELD_SIZE_METERS - RED_HIVE_BYPASS_CORRIDOR_X_M;
    public static final double PARTNER_RED_MIN_Y_M = 0.90;
    public static final double PARTNER_BLUE_MAX_Y_M = FIELD_SIZE_METERS - PARTNER_RED_MIN_Y_M;

    public static final int[] RED_AUDIENCE_TAG_IDS = new int[] {34, 35, 36, 37};
    public static final int[] RED_SCORING_TAG_IDS = new int[] {33, 32, 31, 30};
    public static final int[] BLUE_AUDIENCE_TAG_IDS = new int[] {38, 39, 40, 41};
    public static final int[] BLUE_SCORING_TAG_IDS = new int[] {45, 44, 43, 42};

    public static final int TAG_ID_RED_SCORING_INNER = 30;
    public static final int TAG_ID_RED_SCORING_MID_INNER = 31;
    public static final int TAG_ID_RED_SCORING_MID_OUTER = 32;
    public static final int TAG_ID_RED_SCORING_OUTER = 33;
    public static final int TAG_ID_RED_AUDIENCE_OUTER = 34;
    public static final int TAG_ID_RED_AUDIENCE_MID_OUTER = 35;
    public static final int TAG_ID_RED_AUDIENCE_MID_INNER = 36;
    public static final int TAG_ID_RED_AUDIENCE_INNER = 37;
    public static final int TAG_ID_BLUE_AUDIENCE_INNER = 38;
    public static final int TAG_ID_BLUE_AUDIENCE_MID_INNER = 39;
    public static final int TAG_ID_BLUE_AUDIENCE_MID_OUTER = 40;
    public static final int TAG_ID_BLUE_AUDIENCE_OUTER = 41;
    public static final int TAG_ID_BLUE_SCORING_OUTER = 42;
    public static final int TAG_ID_BLUE_SCORING_MID_OUTER = 43;
    public static final int TAG_ID_BLUE_SCORING_MID_INNER = 44;
    public static final int TAG_ID_BLUE_SCORING_INNER = 45;

    public static final double HIVE_TAG_OFFSET_X_INNER_M = 0.15875;
    public static final double HIVE_TAG_OFFSET_X_MID_INNER_M = 0.25400;
    public static final double HIVE_TAG_OFFSET_X_MID_OUTER_M = 0.39370;
    public static final double HIVE_TAG_OFFSET_X_OUTER_M = 0.48895;
    public static final double HIVE_TAG_UP_Y_OFFSET_M = 0.33278;
    public static final double HIVE_TAG_DOWN_Y_OFFSET_M = 0.29498;
    public static final double HIVE_TAG_UP_Z_M = 1.26481;
    public static final double HIVE_TAG_DOWN_Z_M = 0.90238;
    public static final double HIVE_TAG_UP_CONFIRM_MIN_Z_M = 1.1200;
    public static final double HIVE_TAG_INWARD_NORMAL_PITCH_DEG = 60.0;

    public static final double FLOWER_TOP_OPENING_DIAMETER_M = 0.1014;
    public static final double FLOWER_BOTTOM_HOLE_DIAMETER_M = 0.0709;
    public static final double FLOWER_BOTTOM_RING_TOP_Z_M = 0.0090;
    public static final double FLOWER_RETRIEVAL_OPENING_DEPTH_M = 0.0913;
    public static final double FLOWER_RETRIEVAL_OPENING_HEIGHT_M = 0.0902;
    public static final double FLOWER_FRONT_RADIUS_M = 0.0610;
    public static final double FLOWER_WALL_TO_CENTER_M = 0.06464;
    public static final double FLOWER_WALL_TO_PEANUT_UPRIGHT_M = 0.03429;
    public static final double FLOWER_WALL_RADIUS_M = FLOWER_WALL_TO_CENTER_M;

    public static final double FLOWER_RED_AUDIENCE_X_M = 0.06464;
    public static final double FLOWER_RED_AUDIENCE_Y_M = 1.19869;
    public static final double FLOWER_RED_AUDIENCE_ENTRY_HEADING_RAD = Math.PI;
    public static final double FLOWER_RED_SCORING_X_M = 1.19869;
    public static final double FLOWER_RED_SCORING_Y_M = 3.52108;
    public static final double FLOWER_RED_SCORING_ENTRY_HEADING_RAD = Math.PI * HALF;
    public static final double FLOWER_BLUE_AUDIENCE_X_M = 2.38703;
    public static final double FLOWER_BLUE_AUDIENCE_Y_M = 0.06464;
    public static final double FLOWER_BLUE_AUDIENCE_ENTRY_HEADING_RAD = -Math.PI * HALF;
    public static final double FLOWER_BLUE_SCORING_X_M = 3.52108;
    public static final double FLOWER_BLUE_SCORING_Y_M = 2.38703;
    public static final double FLOWER_BLUE_SCORING_ENTRY_HEADING_RAD = 0.0;

    public static final double GARDEN_WIDTH_M = 0.5887;
    public static final double GARDEN_DEPTH_M = 0.0508;
    public static final double GARDEN_TAPE_WIDTH_M = 0.0254;
    public static final double RED_GARDEN_X_M = GARDEN_WIDTH_M * HALF;
    public static final double RED_GARDEN_Y_M = GARDEN_DEPTH_M * HALF;
    public static final double BLUE_GARDEN_X_M = FIELD_SIZE_METERS - RED_GARDEN_X_M;
    public static final double BLUE_GARDEN_Y_M = FIELD_SIZE_METERS - RED_GARDEN_Y_M;

    public static final double LOADING_ZONE_WIDTH_M = 0.5764;
    public static final double LOADING_ZONE_DEPTH_M = 0.2794;
    public static final double LOADING_ZONE_TAPE_WIDTH_M = 0.0508;
    public static final double RED_LOADING_ZONE_X_M = LOADING_ZONE_DEPTH_M * HALF;
    public static final double RED_LOADING_ZONE_Y_M = 2.6883;
    public static final double BLUE_LOADING_ZONE_X_M = FIELD_SIZE_METERS - RED_LOADING_ZONE_X_M;
    public static final double BLUE_LOADING_ZONE_Y_M = FIELD_SIZE_METERS - RED_LOADING_ZONE_Y_M;

    public static final int POSE_NUMBER_GARDEN = 1;
    public static final int POSE_NUMBER_SCORING = 2;
    public static final double RED_START_POSE_1_X_M = ChassisConfig.LENGTH_C1_RETRACTED_M * HALF;
    public static final double RED_START_POSE_1_Y_M = 0.3048;
    public static final double RED_START_POSE_1_HEADING_RAD = 0.0;
    public static final double RED_START_POSE_2_X_M = ChassisConfig.LENGTH_C1_RETRACTED_M * HALF;
    public static final double RED_START_POSE_2_Y_M = 2.1336;
    public static final double RED_START_POSE_2_HEADING_RAD = 0.0;

    private FieldConfig() {
    }

    public static void getHiveTargetInto(Alliance alliance, HiveCell cell, Vec2d outTarget) {
        if (outTarget == null) {
            return;
        }
        double targetX = (alliance == Alliance.BLUE) ? BLUE_HIVE_TARGET_X_M : RED_HIVE_TARGET_X_M;
        double targetY = (cell == HiveCell.SCORING)
                ? HIVE_SCORING_CELL_Y_M
                : HIVE_AUDIENCE_CELL_Y_M;
        outTarget.set(targetX, targetY);
    }

    public static HiveCell getDefaultInitialHiveCell(Alliance alliance) {
        return (alliance == Alliance.BLUE) ? HiveCell.SCORING : HiveCell.AUDIENCE;
    }

    public static HiveCell getDefaultInitialHiveCell(Alliance alliance, int poseNumber) {
        return getDefaultInitialHiveCell(alliance);
    }

    public static HiveCell getOppositeHiveCell(HiveCell cell) {
        return (cell == HiveCell.SCORING) ? HiveCell.AUDIENCE : HiveCell.SCORING;
    }

    public static int getHiveTipPollenThreshold(int hiveTipCount) {
        return (hiveTipCount <= ZERO_INDEX)
                ? FIRST_HIVE_TIP_POLLEN_THRESHOLD
                : SUBSEQUENT_HIVE_TIP_POLLEN_THRESHOLD;
    }

    public static HiveCell classifyHiveTagCell(Alliance alliance, int tagId) {
        if (alliance == Alliance.RED) {
            if (containsTagId(RED_AUDIENCE_TAG_IDS, tagId)) {
                return HiveCell.AUDIENCE;
            }
            if (containsTagId(RED_SCORING_TAG_IDS, tagId)) {
                return HiveCell.SCORING;
            }
            return null;
        }
        if (alliance == Alliance.BLUE) {
            if (containsTagId(BLUE_AUDIENCE_TAG_IDS, tagId)) {
                return HiveCell.AUDIENCE;
            }
            if (containsTagId(BLUE_SCORING_TAG_IDS, tagId)) {
                return HiveCell.SCORING;
            }
            return null;
        }
        return null;
    }

    private static boolean containsTagId(int[] tagIds, int tagId) {
        for (int i = ZERO_INDEX; i < tagIds.length; i++) {
            if (tagIds[i] == tagId) {
                return true;
            }
        }
        return false;
    }

    public static Alliance classifyHiveTagAlliance(int tagId) {
        if (containsTagId(RED_AUDIENCE_TAG_IDS, tagId)
                || containsTagId(RED_SCORING_TAG_IDS, tagId)) {
            return Alliance.RED;
        }
        if (containsTagId(BLUE_AUDIENCE_TAG_IDS, tagId)
                || containsTagId(BLUE_SCORING_TAG_IDS, tagId)) {
            return Alliance.BLUE;
        }
        return null;
    }

    public static boolean getHiveTagFieldPositionInto(int tagId, Vec2d outFieldPos) {
        if (outFieldPos == null || !isKnownHiveTag(tagId)) {
            return false;
        }
        double offsetX;
        switch (tagId) {
            case TAG_ID_RED_SCORING_INNER:
            case TAG_ID_RED_AUDIENCE_INNER:
                offsetX = -HIVE_TAG_OFFSET_X_INNER_M;
                break;
            case TAG_ID_RED_SCORING_MID_INNER:
            case TAG_ID_RED_AUDIENCE_MID_INNER:
                offsetX = -HIVE_TAG_OFFSET_X_MID_INNER_M;
                break;
            case TAG_ID_RED_SCORING_MID_OUTER:
            case TAG_ID_RED_AUDIENCE_MID_OUTER:
                offsetX = -HIVE_TAG_OFFSET_X_MID_OUTER_M;
                break;
            case TAG_ID_RED_SCORING_OUTER:
            case TAG_ID_RED_AUDIENCE_OUTER:
                offsetX = -HIVE_TAG_OFFSET_X_OUTER_M;
                break;
            case TAG_ID_BLUE_AUDIENCE_INNER:
            case TAG_ID_BLUE_SCORING_INNER:
                offsetX = HIVE_TAG_OFFSET_X_INNER_M;
                break;
            case TAG_ID_BLUE_AUDIENCE_MID_INNER:
            case TAG_ID_BLUE_SCORING_MID_INNER:
                offsetX = HIVE_TAG_OFFSET_X_MID_INNER_M;
                break;
            case TAG_ID_BLUE_AUDIENCE_MID_OUTER:
            case TAG_ID_BLUE_SCORING_MID_OUTER:
                offsetX = HIVE_TAG_OFFSET_X_MID_OUTER_M;
                break;
            case TAG_ID_BLUE_AUDIENCE_OUTER:
            case TAG_ID_BLUE_SCORING_OUTER:
                offsetX = HIVE_TAG_OFFSET_X_OUTER_M;
                break;
            default:
                return false;
        }
        boolean scoringSide = containsTagId(RED_SCORING_TAG_IDS, tagId)
                || containsTagId(BLUE_SCORING_TAG_IDS, tagId);
        double offsetY = scoringSide ? HIVE_TAG_UP_Y_OFFSET_M : -HIVE_TAG_UP_Y_OFFSET_M;
        outFieldPos.set(HIVE_CENTER_X_M + offsetX, HIVE_CENTER_Y_M + offsetY);
        return true;
    }

    public static boolean isKnownHiveTag(int tagId) {
        return containsTagId(RED_AUDIENCE_TAG_IDS, tagId)
                || containsTagId(RED_SCORING_TAG_IDS, tagId)
                || containsTagId(BLUE_AUDIENCE_TAG_IDS, tagId)
                || containsTagId(BLUE_SCORING_TAG_IDS, tagId);
    }

    public static boolean isActiveAllianceUpTag(Alliance alliance, HiveCell activeUpCell, int tagId) {
        if (!isKnownHiveTag(tagId)) {
            return false;
        }
        HiveCell ownCell = classifyHiveTagCell(alliance, tagId);
        return ownCell != null && (activeUpCell == null || ownCell == activeUpCell);
    }

    public static void getStartingPoseInto(Alliance alliance, int poseNumber, Pose2d outPose) {
        if (outPose == null) {
            return;
        }
        if (poseNumber == POSE_NUMBER_SCORING) {
            outPose.set(
                    RED_START_POSE_2_X_M,
                    RED_START_POSE_2_Y_M,
                    RED_START_POSE_2_HEADING_RAD);
        } else {
            outPose.set(
                    RED_START_POSE_1_X_M,
                    RED_START_POSE_1_Y_M,
                    RED_START_POSE_1_HEADING_RAD);
        }
        if (alliance == Alliance.BLUE) {
            mirrorPoseForBlueInto(outPose, outPose);
        }
    }

    public static void mirrorPoseForBlueInto(Pose2d redPose, Pose2d outBluePose) {
        if (redPose == null || outBluePose == null) {
            return;
        }
        double mirroredX = FIELD_SIZE_METERS - redPose.x;
        double mirroredY = FIELD_SIZE_METERS - redPose.y;
        double mirroredHeading = MathUtil.wrapAngleRad(redPose.heading + Math.PI);
        outBluePose.set(mirroredX, mirroredY, mirroredHeading);
    }

    public static boolean isInsideFieldBounds(double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            return false;
        }
        double maxCoord = FIELD_SIZE_METERS - FIELD_WALL_MARGIN_M;
        return x >= FIELD_WALL_MARGIN_M
                && x <= maxCoord
                && y >= FIELD_WALL_MARGIN_M
                && y <= maxCoord;
    }

    public static boolean isOutsideHiveKeepout(double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            return false;
        }
        boolean insideKeepout = x > HIVE_KEEPOUT_MIN_X_M
                && x < HIVE_KEEPOUT_MAX_X_M
                && y > HIVE_KEEPOUT_MIN_Y_M
                && y < HIVE_KEEPOUT_MAX_Y_M;
        return !insideKeepout;
    }

    public static boolean isUnderHiveCanopy(double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            return false;
        }
        return x >= HIVE_CANOPY_MIN_X_M
                && x <= HIVE_CANOPY_MAX_X_M
                && y >= HIVE_CANOPY_MIN_Y_M
                && y <= HIVE_CANOPY_MAX_Y_M;
    }

    public static double getHiveEntranceNormalY(HiveCell cell) {
        return (cell == HiveCell.SCORING) ? POS_ONE_DOUBLE : NEG_ONE_DOUBLE;
    }

    public static boolean isOnHiveCellEntranceSide(HiveCell cell, double shooterY) {
        if (cell == null || !Double.isFinite(shooterY)) {
            return false;
        }
        if (cell == HiveCell.SCORING) {
            return shooterY >= HIVE_CENTER_Y_M;
        }
        return shooterY <= HIVE_CENTER_Y_M;
    }
}
