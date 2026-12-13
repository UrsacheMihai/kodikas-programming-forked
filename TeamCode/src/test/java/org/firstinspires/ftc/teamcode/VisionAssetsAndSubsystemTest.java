package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.google.gson.Gson;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import java.io.File;
import java.io.IOException;
import java.net.InetAddress;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.internal.usb.EthernetOverUsbSerialNumber;
import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.SensorConfig;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.json.JSONException;
import org.json.JSONObject;
import org.junit.Test;
import org.kodikas.ftclib.hardware.CachedServo;
import org.kodikas.ftclib.math.Vec2d;

public final class VisionAssetsAndSubsystemTest {

    private static final String ASSETS_DIR_LOCAL = "src/main/assets";
    private static final String ASSETS_DIR_ROOT = "TeamCode/src/main/assets";
    private static final String VPR_FILE_NAME = "Pollen_Detection.vpr";
    private static final String APRILTAG_VPR_FILE_NAME = "AprilTag_Horizon.vpr";
    private static final String SNAPSCRIPT_FILE_NAME = "pollen_snapscript.py";
    private static final String FMAP_FILE_NAME = "biobuzz_tu09.fmap";

    private static final String EXPECTED_BOT_TYPE = "mecanum";
    private static final String EXPECTED_PIPELINE_TYPE = "pipe_python";
    private static final String EXPECTED_APRILTAG_PIPELINE_TYPE = "pipe_fiducial";
    private static final String EXPECTED_PIPELINE_DESC = "Pollen_Detection";
    private static final String EXPECTED_APRILTAG_DESC = "AprilTag_Horizon";
    private static final String EXPECTED_FIDUCIAL_BACKEND = "umich";
    private static final String EXPECTED_FIDUCIAL_TYPE = "aprilClassic36h11";
    private static final String EXPECTED_FIDUCIAL_VIS_MODE = "3dtargposebotspace";
    private static final String EXPECTED_RUNTIME_CPU = "cpu";
    private static final String EXPECTED_BARCODE_TYPE = "qrzx";

    private static final int EXPECTED_VPR_KEY_COUNT = 103;
    private static final int EXPECTED_HUE_MIN = 14;
    private static final int EXPECTED_HUE_MAX = 27;
    private static final int EXPECTED_SAT_MIN = 185;
    private static final int EXPECTED_SAT_MAX = 255;
    private static final int EXPECTED_VAL_MIN = 72;
    private static final int EXPECTED_VAL_MAX = 255;
    private static final int EXPECTED_EROSION_STEPS = 1;
    private static final int EXPECTED_DILATION_STEPS = 2;
    private static final int EXPECTED_ZERO_INT = 0;
    private static final int EXPECTED_ONE_INT = 1;
    private static final int EXPECTED_TWO_INT = 2;
    private static final int EXPECTED_LED_POWER = 100;
    private static final int EXPECTED_MULTIGROUP_MAX = 7;

    private static final double EXPECTED_AREA_MIN = 0.4;
    private static final double EXPECTED_AREA_MAX = 85.0;
    private static final double EXPECTED_AREA_SIMILARITY = 25.0;
    private static final double EXPECTED_ASPECT_MIN = 0.6;
    private static final double EXPECTED_ASPECT_MAX = 1.55;
    private static final double EXPECTED_CONVEXITY_MIN = 30.0;
    private static final double EXPECTED_CONVEXITY_MAX = 95.0;
    private static final double EXPECTED_CORNER_APPROX = 2.0;
    private static final double EXPECTED_EXPOSURE = 3000.0;
    private static final double EXPECTED_RED_BALANCE = 1300.0;
    private static final double EXPECTED_BLUE_BALANCE = 2150.0;
    private static final double EXPECTED_LCGAIN = 34.0;
    private static final double EXPECTED_QUALITY_FOCUS = 0.3;
    private static final double EXPECTED_FIDUCIAL_SIZE = 82.55;
    private static final double EXPECTED_FIDUCIAL_QUALITY = 2.0;
    private static final double EXPECTED_TV_CONF = 0.5;
    private static final double EXPECTED_MARGIN_TV = 0.2;
    private static final double EXPECTED_OUTLIER_MIQR = 1.5;
    private static final double EXPECTED_DETECTOR_CONF = 0.8;
    private static final double EXPECTED_CLASSIFIER_CONF = 0.1;
    private static final double EXPECTED_DEPTH_MAX = 100.0;
    private static final double EXPECTED_ZERO_DOUBLE = 0.0;
    private static final double EXPECTED_ONE_DOUBLE = 1.0;
    private static final double EXPECTED_NEG_ONE_DOUBLE = -1.0;

    private static final char HASH_CHAR = '#';
    private static final double EPSILON = 1.0e-6;
    private static final double HALF = 0.5;
    private static final double TEST_IMAGE_WIDTH = 320.0;
    private static final double TEST_IMAGE_HEIGHT = 240.0;
    private static final double TEST_LEFT_PIXEL_X = 80.0;
    private static final double TEST_DT_FIFTY_MS = 0.050;
    private static final double TEST_DT_TWENTY_FIVE_MS = 0.025;
    private static final double TEST_DT_TEN_MS = 0.010;
    private static final int TELEOP_TICK_COUNT = 20;

    private static final double TEST_OMEGA_EXCESS_DEG_PER_SEC = 125.0;
    private static final double TEST_OMEGA_OVER_GATE_DEG_PER_SEC = 65.0;
    private static final double TEST_OMEGA_SAFE_DEG_PER_SEC = 45.0;
    private static final double TEST_VALID_LATENCY_MS = 35.0;
    private static final double TEST_EXCESS_LATENCY_MS = 140.0;
    private static final long TEST_VALID_STALENESS_MS = 20L;
    private static final long TEST_EXCESS_STALENESS_MS = 200L;
    private static final double TEST_VALID_TAG_AREA = 0.45;
    private static final double TEST_TINY_TAG_AREA = 0.05;
    private static final double TEST_TAG_DIST_M = 1.35;

    private static final double TEST_BLUE_RAW_X = 1.10715;
    private static final double TEST_BLUE_RAW_Y = 1.00715;
    private static final double EXPECTED_BLUE_FIELD_X = 2.90;
    private static final double EXPECTED_BLUE_FIELD_Y = 2.80;
    private static final double TEST_RED_RAW_X = -1.10;
    private static final double TEST_RED_RAW_Y = -0.80;
    private static final double TEST_OOB_RAW_COORD = 2.00;
    private static final double TEST_HEADING_ZERO = 0.0;

    private static final double TEST_POLLEN_VALID = 1.0;
    private static final double TEST_POLLEN_INVALID = 0.0;
    private static final double TEST_POLLEN_DX_FWD = 0.72;
    private static final double TEST_POLLEN_DY_LEFT = -0.05;
    private static final double TEST_POLLEN_COUNT_DOUBLE = 2.0;
    private static final int EXPECTED_POLLEN_COUNT = 2;
    private static final double TEST_CAL_H_MIN = 16.5;
    private static final double TEST_CAL_H_MAX = 29.5;
    private static final double TEST_CAL_S_MIN = 168.0;
    private static final double TEST_CAL_V_MIN = 84.0;
    private static final double TEST_SHIFTED_CAL_H_MIN = 19.0;
    private static final double TEST_SHIFTED_CAL_H_MAX = 31.0;
    private static final double TEST_SHIFTED_CAL_S_MIN = 142.0;
    private static final double TEST_SHIFTED_CAL_V_MIN = 96.0;
    private static final double CAL_TRIGGER_ACTIVE = 1.0;
    private static final double CAL_TRIGGER_INACTIVE = 0.0;
    private static final int FIRST_INDEX = 0;
    private static final int UNCHANGED_TICK_COUNT = 10;
    private static final int RATE_LIMIT_SUB_TICKS = 4;
    private static final long EXPECTED_QUEUE_COUNT_ONE = 1L;
    private static final long EXPECTED_QUEUE_COUNT_TWO = 2L;
    private static final long EXPECTED_QUEUE_COUNT_THREE = 3L;
    private static final double TEST_DT_FIFTEEN_MS = 0.015;
    private static final double TEST_HEADING_STEP_LARGE_DEG = 5.0;
    private static final double TEST_HEADING_STEP_TINY_DEG = 5.2;
    private static final double EXPECTED_APRILTAG_SERVO_NORM = 0.065;
    private static final double EXPECTED_POLLEN_SERVO_NORM = 0.215;
    private static final double EXPECTED_DATUM_SERVO_NORM = 0.500;
    private static final double EXPECTED_DATUM_OFFSET_DEG = -124.75;
    private static final double EXPECTED_APRILTAG_PITCH_DEG = 27.5;
    private static final double EXPECTED_POLLEN_PITCH_DEG = -25.0;
    private static final long TEST_RESULT_TIMESTAMP_NS = 1_000_000_000L;
    private static final double TEST_ZERO_VAL = 0.0;
    private static final double TEST_FALLBACK_POSE_X = -1.05;
    private static final double TEST_FALLBACK_POSE_Y = -0.65;
    private static final double TEST_FALLBACK_TAG_AREA = 1.25;
    private static final double TEST_FALLBACK_TAG_DIST = 1.45;
    private static final int TEST_POLL_RATE_HZ = 60;
    private static final double TEST_HEADING_STEP_OUTSIDE_DEADBAND_DEG = 6.7;
    private static final int FMAP_EXPECTED_TAG_COUNT = 16;
    private static final int FMAP_MIN_TAG_ID = 30;
    private static final int FMAP_MAX_TAG_ID = 45;
    private static final int FMAP_MATRIX_LENGTH = 16;
    private static final int IDX_M00 = 0;
    private static final int IDX_M01 = 1;
    private static final int IDX_M02 = 2;
    private static final int IDX_M03 = 3;
    private static final int IDX_M10 = 4;
    private static final int IDX_M11 = 5;
    private static final int IDX_M12 = 6;
    private static final int IDX_M13 = 7;
    private static final int IDX_M20 = 8;
    private static final int IDX_M21 = 9;
    private static final int IDX_M22 = 10;
    private static final int IDX_M23 = 11;
    private static final double TEST_RECON_ROBOT_X_M = 0.75;
    private static final double TEST_RECON_ROBOT_Y_M = 1.4366;
    private static final double LOOSE_RECON_EPS = 1.0e-4;
    private static final long SECOND_RESULT_TIMESTAMP_NS = 2_000_000_000L;
    private static final long THIRD_RESULT_TIMESTAMP_NS = 3_000_000_000L;
    private static final int EXPECTED_LLROBOT_LENGTH = 12;
    private static final double TEST_POSE_X_ONE_M = 0.85;
    private static final double TEST_POSE_Y_ONE_M = 1.15;
    private static final double TEST_POSE_H_ONE_RAD = 0.25;
    private static final double TEST_POSE_X_STEP_LARGE_M = 0.90;
    private static final double TEST_POSE_X_STEP_TINY_M = 0.903;
    private static final double TEST_POSE_X_STEP_NEXT_M = 0.95;

    @Test
    public void vprAssetParsesViaGsonAndMatchesAllVisRequirements() throws IOException {
        File vprFile = resolveAssetFile(VPR_FILE_NAME);
        assertTrue(vprFile.exists());
        String rawJson = new String(Files.readAllBytes(vprFile.toPath()), StandardCharsets.UTF_8);
        JsonObject json = new Gson().fromJson(rawJson, JsonObject.class);
        assertNotNull(json);

        assertEquals(EXPECTED_VPR_KEY_COUNT, json.size());

        assertEquals(EXPECTED_BOT_TYPE, json.get("bottype").getAsString());
        assertEquals(ChassisConfig.CHASSIS_WIDTH_M, json.get("botwidth").getAsDouble(), EPSILON);
        assertEquals(
                ChassisConfig.LENGTH_C1_RETRACTED_M,
                json.get("botlength").getAsDouble(),
                EPSILON);
        assertEquals(SNAPSCRIPT_FILE_NAME, json.get("python_snapscript_name").getAsString());

        assertEquals(EXPECTED_PIPELINE_TYPE, json.get("pipeline_type").getAsString());
        assertEquals(EXPECTED_PIPELINE_DESC, json.get("desc").getAsString());
        assertEquals(EXPECTED_EXPOSURE, json.get("exposure").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_RED_BALANCE, json.get("red_balance").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_BLUE_BALANCE, json.get("blue_balance").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_LCGAIN, json.get("lcgain").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_INT, json.get("black_level").getAsInt());
        assertEquals(EXPECTED_ONE_INT, json.get("pipeline_led_enabled").getAsInt());
        assertEquals(EXPECTED_ONE_INT, json.get("send_json").getAsInt());
        assertEquals(EXPECTED_LED_POWER, json.get("pipeline_led_power").getAsInt());
        assertEquals(EXPECTED_ZERO_INT, json.get("pipeline_res").getAsInt());
        assertEquals(EXPECTED_ONE_INT, json.get("flicker").getAsInt());
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("focus").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("crop_focus").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_QUALITY_FOCUS, json.get("quality_focus").getAsDouble(), EPSILON);

        assertEquals(EXPECTED_HUE_MIN, json.get("hue_min").getAsInt());
        assertEquals(EXPECTED_HUE_MAX, json.get("hue_max").getAsInt());
        assertEquals(EXPECTED_ZERO_INT, json.get("invert_hue").getAsInt());
        assertEquals(EXPECTED_SAT_MIN, json.get("sat_min").getAsInt());
        assertEquals(EXPECTED_SAT_MAX, json.get("sat_max").getAsInt());
        assertEquals(EXPECTED_VAL_MIN, json.get("val_min").getAsInt());
        assertEquals(EXPECTED_VAL_MAX, json.get("val_max").getAsInt());

        assertEquals(EXPECTED_EROSION_STEPS, json.get("erosion_steps").getAsInt());
        assertEquals(EXPECTED_DILATION_STEPS, json.get("dilation_steps").getAsInt());
        assertEquals(EXPECTED_ZERO_INT, json.get("reverse_morpho").getAsInt());
        assertEquals(EXPECTED_AREA_MIN, json.get("area_min").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_AREA_MAX, json.get("area_max").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_AREA_SIMILARITY, json.get("area_similarity").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ASPECT_MIN, json.get("aspect_min").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ASPECT_MAX, json.get("aspect_max").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_CONVEXITY_MIN, json.get("convexity_min").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_CONVEXITY_MAX, json.get("convexity_max").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ONE_INT, json.get("force_convex").getAsInt());
        assertEquals(EXPECTED_CORNER_APPROX, json.get("corner_approx").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ONE_INT, json.get("multigroup_min").getAsInt());
        assertEquals(EXPECTED_MULTIGROUP_MAX, json.get("multigroup_max").getAsInt());
        assertEquals(EXPECTED_ZERO_INT, json.get("multigroup_rejector").getAsInt());

        assertEquals(EXPECTED_NEG_ONE_DOUBLE, json.get("crop_x_min").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ONE_DOUBLE, json.get("crop_x_max").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_NEG_ONE_DOUBLE, json.get("crop_y_min").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ONE_DOUBLE, json.get("crop_y_max").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_TV_CONF, json.get("tv_conf").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_MARGIN_TV, json.get("margin_tv").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_OUTLIER_MIQR, json.get("x_outlier_miqr").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_OUTLIER_MIQR, json.get("y_outlier_miqr").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("depthrange_min").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_DEPTH_MAX, json.get("depthrange_max").getAsDouble(), EPSILON);

        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("rsf").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("rspitch").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("rsroll").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("rss").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("rsu").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("rsyaw").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("tsf").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("tss").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_ZERO_DOUBLE, json.get("tsu").getAsDouble(), EPSILON);

        assertEquals(EXPECTED_FIDUCIAL_BACKEND, json.get("fiducial_backend").getAsString());
        assertEquals(EXPECTED_FIDUCIAL_TYPE, json.get("fiducial_type").getAsString());
        assertEquals(EXPECTED_FIDUCIAL_SIZE, json.get("fiducial_size").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_TWO_INT, json.get("fiducial_resdiv").getAsInt());
        assertEquals(
                EXPECTED_FIDUCIAL_QUALITY,
                json.get("fiducial_qualitythreshold").getAsDouble(),
                EPSILON);
        assertEquals(EXPECTED_ZERO_INT, json.get("fiducial_skip3d").getAsInt());
        assertEquals(EXPECTED_FIDUCIAL_VIS_MODE, json.get("fiducial_vis_mode").getAsString());
        assertEquals(EXPECTED_DETECTOR_CONF, json.get("detector_conf").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_RUNTIME_CPU, json.get("detector_runtime").getAsString());
        assertEquals(EXPECTED_CLASSIFIER_CONF, json.get("classifier_conf").getAsDouble(), EPSILON);
        assertEquals(EXPECTED_RUNTIME_CPU, json.get("classifier_runtime").getAsString());
        assertEquals(
                EXPECTED_CLASSIFIER_CONF,
                json.get("zsclassifier_conf").getAsDouble(),
                EPSILON);
        assertEquals(EXPECTED_BARCODE_TYPE, json.get("barcode_type").getAsString());
    }

    @Test
    public void aprilTagVprAssetParsesViaGsonAndMatchesHorizonRequirements() throws IOException {
        File vprFile = resolveAssetFile(APRILTAG_VPR_FILE_NAME);
        assertTrue(vprFile.exists());
        String rawJson = new String(Files.readAllBytes(vprFile.toPath()), StandardCharsets.UTF_8);
        JsonObject json = new Gson().fromJson(rawJson, JsonObject.class);
        assertNotNull(json);

        assertEquals(EXPECTED_VPR_KEY_COUNT, json.size());
        assertEquals(EXPECTED_APRILTAG_DESC, json.get("desc").getAsString());
        assertEquals(EXPECTED_APRILTAG_PIPELINE_TYPE, json.get("pipeline_type").getAsString());
        assertEquals(EXPECTED_FIDUCIAL_SIZE, json.get("fiducial_size").getAsDouble(), EPSILON);
    }

    @Test
    public void snapScriptAssetHasZeroHashCommentsAndImplementsExactEquations() throws IOException {
        File pyFile = resolveAssetFile(SNAPSCRIPT_FILE_NAME);
        assertTrue(pyFile.exists());
        String source = new String(Files.readAllBytes(pyFile.toPath()), StandardCharsets.UTF_8);

        assertTrue(source.indexOf(HASH_CHAR) < EXPECTED_ZERO_INT);
        assertTrue(source.contains("def runPipeline(image, llrobot):"));
        assertTrue(source.contains("def project_pixel_to_robot_nwu("));
        assertTrue(source.contains("def calibrate_hsv_from_patch("));
        assertTrue(source.contains("HFOV_DEG = 54.5"));
        assertTrue(source.contains("VFOV_DEG = 42.0"));
        assertTrue(source.contains("POLLEN_SPHERE_RADIUS_M = 0.03556"));
        assertTrue(source.contains("FIELD_SIZE_M = 3.5857"));
        assertTrue(source.contains("RETICLE_SIZE_PX = 40"));
        assertTrue(source.contains("IQR_MULTIPLIER = 2.5"));
        assertTrue(source.contains("rx = cos_p - sin_p * tan_ay"));
        assertTrue(source.contains("ry = -tan_ax"));
        assertTrue(source.contains("rz = sin_p + cos_p * tan_ay"));
        assertTrue(source.contains("np.percentile"));
        assertTrue(source.contains("llpython = ["));
        assertTrue(source.contains("LLROBOT_MIN_FIELD_FILTER_LEN = 12"));
        assertTrue(source.contains("HIVE_CANOPY_MIN_X_M = 1.08475"));
        assertTrue(source.contains("HIVE_CANOPY_MAX_X_M = 2.50095"));
        assertTrue(source.contains("HIVE_CANOPY_MIN_Y_M = 1.21815"));
        assertTrue(source.contains("HIVE_CANOPY_MAX_Y_M = 2.36755"));
        assertTrue(source.contains("ALLIANCE_MIDLINE_X_M = 1.79285"));
        assertTrue(source.contains("BALL_MIDLINE_CLEARANCE_M = 0.187795"));

        double halfW = TEST_IMAGE_WIDTH * HALF;
        double halfH = TEST_IMAGE_HEIGHT * HALF;
        double pitchRad = Math.toRadians(SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG);
        double rxCenter = Math.cos(pitchRad);
        double rzCenter = Math.sin(pitchRad);
        double rayScale = -(SensorConfig.LIMELIGHT_CAMERA_HEIGHT_M - SensorConfig.POLLEN_SPHERE_RADIUS_M)
                / rzCenter;
        double expectedCenterFwd = SensorConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_M + rayScale * rxCenter;
        double closedFormFwd = SensorConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_M
                + (SensorConfig.LIMELIGHT_CAMERA_HEIGHT_M - SensorConfig.POLLEN_SPHERE_RADIUS_M)
                        / Math.tan(Math.abs(pitchRad));
        assertEquals(closedFormFwd, expectedCenterFwd, EPSILON);

        double tanAxLeft = ((TEST_LEFT_PIXEL_X - halfW) / halfW)
                * Math.tan(Math.toRadians(SensorConfig.LIMELIGHT_HFOV_DEG * HALF));
        double ryLeft = -tanAxLeft;
        double dyLeftM = SensorConfig.LIMELIGHT_CAMERA_SIDEWAYS_OFFSET_M + rayScale * ryLeft;
        assertTrue(dyLeftM > EXPECTED_ZERO_DOUBLE);
        assertEquals(halfH, TEST_IMAGE_HEIGHT * HALF, EPSILON);
    }

    @Test
    public void teleOpDefaultsToAprilTagHorizonAndHoldsUpPitchRelativeToDatum() {
        RobotState robotState = new RobotState();
        CachedServo servo = createTestServo();
        VisionSubsystem vision = new VisionSubsystem((Limelight3A) null, servo, robotState);

        assertEquals(VisionSubsystem.SUBSYSTEM_ID, vision.subsystemId());
        assertEquals(VisionSubsystem.VisionMode.APRILTAG_HORIZON, vision.getMode());
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG,
                vision.getCurrentPitchDeg(),
                EPSILON);

        assertEquals(EXPECTED_APRILTAG_SERVO_NORM, SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM, EPSILON);
        assertEquals(EXPECTED_POLLEN_SERVO_NORM, SensorConfig.LIMELIGHT_POLLEN_SERVO_NORM, EPSILON);
        assertEquals(EXPECTED_DATUM_SERVO_NORM, SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED, EPSILON);
        assertEquals(EXPECTED_DATUM_OFFSET_DEG, SensorConfig.LIMELIGHT_SERVO_DATUM_OFFSET_DEG, EPSILON);
        assertEquals(EXPECTED_APRILTAG_PITCH_DEG, SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG, EPSILON);
        assertEquals(EXPECTED_POLLEN_PITCH_DEG, SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG, EPSILON);

        double expectedServoUp = SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM;
        assertEquals(expectedServoUp, vision.getTargetServoNormalized(), EPSILON);
        assertTrue(vision.getTargetServoNormalized() < SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED);
        assertFalse(vision.isBlankoutActive());

        for (int i = FIRST_INDEX; i < TELEOP_TICK_COUNT; i++) {
            vision.readSensors(TEST_DT_TEN_MS);
            vision.compute(TEST_DT_TEN_MS);
            vision.writeActuators();
        }

        assertEquals(VisionSubsystem.VisionMode.APRILTAG_HORIZON, vision.getMode());
        assertEquals(expectedServoUp, servo.getLastWrittenPosition(), EPSILON);
        assertFalse(robotState.visionPitchBlankoutActive);
    }

    @Test
    public void modeSwitchToPollenFloorEnforcesBlankoutAndSetsDownPitchFromDatum() {
        RobotState robotState = new RobotState();
        CachedServo servo = createTestServo();
        VisionSubsystem vision = new VisionSubsystem((Limelight3A) null, servo, robotState);

        vision.setMode(VisionSubsystem.VisionMode.POLLEN_FLOOR);
        assertEquals(VisionSubsystem.VisionMode.POLLEN_FLOOR, vision.getMode());
        assertEquals(
                SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG,
                vision.getCurrentPitchDeg(),
                EPSILON);

        double expectedServoDown = SensorConfig.LIMELIGHT_POLLEN_SERVO_NORM;
        assertEquals(expectedServoDown, vision.getTargetServoNormalized(), EPSILON);
        assertTrue(vision.getTargetServoNormalized() < SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED);
        assertTrue(vision.isBlankoutActive());
        assertTrue(robotState.visionPitchBlankoutActive);

        double[] samplePollen = new double[] {
                TEST_POLLEN_VALID,
                TEST_POLLEN_DX_FWD,
                TEST_POLLEN_DY_LEFT,
                TEST_POLLEN_COUNT_DOUBLE,
                SensorConfig.POLLEN_DEFAULT_H_MIN,
                SensorConfig.POLLEN_DEFAULT_H_MAX,
                SensorConfig.POLLEN_DEFAULT_S_MIN,
                SensorConfig.POLLEN_DEFAULT_V_MIN
        };

        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();
        assertTrue(vision.isBlankoutActive());
        assertFalse(vision.processPollenPythonOutput(samplePollen));
        assertFalse(robotState.pollenVisible);

        vision.readSensors(TEST_DT_FIFTY_MS);
        assertTrue(vision.isBlankoutActive());
        assertFalse(vision.processPollenPythonOutput(samplePollen));

        vision.readSensors(TEST_DT_FIFTY_MS);
        assertTrue(vision.isBlankoutActive());
        assertFalse(vision.processPollenPythonOutput(samplePollen));

        vision.readSensors(TEST_DT_FIFTY_MS);
        assertTrue(vision.isBlankoutActive());
        assertFalse(vision.processPollenPythonOutput(samplePollen));

        vision.readSensors(TEST_DT_TWENTY_FIVE_MS);
        assertFalse(vision.isBlankoutActive());
        assertFalse(robotState.visionPitchBlankoutActive);
        assertTrue(vision.processPollenPythonOutput(samplePollen));
        assertTrue(robotState.pollenVisible);
        assertEquals(TEST_POLLEN_DX_FWD, robotState.pollenRobotRelative.x, EPSILON);
        assertEquals(TEST_POLLEN_DY_LEFT, robotState.pollenRobotRelative.y, EPSILON);
        assertEquals(EXPECTED_POLLEN_COUNT, robotState.pollenVisibleCount);

        vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
        assertTrue(vision.isBlankoutActive());
        assertFalse(vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_AUDIENCE_TAG_IDS[FIRST_INDEX]));

        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.readSensors(TEST_DT_TWENTY_FIVE_MS);
        assertFalse(vision.isBlankoutActive());
        assertTrue(vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_AUDIENCE_TAG_IDS[FIRST_INDEX]));
    }

    @Test
    public void omegaGateRejectsHighSpinAndAcceptsSafeAngularRate() {
        RobotState robotState = new RobotState();
        VisionSubsystem vision = new VisionSubsystem(
                (Limelight3A) null,
                createTestServo(),
                robotState);

        robotState.robotVelocity.omega = Math.toRadians(TEST_OMEGA_EXCESS_DEG_PER_SEC);
        boolean acceptedHighSpin = vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_AUDIENCE_TAG_IDS[FIRST_INDEX]);
        assertFalse(acceptedHighSpin);
        assertFalse(robotState.visionMeasurementFresh);
        assertFalse(robotState.visionMeasurement.valid);

        robotState.robotVelocity.omega = Math.toRadians(TEST_OMEGA_OVER_GATE_DEG_PER_SEC);
        boolean acceptedOverGateSpin = vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_AUDIENCE_TAG_IDS[FIRST_INDEX]);
        assertFalse(acceptedOverGateSpin);
        assertFalse(robotState.visionMeasurementFresh);
        assertFalse(robotState.visionMeasurement.valid);

        robotState.robotVelocity.omega = Math.toRadians(TEST_OMEGA_SAFE_DEG_PER_SEC);
        boolean acceptedSafeSpin = vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_AUDIENCE_TAG_IDS[FIRST_INDEX]);
        assertTrue(acceptedSafeSpin);
        assertTrue(robotState.visionMeasurementFresh);
        assertTrue(robotState.visionMeasurement.valid);
    }

    @Test
    public void centerOriginBlueQuadrantBotposeTransformAndQualityGatesWork() {
        RobotState robotState = new RobotState();
        robotState.resetForMatch(FieldConfig.Alliance.BLUE, FieldConfig.POSE_NUMBER_GARDEN, false);
        VisionSubsystem vision = new VisionSubsystem(
                (Limelight3A) null,
                createTestServo(),
                robotState);

        boolean acceptedBlue = vision.processAprilTagObservation(
                TEST_BLUE_RAW_X,
                TEST_BLUE_RAW_Y,
                Math.PI,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.BLUE_SCORING_TAG_IDS[FIRST_INDEX]);
        assertTrue(acceptedBlue);
        assertEquals(EXPECTED_BLUE_FIELD_X, robotState.visionMeasurement.measuredFieldPose.x, EPSILON);
        assertEquals(EXPECTED_BLUE_FIELD_Y, robotState.visionMeasurement.measuredFieldPose.y, EPSILON);

        assertFalse(vision.processAprilTagObservation(
                TEST_OOB_RAW_COORD,
                TEST_OOB_RAW_COORD,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.BLUE_SCORING_TAG_IDS[FIRST_INDEX]));
        assertFalse(vision.processAprilTagObservation(
                TEST_BLUE_RAW_X,
                TEST_BLUE_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_EXCESS_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.BLUE_SCORING_TAG_IDS[FIRST_INDEX]));
        assertFalse(vision.processAprilTagObservation(
                TEST_BLUE_RAW_X,
                TEST_BLUE_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_EXCESS_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.BLUE_SCORING_TAG_IDS[FIRST_INDEX]));
        assertFalse(vision.processAprilTagObservation(
                TEST_BLUE_RAW_X,
                TEST_BLUE_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_TINY_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.BLUE_SCORING_TAG_IDS[FIRST_INDEX]));
    }

    @Test
    public void fastAutoInitialHiveAprilTagCheckConfirmsRedAudienceAndBlueScoring() {
        RobotState redState = new RobotState();
        redState.resetForMatch(FieldConfig.Alliance.RED, FieldConfig.POSE_NUMBER_SCORING, true);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, redState.activeHiveCell);
        VisionSubsystem redVision = new VisionSubsystem(
                (Limelight3A) null,
                createTestServo(),
                redState);
        redVision.enableInitialHiveCheck(true);

        assertFalse(redVision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_SCORING_TAG_IDS[FIRST_INDEX]));
        assertFalse(redState.initialHiveTagConfirmed);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, redState.activeHiveCell);

        assertTrue(redVision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_AUDIENCE_TAG_IDS[FIRST_INDEX]));
        assertTrue(redState.initialHiveTagConfirmed);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, redState.detectedInitialHiveCell);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, redState.activeHiveCell);
        assertEquals(FieldConfig.RED_HIVE_TARGET_X_M, redState.activeHiveTarget.x, EPSILON);
        assertEquals(FieldConfig.HIVE_AUDIENCE_CELL_Y_M, redState.activeHiveTarget.y, EPSILON);

        RobotState blueState = new RobotState();
        blueState.resetForMatch(FieldConfig.Alliance.BLUE, FieldConfig.POSE_NUMBER_SCORING, true);
        assertEquals(FieldConfig.HiveCell.SCORING, blueState.activeHiveCell);
        VisionSubsystem blueVision = new VisionSubsystem(
                (Limelight3A) null,
                createTestServo(),
                blueState);
        blueVision.enableInitialHiveCheck(true);

        assertFalse(blueVision.processAprilTagObservation(
                TEST_BLUE_RAW_X,
                TEST_BLUE_RAW_Y,
                Math.PI,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.BLUE_AUDIENCE_TAG_IDS[FIRST_INDEX]));
        assertFalse(blueState.initialHiveTagConfirmed);
        assertEquals(FieldConfig.HiveCell.SCORING, blueState.activeHiveCell);

        assertTrue(blueVision.processAprilTagObservation(
                TEST_BLUE_RAW_X,
                TEST_BLUE_RAW_Y,
                Math.PI,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.BLUE_SCORING_TAG_IDS[FIRST_INDEX]));
        assertTrue(blueState.initialHiveTagConfirmed);
        assertEquals(FieldConfig.HiveCell.SCORING, blueState.detectedInitialHiveCell);
        assertEquals(FieldConfig.HiveCell.SCORING, blueState.activeHiveCell);
        assertEquals(FieldConfig.BLUE_HIVE_TARGET_X_M, blueState.activeHiveTarget.x, EPSILON);
        assertEquals(FieldConfig.HIVE_SCORING_CELL_Y_M, blueState.activeHiveTarget.y, EPSILON);
    }

    @Test
    public void oneTapHsvCalibrationUpdatesRobotStateFromPythonOutput() {
        RobotState robotState = new RobotState();
        VisionSubsystem vision = new VisionSubsystem(
                (Limelight3A) null,
                createTestServo(),
                robotState);

        vision.requestHsvCalibration();
        assertEquals(VisionSubsystem.VisionMode.POLLEN_FLOOR, vision.getMode());
        assertTrue(vision.isBlankoutActive());
        assertEquals(
                CAL_TRIGGER_INACTIVE,
                vision.getPythonInput(SensorConfig.LLROBOT_IDX_CAL_TRIGGER),
                EPSILON);

        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();

        assertFalse(vision.isBlankoutActive());
        assertEquals(
                CAL_TRIGGER_ACTIVE,
                vision.getPythonInput(SensorConfig.LLROBOT_IDX_CAL_TRIGGER),
                EPSILON);

        double[] calibratedOutput = new double[] {
                TEST_POLLEN_VALID,
                TEST_POLLEN_DX_FWD,
                TEST_POLLEN_DY_LEFT,
                TEST_POLLEN_COUNT_DOUBLE,
                TEST_CAL_H_MIN,
                TEST_CAL_H_MAX,
                TEST_CAL_S_MIN,
                TEST_CAL_V_MIN
        };
        assertTrue(vision.processPollenPythonOutput(calibratedOutput));
        assertTrue(robotState.hsvCalibrationUpdated);
        assertEquals(TEST_CAL_H_MIN, robotState.calibratedHMin, EPSILON);
        assertEquals(TEST_CAL_H_MAX, robotState.calibratedHMax, EPSILON);
        assertEquals(TEST_CAL_S_MIN, robotState.calibratedSMin, EPSILON);
        assertEquals(TEST_CAL_V_MIN, robotState.calibratedVMin, EPSILON);
        assertEquals(
                CAL_TRIGGER_INACTIVE,
                vision.getPythonInput(SensorConfig.LLROBOT_IDX_CAL_TRIGGER),
                EPSILON);

        double expectedPackedSV = TEST_CAL_S_MIN * SensorConfig.LLROBOT_SV_PACK_SCALE + TEST_CAL_V_MIN;
        assertEquals(
                expectedPackedSV,
                vision.getPythonInput(SensorConfig.LLROBOT_IDX_SV_PACKED),
                EPSILON);
    }

    @Test
    public void oneTapHsvCalibrationSucceedsWhenZeroContoursMatchOldThresholds() {
        RobotState robotState = new RobotState();
        VisionSubsystem vision = new VisionSubsystem(
                (Limelight3A) null,
                createTestServo(),
                robotState);

        vision.requestHsvCalibration();
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();

        assertFalse(vision.isBlankoutActive());
        assertEquals(
                CAL_TRIGGER_ACTIVE,
                vision.getPythonInput(SensorConfig.LLROBOT_IDX_CAL_TRIGGER),
                EPSILON);

        long queueCountBeforeCalCommit = vision.getPythonInputsQueueCount();

        double[] zeroContourCalibratedOutput = new double[] {
                TEST_POLLEN_INVALID,
                EXPECTED_ZERO_DOUBLE,
                EXPECTED_ZERO_DOUBLE,
                EXPECTED_ZERO_DOUBLE,
                TEST_SHIFTED_CAL_H_MIN,
                TEST_SHIFTED_CAL_H_MAX,
                TEST_SHIFTED_CAL_S_MIN,
                TEST_SHIFTED_CAL_V_MIN
        };

        assertFalse(vision.processPollenPythonOutput(zeroContourCalibratedOutput));
        assertFalse(robotState.pollenVisible);
        assertEquals(EXPECTED_ZERO_INT, robotState.pollenVisibleCount);
        assertTrue(robotState.hsvCalibrationUpdated);
        assertEquals(TEST_SHIFTED_CAL_H_MIN, robotState.calibratedHMin, EPSILON);
        assertEquals(TEST_SHIFTED_CAL_H_MAX, robotState.calibratedHMax, EPSILON);
        assertEquals(TEST_SHIFTED_CAL_S_MIN, robotState.calibratedSMin, EPSILON);
        assertEquals(TEST_SHIFTED_CAL_V_MIN, robotState.calibratedVMin, EPSILON);
        assertEquals(
                CAL_TRIGGER_INACTIVE,
                vision.getPythonInput(SensorConfig.LLROBOT_IDX_CAL_TRIGGER),
                EPSILON);

        vision.compute(TEST_DT_TEN_MS);
        vision.writeActuators();
        long queueCountAfterCalCommit = vision.getPythonInputsQueueCount();
        assertEquals(queueCountBeforeCalCommit + EXPECTED_QUEUE_COUNT_ONE, queueCountAfterCalCommit);

        for (int i = FIRST_INDEX; i < UNCHANGED_TICK_COUNT; i++) {
            vision.readSensors(TEST_DT_TEN_MS);
            vision.compute(TEST_DT_TEN_MS);
            vision.writeActuators();
        }
        assertEquals(queueCountAfterCalCommit, vision.getPythonInputsQueueCount());
    }

    @Test
    public void writeActuatorsQueuesDirtyOnlyPythonInputsAndRateLimitedOrientation() {
        assertEquals(EXPECTED_LLROBOT_LENGTH, SensorConfig.LLROBOT_LENGTH);
        RobotState robotState = new RobotState();
        VisionSubsystem vision = new VisionSubsystem(
                (Limelight3A) null,
                createTestServo(),
                robotState);

        robotState.pose.heading = TEST_HEADING_ZERO;
        vision.readSensors(TEST_DT_TEN_MS);
        vision.compute(TEST_DT_TEN_MS);
        vision.writeActuators();
        assertEquals(EXPECTED_QUEUE_COUNT_ONE, vision.getOrientationQueueCount());

        robotState.pose.heading = Math.toRadians(TEST_HEADING_STEP_LARGE_DEG);
        for (int i = FIRST_INDEX; i < RATE_LIMIT_SUB_TICKS; i++) {
            vision.readSensors(TEST_DT_TEN_MS);
            vision.compute(TEST_DT_TEN_MS);
            vision.writeActuators();
        }
        assertEquals(EXPECTED_QUEUE_COUNT_ONE, vision.getOrientationQueueCount());

        vision.readSensors(TEST_DT_FIFTEEN_MS);
        vision.compute(TEST_DT_FIFTEEN_MS);
        vision.writeActuators();
        assertEquals(EXPECTED_QUEUE_COUNT_TWO, vision.getOrientationQueueCount());

        robotState.pose.heading = Math.toRadians(TEST_HEADING_STEP_TINY_DEG);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();
        assertEquals(EXPECTED_QUEUE_COUNT_TWO, vision.getOrientationQueueCount());

        robotState.pose.heading = Math.toRadians(TEST_HEADING_STEP_OUTSIDE_DEADBAND_DEG);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();
        assertEquals(EXPECTED_QUEUE_COUNT_THREE, vision.getOrientationQueueCount());

        vision.setMode(VisionSubsystem.VisionMode.POLLEN_FLOOR);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_TEN_MS);
        vision.writeActuators();
        assertEquals(EXPECTED_QUEUE_COUNT_ONE, vision.getPythonInputsQueueCount());

        for (int i = FIRST_INDEX; i < UNCHANGED_TICK_COUNT; i++) {
            vision.readSensors(TEST_DT_TEN_MS);
            vision.compute(TEST_DT_TEN_MS);
            vision.writeActuators();
        }
        assertEquals(EXPECTED_QUEUE_COUNT_ONE, vision.getPythonInputsQueueCount());

        vision.requestHsvCalibration();
        vision.compute(TEST_DT_TEN_MS);
        vision.writeActuators();
        assertEquals(EXPECTED_QUEUE_COUNT_TWO, vision.getPythonInputsQueueCount());

        for (int i = FIRST_INDEX; i < UNCHANGED_TICK_COUNT; i++) {
            vision.readSensors(TEST_DT_TEN_MS);
            vision.compute(TEST_DT_TEN_MS);
            vision.writeActuators();
        }
        assertEquals(EXPECTED_QUEUE_COUNT_TWO, vision.getPythonInputsQueueCount());

        robotState.pose.set(TEST_POSE_X_ONE_M, TEST_POSE_Y_ONE_M, TEST_POSE_H_ONE_RAD);
        vision.compute(TEST_DT_TEN_MS);
        assertEquals(TEST_POSE_X_ONE_M, vision.getPythonInput(SensorConfig.LLROBOT_IDX_POSE_X_M), EPSILON);
        assertEquals(TEST_POSE_Y_ONE_M, vision.getPythonInput(SensorConfig.LLROBOT_IDX_POSE_Y_M), EPSILON);
        assertEquals(TEST_POSE_H_ONE_RAD, vision.getPythonInput(SensorConfig.LLROBOT_IDX_HEADING_RAD), EPSILON);
        assertEquals(
                SensorConfig.LLROBOT_ALLIANCE_RED_SIGN,
                vision.getPythonInput(SensorConfig.LLROBOT_IDX_ALLIANCE_SIGN),
                EPSILON);

        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();
        assertEquals(EXPECTED_QUEUE_COUNT_THREE, vision.getPythonInputsQueueCount());

        robotState.pose.x = TEST_POSE_X_STEP_LARGE_M;
        for (int i = FIRST_INDEX; i < RATE_LIMIT_SUB_TICKS; i++) {
            vision.readSensors(TEST_DT_TEN_MS);
            vision.compute(TEST_DT_TEN_MS);
            vision.writeActuators();
        }
        assertEquals(EXPECTED_QUEUE_COUNT_THREE, vision.getPythonInputsQueueCount());

        vision.readSensors(TEST_DT_FIFTEEN_MS);
        vision.compute(TEST_DT_FIFTEEN_MS);
        vision.writeActuators();
        long countAfterPoseMove = vision.getPythonInputsQueueCount();
        assertEquals(EXPECTED_QUEUE_COUNT_THREE + EXPECTED_QUEUE_COUNT_ONE, countAfterPoseMove);

        robotState.pose.x = TEST_POSE_X_STEP_TINY_M;
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();
        assertEquals(countAfterPoseMove, vision.getPythonInputsQueueCount());

        robotState.pose.x = TEST_POSE_X_STEP_NEXT_M;
        vision.readSensors(TEST_DT_FIFTY_MS);
        vision.compute(TEST_DT_FIFTY_MS);
        vision.writeActuators();
        assertEquals(countAfterPoseMove + EXPECTED_QUEUE_COUNT_ONE, vision.getPythonInputsQueueCount());

        robotState.alliance = FieldConfig.Alliance.BLUE;
        vision.compute(TEST_DT_TEN_MS);
        assertEquals(
                SensorConfig.LLROBOT_ALLIANCE_BLUE_SIGN,
                vision.getPythonInput(SensorConfig.LLROBOT_IDX_ALLIANCE_SIGN),
                EPSILON);
        vision.writeActuators();
        assertEquals(countAfterPoseMove + EXPECTED_QUEUE_COUNT_TWO, vision.getPythonInputsQueueCount());

        vision.setAllianceFilterEnabled(false);
        assertEquals(
                SensorConfig.LLROBOT_ALLIANCE_UNFILTERED_SIGN,
                vision.getPythonInput(SensorConfig.LLROBOT_IDX_ALLIANCE_SIGN),
                EPSILON);
        vision.writeActuators();
        assertEquals(countAfterPoseMove + EXPECTED_QUEUE_COUNT_THREE, vision.getPythonInputsQueueCount());
    }

    @Test
    public void mt2ZeroPoseFallsBackToStandardBotposeInReadSensors() throws JSONException {
        RobotState robotState = new RobotState();
        CachedServo servo = createTestServo();

        Pose3D zeroMt2Pose = new Pose3D(
                new Position(DistanceUnit.METER, TEST_ZERO_VAL, TEST_ZERO_VAL, TEST_ZERO_VAL, ZERO_LONG),
                new YawPitchRollAngles(AngleUnit.RADIANS, TEST_ZERO_VAL, TEST_ZERO_VAL, TEST_ZERO_VAL, ZERO_LONG));
        Pose3D validMt1Pose = new Pose3D(
                new Position(DistanceUnit.METER, TEST_FALLBACK_POSE_X, TEST_FALLBACK_POSE_Y, TEST_ZERO_VAL, ZERO_LONG),
                new YawPitchRollAngles(AngleUnit.RADIANS, TEST_ZERO_VAL, TEST_ZERO_VAL, TEST_ZERO_VAL, ZERO_LONG));

        LLResultTypes.FiducialResult validRedUpFiducial = createTestFiducial(
                FieldConfig.RED_AUDIENCE_TAG_IDS[FIRST_INDEX],
                TEST_FALLBACK_TAG_AREA,
                null);

        LLResult fakeResult = new LLResult(new JSONObject()) {
            @Override
            public boolean isValid() {
                return true;
            }

            @Override
            public int getPipelineIndex() {
                return SensorConfig.LIMELIGHT_PIPELINE_APRILTAG;
            }

            @Override
            public long getControlHubTimeStampNanos() {
                return TEST_RESULT_TIMESTAMP_NS;
            }

            @Override
            public long getStaleness() {
                return TEST_VALID_STALENESS_MS;
            }

            @Override
            public double getCaptureLatency() {
                return TEST_VALID_LATENCY_MS;
            }

            @Override
            public double getTargetingLatency() {
                return TEST_ZERO_VAL;
            }

            @Override
            public double getParseLatency() {
                return TEST_ZERO_VAL;
            }

            @Override
            public int getBotposeTagCount() {
                return EXPECTED_ONE_INT;
            }

            @Override
            public double getBotposeAvgArea() {
                return TEST_FALLBACK_TAG_AREA;
            }

            @Override
            public double getBotposeAvgDist() {
                return TEST_FALLBACK_TAG_DIST;
            }

            @Override
            public List<LLResultTypes.FiducialResult> getFiducialResults() {
                return Collections.singletonList(validRedUpFiducial);
            }

            @Override
            public Pose3D getBotpose_MT2() {
                return zeroMt2Pose;
            }

            @Override
            public Pose3D getBotpose() {
                return validMt1Pose;
            }
        };

        Limelight3A fakeLimelight = new Limelight3A(
                EthernetOverUsbSerialNumber.fromIpAddress("127.0.0.1", "lo"),
                "fake",
                InetAddress.getLoopbackAddress()) {
            @Override
            public synchronized void setPollRateHz(int rateHz) {
                assertEquals(TEST_POLL_RATE_HZ, rateHz);
            }

            @Override
            public synchronized void start() {
            }

            @Override
            public synchronized void stop() {
            }

            @Override
            public boolean isConnected() {
                return true;
            }

            @Override
            public LLResult getLatestResult() {
                return fakeResult;
            }
        };

        VisionSubsystem vision = new VisionSubsystem(fakeLimelight, servo, robotState);
        try {
            vision.readSensors(TEST_DT_TEN_MS);
            assertTrue(robotState.visionMeasurementFresh);
            assertTrue(robotState.visionMeasurement.valid);
            assertEquals(
                    TEST_FALLBACK_POSE_X + FieldConfig.FIELD_HALF_METERS,
                    robotState.visionMeasurement.measuredFieldPose.x,
                    EPSILON);
            assertEquals(
                    TEST_FALLBACK_POSE_Y + FieldConfig.FIELD_HALF_METERS,
                    robotState.visionMeasurement.measuredFieldPose.y,
                    EPSILON);
        } finally {
            vision.stop();
        }
    }

    @Test
    public void fmapAssetHasOrthonormalThirtyDegreeTagMatricesForAllSixteenTags() throws IOException {
        File fmapFile = resolveAssetFile(FMAP_FILE_NAME);
        assertTrue(fmapFile.exists());
        String rawJson = new String(Files.readAllBytes(fmapFile.toPath()), StandardCharsets.UTF_8);
        JsonObject json = new Gson().fromJson(rawJson, JsonObject.class);
        assertNotNull(json);

        assertEquals(FieldConfig.FIELD_SIZE_METERS, json.get("fieldlength").getAsDouble(), EPSILON);
        assertEquals(FieldConfig.FIELD_SIZE_METERS, json.get("fieldwidth").getAsDouble(), EPSILON);

        JsonArray fiducials = json.getAsJsonArray("fiducials");
        assertNotNull(fiducials);
        assertEquals(FMAP_EXPECTED_TAG_COUNT, fiducials.size());

        double cos30 = Math.cos(Math.toRadians(FieldConfig.HIVE_TILT_ANGLE_DEG));
        double sin30 = Math.sin(Math.toRadians(FieldConfig.HIVE_TILT_ANGLE_DEG));
        boolean[] seen = new boolean[FMAP_EXPECTED_TAG_COUNT];
        Vec2d expectedPos = new Vec2d();

        for (int i = FIRST_INDEX; i < fiducials.size(); i++) {
            JsonObject fid = fiducials.get(i).getAsJsonObject();
            int tagId = fid.get("id").getAsInt();
            assertTrue(tagId >= FMAP_MIN_TAG_ID && tagId <= FMAP_MAX_TAG_ID);
            seen[tagId - FMAP_MIN_TAG_ID] = true;
            assertEquals(EXPECTED_FIDUCIAL_SIZE, fid.get("size").getAsDouble(), EPSILON);

            JsonArray m = fid.getAsJsonArray("transform");
            assertNotNull(m);
            assertEquals(FMAP_MATRIX_LENGTH, m.size());

            double c0x = m.get(IDX_M00).getAsDouble();
            double c0y = m.get(IDX_M10).getAsDouble();
            double c0z = m.get(IDX_M20).getAsDouble();
            double c1x = m.get(IDX_M01).getAsDouble();
            double c1y = m.get(IDX_M11).getAsDouble();
            double c1z = m.get(IDX_M21).getAsDouble();
            double c2x = m.get(IDX_M02).getAsDouble();
            double c2y = m.get(IDX_M12).getAsDouble();
            double c2z = m.get(IDX_M22).getAsDouble();

            assertEquals(EXPECTED_ONE_DOUBLE, c0x * c0x + c0y * c0y + c0z * c0z, EPSILON);
            assertEquals(EXPECTED_ONE_DOUBLE, c1x * c1x + c1y * c1y + c1z * c1z, EPSILON);
            assertEquals(EXPECTED_ONE_DOUBLE, c2x * c2x + c2y * c2y + c2z * c2z, EPSILON);
            assertEquals(EXPECTED_ZERO_DOUBLE, c0x * c1x + c0y * c1y + c0z * c1z, EPSILON);
            assertEquals(EXPECTED_ZERO_DOUBLE, c0x * c2x + c0y * c2y + c0z * c2z, EPSILON);
            assertEquals(EXPECTED_ZERO_DOUBLE, c1x * c2x + c1y * c2y + c1z * c2z, EPSILON);

            double det = c0x * (c1y * c2z - c1z * c2y)
                    - c1x * (c0y * c2z - c0z * c2y)
                    + c2x * (c0y * c1z - c0z * c1y);
            assertEquals(EXPECTED_ONE_DOUBLE, det, EPSILON);

            boolean isScoring = FieldConfig.classifyHiveTagCell(FieldConfig.Alliance.RED, tagId)
                    == FieldConfig.HiveCell.SCORING
                    || FieldConfig.classifyHiveTagCell(FieldConfig.Alliance.BLUE, tagId)
                    == FieldConfig.HiveCell.SCORING;
            assertEquals(EXPECTED_ZERO_DOUBLE, c0x, EPSILON);
            assertEquals(isScoring ? sin30 : -sin30, c0y, EPSILON);
            assertEquals(-cos30, c0z, EPSILON);
            assertEquals(isScoring ? EXPECTED_NEG_ONE_DOUBLE : EXPECTED_ONE_DOUBLE, c1x, EPSILON);
            assertEquals(EXPECTED_ZERO_DOUBLE, c1y, EPSILON);
            assertEquals(EXPECTED_ZERO_DOUBLE, c1z, EPSILON);
            assertEquals(EXPECTED_ZERO_DOUBLE, c2x, EPSILON);
            assertEquals(isScoring ? cos30 : -cos30, c2y, EPSILON);
            assertEquals(sin30, c2z, EPSILON);

            double tx = m.get(IDX_M03).getAsDouble();
            double ty = m.get(IDX_M13).getAsDouble();
            double tz = m.get(IDX_M23).getAsDouble();
            assertTrue(FieldConfig.getHiveTagFieldPositionInto(tagId, expectedPos));
            assertEquals(expectedPos.x - FieldConfig.HIVE_CENTER_X_M, tx, LOOSE_RECON_EPS);
            assertEquals(expectedPos.y - FieldConfig.HIVE_CENTER_Y_M, ty, LOOSE_RECON_EPS);
            assertEquals(FieldConfig.HIVE_TAG_UP_Z_M, tz, LOOSE_RECON_EPS);
        }

        for (int i = FIRST_INDEX; i < FMAP_EXPECTED_TAG_COUNT; i++) {
            assertTrue(seen[i]);
        }
    }

    @Test
    public void seesawAwareGatingRejectsDownCellAndOpposingAllianceTags() {
        RobotState redState = new RobotState();
        redState.resetForMatch(FieldConfig.Alliance.RED, FieldConfig.POSE_NUMBER_GARDEN, false);
        VisionSubsystem vision = new VisionSubsystem(
                (Limelight3A) null,
                createTestServo(),
                redState);

        assertFalse(vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_SCORING_TAG_IDS[FIRST_INDEX]));
        assertFalse(redState.visionMeasurementFresh);

        assertFalse(vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.BLUE_AUDIENCE_TAG_IDS[FIRST_INDEX]));
        assertFalse(vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.BLUE_SCORING_TAG_IDS[FIRST_INDEX]));

        assertTrue(vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_AUDIENCE_TAG_IDS[FIRST_INDEX]));
        assertTrue(redState.visionMeasurementFresh);

        redState.activeHiveCell = FieldConfig.HiveCell.SCORING;
        assertFalse(vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_AUDIENCE_TAG_IDS[FIRST_INDEX]));
        assertTrue(vision.processAprilTagObservation(
                TEST_RED_RAW_X,
                TEST_RED_RAW_Y,
                TEST_HEADING_ZERO,
                TEST_VALID_LATENCY_MS,
                TEST_VALID_STALENESS_MS,
                TEST_VALID_TAG_AREA,
                TEST_TAG_DIST_M,
                FieldConfig.RED_SCORING_TAG_IDS[FIRST_INDEX]));
    }

    @Test
    public void mixedFiducialsReconstructFromValidUpTagAndRejectOwnDownCellTags() throws JSONException {
        RobotState redState = new RobotState();
        redState.resetForMatch(FieldConfig.Alliance.RED, FieldConfig.POSE_NUMBER_GARDEN, false);
        redState.pose.set(TEST_RECON_ROBOT_X_M, TEST_RECON_ROBOT_Y_M, TEST_HEADING_ZERO);

        int upTagId = FieldConfig.RED_AUDIENCE_TAG_IDS[FIRST_INDEX];
        Vec2d tagFieldPos = new Vec2d();
        assertTrue(FieldConfig.getHiveTagFieldPositionInto(upTagId, tagFieldPos));

        double robotToTagFwd = tagFieldPos.x - TEST_RECON_ROBOT_X_M;
        double robotToTagLeft = tagFieldPos.y - TEST_RECON_ROBOT_Y_M;
        double camToTagFwd = robotToTagFwd - SensorConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_M;
        double camToTagLeft = robotToTagLeft - SensorConfig.LIMELIGHT_CAMERA_SIDEWAYS_OFFSET_M;
        double camToTagVertZ = FieldConfig.HIVE_TAG_UP_Z_M - SensorConfig.LIMELIGHT_CAMERA_HEIGHT_M;
        double pitchRad = Math.toRadians(SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG);
        double cx = -camToTagLeft;
        double cy = camToTagFwd * Math.sin(pitchRad) - camToTagVertZ * Math.cos(pitchRad);
        double cz = camToTagFwd * Math.cos(pitchRad) + camToTagVertZ * Math.sin(pitchRad);

        Pose3D upCamPose = new Pose3D(
                new Position(DistanceUnit.METER, cx, cy, cz, ZERO_LONG),
                new YawPitchRollAngles(AngleUnit.RADIANS, TEST_ZERO_VAL, TEST_ZERO_VAL, TEST_ZERO_VAL, ZERO_LONG));

        LLResultTypes.FiducialResult ownUpFid = createTestFiducial(upTagId, TEST_VALID_TAG_AREA, upCamPose);
        LLResultTypes.FiducialResult opposingFid = createTestFiducial(
                FieldConfig.BLUE_SCORING_TAG_IDS[FIRST_INDEX],
                TEST_VALID_TAG_AREA,
                upCamPose);
        LLResultTypes.FiducialResult ownDownFid = createTestFiducial(
                FieldConfig.RED_SCORING_TAG_IDS[FIRST_INDEX],
                TEST_VALID_TAG_AREA,
                upCamPose);

        Pose3D corruptedBotpose = new Pose3D(
                new Position(DistanceUnit.METER, TEST_BLUE_RAW_X, TEST_BLUE_RAW_Y, TEST_ZERO_VAL, ZERO_LONG),
                new YawPitchRollAngles(AngleUnit.RADIANS, TEST_ZERO_VAL, TEST_ZERO_VAL, TEST_ZERO_VAL, ZERO_LONG));

        LLResult[] currentResult = new LLResult[EXPECTED_ONE_INT];
        currentResult[FIRST_INDEX] = new LLResult(new JSONObject()) {
            @Override
            public boolean isValid() {
                return true;
            }

            @Override
            public int getPipelineIndex() {
                return SensorConfig.LIMELIGHT_PIPELINE_APRILTAG;
            }

            @Override
            public long getControlHubTimeStampNanos() {
                return TEST_RESULT_TIMESTAMP_NS;
            }

            @Override
            public long getStaleness() {
                return TEST_VALID_STALENESS_MS;
            }

            @Override
            public double getCaptureLatency() {
                return TEST_VALID_LATENCY_MS;
            }

            @Override
            public int getBotposeTagCount() {
                return EXPECTED_TWO_INT;
            }

            @Override
            public double getBotposeAvgArea() {
                return TEST_VALID_TAG_AREA;
            }

            @Override
            public double getBotposeAvgDist() {
                return TEST_TAG_DIST_M;
            }

            @Override
            public List<LLResultTypes.FiducialResult> getFiducialResults() {
                return Arrays.asList(ownUpFid, opposingFid);
            }

            @Override
            public Pose3D getBotpose_MT2() {
                return corruptedBotpose;
            }
        };

        Limelight3A fakeLimelight = new Limelight3A(
                EthernetOverUsbSerialNumber.fromIpAddress("127.0.0.1", "lo"),
                "fake",
                InetAddress.getLoopbackAddress()) {
            @Override
            public synchronized void setPollRateHz(int rateHz) {
            }

            @Override
            public synchronized void start() {
            }

            @Override
            public synchronized void stop() {
            }

            @Override
            public boolean isConnected() {
                return true;
            }

            @Override
            public LLResult getLatestResult() {
                return currentResult[FIRST_INDEX];
            }
        };

        VisionSubsystem vision = new VisionSubsystem(
                fakeLimelight,
                createTestServo(),
                redState);
        try {
            vision.readSensors(TEST_DT_TEN_MS);
            assertTrue(redState.visionMeasurementFresh);
            assertTrue(redState.visionMeasurement.valid);
            assertEquals(EXPECTED_ONE_INT, redState.visionMeasurement.tagCount);
            assertEquals(TEST_RECON_ROBOT_X_M, redState.visionMeasurement.measuredFieldPose.x, LOOSE_RECON_EPS);
            assertEquals(TEST_RECON_ROBOT_Y_M, redState.visionMeasurement.measuredFieldPose.y, LOOSE_RECON_EPS);
            assertFalse(vision.isHiveCellConfirmedUp(FieldConfig.HiveCell.AUDIENCE));

            currentResult[FIRST_INDEX] = new LLResult(new JSONObject()) {
                @Override
                public boolean isValid() {
                    return true;
                }

                @Override
                public int getPipelineIndex() {
                    return SensorConfig.LIMELIGHT_PIPELINE_APRILTAG;
                }

                @Override
                public long getControlHubTimeStampNanos() {
                    return SECOND_RESULT_TIMESTAMP_NS;
                }

                @Override
                public long getStaleness() {
                    return TEST_VALID_STALENESS_MS;
                }

                @Override
                public double getCaptureLatency() {
                    return TEST_VALID_LATENCY_MS;
                }

                @Override
                public int getBotposeTagCount() {
                    return EXPECTED_TWO_INT;
                }

                @Override
                public double getBotposeAvgArea() {
                    return TEST_VALID_TAG_AREA;
                }

                @Override
                public double getBotposeAvgDist() {
                    return TEST_TAG_DIST_M;
                }

                @Override
                public List<LLResultTypes.FiducialResult> getFiducialResults() {
                    return Arrays.asList(ownUpFid, opposingFid);
                }

                @Override
                public Pose3D getBotpose_MT2() {
                    return corruptedBotpose;
                }
            };
            vision.readSensors(TEST_DT_TEN_MS);
            assertTrue(vision.isHiveCellConfirmedUp(FieldConfig.HiveCell.AUDIENCE));

            currentResult[FIRST_INDEX] = new LLResult(new JSONObject()) {
                @Override
                public boolean isValid() {
                    return true;
                }

                @Override
                public int getPipelineIndex() {
                    return SensorConfig.LIMELIGHT_PIPELINE_APRILTAG;
                }

                @Override
                public long getControlHubTimeStampNanos() {
                    return THIRD_RESULT_TIMESTAMP_NS;
                }

                @Override
                public long getStaleness() {
                    return TEST_VALID_STALENESS_MS;
                }

                @Override
                public double getCaptureLatency() {
                    return TEST_VALID_LATENCY_MS;
                }

                @Override
                public int getBotposeTagCount() {
                    return EXPECTED_ONE_INT;
                }

                @Override
                public List<LLResultTypes.FiducialResult> getFiducialResults() {
                    return Collections.singletonList(ownDownFid);
                }

                @Override
                public Pose3D getBotpose_MT2() {
                    return corruptedBotpose;
                }
            };

            vision.readSensors(TEST_DT_TEN_MS);
            assertFalse(redState.visionMeasurementFresh);
            assertFalse(redState.visionMeasurement.valid);
        } finally {
            vision.stop();
        }
    }

    private static LLResultTypes.FiducialResult createTestFiducial(
            int fiducialId,
            double area,
            Pose3D camPose) throws JSONException {
        return new LLResultTypes.FiducialResult(new JSONObject()) {
            @Override
            public int getFiducialId() {
                return fiducialId;
            }

            @Override
            public double getTargetArea() {
                return area;
            }

            @Override
            public Pose3D getTargetPoseCameraSpace() {
                return camPose;
            }
        };
    }

    private static final long ZERO_LONG = 0L;

    private static CachedServo createTestServo() {
        return new CachedServo(
                null,
                SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_REVERSED);
    }

    private static File resolveAssetFile(String fileName) {
        File localCandidate = new File(ASSETS_DIR_LOCAL, fileName);
        if (localCandidate.exists()) {
            return localCandidate;
        }
        File rootCandidate = new File(ASSETS_DIR_ROOT, fileName);
        assertNotNull(rootCandidate);
        return rootCandidate;
    }
}
