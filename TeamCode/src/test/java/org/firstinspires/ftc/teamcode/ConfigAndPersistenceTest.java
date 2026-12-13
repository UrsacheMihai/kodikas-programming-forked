package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.google.gson.Gson;
import com.google.gson.JsonObject;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Proxy;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.HashSet;
import java.util.Set;
import org.firstinspires.ftc.teamcode.config.CalibrationDumpWriter;
import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.HardwarePorts;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.MatchSession;
import org.firstinspires.ftc.teamcode.config.PursuitConfig;
import org.firstinspires.ftc.teamcode.config.SensorConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;
import org.kodikas.ftclib.ballistics.BallisticProfile;
import org.kodikas.ftclib.kodipursuit.PathConstraints;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

public class ConfigAndPersistenceTest {

    private static final double EPS = 1.0e-6;
    private static final double LOOSE_EPS = 1.0e-4;
    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final int TWO_INT = 2;
    private static final int THREE_INT = 3;
    private static final int EXPECTED_SESSION_KEY_COUNT = 3;
    private static final int EXPECTED_FIRST_HIVE_TIP_THRESHOLD = 3;
    private static final int EXPECTED_SUBSEQUENT_HIVE_TIP_THRESHOLD = 8;
    private static final int EXPECTED_PORT_COUNT = 15;
    private static final double EXPECTED_CHASSIS_WIDTH_MM = 292.00;
    private static final double EXPECTED_C1_MM = 375.59;
    private static final double EXPECTED_C3_MM = 460.59;
    private static final double EXPECTED_C2_MM = 472.32;
    private static final double EXPECTED_LATERAL_MULT = 1.12;
    private static final double EXPECTED_KS_STATIC = 0.04;
    private static final double EXPECTED_TURRET_SERVO_MAX_DEG = 350.0;
    private static final double EXPECTED_SYMMETRIC_HALF_DIVISOR = 2.0;
    private static final double EXPECTED_TURRET_GEAR_RATIO = 2.75;
    private static final double EXPECTED_HARD_STOP_DEG =
            EXPECTED_TURRET_SERVO_MAX_DEG
                    / (EXPECTED_SYMMETRIC_HALF_DIVISOR * EXPECTED_TURRET_GEAR_RATIO);
    private static final double EXPECTED_LUT_KNOT_0_DIST_M = 0.75;
    private static final double EXPECTED_TRANSFER_REVERSE_POWER = 0.85;
    private static final double EXPECTED_OUTTAKE_REVERSE_POWER = 0.85;
    private static final double EXPECTED_REVERSE_EMPTY_ALL_CLEAR_SEC = 1.00;
    private static final double EXTREME_LOW_DIST_M = 0.25;
    private static final double EXTREME_HIGH_DIST_M = 6.00;
    private static final double EXPECTED_TRANSFER_CLEAR_M = 0.52;
    private static final double TEST_POSE_X_M = 1.42;
    private static final double TEST_POSE_Y_M = 2.18;
    private static final double TEST_POSE_HEADING_RAD = 0.75;
    private static final double OUTSIDE_FIELD_COORD_M = 5.0;
    private static final int INVALID_TAG_ID = 99;
    private static final int RED_AUDIENCE_TAG_SAMPLE = 34;
    private static final int RED_SCORING_TAG_SAMPLE = 31;
    private static final int BLUE_AUDIENCE_TAG_SAMPLE = 40;
    private static final int BLUE_SCORING_TAG_SAMPLE = 45;
    private static final double EXPECTED_FIELD_SIZE_M = 3.5857;
    private static final double EXPECTED_RED_HIVE_X_M = 1.4690;
    private static final double EXPECTED_BLUE_HIVE_X_M = 2.1167;
    private static final double EXPECTED_AUDIENCE_Y_M = 1.36985;
    private static final double EXPECTED_SCORING_Y_M = 2.21585;
    private static final double EXPECTED_APPROACH_MAX_VEL = 0.85;
    private static final double EXPECTED_DEFAULT_MAX_VEL = 1.85;
    private static final int EXPECTED_HIVE_CELL_COUNT = 2;
    private static final int EXPECTED_FLOWER_POLLEN_COUNT = 4;
    private static final int EXPECTED_GARDEN_POLLEN_COUNT = 4;
    private static final int EXPECTED_HIVE_NECTAR_COUNT = 3;
    private static final int EXPECTED_ALLIANCE_AREA_NECTAR_COUNT = 5;
    private static final double EXPECTED_GARDEN_WIDTH_M = 0.5887;
    private static final double EXPECTED_GARDEN_DEPTH_M = 0.0508;
    private static final double EXPECTED_LOADING_ZONE_WIDTH_M = 0.5764;
    private static final double EXPECTED_LOADING_ZONE_DEPTH_M = 0.2794;
    private static final double EXPECTED_HIVE_WIDTH_M = 1.2562;
    private static final double EXPECTED_HIVE_DEPTH_M = 0.9894;
    private static final double EXPECTED_HIVE_OPENING_CENTER_Z_M = 1.4737;
    private static final double EXPECTED_APRILTAG_SIZE_M = 0.08255;
    private static final double EXPECTED_POLLEN_DIAMETER_M = 0.07112;
    private static final double EXPECTED_NECTAR_DIAMETER_M = 0.09195;
    private static final double EXPECTED_HIVE_TAG_OFFSET_X_INNER_M = 0.15875;
    private static final double EXPECTED_HIVE_TAG_UP_Y_OFFSET_M = 0.33278;
    private static final double EXPECTED_FLOWER_RED_AUDIENCE_X_M = 0.06464;
    private static final double EXPECTED_RED_LOADING_ZONE_Y_M = 2.6883;
    private static final double EXPECTED_HIVE_CELL_WIDTH_M = 0.5080;
    private static final double EXPECTED_HIVE_CELL_DEPTH_M = 0.3058;
    private static final double EXPECTED_HIVE_CELL_SEP_M = 0.4785;
    private static final double EXPECTED_START_POSE_X_M = 0.187795;
    private static final double EXPECTED_START_POSE_2_Y_M = 2.1336;
    private static final double HALF = 0.5;
    private static final double ZERO_DOUBLE = 0.0;
    private static final double ONE_DOUBLE = 1.0;
    private static final double NEG_ONE_DOUBLE = -1.0;
    private static final double TEST_TINY_POWER = 5.0e-5;
    private static final double TEST_POS_HALF_POWER = 0.50;
    private static final double TEST_NEG_QUARTER_POWER = -0.25;
    private static final double TEST_OVERDRIVE_POWER = 1.50;
    private static final double EXPECTED_CANOPY_MIN_X = 1.08475;
    private static final double EXPECTED_CANOPY_MAX_X = 2.50095;
    private static final double EXPECTED_CANOPY_MIN_Y = 1.21815;
    private static final double EXPECTED_CANOPY_MAX_Y = 2.36755;
    private static final double CANOPY_MARGIN_EPS = 0.001;
    private static final double DUMP_TEST_FWD_MM = -81.25;
    private static final double DUMP_TEST_CAM_HEIGHT_M = 0.295;
    private static final double DUMP_TEST_H_MIN = 15.5;
    private static final double DUMP_TEST_PLOW_LIFTED = 0.718;
    private static final double EXPECTED_PLOW_MIN_LIMIT = 0.020;
    private static final double EXPECTED_PLOW_MAX_LIMIT = 0.980;
    private static final double EXPECTED_PLOW_LIFTED_POS = 0.285;
    private static final double EXPECTED_PLOW_DEPLOYED_POS = 0.565;
    private static final double EXPECTED_PLOW_STOWED_US = 1070.0;
    private static final double EXPECTED_PLOW_DEPLOYED_US = 1630.0;
    private static final double EXPECTED_VISION_MAX_OMEGA_DEG_PER_SEC = 60.0;

    private static final String EXPECTED_DEFAULT_DUMP_PATH = "/sdcard/config/calibration_dump.txt";
    private static final String EXPECTED_DEFAULT_SESSION_PATH = "/sdcard/config/match_state.json";
    private static final String PULL_PS1_ROOT = "pull_calibration.ps1";
    private static final String PULL_PS1_PARENT = "../pull_calibration.ps1";
    private static final String PULL_BAT_ROOT = "pull_calibration.bat";
    private static final String PULL_BAT_PARENT = "../pull_calibration.bat";

    @Rule
    public TemporaryFolder tempFolder = new TemporaryFolder();

    @Test
    public void verifyHardwarePortsAreCompleteUniqueAndResolveCaseInsensitively() {
        assertEquals(EXPECTED_PORT_COUNT, HardwarePorts.PORT_COUNT);
        assertEquals(EXPECTED_PORT_COUNT, HardwarePorts.ALL_PORTS.length);
        Set<String> unique = new HashSet<>();
        for (int i = ZERO_INT; i < HardwarePorts.ALL_PORTS.length; i++) {
            assertTrue(unique.add(HardwarePorts.ALL_PORTS[i]));
        }
        assertEquals(EXPECTED_PORT_COUNT, unique.size());
        assertEquals(ZERO_INT, HardwarePorts.CONTROL_HUB_BR_MOTOR_PORT);
        assertEquals(ONE_INT, HardwarePorts.CONTROL_HUB_BL_MOTOR_PORT);
        assertEquals(TWO_INT, HardwarePorts.CONTROL_HUB_FL_MOTOR_PORT);
        assertEquals(THREE_INT, HardwarePorts.CONTROL_HUB_FR_MOTOR_PORT);

        DcMotorEx mockFl = createMockDcMotorEx();
        DcMotorEx mockFr = createMockDcMotorEx();
        java.util.Map<String, DcMotorEx> namedMap = new java.util.LinkedHashMap<>();
        namedMap.put("flmotor", mockFl);
        namedMap.put("  fRmOtOr  ", mockFr);

        assertSame(mockFl, HardwarePorts.resolveFromNamedMap(namedMap, HardwarePorts.FL_MOTOR));
        assertSame(mockFr, HardwarePorts.resolveFromNamedMap(namedMap, HardwarePorts.FR_MOTOR));
        assertNull(HardwarePorts.resolveFromNamedMap(namedMap, HardwarePorts.BL_MOTOR));
        assertNull(HardwarePorts.resolveDevice(null, DcMotorEx.class, HardwarePorts.FL_MOTOR));
    }

    @Test
    public void verifyChassisAndTurretAndIntakeConstantsAndStaticFeedforward() {
        assertEquals(EXPECTED_CHASSIS_WIDTH_MM, ChassisConfig.CHASSIS_WIDTH_MM, EPS);
        assertEquals(EXPECTED_C1_MM, ChassisConfig.LENGTH_C1_RETRACTED_MM, EPS);
        assertEquals(EXPECTED_C3_MM, ChassisConfig.LENGTH_C3_PLOW_DEPLOYED_TURRET_REST_MM, EPS);
        assertEquals(EXPECTED_C2_MM, ChassisConfig.LENGTH_C2_PLOW_DEPLOYED_TURRET_ROTATED_MM, EPS);
        assertEquals(
                EXPECTED_C2_MM - EXPECTED_C3_MM,
                ChassisConfig.HOOD_REAR_OVERHANG_MM,
                EPS);
        assertEquals(EXPECTED_LATERAL_MULT, ChassisConfig.LATERAL_MULTIPLIER, EPS);
        assertEquals(EXPECTED_KS_STATIC, ChassisConfig.DRIVETRAIN_KS_STATIC, EPS);
        assertTrue(ChassisConfig.HAS_EXTERNAL_SERVO_POWER_INJECTOR);

        assertEquals(ZERO_DOUBLE, ChassisConfig.applyStaticFeedforward(ZERO_DOUBLE), EPS);
        assertEquals(ZERO_DOUBLE, ChassisConfig.applyStaticFeedforward(TEST_TINY_POWER), EPS);
        assertEquals(ZERO_DOUBLE, ChassisConfig.applyStaticFeedforward(-TEST_TINY_POWER), EPS);
        assertEquals(ZERO_DOUBLE, ChassisConfig.applyStaticFeedforward(Double.NaN), EPS);
        double expectedPosHalf = EXPECTED_KS_STATIC
                + (ONE_DOUBLE - EXPECTED_KS_STATIC) * TEST_POS_HALF_POWER;
        assertEquals(
                expectedPosHalf,
                ChassisConfig.applyStaticFeedforward(TEST_POS_HALF_POWER),
                EPS);
        double expectedNegQuarter = -(EXPECTED_KS_STATIC
                + (ONE_DOUBLE - EXPECTED_KS_STATIC) * Math.abs(TEST_NEG_QUARTER_POWER));
        assertEquals(
                expectedNegQuarter,
                ChassisConfig.applyStaticFeedforward(TEST_NEG_QUARTER_POWER),
                EPS);
        assertEquals(ONE_DOUBLE, ChassisConfig.applyStaticFeedforward(ONE_DOUBLE), EPS);
        assertEquals(NEG_ONE_DOUBLE, ChassisConfig.applyStaticFeedforward(NEG_ONE_DOUBLE), EPS);
        assertEquals(ONE_DOUBLE, ChassisConfig.applyStaticFeedforward(TEST_OVERDRIVE_POWER), EPS);

        assertEquals(EXPECTED_HARD_STOP_DEG, TurretConfig.TURRET_PHYSICAL_HARD_STOP_DEG, LOOSE_EPS);
        assertEquals(EXPECTED_LUT_KNOT_0_DIST_M, TurretConfig.DEFAULT_LUT_DISTANCES_M[ZERO_INT], EPS);
        BallisticProfile profile = TurretConfig.createDefaultBallisticProfile();
        double lowPitch = profile.evaluateHoodPitch(EXTREME_LOW_DIST_M);
        double highPitch = profile.evaluateHoodPitch(EXTREME_HIGH_DIST_M);
        assertTrue(lowPitch >= TurretConfig.HOOD_MIN_CLAMP - EPS);
        assertTrue(highPitch <= TurretConfig.HOOD_MAX_CLAMP + EPS);

        assertEquals(EXPECTED_TRANSFER_CLEAR_M, IntakeConfig.L_TRANSFER_CLEAR_M, EPS);
        assertEquals(EXPECTED_TRANSFER_REVERSE_POWER, IntakeConfig.TRANSFER_REVERSE_POWER, EPS);
        assertEquals(EXPECTED_OUTTAKE_REVERSE_POWER, IntakeConfig.OUTTAKE_REVERSE_POWER, EPS);
        assertEquals(
                EXPECTED_REVERSE_EMPTY_ALL_CLEAR_SEC,
                IntakeConfig.REVERSE_EMPTY_ALL_CLEAR_SEC,
                EPS);

        assertEquals(DcMotorSimple.Direction.FORWARD, ChassisConfig.FL_DIRECTION);
        assertEquals(DcMotorSimple.Direction.REVERSE, ChassisConfig.FR_DIRECTION);
        assertEquals(DcMotorSimple.Direction.FORWARD, ChassisConfig.BL_DIRECTION);
        assertEquals(DcMotorSimple.Direction.REVERSE, ChassisConfig.BR_DIRECTION);
        assertTrue(ChassisConfig.SWAP_FRONT_BACK_DRIVE_PORTS);
        assertEquals(
                HardwarePorts.BL_MOTOR,
                ChassisConfig.resolveDriveMotorPort(HardwarePorts.FL_MOTOR));
        assertEquals(
                HardwarePorts.FL_MOTOR,
                ChassisConfig.resolveDriveMotorPort(HardwarePorts.BL_MOTOR));
        assertEquals(
                HardwarePorts.BR_MOTOR,
                ChassisConfig.resolveDriveMotorPort(HardwarePorts.FR_MOTOR));
        assertEquals(
                HardwarePorts.FR_MOTOR,
                ChassisConfig.resolveDriveMotorPort(HardwarePorts.BR_MOTOR));
        assertEquals(
                HardwarePorts.BL_MOTOR,
                ChassisConfig.resolveDriveMotorPort("flmotor", true));
        assertEquals(
                HardwarePorts.FL_MOTOR,
                ChassisConfig.resolveDriveMotorPort(HardwarePorts.FL_MOTOR, false));
        assertEquals(
                HardwarePorts.TRANSFER_MOTOR,
                ChassisConfig.resolveDriveMotorPort(HardwarePorts.TRANSFER_MOTOR, true));
        assertNull(ChassisConfig.resolveDriveMotorPort(null, true));

        assertEquals(DcMotorSimple.Direction.FORWARD, TurretConfig.L_TURRET_DIRECTION);
        assertEquals(DcMotorSimple.Direction.FORWARD, TurretConfig.R_TURRET_DIRECTION);

        assertEquals(DcMotorSimple.Direction.REVERSE, IntakeConfig.TRANSFER_DIRECTION);
        assertFalse(IntakeConfig.PLOW_REVERSED);
        assertEquals(EXPECTED_PLOW_MIN_LIMIT, IntakeConfig.PLOW_MIN_LIMIT, EPS);
        assertEquals(EXPECTED_PLOW_MAX_LIMIT, IntakeConfig.PLOW_MAX_LIMIT, EPS);
        assertEquals(EXPECTED_PLOW_LIFTED_POS, IntakeConfig.PLOW_LIFTED_POSITION, EPS);
        assertEquals(EXPECTED_PLOW_DEPLOYED_POS, IntakeConfig.PLOW_DEPLOYED_POSITION, EPS);
        assertEquals(EXPECTED_PLOW_STOWED_US, IntakeConfig.PLOW_STOWED_US, EPS);
        assertEquals(EXPECTED_PLOW_DEPLOYED_US, IntakeConfig.PLOW_DEPLOYED_US, EPS);
    }

    @Test
    public void verifyPullCalibrationScriptsExistWithWifiAndUsbAdbWorkflow() throws IOException {
        File ps1File = new File(PULL_PS1_ROOT);
        if (!ps1File.isFile()) {
            ps1File = new File(PULL_PS1_PARENT);
        }
        File batFile = new File(PULL_BAT_ROOT);
        if (!batFile.isFile()) {
            batFile = new File(PULL_BAT_PARENT);
        }
        assertTrue(ps1File.isFile());
        assertTrue(batFile.isFile());

        String ps1Text = new String(Files.readAllBytes(ps1File.toPath()), StandardCharsets.UTF_8);
        assertTrue(ps1Text.contains("192.168.43.1:5555"));
        assertTrue(ps1Text.contains(CalibrationDumpWriter.DEFAULT_DUMP_PATH));
        assertTrue(ps1Text.contains("c:\\kodi\\sdcard\\config"));
        assertTrue(ps1Text.contains("adb.exe"));
        assertTrue(ps1Text.contains("NoOpenNotepad"));
        assertTrue(ps1Text.contains("notepad.exe"));

        String batText = new String(Files.readAllBytes(batFile.toPath()), StandardCharsets.UTF_8);
        assertTrue(batText.contains("pull_calibration.ps1"));
    }

    @Test
    public void verifySensorDatumPitchMathFieldGeometryAndHiveCanopyBounds() {
        double datumNorm = SensorConfig.pitchDegToServoNormalized(
                SensorConfig.LIMELIGHT_SERVO_DATUM_OFFSET_DEG,
                SensorConfig.LIMELIGHT_SERVO_DATUM_OFFSET_DEG,
                SensorConfig.LIMELIGHT_SERVO_SPAN_DEG,
                SensorConfig.LIMELIGHT_SERVO_DIRECTION_SIGN);
        assertEquals(SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED, datumNorm, EPS);

        double upNorm = SensorConfig.pitchDegToServoNormalized(
                SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG,
                SensorConfig.LIMELIGHT_SERVO_DATUM_OFFSET_DEG,
                SensorConfig.LIMELIGHT_SERVO_SPAN_DEG,
                SensorConfig.LIMELIGHT_SERVO_DIRECTION_SIGN);
        double upDeg = SensorConfig.servoNormalizedToPitchDeg(
                upNorm,
                SensorConfig.LIMELIGHT_SERVO_DATUM_OFFSET_DEG,
                SensorConfig.LIMELIGHT_SERVO_SPAN_DEG,
                SensorConfig.LIMELIGHT_SERVO_DIRECTION_SIGN);
        assertEquals(SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG, upDeg, EPS);

        double downNorm = SensorConfig.pitchDegToServoNormalized(
                SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG,
                SensorConfig.LIMELIGHT_SERVO_DATUM_OFFSET_DEG,
                SensorConfig.LIMELIGHT_SERVO_SPAN_DEG,
                SensorConfig.LIMELIGHT_SERVO_DIRECTION_SIGN);
        double downDeg = SensorConfig.servoNormalizedToPitchDeg(
                downNorm,
                SensorConfig.LIMELIGHT_SERVO_DATUM_OFFSET_DEG,
                SensorConfig.LIMELIGHT_SERVO_SPAN_DEG,
                SensorConfig.LIMELIGHT_SERVO_DIRECTION_SIGN);
        assertEquals(SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG, downDeg, EPS);

        assertEquals(EXPECTED_CANOPY_MIN_X, FieldConfig.HIVE_CANOPY_MIN_X_M, LOOSE_EPS);
        assertEquals(EXPECTED_CANOPY_MAX_X, FieldConfig.HIVE_CANOPY_MAX_X_M, LOOSE_EPS);
        assertEquals(EXPECTED_CANOPY_MIN_Y, FieldConfig.HIVE_CANOPY_MIN_Y_M, LOOSE_EPS);
        assertEquals(EXPECTED_CANOPY_MAX_Y, FieldConfig.HIVE_CANOPY_MAX_Y_M, LOOSE_EPS);
        assertTrue(FieldConfig.isUnderHiveCanopy(
                FieldConfig.HIVE_CENTER_X_M,
                FieldConfig.HIVE_CENTER_Y_M));
        assertTrue(FieldConfig.isUnderHiveCanopy(EXPECTED_CANOPY_MIN_X, EXPECTED_CANOPY_MIN_Y));
        assertTrue(FieldConfig.isUnderHiveCanopy(EXPECTED_CANOPY_MAX_X, EXPECTED_CANOPY_MAX_Y));
        assertFalse(FieldConfig.isUnderHiveCanopy(
                EXPECTED_CANOPY_MIN_X - CANOPY_MARGIN_EPS,
                FieldConfig.HIVE_CENTER_Y_M));
        assertFalse(FieldConfig.isUnderHiveCanopy(
                EXPECTED_CANOPY_MAX_X + CANOPY_MARGIN_EPS,
                FieldConfig.HIVE_CENTER_Y_M));
        assertFalse(FieldConfig.isUnderHiveCanopy(
                FieldConfig.HIVE_CENTER_X_M,
                EXPECTED_CANOPY_MIN_Y - CANOPY_MARGIN_EPS));
        assertFalse(FieldConfig.isUnderHiveCanopy(
                FieldConfig.HIVE_CENTER_X_M,
                EXPECTED_CANOPY_MAX_Y + CANOPY_MARGIN_EPS));
        assertFalse(FieldConfig.isUnderHiveCanopy(Double.NaN, FieldConfig.HIVE_CENTER_Y_M));

        assertEquals(
                FieldConfig.HiveCell.AUDIENCE,
                FieldConfig.classifyHiveTagCell(FieldConfig.Alliance.RED, RED_AUDIENCE_TAG_SAMPLE));
        assertEquals(
                FieldConfig.HiveCell.SCORING,
                FieldConfig.classifyHiveTagCell(FieldConfig.Alliance.RED, RED_SCORING_TAG_SAMPLE));
        assertEquals(
                FieldConfig.HiveCell.AUDIENCE,
                FieldConfig.classifyHiveTagCell(FieldConfig.Alliance.BLUE, BLUE_AUDIENCE_TAG_SAMPLE));
        assertEquals(
                FieldConfig.HiveCell.SCORING,
                FieldConfig.classifyHiveTagCell(FieldConfig.Alliance.BLUE, BLUE_SCORING_TAG_SAMPLE));
        assertNull(FieldConfig.classifyHiveTagCell(FieldConfig.Alliance.RED, INVALID_TAG_ID));

        Vec2d target = new Vec2d();
        FieldConfig.getHiveTargetInto(FieldConfig.Alliance.RED, FieldConfig.HiveCell.AUDIENCE, target);
        assertEquals(EXPECTED_RED_HIVE_X_M, target.x, EPS);
        assertEquals(EXPECTED_AUDIENCE_Y_M, target.y, EPS);

        FieldConfig.getHiveTargetInto(FieldConfig.Alliance.BLUE, FieldConfig.HiveCell.SCORING, target);
        assertEquals(EXPECTED_BLUE_HIVE_X_M, target.x, EPS);
        assertEquals(EXPECTED_SCORING_Y_M, target.y, EPS);

        Pose2d redStart = new Pose2d();
        Pose2d blueStart = new Pose2d();
        FieldConfig.getStartingPoseInto(FieldConfig.Alliance.RED, FieldConfig.POSE_NUMBER_GARDEN, redStart);
        FieldConfig.getStartingPoseInto(FieldConfig.Alliance.BLUE, FieldConfig.POSE_NUMBER_GARDEN, blueStart);
        assertEquals(EXPECTED_FIELD_SIZE_M - redStart.x, blueStart.x, EPS);
        assertEquals(EXPECTED_FIELD_SIZE_M - redStart.y, blueStart.y, EPS);
        assertEquals(Math.PI, Math.abs(blueStart.heading), EPS);

        assertTrue(FieldConfig.isInsideFieldBounds(redStart.x, redStart.y));
        assertFalse(FieldConfig.isInsideFieldBounds(OUTSIDE_FIELD_COORD_M, OUTSIDE_FIELD_COORD_M));

        assertEquals(EXPECTED_HIVE_CELL_COUNT, FieldConfig.HiveCell.values().length);
        assertEquals(EXPECTED_FLOWER_POLLEN_COUNT, FieldConfig.FLOWER_STAGED_POLLEN_COUNT);
        assertEquals(EXPECTED_GARDEN_POLLEN_COUNT, FieldConfig.GARDEN_STAGED_POLLEN_COUNT);
        assertEquals(EXPECTED_HIVE_NECTAR_COUNT, FieldConfig.HIVE_CELL_INITIAL_NECTAR_COUNT);
        assertEquals(EXPECTED_FIRST_HIVE_TIP_THRESHOLD, FieldConfig.FIRST_HIVE_TIP_POLLEN_THRESHOLD);
        assertEquals(
                EXPECTED_SUBSEQUENT_HIVE_TIP_THRESHOLD,
                FieldConfig.SUBSEQUENT_HIVE_TIP_POLLEN_THRESHOLD);
        assertEquals(
                EXPECTED_SUBSEQUENT_HIVE_TIP_THRESHOLD,
                FieldConfig.HIVE_TIP_THRESHOLD);
        assertEquals(
                EXPECTED_FIRST_HIVE_TIP_THRESHOLD,
                FieldConfig.getHiveTipPollenThreshold(ZERO_INT));
        assertEquals(
                EXPECTED_SUBSEQUENT_HIVE_TIP_THRESHOLD,
                FieldConfig.getHiveTipPollenThreshold(ONE_INT));
        assertEquals(EXPECTED_ALLIANCE_AREA_NECTAR_COUNT, FieldConfig.ALLIANCE_AREA_INITIAL_NECTAR_COUNT);
        assertEquals(EXPECTED_GARDEN_WIDTH_M, FieldConfig.GARDEN_WIDTH_M, EPS);
        assertEquals(EXPECTED_GARDEN_DEPTH_M, FieldConfig.GARDEN_DEPTH_M, EPS);
        assertEquals(EXPECTED_LOADING_ZONE_WIDTH_M, FieldConfig.LOADING_ZONE_WIDTH_M, EPS);
        assertEquals(EXPECTED_LOADING_ZONE_DEPTH_M, FieldConfig.LOADING_ZONE_DEPTH_M, EPS);
        assertEquals(EXPECTED_HIVE_WIDTH_M, FieldConfig.HIVE_WIDTH_M, EPS);
        assertEquals(EXPECTED_HIVE_DEPTH_M, FieldConfig.HIVE_DEPTH_M, EPS);
        double expectedKeepoutSpanX =
                EXPECTED_HIVE_WIDTH_M + FieldConfig.HIVE_KEEPOUT_MARGIN_M / HALF;
        double expectedKeepoutSpanY =
                EXPECTED_HIVE_DEPTH_M + FieldConfig.HIVE_KEEPOUT_MARGIN_M / HALF;
        assertEquals(
                expectedKeepoutSpanX,
                FieldConfig.HIVE_KEEPOUT_MAX_X_M - FieldConfig.HIVE_KEEPOUT_MIN_X_M,
                EPS);
        assertEquals(
                expectedKeepoutSpanY,
                FieldConfig.HIVE_KEEPOUT_MAX_Y_M - FieldConfig.HIVE_KEEPOUT_MIN_Y_M,
                EPS);
        assertEquals(EXPECTED_HIVE_CELL_WIDTH_M, FieldConfig.HIVE_CELL_WIDTH_M, EPS);
        assertEquals(EXPECTED_HIVE_CELL_DEPTH_M, FieldConfig.HIVE_CELL_DEPTH_M, EPS);
        assertEquals(EXPECTED_HIVE_CELL_SEP_M, FieldConfig.HIVE_CELL_SEPARATION_M, EPS);
        assertEquals(EXPECTED_HIVE_OPENING_CENTER_Z_M, FieldConfig.HIVE_OPENING_CENTER_Z_M, EPS);
        assertEquals(EXPECTED_APRILTAG_SIZE_M, FieldConfig.APRILTAG_SIZE_M, EPS);
        assertEquals(EXPECTED_POLLEN_DIAMETER_M, FieldConfig.POLLEN_DIAMETER_M, EPS);
        assertEquals(EXPECTED_NECTAR_DIAMETER_M, FieldConfig.NECTAR_DIAMETER_M, EPS);
        assertEquals(EXPECTED_HIVE_TAG_OFFSET_X_INNER_M, FieldConfig.HIVE_TAG_OFFSET_X_INNER_M, EPS);
        assertEquals(EXPECTED_HIVE_TAG_UP_Y_OFFSET_M, FieldConfig.HIVE_TAG_UP_Y_OFFSET_M, EPS);
        assertEquals(EXPECTED_FLOWER_RED_AUDIENCE_X_M, FieldConfig.FLOWER_RED_AUDIENCE_X_M, EPS);
        assertEquals(EXPECTED_RED_LOADING_ZONE_Y_M, FieldConfig.RED_LOADING_ZONE_Y_M, EPS);
        assertEquals(Math.PI, FieldConfig.FLOWER_RED_AUDIENCE_ENTRY_HEADING_RAD, EPS);
        assertEquals(Math.PI * HALF, FieldConfig.FLOWER_RED_SCORING_ENTRY_HEADING_RAD, EPS);
        assertEquals(-Math.PI * HALF, FieldConfig.FLOWER_BLUE_AUDIENCE_ENTRY_HEADING_RAD, EPS);
        assertEquals((double) ZERO_INT, FieldConfig.FLOWER_BLUE_SCORING_ENTRY_HEADING_RAD, EPS);
        assertEquals(EXPECTED_START_POSE_X_M, FieldConfig.RED_START_POSE_1_X_M, EPS);
        assertEquals(EXPECTED_START_POSE_X_M, FieldConfig.RED_START_POSE_2_X_M, EPS);
        assertEquals(EXPECTED_START_POSE_2_Y_M, FieldConfig.RED_START_POSE_2_Y_M, EPS);
        double redLoadingZoneMinY =
                FieldConfig.RED_LOADING_ZONE_Y_M - FieldConfig.LOADING_ZONE_WIDTH_M * HALF;
        assertTrue(FieldConfig.RED_START_POSE_2_Y_M < redLoadingZoneMinY);

        PathConstraints defaultConstraints = PursuitConfig.createDefaultConstraints();
        PathConstraints flowerConstraints = PursuitConfig.createFlowerApproachConstraints();
        assertEquals(EXPECTED_DEFAULT_MAX_VEL, defaultConstraints.maxVelMPerS, EPS);
        assertEquals(EXPECTED_APPROACH_MAX_VEL, flowerConstraints.maxVelMPerS, EPS);
        assertEquals(ZERO_DOUBLE, defaultConstraints.minTranslationalSpeedMPerS, EPS);
        assertEquals(ZERO_DOUBLE, defaultConstraints.minTurnStictionOmegaRadPerSec, EPS);
        assertEquals(PursuitConfig.SETTLE_DWELL_SEC, defaultConstraints.settleDwellSec, EPS);
        assertEquals(ZERO_DOUBLE, flowerConstraints.minTranslationalSpeedMPerS, EPS);
        assertEquals(ZERO_DOUBLE, flowerConstraints.minTurnStictionOmegaRadPerSec, EPS);
        assertEquals(PursuitConfig.SETTLE_DWELL_SEC, flowerConstraints.settleDwellSec, EPS);
        assertEquals(
                EXPECTED_VISION_MAX_OMEGA_DEG_PER_SEC,
                SensorConfig.VISION_MAX_OMEGA_DEG_PER_SEC,
                EPS);
        assertEquals(
                Math.toRadians(EXPECTED_VISION_MAX_OMEGA_DEG_PER_SEC),
                SensorConfig.VISION_MAX_OMEGA_RAD_PER_SEC,
                EPS);
    }

    @Test
    public void verifyCalibrationDumpWriterOutputsCopyPasteableJavaConstants() throws IOException {
        assertEquals(EXPECTED_DEFAULT_DUMP_PATH, CalibrationDumpWriter.DEFAULT_DUMP_PATH);

        File dumpFile = tempFolder.newFile("calibration_dump.txt");
        CalibrationDumpWriter.Snapshot snapshot = new CalibrationDumpWriter.Snapshot();
        snapshot.pinpointForwardOffsetMm = DUMP_TEST_FWD_MM;
        snapshot.camHeightM = DUMP_TEST_CAM_HEIGHT_M;
        snapshot.pollenHMin = DUMP_TEST_H_MIN;
        snapshot.plowLiftedPos = DUMP_TEST_PLOW_LIFTED;
        snapshot.lutDistancesM[ZERO_INT] = TurretConfig.DEFAULT_LUT_DISTANCES_M[ZERO_INT];

        String formatted = CalibrationDumpWriter.formatJavaConstantsDump(snapshot);
        assertTrue(formatted.contains(
                "public static final double PINPOINT_FORWARD_POD_SIDEWAYS_OFFSET_MM = -81.250;"));
        assertTrue(formatted.contains(
                "public static final double LIMELIGHT_CAMERA_HEIGHT_M = 0.2950;"));
        assertTrue(formatted.contains(
                "public static final double POLLEN_DEFAULT_H_MIN = 15.5;"));
        assertTrue(formatted.contains(
                "public static final double[] DEFAULT_LUT_DISTANCES_M = new double[] {0.750,"));
        assertTrue(formatted.contains(
                "public static final double PLOW_LIFTED_POSITION = 0.7180;"));

        assertTrue(CalibrationDumpWriter.writeToFile(dumpFile, snapshot));
        String writtenContent = new String(
                Files.readAllBytes(dumpFile.toPath()),
                StandardCharsets.UTF_8);
        assertTrue(writtenContent.contains(
                "public static final double PINPOINT_FORWARD_POD_SIDEWAYS_OFFSET_MM = -81.250;"));
        assertTrue(writtenContent.contains(
                "public static final double[] DEFAULT_LUT_HOOD_PITCHES = new double[] {"));
    }

    @Test
    public void verifyMatchSessionStrictThreeKeyJsonSchemaAndPoseResolution() throws IOException {
        assertEquals(EXPECTED_DEFAULT_SESSION_PATH, MatchSession.DEFAULT_SESSION_PATH);

        File sessionFile = tempFolder.newFile("match_state.json");
        Pose2d endPose = new Pose2d(TEST_POSE_X_M, TEST_POSE_Y_M, TEST_POSE_HEADING_RAD);
        assertTrue(MatchSession.saveAutoEndPose(
                sessionFile,
                FieldConfig.Alliance.BLUE,
                FieldConfig.POSE_NUMBER_SCORING,
                endPose));

        String rawJson = new String(
                Files.readAllBytes(sessionFile.toPath()),
                StandardCharsets.UTF_8);
        JsonObject json = new Gson().fromJson(rawJson, JsonObject.class);
        assertNotNull(json);
        assertEquals(EXPECTED_SESSION_KEY_COUNT, json.entrySet().size());
        assertTrue(json.has("alliance"));
        assertTrue(json.has("beginningPose"));
        assertTrue(json.has("endPose"));

        MatchSession.SessionData loaded = MatchSession.loadFromFile(sessionFile);
        assertEquals(FieldConfig.Alliance.BLUE, loaded.resolveAlliance());
        assertEquals(FieldConfig.POSE_NUMBER_SCORING, loaded.getPoseNumber());
        assertTrue(loaded.hasAutoEndPose());
        assertEquals(TEST_POSE_X_M, loaded.endPose.x, EPS);
        assertEquals(TEST_POSE_Y_M, loaded.endPose.y, EPS);
        assertEquals(TEST_POSE_HEADING_RAD, loaded.endPose.headingRad, EPS);

        Pose2d resolved = new Pose2d();
        MatchSession.resolveInitialPoseInto(loaded, resolved);
        assertEquals(TEST_POSE_X_M, resolved.x, EPS);
        assertEquals(TEST_POSE_Y_M, resolved.y, EPS);
        assertEquals(TEST_POSE_HEADING_RAD, resolved.heading, EPS);

        loaded.endPose.hasEndPose = false;
        MatchSession.resolveInitialPoseInto(loaded, resolved);
        Pose2d expectedStart = new Pose2d();
        FieldConfig.getStartingPoseInto(
                FieldConfig.Alliance.BLUE,
                FieldConfig.POSE_NUMBER_SCORING,
                expectedStart);
        assertEquals(expectedStart.x, resolved.x, EPS);
        assertEquals(expectedStart.y, resolved.y, EPS);
        assertEquals(expectedStart.heading, resolved.heading, EPS);

        assertEquals(
                FieldConfig.HiveCell.AUDIENCE,
                FieldConfig.getDefaultInitialHiveCell(
                        FieldConfig.Alliance.RED,
                        FieldConfig.POSE_NUMBER_GARDEN));
        assertEquals(
                FieldConfig.HiveCell.AUDIENCE,
                FieldConfig.getDefaultInitialHiveCell(
                        FieldConfig.Alliance.RED,
                        FieldConfig.POSE_NUMBER_SCORING));
        assertEquals(
                FieldConfig.HiveCell.SCORING,
                FieldConfig.getDefaultInitialHiveCell(
                        FieldConfig.Alliance.BLUE,
                        FieldConfig.POSE_NUMBER_GARDEN));
        assertEquals(
                FieldConfig.HiveCell.SCORING,
                FieldConfig.getDefaultInitialHiveCell(
                        FieldConfig.Alliance.BLUE,
                        FieldConfig.POSE_NUMBER_SCORING));
    }

    private static DcMotorEx createMockDcMotorEx() {
        return (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(),
                new Class<?>[] {DcMotorEx.class},
                (proxy, method, args) -> {
                    Class<?> rt = method.getReturnType();
                    if (rt == boolean.class) {
                        return false;
                    }
                    if (rt == int.class) {
                        return ZERO_INT;
                    }
                    if (rt == double.class) {
                        return ZERO_DOUBLE;
                    }
                    return null;
                });
    }
}
