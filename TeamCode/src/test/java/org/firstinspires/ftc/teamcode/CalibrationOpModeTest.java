package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLFieldMap;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Proxy;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.HardwarePorts;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.SensorConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.opmodes.calibration.CalibrationOpMode;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;
import org.kodikas.ftclib.ballistics.BallisticProfile;
import org.kodikas.ftclib.calibration.CameraExtrinsicSolver;
import org.kodikas.ftclib.calibration.DeadWheelSpinCalibrator;
import org.kodikas.ftclib.math.MathUtil;

public final class CalibrationOpModeTest {

    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final int TWO_INT = 2;
    private static final int THREE_INT = 3;
    private static final int TWELVE_INT = 12;
    private static final int TWENTY_FOUR_INT = 24;
    private static final int IMU_AUDIT_TICKS = 500;
    private static final int SPIN_SAMPLE_STEPS = 100;
    private static final int BLANKOUT_CLEAR_TICKS = 8;
    private static final int EXPECTED_FMAP_TAG_COUNT = 16;

    private static final double ZERO_DOUBLE = 0.0;
    private static final double ONE_DOUBLE = 1.0;
    private static final double TWO_DOUBLE = 2.0;
    private static final double EPS = 1.0e-4;
    private static final double TIGHT_EPS = 1.0e-5;
    private static final double MM_TOLERANCE = 0.25;
    private static final double DT_TWENTY_MS = 0.020;
    private static final double DT_TEN_MS = 0.010;
    private static final float ZERO_FLOAT = 0.0f;

    private static final String EXPECTED_OPMODE_NAME = "Kodi Calibration & Inspector";
    private static final String EXPECTED_OPMODE_GROUP = "Calibration";
    private static final String DUMP_FILE_NAME = "calibration_dump.txt";
    private static final String FMAP_PATH_ROOT = "TeamCode/src/main/assets/biobuzz_tu09.fmap";
    private static final String FMAP_PATH_LOCAL = "src/main/assets/biobuzz_tu09.fmap";

    private static final double REF_TAG_DIST_M = 1.50;
    private static final double WALL_TAG_Z_M = 0.55;
    private static final double TRUE_CAM_X_M = 0.172;
    private static final double TRUE_CAM_Y_M = -0.012;
    private static final double TRUE_CAM_Z_M = 0.292;
    private static final double TRUE_DATUM_OFFSET_DEG = 1.5;
    private static final double TRUE_SERVO_SPAN_DEG = 175.0;
    private static final double CAMERA_MIN_R2 = 0.998;
    private static final double[] EXTRINSIC_TEST_PWMS = new double[] {
            0.065, 0.140, 0.220, 0.300
    };

    private static final double CAL_PY_VALID = 1.0;
    private static final double CAL_PY_DX = 0.65;
    private static final double CAL_PY_DY = 0.02;
    private static final double CAL_PY_COUNT = 2.0;
    private static final double CAL_H_MIN = 15.5;
    private static final double CAL_H_MAX = 28.5;
    private static final double CAL_S_MIN = 175.0;
    private static final double CAL_V_MIN = 80.0;

    private static final double POLLEN_ENTER_MM = 28.0;
    private static final double POLLEN_CLEAR_MM = 62.0;
    private static final float YELLOW_R = 0.90f;
    private static final float YELLOW_G = 0.70f;
    private static final float YELLOW_B = 0.10f;
    private static final float BLUE_R = 0.10f;
    private static final float BLUE_G = 0.20f;
    private static final float BLUE_B = 0.90f;

    private static final double RED_ROBOT_X_M = 0.50;
    private static final double RED_ROBOT_Y_M = 0.50;
    private static final double BLUE_ROBOT_X_M = 3.10;
    private static final double BLUE_ROBOT_Y_M = 3.00;
    private static final double POLLEN_ACCESSIBLE_FWD_M = 0.30;
    private static final double POLLEN_OPPONENT_FWD_M = 1.80;
    private static final double POLLEN_HIVE_X_OFFSET_M = 1.00;
    private static final double POLLEN_HIVE_Y_OFFSET_M = 1.33;
    private static final double POLLEN_WALL_OUTSIDE_FWD_M = -0.48;
    private static final double BLUE_POLLEN_OPPONENT_FWD_M = -1.75;
    private static final double BLUE_POLLEN_HIVE_FWD_M = -0.95;
    private static final double BLUE_POLLEN_HIVE_LEFT_M = -1.17;
    private static final double BLUE_POLLEN_WALL_FWD_M = 0.54;

    private static final double DROOP_BATTERY_V = 10.0;
    private static final double NOMINAL_BATTERY_V = 12.0;
    private static final float TRIGGER_HALF = 0.50f;
    private static final float TRIGGER_EIGHTY = 0.80f;
    private static final float TRIGGER_SEVENTY = 0.70f;
    private static final double EXPECTED_FLYWHEEL_DROOP_PWR = 0.84;
    private static final double MOCK_WHEEL_RPM = 210.0;
    private static final double MOCK_FLYWHEEL_RPM = 4800.0;
    private static final double MOCK_MOTOR_AMPS = 2.4;

    private static final double PUSH_DISTANCE_M = 0.20;
    private static final double TRUE_FWD_OFFSET_MM = -84.0;
    private static final double TRUE_STRAFE_OFFSET_MM = -168.0;
    private static final double SPIN_REVOLUTIONS = 2.5;
    private static final double REQUIRED_MIN_R2 = 0.999;

    private static final double KNOT0_EXPECTED_DIST_M = 0.75;
    private static final double KNOT0_EXPECTED_HOOD = 0.14;
    private static final double KNOT0_EXPECTED_TOF = 0.16;
    private static final double KNOT0_EXPECTED_PWR = 0.76;
    private static final double LUT_STEP_PWR_COARSE = 0.02;
    private static final double LUT_STEP_TOF_COARSE = 0.02;
    private static final double LUT_STEP_DIST_FINE = 0.02;

    private static final double OPEN_AIM_POSE_X_M = 0.50;
    private static final double OPEN_AIM_POSE_Y_M = 1.00;
    private static final double CANOPY_POSE_X_M = 1.50;
    private static final double CANOPY_POSE_Y_M = 1.83;
    private static final double CANOPY_POSE_HEADING_RAD = 0.35;
    private static final double PAGE4_READY_RPM = 4600.0;
    private static final double PAGE4_REVERSE_POLARITY_RPM = -300.0;
    private static final double PAGE4_ASYMMETRIC_LOW_RPM = 2000.0;
    private static final double PAGE4_UNDERSPEED_RPM = 2400.0;
    private static final double PAGE4_FALLBACK_RPM = 3800.0;
    private static final int SPINUP_FALLBACK_TICKS = 30;

    private static final double SECONDS_PER_MIN = 60.0;

    @Rule
    public TemporaryFolder tempFolder = new TemporaryFolder();

    private static final class MockPinpointProbe implements CalibrationOpMode.PinpointProbe {

        private int encoderX = ZERO_INT;
        private int encoderY = ZERO_INT;
        private double unwrappedHeadingRad = ZERO_DOUBLE;
        private int deviceId = CalibrationOpMode.PINPOINT_EXPECTED_DEVICE_ID;
        private GoBildaPinpointDriver.DeviceStatus deviceStatus =
                GoBildaPinpointDriver.DeviceStatus.READY;

        @Override
        public void update() {
        }

        @Override
        public int getEncoderX() {
            return encoderX;
        }

        @Override
        public int getEncoderY() {
            return encoderY;
        }

        @Override
        public double getUnwrappedHeadingRad() {
            return unwrappedHeadingRad;
        }

        @Override
        public void reset() {
            encoderX = ZERO_INT;
            encoderY = ZERO_INT;
            unwrappedHeadingRad = ZERO_DOUBLE;
        }

        @Override
        public int getDeviceId() {
            return deviceId;
        }

        @Override
        public GoBildaPinpointDriver.DeviceStatus getDeviceStatus() {
            return deviceStatus;
        }

        private void setState(int encoderX, int encoderY, double unwrappedHeadingRad) {
            this.encoderX = encoderX;
            this.encoderY = encoderY;
            this.unwrappedHeadingRad = unwrappedHeadingRad;
        }

        private void setHealth(int deviceId, GoBildaPinpointDriver.DeviceStatus deviceStatus) {
            this.deviceId = deviceId;
            this.deviceStatus = deviceStatus;
        }
    }

    private static final class MockAprilTagProbe implements CalibrationOpMode.AprilTagExtrinsicProbe {

        private final double[] sample = new double[CalibrationOpMode.EXTRINSIC_BUF_LEN];

        private void setObservation(
                double camToTagX,
                double camToTagY,
                double camToTagZ,
                double pitchRad) {
            sample[CalibrationOpMode.EXTRINSIC_IDX_VALID] = ONE_DOUBLE;
            sample[CalibrationOpMode.EXTRINSIC_IDX_CAM_TO_TAG_X] = camToTagX;
            sample[CalibrationOpMode.EXTRINSIC_IDX_CAM_TO_TAG_Y] = camToTagY;
            sample[CalibrationOpMode.EXTRINSIC_IDX_CAM_TO_TAG_Z] = camToTagZ;
            sample[CalibrationOpMode.EXTRINSIC_IDX_MEASURED_PITCH_RAD] = pitchRad;
        }

        @Override
        public boolean readCameraSpaceObservation(double[] outBuf) {
            System.arraycopy(sample, ZERO_INT, outBuf, ZERO_INT, CalibrationOpMode.EXTRINSIC_BUF_LEN);
            return true;
        }
    }

    private static final class MockColorProbe implements IntakeTransferSubsystem.ColorProximityProbe {

        private double distanceMm = POLLEN_ENTER_MM;
        private float red = YELLOW_R;
        private float green = YELLOW_G;
        private float blue = YELLOW_B;

        private void setReading(double distanceMm, float r, float g, float b) {
            this.distanceMm = distanceMm;
            this.red = r;
            this.green = g;
            this.blue = b;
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
    public void verifyPage1SafeBootModeToggleExtrinsicsHsvFieldMapPollenAndColorSensor()
            throws IOException {
        TeleOp teleOpAnn = CalibrationOpMode.class.getAnnotation(TeleOp.class);
        assertNotNull(teleOpAnn);
        assertEquals(EXPECTED_OPMODE_NAME, teleOpAnn.name());
        assertEquals(EXPECTED_OPMODE_GROUP, teleOpAnn.group());

        File dumpFile = tempFolder.newFile(DUMP_FILE_NAME);
        MockAprilTagProbe aprilTagProbe = new MockAprilTagProbe();
        MockColorProbe colorProbe = new MockColorProbe();
        Gamepad gamepad = new Gamepad();

        CalibrationOpMode opMode = new CalibrationOpMode();
        opMode.telemetry = null;
        opMode.setDumpFileForTest(dumpFile);
        opMode.setGamepadForTest(gamepad);
        opMode.setAprilTagProbeForTest(aprilTagProbe);
        opMode.setColorProbeForTest(colorProbe);
        opMode.initialize();
        opMode.startMatch();

        assertEquals(
                CalibrationOpMode.InspectorPage.VISION_AND_COLOR_INSPECTOR,
                opMode.getActivePage());
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);
        assertFalse(
                Math.abs(
                        opMode.getLimelightServo().getLastWrittenPosition()
                                - SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED)
                        < EPS);

        pressSquare(opMode, gamepad);
        assertEquals(VisionSubsystem.VisionMode.POLLEN_FLOOR, opMode.getVision().getMode());
        assertEquals(
                SensorConfig.LIMELIGHT_POLLEN_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);

        pressSquare(opMode, gamepad);
        assertEquals(VisionSubsystem.VisionMode.APRILTAG_HORIZON, opMode.getVision().getMode());
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);

        double beforeTrim = opMode.getLiveLimelightPwm();
        double beforePitchDeg = opMode.getSnapshot().aprilTagUpPitchDeg;
        pressDpadUp(opMode, gamepad);
        pressDpadRight(opMode, gamepad);
        double expectedTrimmed = MathUtil.clamp(
                beforeTrim - CalibrationOpMode.COARSE_SERVO_STEP - CalibrationOpMode.FINE_SERVO_STEP,
                SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
        assertEquals(expectedTrimmed, opMode.getLiveLimelightPwm(), TIGHT_EPS);
        assertEquals(expectedTrimmed, opMode.getLimelightServo().getLastWrittenPosition(), TIGHT_EPS);
        assertEquals(expectedTrimmed, opMode.getSnapshot().limelightAprilTagServoPos, TIGHT_EPS);
        assertTrue(opMode.getSnapshot().aprilTagUpPitchDeg > beforePitchDeg);

        assertEquals(FieldConfig.HIVE_TAG_UP_Z_M, opMode.getRefTagHeightZM(), TIGHT_EPS);
        pressShare(opMode, gamepad);
        assertEquals(WALL_TAG_Z_M, opMode.getRefTagHeightZM(), TIGHT_EPS);
        opMode.setDesiredTagDistM(REF_TAG_DIST_M);

        double trueDatumRad = Math.toRadians(TRUE_DATUM_OFFSET_DEG);
        double trueSlopeRad = Math.toRadians(TRUE_SERVO_SPAN_DEG);
        for (int i = ZERO_INT; i < EXTRINSIC_TEST_PWMS.length; i++) {
            double pwm = EXTRINSIC_TEST_PWMS[i];
            double pitchRad =
                    trueDatumRad
                            + trueSlopeRad * (pwm - SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED);
            opMode.setLiveLimelightPwm(pwm);
            aprilTagProbe.setObservation(
                    REF_TAG_DIST_M - TRUE_CAM_X_M,
                    ZERO_DOUBLE - TRUE_CAM_Y_M,
                    WALL_TAG_Z_M - TRUE_CAM_Z_M,
                    pitchRad);
            pressCross(opMode, gamepad);
        }
        assertEquals(TRUE_CAM_X_M, opMode.getLiveXCamM(), EPS);
        assertEquals(TRUE_CAM_Z_M, opMode.getLiveZCamM(), EPS);

        pressCircle(opMode, gamepad);
        CameraExtrinsicSolver.CameraExtrinsicResult camRes =
                opMode.getCameraExtrinsicSolver().getResult();
        assertTrue(camRes.valid);
        assertTrue(camRes.pitchR2 > CAMERA_MIN_R2);
        assertEquals(TRUE_CAM_X_M, opMode.getSnapshot().camOffsetXM, EPS);
        assertEquals(TRUE_CAM_Y_M, opMode.getSnapshot().camOffsetYM, EPS);
        assertEquals(TRUE_CAM_Z_M, opMode.getSnapshot().camHeightM, EPS);
        assertEquals(TRUE_DATUM_OFFSET_DEG, opMode.getSnapshot().limelightDatumOffsetDeg, EPS);
        assertEquals(TRUE_SERVO_SPAN_DEG, opMode.getSnapshot().limelightServoSpanDeg, EPS);

        pressSquare(opMode, gamepad);
        assertEquals(VisionSubsystem.VisionMode.POLLEN_FLOOR, opMode.getVision().getMode());
        for (int i = ZERO_INT; i < BLANKOUT_CLEAR_TICKS; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        pressCircle(opMode, gamepad);
        double[] pyOutput = new double[] {
                CAL_PY_VALID,
                CAL_PY_DX,
                CAL_PY_DY,
                CAL_PY_COUNT,
                CAL_H_MIN,
                CAL_H_MAX,
                CAL_S_MIN,
                CAL_V_MIN
        };
        assertTrue(opMode.getVision().processPollenPythonOutput(pyOutput));
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CAL_H_MIN, opMode.getSnapshot().pollenHMin, TIGHT_EPS);
        assertEquals(CAL_H_MAX, opMode.getSnapshot().pollenHMax, TIGHT_EPS);
        assertEquals(CAL_S_MIN, opMode.getSnapshot().pollenSMin, TIGHT_EPS);
        assertEquals(CAL_V_MIN, opMode.getSnapshot().pollenVMin, TIGHT_EPS);

        File fmapFile = new File(FMAP_PATH_ROOT);
        if (!fmapFile.isFile()) {
            fmapFile = new File(FMAP_PATH_LOCAL);
        }
        assertTrue(fmapFile.isFile());
        String fmapJson = new String(Files.readAllBytes(fmapFile.toPath()), StandardCharsets.UTF_8);
        LLFieldMap fieldMap = CalibrationOpMode.buildFieldMapFromJson(fmapJson);
        assertNotNull(fieldMap);
        assertTrue(fieldMap.isValid());
        assertEquals(EXPECTED_FMAP_TAG_COUNT, fieldMap.getNumberOfTags());

        assertEquals(
                CalibrationOpMode.POLLEN_YES_ACCESSIBLE,
                CalibrationOpMode.classifyPollenAccessibility(
                        RED_ROBOT_X_M,
                        RED_ROBOT_Y_M,
                        ZERO_DOUBLE,
                        POLLEN_ACCESSIBLE_FWD_M,
                        ZERO_DOUBLE,
                        FieldConfig.Alliance.RED));
        assertEquals(
                CalibrationOpMode.POLLEN_NO_OPPONENT_HALF,
                CalibrationOpMode.classifyPollenAccessibility(
                        RED_ROBOT_X_M,
                        RED_ROBOT_Y_M,
                        ZERO_DOUBLE,
                        POLLEN_OPPONENT_FWD_M,
                        ZERO_DOUBLE,
                        FieldConfig.Alliance.RED));
        assertEquals(
                CalibrationOpMode.POLLEN_NO_HIVE_FRAME,
                CalibrationOpMode.classifyPollenAccessibility(
                        RED_ROBOT_X_M,
                        RED_ROBOT_Y_M,
                        ZERO_DOUBLE,
                        POLLEN_HIVE_X_OFFSET_M,
                        POLLEN_HIVE_Y_OFFSET_M,
                        FieldConfig.Alliance.RED));
        assertEquals(
                CalibrationOpMode.POLLEN_NO_WALL_BOUNDS,
                CalibrationOpMode.classifyPollenAccessibility(
                        RED_ROBOT_X_M,
                        RED_ROBOT_Y_M,
                        ZERO_DOUBLE,
                        POLLEN_WALL_OUTSIDE_FWD_M,
                        ZERO_DOUBLE,
                        FieldConfig.Alliance.RED));

        assertEquals(
                CalibrationOpMode.POLLEN_YES_ACCESSIBLE,
                CalibrationOpMode.classifyPollenAccessibility(
                        BLUE_ROBOT_X_M,
                        BLUE_ROBOT_Y_M,
                        ZERO_DOUBLE,
                        -POLLEN_ACCESSIBLE_FWD_M,
                        ZERO_DOUBLE,
                        FieldConfig.Alliance.BLUE));
        assertEquals(
                CalibrationOpMode.POLLEN_NO_OPPONENT_HALF,
                CalibrationOpMode.classifyPollenAccessibility(
                        BLUE_ROBOT_X_M,
                        BLUE_ROBOT_Y_M,
                        ZERO_DOUBLE,
                        BLUE_POLLEN_OPPONENT_FWD_M,
                        ZERO_DOUBLE,
                        FieldConfig.Alliance.BLUE));
        assertEquals(
                CalibrationOpMode.POLLEN_NO_HIVE_FRAME,
                CalibrationOpMode.classifyPollenAccessibility(
                        BLUE_ROBOT_X_M,
                        BLUE_ROBOT_Y_M,
                        ZERO_DOUBLE,
                        BLUE_POLLEN_HIVE_FWD_M,
                        BLUE_POLLEN_HIVE_LEFT_M,
                        FieldConfig.Alliance.BLUE));
        assertEquals(
                CalibrationOpMode.POLLEN_NO_WALL_BOUNDS,
                CalibrationOpMode.classifyPollenAccessibility(
                        BLUE_ROBOT_X_M,
                        BLUE_ROBOT_Y_M,
                        ZERO_DOUBLE,
                        BLUE_POLLEN_WALL_FWD_M,
                        ZERO_DOUBLE,
                        FieldConfig.Alliance.BLUE));

        colorProbe.setReading(POLLEN_ENTER_MM, YELLOW_R, YELLOW_G, YELLOW_B);
        opMode.tickLoop(DT_TWENTY_MS);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.COLOR_MSG_POLLEN_ENTERING, opMode.getLastColorMessage());

        colorProbe.setReading(POLLEN_ENTER_MM, BLUE_R, BLUE_G, BLUE_B);
        opMode.tickLoop(DT_TWENTY_MS);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.COLOR_MSG_OBJECT_NOT_YELLOW, opMode.getLastColorMessage());

        colorProbe.setReading(POLLEN_CLEAR_MM, BLUE_R, BLUE_G, BLUE_B);
        opMode.tickLoop(DT_TWENTY_MS);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.COLOR_MSG_CLEAR, opMode.getLastColorMessage());

        opMode.stopMatch();
    }

    @Test
    public void verifyPage2ServoHornOffRestorePowerBudgeterDroopRawBypassAndCoupledReverse()
            throws IOException {
        File dumpFile = tempFolder.newFile(DUMP_FILE_NAME);
        Gamepad gamepad = new Gamepad();
        DcMotorEx mockFl = createMockMotor(MOCK_MOTOR_AMPS, MOCK_WHEEL_RPM, ChassisConfig.DRIVETRAIN_ENCODER_TICKS_PER_REV);
        DcMotorEx mockFr = createMockMotor(MOCK_MOTOR_AMPS, MOCK_WHEEL_RPM, ChassisConfig.DRIVETRAIN_ENCODER_TICKS_PER_REV);
        DcMotorEx mockBl = createMockMotor(MOCK_MOTOR_AMPS, MOCK_WHEEL_RPM, ChassisConfig.DRIVETRAIN_ENCODER_TICKS_PER_REV);
        DcMotorEx mockBr = createMockMotor(MOCK_MOTOR_AMPS, MOCK_WHEEL_RPM, ChassisConfig.DRIVETRAIN_ENCODER_TICKS_PER_REV);
        DcMotorEx mockTransfer = createMockMotor(MOCK_MOTOR_AMPS, MOCK_FLYWHEEL_RPM, TurretConfig.FLYWHEEL_TICKS_PER_REV);
        DcMotorEx mockOuttake = createMockMotor(MOCK_MOTOR_AMPS, MOCK_FLYWHEEL_RPM, TurretConfig.FLYWHEEL_TICKS_PER_REV);
        DcMotorEx mockLeftFly = createMockMotor(MOCK_MOTOR_AMPS, MOCK_FLYWHEEL_RPM, TurretConfig.FLYWHEEL_TICKS_PER_REV);
        DcMotorEx mockRightFly = createMockMotor(MOCK_MOTOR_AMPS, MOCK_FLYWHEEL_RPM, TurretConfig.FLYWHEEL_TICKS_PER_REV);

        CalibrationOpMode opMode = new CalibrationOpMode();
        opMode.telemetry = null;
        opMode.setDumpFileForTest(dumpFile);
        opMode.setGamepadForTest(gamepad);
        opMode.setMotorsForTest(
                mockFl,
                mockFr,
                mockBl,
                mockBr,
                mockTransfer,
                mockOuttake,
                mockLeftFly,
                mockRightFly);
        opMode.initialize();
        opMode.startMatch();

        pressRightBumper(opMode, gamepad);
        assertEquals(
                CalibrationOpMode.InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR,
                opMode.getActivePage());
        assertEquals(CalibrationOpMode.ServoTarget.NONE, opMode.getSelectedServo());
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);

        pressSquare(opMode, gamepad);
        assertEquals(CalibrationOpMode.ServoTarget.TURRET, opMode.getSelectedServo());
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);

        pressSquare(opMode, gamepad);
        assertEquals(CalibrationOpMode.ServoTarget.HOOD, opMode.getSelectedServo());
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);

        pressSquare(opMode, gamepad);
        assertEquals(CalibrationOpMode.ServoTarget.PLOW, opMode.getSelectedServo());
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);

        pressSquare(opMode, gamepad);
        assertEquals(CalibrationOpMode.ServoTarget.LIMELIGHT, opMode.getSelectedServo());
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);
        pressDpadDown(opMode, gamepad);
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getSnapshot().limelightAprilTagServoPos,
                TIGHT_EPS);

        pressSquare(opMode, gamepad);
        assertEquals(
                CalibrationOpMode.ServoTarget.LIMELIGHT_1500US_HORN_OFF,
                opMode.getSelectedServo());
        assertEquals(
                SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);

        pressRightBumper(opMode, gamepad);
        assertEquals(
                CalibrationOpMode.InspectorPage.PINPOINT_SPIN_OFFSET_SOLVER,
                opMode.getActivePage());
        assertEquals(CalibrationOpMode.ServoTarget.NONE, opMode.getSelectedServo());
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);
        pressLeftBumper(opMode, gamepad);
        assertEquals(
                CalibrationOpMode.InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR,
                opMode.getActivePage());
        assertEquals(CalibrationOpMode.ServoTarget.NONE, opMode.getSelectedServo());
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);

        opMode.getHubManager().setSimulatedBatteryVoltage(NOMINAL_BATTERY_V);
        pressTriangle(opMode, gamepad);
        assertEquals(CalibrationOpMode.MotorTarget.FL_ONLY, opMode.getSelectedMotor());
        gamepad.cross = true;
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.BREAKAWAY_TEST_POWER, opMode.getFlMotor().getLastAppliedPower(), TIGHT_EPS);
        assertEquals(ZERO_DOUBLE, opMode.getFrMotor().getLastAppliedPower(), TIGHT_EPS);
        gamepad.cross = false;

        opMode.getHubManager().setSimulatedBatteryVoltage(DROOP_BATTERY_V);
        gamepad.right_trigger = TRIGGER_EIGHTY;
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals((double) TRIGGER_EIGHTY, opMode.getLastRawMotorPower(), EPS);
        assertTrue(opMode.getLastBudgetedMotorPower() < opMode.getLastRawMotorPower());
        assertEquals(
                opMode.getLastBudgetedMotorPower(),
                opMode.getFlMotor().getLastAppliedPower(),
                TIGHT_EPS);

        pressShare(opMode, gamepad);
        assertFalse(opMode.isUseBudgeterOutput());
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(
                opMode.getLastRawMotorPower(),
                opMode.getFlMotor().getLastAppliedPower(),
                TIGHT_EPS);
        pressShare(opMode, gamepad);
        assertTrue(opMode.isUseBudgeterOutput());
        gamepad.right_trigger = ZERO_FLOAT;

        pressTriangle(opMode, gamepad);
        assertEquals(CalibrationOpMode.MotorTarget.FR_ONLY, opMode.getSelectedMotor());
        gamepad.right_trigger = TRIGGER_HALF;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(opMode.getFrMotor().getLastAppliedPower() > ZERO_DOUBLE);
        gamepad.right_trigger = ZERO_FLOAT;

        pressTriangle(opMode, gamepad);
        assertEquals(CalibrationOpMode.MotorTarget.BL_ONLY, opMode.getSelectedMotor());
        gamepad.cross = true;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(opMode.getBlMotor().getLastAppliedPower() > ZERO_DOUBLE);
        gamepad.cross = false;

        pressTriangle(opMode, gamepad);
        assertEquals(CalibrationOpMode.MotorTarget.BR_ONLY, opMode.getSelectedMotor());
        gamepad.cross = true;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(opMode.getBrMotor().getLastAppliedPower() > ZERO_DOUBLE);
        gamepad.cross = false;

        while (opMode.getSelectedMotor() != CalibrationOpMode.MotorTarget.TRANSFER_AND_OUTTAKE) {
            pressTriangle(opMode, gamepad);
        }
        opMode.getHubManager().setSimulatedBatteryVoltage(NOMINAL_BATTERY_V);
        gamepad.circle = true;
        for (int i = ZERO_INT; i < TWELVE_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertEquals(
                -IntakeConfig.OUTTAKE_REVERSE_POWER,
                opMode.getTransferMotor().getLastAppliedPower(),
                EPS);
        assertEquals(
                -IntakeConfig.OUTTAKE_REVERSE_POWER,
                opMode.getOuttakeMotor().getLastAppliedPower(),
                EPS);
        gamepad.circle = false;

        while (opMode.getSelectedMotor() != CalibrationOpMode.MotorTarget.BOTH_FLYWHEELS) {
            pressTriangle(opMode, gamepad);
        }
        opMode.getHubManager().setSimulatedBatteryVoltage(DROOP_BATTERY_V);
        gamepad.right_trigger = TRIGGER_SEVENTY;
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals((double) TRIGGER_SEVENTY, opMode.getLastRawMotorPower(), EPS);
        assertEquals(EXPECTED_FLYWHEEL_DROOP_PWR, opMode.getLastBudgetedMotorPower(), EPS);
        assertTrue(opMode.getLastBudgetedMotorPower() > opMode.getLastRawMotorPower());
        assertEquals(
                EXPECTED_FLYWHEEL_DROOP_PWR,
                opMode.getLeftFlywheel().getLastAppliedPower(),
                EPS);
        assertEquals(
                EXPECTED_FLYWHEEL_DROOP_PWR,
                opMode.getRightFlywheel().getLastAppliedPower(),
                EPS);
        gamepad.right_trigger = ZERO_FLOAT;

        opMode.stopMatch();
    }

    @Test
    public void verifyPage3PinpointImuAuditPolarityAndOlsSpinOffsets() throws IOException {
        File dumpFile = tempFolder.newFile(DUMP_FILE_NAME);
        MockPinpointProbe pinpointProbe = new MockPinpointProbe();
        Gamepad gamepad = new Gamepad();

        CalibrationOpMode opMode = new CalibrationOpMode();
        opMode.telemetry = null;
        opMode.setDumpFileForTest(dumpFile);
        opMode.setGamepadForTest(gamepad);
        opMode.setPinpointProbeForTest(pinpointProbe);
        opMode.initialize();
        opMode.startMatch();

        pressRightBumper(opMode, gamepad);
        pressRightBumper(opMode, gamepad);
        assertEquals(
                CalibrationOpMode.InspectorPage.PINPOINT_SPIN_OFFSET_SOLVER,
                opMode.getActivePage());
        assertEquals(CalibrationOpMode.PinpointStep.IMU_10S_AUDIT, opMode.getPinpointStep());

        executePage3CalibrationSequence(opMode, gamepad, pinpointProbe);

        DeadWheelSpinCalibrator.SpinCalibrationResult res =
                opMode.getDeadWheelCalibrator().getResult();
        assertTrue(opMode.isImuAuditPassed());
        assertTrue(opMode.getSnapshot().imuAuditPassed);
        assertTrue(res.polarityValid);
        assertTrue(opMode.getSnapshot().pinpointForwardReversed);
        assertFalse(opMode.getSnapshot().pinpointStrafeReversed);
        assertTrue(res.regressionPassed);
        assertTrue(res.r2Forward > REQUIRED_MIN_R2);
        assertTrue(res.r2Strafe > REQUIRED_MIN_R2);
        assertEquals(TRUE_FWD_OFFSET_MM, opMode.getSnapshot().pinpointForwardOffsetMm, MM_TOLERANCE);
        assertEquals(TRUE_STRAFE_OFFSET_MM, opMode.getSnapshot().pinpointStrafeOffsetMm, MM_TOLERANCE);

        opMode.stopMatch();
    }

    @Test
    public void verifyPage4LutTuningUnderHiveInhibitFeedReverseAndDumpFileExport()
            throws IOException {
        File dumpFile = tempFolder.newFile(DUMP_FILE_NAME);
        MockPinpointProbe pinpointProbe = new MockPinpointProbe();
        MockAprilTagProbe aprilTagProbe = new MockAprilTagProbe();
        Gamepad gamepad = new Gamepad();
        double[] leftFlyRpmHolder = new double[] {PAGE4_READY_RPM};
        double[] rightFlyRpmHolder = new double[] {PAGE4_READY_RPM};
        DcMotorEx mockLeftFly = createVariableRpmMockMotor(
                MOCK_MOTOR_AMPS, leftFlyRpmHolder, TurretConfig.FLYWHEEL_TICKS_PER_REV);
        DcMotorEx mockRightFly = createVariableRpmMockMotor(
                MOCK_MOTOR_AMPS, rightFlyRpmHolder, TurretConfig.FLYWHEEL_TICKS_PER_REV);

        CalibrationOpMode opMode = new CalibrationOpMode();
        opMode.telemetry = null;
        opMode.setDumpFileForTest(dumpFile);
        opMode.setGamepadForTest(gamepad);
        opMode.setPinpointProbeForTest(pinpointProbe);
        opMode.setAprilTagProbeForTest(aprilTagProbe);
        opMode.setMotorsForTest(
                null,
                null,
                null,
                null,
                null,
                null,
                mockLeftFly,
                mockRightFly);
        opMode.initialize();
        opMode.startMatch();

        opMode.setDesiredTagDistM(REF_TAG_DIST_M);
        opMode.setRefTagHeightZM(WALL_TAG_Z_M);
        double trueDatumRad = Math.toRadians(TRUE_DATUM_OFFSET_DEG);
        double trueSlopeRad = Math.toRadians(TRUE_SERVO_SPAN_DEG);
        for (int i = ZERO_INT; i < EXTRINSIC_TEST_PWMS.length; i++) {
            double pwm = EXTRINSIC_TEST_PWMS[i];
            double pitchRad =
                    trueDatumRad
                            + trueSlopeRad * (pwm - SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED);
            opMode.setLiveLimelightPwm(pwm);
            aprilTagProbe.setObservation(
                    REF_TAG_DIST_M - TRUE_CAM_X_M,
                    ZERO_DOUBLE - TRUE_CAM_Y_M,
                    WALL_TAG_Z_M - TRUE_CAM_Z_M,
                    pitchRad);
            pressCross(opMode, gamepad);
        }
        pressCircle(opMode, gamepad);

        pressRightBumper(opMode, gamepad);
        pressRightBumper(opMode, gamepad);
        executePage3CalibrationSequence(opMode, gamepad, pinpointProbe);

        pressRightBumper(opMode, gamepad);
        assertEquals(
                CalibrationOpMode.InspectorPage.DISTANCE_SHOT_HOOD_AND_LUT_TUNER,
                opMode.getActivePage());

        assertEquals(ZERO_INT, opMode.getLutKnotIndex());
        assertEquals(CalibrationOpMode.LutField.HOOD_PITCH, opMode.getLutField());
        assertEquals(KNOT0_EXPECTED_DIST_M, opMode.getSnapshot().lutDistancesM[ZERO_INT], TIGHT_EPS);
        assertEquals(KNOT0_EXPECTED_HOOD, opMode.getSnapshot().lutHoodPitches[ZERO_INT], TIGHT_EPS);
        assertEquals(KNOT0_EXPECTED_TOF, opMode.getSnapshot().lutTofSec[ZERO_INT], TIGHT_EPS);
        assertEquals(KNOT0_EXPECTED_PWR, opMode.getSnapshot().lutScoringPowers[ZERO_INT], TIGHT_EPS);
        assertEquals(
                IntakeConfig.PLOW_LIFTED_POSITION,
                opMode.getPlowServo().getLastWrittenPosition(),
                TIGHT_EPS);

        pressDpadUp(opMode, gamepad);
        double expectedHood0 = KNOT0_EXPECTED_HOOD + CalibrationOpMode.COARSE_SERVO_STEP;
        assertEquals(expectedHood0, opMode.getSnapshot().lutHoodPitches[ZERO_INT], TIGHT_EPS);
        assertEquals(expectedHood0, opMode.getHoodServo().getTargetPosition(), TIGHT_EPS);
        assertEquals(ONE_DOUBLE - expectedHood0, opMode.getHoodServo().getLastWrittenPosition(), TIGHT_EPS);

        pressTriangle(opMode, gamepad);
        assertEquals(CalibrationOpMode.LutField.SCORING_POWER, opMode.getLutField());
        pressDpadUp(opMode, gamepad);
        double expectedPwr0 = KNOT0_EXPECTED_PWR + LUT_STEP_PWR_COARSE;
        assertEquals(expectedPwr0, opMode.getSnapshot().lutScoringPowers[ZERO_INT], TIGHT_EPS);

        pressTriangle(opMode, gamepad);
        assertEquals(CalibrationOpMode.LutField.TOF_SEC, opMode.getLutField());
        pressDpadUp(opMode, gamepad);
        double expectedTof0 = KNOT0_EXPECTED_TOF + LUT_STEP_TOF_COARSE;
        assertEquals(expectedTof0, opMode.getSnapshot().lutTofSec[ZERO_INT], TIGHT_EPS);

        pressTriangle(opMode, gamepad);
        assertEquals(CalibrationOpMode.LutField.DISTANCE_M, opMode.getLutField());
        pressDpadRight(opMode, gamepad);
        double expectedDist0 = KNOT0_EXPECTED_DIST_M + LUT_STEP_DIST_FINE;
        assertEquals(expectedDist0, opMode.getSnapshot().lutDistancesM[ZERO_INT], TIGHT_EPS);

        BallisticProfile profile = opMode.getActiveBallisticProfile();
        assertEquals(expectedHood0, profile.evaluateHoodPitch(expectedDist0), TIGHT_EPS);
        assertEquals(expectedTof0, profile.evaluateTimeOfFlight(expectedDist0), TIGHT_EPS);
        assertEquals(expectedPwr0, profile.evaluateScoringPower(expectedDist0), TIGHT_EPS);

        pressSquare(opMode, gamepad);
        assertEquals(ONE_INT, opMode.getLutKnotIndex());
        pressSquare(opMode, gamepad);
        assertEquals(TWO_INT, opMode.getLutKnotIndex());
        pressSquare(opMode, gamepad);
        assertEquals(THREE_INT, opMode.getLutKnotIndex());
        pressSquare(opMode, gamepad);
        assertEquals(ZERO_INT, opMode.getLutKnotIndex());

        opMode.getRobotState().pose.set(OPEN_AIM_POSE_X_M, OPEN_AIM_POSE_Y_M, ZERO_DOUBLE);
        assertFalse(opMode.isTurretLiveAim());
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(
                TurretConfig.TURRET_CENTER_PWM,
                opMode.getTurretServo().getLastWrittenPosition(),
                TIGHT_EPS);

        pressShare(opMode, gamepad);
        assertTrue(opMode.isTurretLiveAim());
        assertFalse(opMode.isUnderHiveCanopy());
        assertTrue(
                Math.abs(
                        opMode.getTurretServo().getLastWrittenPosition()
                                - TurretConfig.TURRET_CENTER_PWM)
                        > EPS);

        opMode.getRobotState().pose.set(CANOPY_POSE_X_M, CANOPY_POSE_Y_M, CANOPY_POSE_HEADING_RAD);
        gamepad.right_trigger = TRIGGER_EIGHTY;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(opMode.isUnderHiveCanopy());
        assertFalse(opMode.isFlywheelReady());
        assertEquals(
                TurretConfig.TURRET_CENTER_PWM,
                opMode.getTurretServo().getLastWrittenPosition(),
                TIGHT_EPS);
        assertEquals(ZERO_DOUBLE, opMode.getLeftFlywheel().getLastAppliedPower(), TIGHT_EPS);
        assertEquals(ZERO_DOUBLE, opMode.getRightFlywheel().getLastAppliedPower(), TIGHT_EPS);

        opMode.getRobotState().pose.set(OPEN_AIM_POSE_X_M, OPEN_AIM_POSE_Y_M, ZERO_DOUBLE);
        leftFlyRpmHolder[ZERO_INT] = PAGE4_REVERSE_POLARITY_RPM;
        rightFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        opMode.tickLoop(DT_TWENTY_MS);
        assertFalse(opMode.isUnderHiveCanopy());
        assertTrue(opMode.isFlywheelPolarityWarn());
        assertFalse(opMode.isFlywheelReady());

        leftFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        rightFlyRpmHolder[ZERO_INT] = PAGE4_ASYMMETRIC_LOW_RPM;
        opMode.tickLoop(DT_TWENTY_MS);
        assertFalse(opMode.isFlywheelPolarityWarn());
        assertFalse(opMode.isFlywheelReady());

        leftFlyRpmHolder[ZERO_INT] = PAGE4_UNDERSPEED_RPM;
        rightFlyRpmHolder[ZERO_INT] = PAGE4_UNDERSPEED_RPM;
        opMode.tickLoop(DT_TWENTY_MS);
        assertFalse(opMode.isFlywheelReady());

        leftFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        rightFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(opMode.isFlywheelReady());
        assertEquals(expectedPwr0, opMode.getLeftFlywheel().getLastAppliedPower(), EPS);
        assertEquals(expectedPwr0, opMode.getRightFlywheel().getLastAppliedPower(), EPS);

        gamepad.right_trigger = ZERO_FLOAT;
        opMode.tickLoop(DT_TWENTY_MS);
        assertFalse(opMode.isFlywheelReady());

        leftFlyRpmHolder[ZERO_INT] = PAGE4_FALLBACK_RPM;
        rightFlyRpmHolder[ZERO_INT] = PAGE4_FALLBACK_RPM;
        gamepad.right_trigger = TRIGGER_EIGHTY;
        opMode.tickLoop(DT_TWENTY_MS);
        assertFalse(opMode.isFlywheelReady());
        for (int i = ZERO_INT; i < SPINUP_FALLBACK_TICKS; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertTrue(opMode.isFlywheelReady());

        leftFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        rightFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(opMode.isFlywheelReady());

        gamepad.cross = true;
        for (int i = ZERO_INT; i < TWELVE_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertEquals(
                IntakeConfig.TRANSFER_FEED_POWER,
                opMode.getTransferMotor().getLastAppliedPower(),
                EPS);
        assertEquals(
                IntakeConfig.OUTTAKE_FEED_POWER,
                opMode.getOuttakeMotor().getLastAppliedPower(),
                EPS);

        gamepad.cross = false;
        gamepad.right_trigger = ZERO_FLOAT;
        gamepad.circle = true;
        for (int i = ZERO_INT; i < TWENTY_FOUR_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertEquals(
                -IntakeConfig.TRANSFER_REVERSE_POWER,
                opMode.getTransferMotor().getLastAppliedPower(),
                EPS);
        assertEquals(
                -IntakeConfig.OUTTAKE_REVERSE_POWER,
                opMode.getOuttakeMotor().getLastAppliedPower(),
                EPS);
        gamepad.circle = false;
        opMode.tickLoop(DT_TEN_MS);

        pressOptions(opMode, gamepad);
        assertTrue(opMode.isLastSaveSucceeded());
        assertTrue(dumpFile.isFile());
        assertTrue(opMode.getLastDumpSummary().contains("PP=("));
        assertTrue(opMode.getLastDumpSummary().contains("Plow=("));
        assertTrue(opMode.getLastDumpSummary().contains("HSV=["));

        String dumpText = new String(Files.readAllBytes(dumpFile.toPath()), StandardCharsets.UTF_8);
        assertTrue(
                dumpText,
                dumpText.contains("public static final double PINPOINT_FORWARD_POD_SIDEWAYS_OFFSET_MM = -83.99")
                        || dumpText.contains("public static final double PINPOINT_FORWARD_POD_SIDEWAYS_OFFSET_MM = -84.0"));
        assertTrue(dumpText.contains("public static final double PINPOINT_STRAFE_POD_FORWARD_OFFSET_MM = -168."));
        assertTrue(dumpText.contains("PINPOINT_FORWARD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.REVERSED;"));
        assertTrue(dumpText.contains("PINPOINT_STRAFE_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD;"));
        assertTrue(dumpText.contains(String.format(
                Locale.US,
                "public static final double LIMELIGHT_CAMERA_HEIGHT_M = %.4f;",
                TRUE_CAM_Z_M)));
        assertTrue(dumpText.contains(String.format(
                Locale.US,
                "public static final double[] DEFAULT_LUT_DISTANCES_M = new double[] {%.3f,",
                expectedDist0)));
        assertTrue(dumpText.contains(String.format(
                Locale.US,
                "public static final double[] DEFAULT_LUT_HOOD_PITCHES = new double[] {%.3f,",
                expectedHood0)));
        assertTrue(dumpText.contains(String.format(
                Locale.US,
                "public static final double[] DEFAULT_LUT_TOF_SEC = new double[] {%.3f,",
                expectedTof0)));
        assertTrue(dumpText.contains(String.format(
                Locale.US,
                "public static final double[] DEFAULT_LUT_SCORING_POWERS = new double[] {%.3f,",
                expectedPwr0)));

        opMode.stopMatch();
    }

    @Test
    public void verifyDrivePortSwapInCalibrationOpModeHardwareMapAndTelemetry() {
        double[] xmlFlPwr = new double[ONE_INT];
        double[] xmlFrPwr = new double[ONE_INT];
        double[] xmlBlPwr = new double[ONE_INT];
        double[] xmlBrPwr = new double[ONE_INT];
        DcMotorEx xmlFl = createPowerTrackingMotor(xmlFlPwr);
        DcMotorEx xmlFr = createPowerTrackingMotor(xmlFrPwr);
        DcMotorEx xmlBl = createPowerTrackingMotor(xmlBlPwr);
        DcMotorEx xmlBr = createPowerTrackingMotor(xmlBrPwr);

        Map<String, Object> namedDevices = new HashMap<>();
        namedDevices.put(HardwarePorts.FL_MOTOR, xmlFl);
        namedDevices.put(HardwarePorts.FR_MOTOR, xmlFr);
        namedDevices.put(HardwarePorts.BL_MOTOR, xmlBl);
        namedDevices.put(HardwarePorts.BR_MOTOR, xmlBr);
        HardwareMap map = new HardwareMap(null, null) {
            @Override
            public <T> T tryGet(Class<? extends T> type, String deviceName) {
                Object dev = namedDevices.get(deviceName);
                if (type != null && type.isInstance(dev)) {
                    return type.cast(dev);
                }
                return null;
            }

            @Override
            public <T> List<T> getAll(Class<? extends T> type) {
                return Collections.emptyList();
            }
        };

        Gamepad gamepad = new Gamepad();
        CalibrationOpMode opMode = new CalibrationOpMode();
        opMode.telemetry = null;
        opMode.hardwareMap = map;
        opMode.setGamepadForTest(gamepad);
        opMode.initialize();
        opMode.startMatch();

        assertTrue(opMode.isDrivePortSwapActive());
        opMode.setActivePage(CalibrationOpMode.InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR);

        opMode.setSelectedMotor(CalibrationOpMode.MotorTarget.FL_ONLY);
        gamepad.cross = true;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(Math.abs(xmlBlPwr[ZERO_INT]) > EPS);
        assertEquals(ZERO_DOUBLE, xmlFlPwr[ZERO_INT], TIGHT_EPS);
        assertEquals(ZERO_DOUBLE, xmlFrPwr[ZERO_INT], TIGHT_EPS);
        assertEquals(ZERO_DOUBLE, xmlBrPwr[ZERO_INT], TIGHT_EPS);
        gamepad.cross = false;
        opMode.tickLoop(DT_TWENTY_MS);

        opMode.setSelectedMotor(CalibrationOpMode.MotorTarget.FR_ONLY);
        gamepad.cross = true;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(Math.abs(xmlBrPwr[ZERO_INT]) > EPS);
        gamepad.cross = false;
        opMode.tickLoop(DT_TWENTY_MS);

        opMode.setSelectedMotor(CalibrationOpMode.MotorTarget.BL_ONLY);
        gamepad.cross = true;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(Math.abs(xmlFlPwr[ZERO_INT]) > EPS);
        gamepad.cross = false;
        opMode.tickLoop(DT_TWENTY_MS);

        opMode.setSelectedMotor(CalibrationOpMode.MotorTarget.BR_ONLY);
        gamepad.cross = true;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(Math.abs(xmlFrPwr[ZERO_INT]) > EPS);
        gamepad.cross = false;

        opMode.stopMatch();
    }

    @Test
    public void verifyZeroServoMotionDuringInitAndPage2EndpointLatchingToDump() throws IOException {
        File dumpFile = tempFolder.newFile(DUMP_FILE_NAME);
        Gamepad gamepad = new Gamepad();
        CalibrationOpMode opMode = new CalibrationOpMode();
        opMode.telemetry = null;
        opMode.setDumpFileForTest(dumpFile);
        opMode.setGamepadForTest(gamepad);
        opMode.initialize();

        assertFalse(opMode.getTurretServo().isFlushedOnce());
        assertFalse(opMode.getHoodServo().isFlushedOnce());
        assertFalse(opMode.getPlowServo().isFlushedOnce());
        assertFalse(opMode.getLimelightServo().isFlushedOnce());

        for (int i = ZERO_INT; i < BLANKOUT_CLEAR_TICKS; i++) {
            opMode.tickInitLoop();
        }
        assertFalse(opMode.getTurretServo().isFlushedOnce());
        assertFalse(opMode.getHoodServo().isFlushedOnce());
        assertFalse(opMode.getPlowServo().isFlushedOnce());
        assertFalse(opMode.getLimelightServo().isFlushedOnce());

        opMode.startMatch();
        assertTrue(opMode.getTurretServo().isFlushedOnce());
        assertTrue(opMode.getHoodServo().isFlushedOnce());
        assertTrue(opMode.getPlowServo().isFlushedOnce());
        assertTrue(opMode.getLimelightServo().isFlushedOnce());
        assertEquals(
                IntakeConfig.PLOW_LIFTED_POSITION,
                opMode.getPlowServo().getLastWrittenPosition(),
                TIGHT_EPS);
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                opMode.getLimelightServo().getLastWrittenPosition(),
                TIGHT_EPS);

        opMode.setActivePage(CalibrationOpMode.InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR);
        opMode.setSelectedMotor(CalibrationOpMode.MotorTarget.ALL_STOP);
        opMode.setSelectedServo(CalibrationOpMode.ServoTarget.PLOW);

        pressDpadUp(opMode, gamepad);
        pressDpadUp(opMode, gamepad);
        double expectedLifted = IntakeConfig.PLOW_LIFTED_POSITION + TWO_DOUBLE * CalibrationOpMode.COARSE_SERVO_STEP;
        pressCross(opMode, gamepad);
        assertEquals(expectedLifted, opMode.getSnapshot().plowLiftedPos, TIGHT_EPS);

        for (int i = ZERO_INT; i < TWELVE_INT; i++) {
            pressDpadUp(opMode, gamepad);
        }
        double expectedDeployed = expectedLifted + TWELVE_INT * CalibrationOpMode.COARSE_SERVO_STEP;
        pressCircle(opMode, gamepad);
        assertEquals(expectedDeployed, opMode.getSnapshot().plowDeployedPos, TIGHT_EPS);

        opMode.setSelectedServo(CalibrationOpMode.ServoTarget.HOOD);
        double startHood = opMode.getSnapshot().liveHoodPwm;
        pressDpadUp(opMode, gamepad);
        double expectedHoodMin = startHood + CalibrationOpMode.COARSE_SERVO_STEP;
        pressCross(opMode, gamepad);
        assertEquals(expectedHoodMin, opMode.getSnapshot().hoodMinClamp, TIGHT_EPS);

        for (int i = ZERO_INT; i < TWENTY_FOUR_INT; i++) {
            pressDpadUp(opMode, gamepad);
        }
        double expectedHoodMax = expectedHoodMin + TWENTY_FOUR_INT * CalibrationOpMode.COARSE_SERVO_STEP;
        pressCircle(opMode, gamepad);
        assertEquals(expectedHoodMax, opMode.getSnapshot().hoodMaxClamp, TIGHT_EPS);

        pressOptions(opMode, gamepad);
        assertTrue(opMode.isLastSaveSucceeded());
        String dumpText = new String(Files.readAllBytes(dumpFile.toPath()), StandardCharsets.UTF_8);
        assertTrue(dumpText.contains(String.format(
                Locale.US,
                "public static final double PLOW_LIFTED_POSITION = %.4f;",
                expectedLifted)));
        assertTrue(dumpText.contains(String.format(
                Locale.US,
                "public static final double PLOW_DEPLOYED_POSITION = %.4f;",
                expectedDeployed)));
        assertTrue(dumpText.contains(String.format(
                Locale.US,
                "public static final double HOOD_MIN_CLAMP = %.3f;",
                expectedHoodMin)));
        assertTrue(dumpText.contains(String.format(
                Locale.US,
                "public static final double HOOD_MAX_CLAMP = %.3f;",
                expectedHoodMax)));
        assertTrue(opMode.getLastDumpSummary().contains(String.format(
                Locale.US,
                "Plow=(%.4f/%.4f)",
                expectedLifted,
                expectedDeployed)));

        opMode.stopMatch();
    }

    @Test
    public void verifyPage4SchmittHysteresisFeedGateManualForceAndPage2CoupledShoot() {
        double[] leftFlyRpmHolder = new double[] {PAGE4_UNDERSPEED_RPM};
        double[] rightFlyRpmHolder = new double[] {PAGE4_UNDERSPEED_RPM};
        DcMotorEx mockLeftFly = createVariableRpmMockMotor(
                MOCK_MOTOR_AMPS, leftFlyRpmHolder, TurretConfig.FLYWHEEL_TICKS_PER_REV);
        DcMotorEx mockRightFly = createVariableRpmMockMotor(
                MOCK_MOTOR_AMPS, rightFlyRpmHolder, TurretConfig.FLYWHEEL_TICKS_PER_REV);

        Gamepad gamepad = new Gamepad();
        CalibrationOpMode opMode = new CalibrationOpMode();
        opMode.telemetry = null;
        opMode.setGamepadForTest(gamepad);
        opMode.setMotorsForTest(
                null,
                null,
                null,
                null,
                null,
                null,
                mockLeftFly,
                mockRightFly);
        opMode.initialize();
        opMode.startMatch();

        opMode.setActivePage(CalibrationOpMode.InspectorPage.DISTANCE_SHOT_HOOD_AND_LUT_TUNER);
        gamepad.right_trigger = TRIGGER_EIGHTY;
        gamepad.cross = true;
        opMode.tickLoop(DT_TWENTY_MS);
        assertFalse(opMode.isFlywheelReady());
        assertEquals(CalibrationOpMode.FEED_GATE_WAITING_RPM, opMode.getPage4FeedGateStatus());
        assertEquals(ZERO_DOUBLE, opMode.getTransferMotor().getLastAppliedPower(), TIGHT_EPS);
        assertEquals(ZERO_DOUBLE, opMode.getOuttakeMotor().getLastAppliedPower(), TIGHT_EPS);

        leftFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        rightFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        for (int i = ZERO_INT; i < TWELVE_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertTrue(opMode.isFlywheelReady());
        assertEquals(CalibrationOpMode.FEED_GATE_READY_FEEDING, opMode.getPage4FeedGateStatus());
        assertEquals(IntakeConfig.TRANSFER_FEED_POWER, opMode.getTransferMotor().getLastAppliedPower(), EPS);
        assertEquals(IntakeConfig.OUTTAKE_FEED_POWER, opMode.getOuttakeMotor().getLastAppliedPower(), EPS);

        double minorSagRpm = 4100.0;
        leftFlyRpmHolder[ZERO_INT] = minorSagRpm;
        rightFlyRpmHolder[ZERO_INT] = minorSagRpm;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(opMode.isFlywheelReady());
        assertEquals(CalibrationOpMode.FEED_GATE_READY_FEEDING, opMode.getPage4FeedGateStatus());
        assertEquals(IntakeConfig.TRANSFER_FEED_POWER, opMode.getTransferMotor().getLastAppliedPower(), EPS);

        double deepSagRpm = 3600.0;
        leftFlyRpmHolder[ZERO_INT] = deepSagRpm;
        rightFlyRpmHolder[ZERO_INT] = deepSagRpm;
        opMode.tickLoop(DT_TWENTY_MS);
        assertFalse(opMode.isFlywheelReady());
        assertEquals(CalibrationOpMode.FEED_GATE_WAITING_RPM, opMode.getPage4FeedGateStatus());
        assertEquals(ZERO_DOUBLE, opMode.getTransferMotor().getTargetPower(), TIGHT_EPS);
        assertEquals(ZERO_DOUBLE, opMode.getOuttakeMotor().getLastAppliedPower(), TIGHT_EPS);

        double midRecoveryRpm = 4000.0;
        leftFlyRpmHolder[ZERO_INT] = midRecoveryRpm;
        rightFlyRpmHolder[ZERO_INT] = midRecoveryRpm;
        for (int i = ZERO_INT; i < TWELVE_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertFalse(opMode.isFlywheelReady());
        assertEquals(CalibrationOpMode.FEED_GATE_WAITING_RPM, opMode.getPage4FeedGateStatus());
        assertEquals(ZERO_DOUBLE, opMode.getTransferMotor().getLastAppliedPower(), TIGHT_EPS);

        leftFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        rightFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        for (int i = ZERO_INT; i < TWELVE_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertTrue(opMode.isFlywheelReady());
        assertEquals(CalibrationOpMode.FEED_GATE_READY_FEEDING, opMode.getPage4FeedGateStatus());
        assertEquals(IntakeConfig.TRANSFER_FEED_POWER, opMode.getTransferMotor().getLastAppliedPower(), EPS);

        leftFlyRpmHolder[ZERO_INT] = ZERO_DOUBLE;
        rightFlyRpmHolder[ZERO_INT] = ZERO_DOUBLE;
        gamepad.left_trigger = TRIGGER_EIGHTY;
        for (int i = ZERO_INT; i < TWELVE_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertEquals(CalibrationOpMode.FEED_GATE_MANUAL_FORCE, opMode.getPage4FeedGateStatus());
        assertEquals(IntakeConfig.TRANSFER_FEED_POWER, opMode.getTransferMotor().getLastAppliedPower(), EPS);
        assertEquals(IntakeConfig.OUTTAKE_FEED_POWER, opMode.getOuttakeMotor().getLastAppliedPower(), EPS);

        gamepad.left_trigger = ZERO_FLOAT;
        gamepad.right_trigger = ZERO_FLOAT;
        gamepad.cross = false;
        opMode.tickLoop(DT_TWENTY_MS);

        opMode.setActivePage(CalibrationOpMode.InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR);
        opMode.setSelectedMotor(CalibrationOpMode.MotorTarget.TRANSFER_AND_OUTTAKE);
        gamepad.cross = true;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(opMode.getLeftFlywheel().getLastAppliedPower() >= TurretConfig.FLYWHEEL_WARM_IDLE_POWER - EPS);
        assertTrue(opMode.getRightFlywheel().getLastAppliedPower() >= TurretConfig.FLYWHEEL_WARM_IDLE_POWER - EPS);
        assertEquals(ZERO_DOUBLE, opMode.getTransferMotor().getLastAppliedPower(), TIGHT_EPS);
        for (int i = ZERO_INT; i < TWELVE_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertEquals(CalibrationOpMode.BREAKAWAY_TEST_POWER, opMode.getTransferMotor().getLastAppliedPower(), EPS);
        assertEquals(CalibrationOpMode.BREAKAWAY_TEST_POWER, opMode.getOuttakeMotor().getLastAppliedPower(), EPS);
        gamepad.cross = false;

        gamepad.circle = true;
        for (int i = ZERO_INT; i < TWELVE_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertEquals(ZERO_DOUBLE, opMode.getLeftFlywheel().getLastAppliedPower(), TIGHT_EPS);
        assertEquals(ZERO_DOUBLE, opMode.getRightFlywheel().getLastAppliedPower(), TIGHT_EPS);
        assertEquals(-IntakeConfig.OUTTAKE_REVERSE_POWER, opMode.getTransferMotor().getLastAppliedPower(), EPS);
        assertEquals(-IntakeConfig.OUTTAKE_REVERSE_POWER, opMode.getOuttakeMotor().getLastAppliedPower(), EPS);
        gamepad.circle = false;
        opMode.tickLoop(DT_TWENTY_MS);

        opMode.setSelectedMotor(CalibrationOpMode.MotorTarget.SHOOT_WITH_FLYWHEELS);
        leftFlyRpmHolder[ZERO_INT] = PAGE4_UNDERSPEED_RPM;
        rightFlyRpmHolder[ZERO_INT] = PAGE4_UNDERSPEED_RPM;
        gamepad.right_trigger = TRIGGER_EIGHTY;
        opMode.tickLoop(DT_TWENTY_MS);
        assertTrue(opMode.getLeftFlywheel().getLastAppliedPower() > TurretConfig.FLYWHEEL_WARM_IDLE_POWER);
        assertEquals(ZERO_DOUBLE, opMode.getTransferMotor().getLastAppliedPower(), TIGHT_EPS);
        assertEquals(ZERO_DOUBLE, opMode.getOuttakeMotor().getLastAppliedPower(), TIGHT_EPS);

        leftFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        rightFlyRpmHolder[ZERO_INT] = PAGE4_READY_RPM;
        for (int i = ZERO_INT; i < TWELVE_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertEquals(IntakeConfig.TRANSFER_FEED_POWER, opMode.getTransferMotor().getLastAppliedPower(), EPS);
        assertEquals(IntakeConfig.OUTTAKE_FEED_POWER, opMode.getOuttakeMotor().getLastAppliedPower(), EPS);

        gamepad.right_trigger = ZERO_FLOAT;
        gamepad.circle = true;
        for (int i = ZERO_INT; i < TWENTY_FOUR_INT; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertEquals(ZERO_DOUBLE, opMode.getLeftFlywheel().getLastAppliedPower(), TIGHT_EPS);
        assertEquals(-IntakeConfig.OUTTAKE_REVERSE_POWER, opMode.getTransferMotor().getLastAppliedPower(), EPS);
        assertEquals(-IntakeConfig.OUTTAKE_REVERSE_POWER, opMode.getOuttakeMotor().getLastAppliedPower(), EPS);
        gamepad.circle = false;

        opMode.stopMatch();
    }

    @Test
    public void verifyPinpointAndColorI2cHealthDiagnosticsAndRawEncoders() {
        MockPinpointProbe pinpointProbe = new MockPinpointProbe();
        MockColorProbe colorProbe = new MockColorProbe();
        Gamepad gamepad = new Gamepad();

        CalibrationOpMode opMode = new CalibrationOpMode();
        opMode.telemetry = null;
        opMode.setGamepadForTest(gamepad);
        opMode.setPinpointProbeForTest(pinpointProbe);
        opMode.setColorProbeForTest(colorProbe);
        opMode.initialize();

        pinpointProbe.setState(1234, -567, Math.toRadians(45.0));
        opMode.tickInitLoop();
        opMode.tickInitLoop();
        assertEquals(CalibrationOpMode.PP_HEALTH_READY, opMode.getPinpointI2cHealth());
        assertEquals(CalibrationOpMode.PINPOINT_EXPECTED_DEVICE_ID, opMode.getPinpointDeviceId());
        assertEquals(1234, opMode.getCurrentEncoderX());
        assertEquals(-567, opMode.getCurrentEncoderY());
        assertEquals(45.0, opMode.getCurrentHeadingDeg(), EPS);
        assertEquals(CalibrationOpMode.COLOR_HEALTH_OK_40HZ, opMode.getColorI2cHealth());

        opMode.startMatch();

        pinpointProbe.setHealth(
                CalibrationOpMode.PINPOINT_EXPECTED_DEVICE_ID,
                GoBildaPinpointDriver.DeviceStatus.CALIBRATING);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.PP_HEALTH_CALIBRATING, opMode.getPinpointI2cHealth());

        pinpointProbe.setHealth(
                CalibrationOpMode.PINPOINT_EXPECTED_DEVICE_ID,
                GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.PP_HEALTH_FAULT_NO_PODS, opMode.getPinpointI2cHealth());

        pinpointProbe.setHealth(
                CalibrationOpMode.PINPOINT_EXPECTED_DEVICE_ID,
                GoBildaPinpointDriver.DeviceStatus.FAULT_IMU_RUNAWAY);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.PP_HEALTH_FAULT_IMU_RUNAWAY, opMode.getPinpointI2cHealth());

        pinpointProbe.setHealth(
                CalibrationOpMode.PINPOINT_EXPECTED_DEVICE_ID,
                GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.PP_HEALTH_DEAD_NACK, opMode.getPinpointI2cHealth());

        pinpointProbe.setHealth(ZERO_INT, GoBildaPinpointDriver.DeviceStatus.READY);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.PP_HEALTH_DEAD_NACK, opMode.getPinpointI2cHealth());

        colorProbe.setReading(ZERO_DOUBLE, YELLOW_R, YELLOW_G, YELLOW_B);
        opMode.tickLoop(DT_TWENTY_MS);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.COLOR_HEALTH_DEAD_NACK, opMode.getColorI2cHealth());

        colorProbe.setReading(POLLEN_ENTER_MM, YELLOW_R, YELLOW_G, YELLOW_B);
        opMode.setActivePage(CalibrationOpMode.InspectorPage.PINPOINT_SPIN_OFFSET_SOLVER);
        pinpointProbe.setHealth(
                CalibrationOpMode.PINPOINT_EXPECTED_DEVICE_ID,
                GoBildaPinpointDriver.DeviceStatus.READY);
        opMode.tickLoop(DT_TWENTY_MS);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.PP_HEALTH_READY, opMode.getPinpointI2cHealth());
        assertEquals(CalibrationOpMode.COLOR_HEALTH_OK_40HZ, opMode.getColorI2cHealth());

        opMode.setPinpointProbeForTest(null);
        opMode.setColorProbeForTest(null);
        opMode.tickLoop(DT_TWENTY_MS);
        opMode.tickLoop(DT_TWENTY_MS);
        assertEquals(CalibrationOpMode.PP_HEALTH_DEAD_NACK, opMode.getPinpointI2cHealth());
        assertEquals(CalibrationOpMode.COLOR_HEALTH_DEAD_NACK, opMode.getColorI2cHealth());

        opMode.stopMatch();
    }

    private static DcMotorEx createPowerTrackingMotor(double[] powerHolder) {
        return (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(),
                new Class<?>[] {DcMotorEx.class},
                (proxy, method, args) -> {
                    String name = method.getName();
                    if ("setPower".equals(name) && args != null && args.length == ONE_INT) {
                        powerHolder[ZERO_INT] = ((Double) args[ZERO_INT]).doubleValue();
                        return null;
                    }
                    Class<?> rt = method.getReturnType();
                    if (rt == boolean.class) {
                        return Boolean.FALSE;
                    }
                    if (rt == int.class) {
                        return Integer.valueOf(ZERO_INT);
                    }
                    if (rt == double.class) {
                        return Double.valueOf(ZERO_DOUBLE);
                    }
                    return null;
                });
    }

    private static DcMotorEx createMockMotor(double amps, double rpm, double ticksPerRev) {
        return createVariableRpmMockMotor(amps, new double[] {rpm}, ticksPerRev);
    }

    private static DcMotorEx createVariableRpmMockMotor(
            double amps, double[] rpmHolder, double ticksPerRev) {
        return (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(),
                new Class<?>[] {DcMotorEx.class},
                (proxy, method, args) -> {
                    String name = method.getName();
                    if ("getCurrent".equals(name)) {
                        return Double.valueOf(amps);
                    }
                    if ("getVelocity".equals(name)) {
                        double ticksPerSec = (rpmHolder[ZERO_INT] / SECONDS_PER_MIN) * ticksPerRev;
                        return Double.valueOf(ticksPerSec);
                    }
                    Class<?> rt = method.getReturnType();
                    if (rt == boolean.class) {
                        return Boolean.FALSE;
                    }
                    if (rt == int.class) {
                        return Integer.valueOf(ZERO_INT);
                    }
                    if (rt == double.class) {
                        return Double.valueOf(ZERO_DOUBLE);
                    }
                    return null;
                });
    }

    private static void executePage3CalibrationSequence(
            CalibrationOpMode opMode,
            Gamepad gamepad,
            MockPinpointProbe pinpointProbe) {
        pressCross(opMode, gamepad);
        assertTrue(opMode.isImuAuditRunning());
        for (int i = ZERO_INT; i < IMU_AUDIT_TICKS; i++) {
            opMode.tickLoop(DT_TWENTY_MS);
        }
        assertFalse(opMode.isImuAuditRunning());
        assertTrue(opMode.isImuAuditPassed());

        pressSquare(opMode, gamepad);
        assertEquals(
                CalibrationOpMode.PinpointStep.PUSH_FORWARD_POLARITY,
                opMode.getPinpointStep());
        int pushTicks = (int) Math.round(
                PUSH_DISTANCE_M
                        * ChassisConfig.MM_PER_METER
                        * SensorConfig.PINPOINT_FOUR_BAR_TICKS_PER_MM);
        pinpointProbe.setState(-pushTicks, ZERO_INT, ZERO_DOUBLE);
        pressCross(opMode, gamepad);
        assertEquals(
                CalibrationOpMode.PinpointStep.PUSH_LEFT_POLARITY,
                opMode.getPinpointStep());

        pinpointProbe.setState(-pushTicks, pushTicks, ZERO_DOUBLE);
        pressCross(opMode, gamepad);
        assertEquals(
                CalibrationOpMode.PinpointStep.SPIN_TO_SOLVE_OFFSETS,
                opMode.getPinpointStep());

        pressCross(opMode, gamepad);
        assertTrue(opMode.isSpinRecording());
        int baseEncX = pinpointProbe.getEncoderX();
        int baseEncY = pinpointProbe.getEncoderY();
        double totalAngleRad = SPIN_REVOLUTIONS * TWO_DOUBLE * Math.PI;
        for (int step = ONE_INT; step <= SPIN_SAMPLE_STEPS; step++) {
            double deltaTheta = totalAngleRad * ((double) step / (double) SPIN_SAMPLE_STEPS);
            double rawFwdMm = TRUE_FWD_OFFSET_MM * deltaTheta;
            double rawStrMm = TRUE_STRAFE_OFFSET_MM * deltaTheta;
            int encX = baseEncX
                    + (int) Math.round(rawFwdMm * SensorConfig.PINPOINT_FOUR_BAR_TICKS_PER_MM);
            int encY = baseEncY
                    + (int) Math.round(rawStrMm * SensorConfig.PINPOINT_FOUR_BAR_TICKS_PER_MM);
            pinpointProbe.setState(encX, encY, deltaTheta);
            opMode.tickLoop(DT_TWENTY_MS);
        }
        pressCircle(opMode, gamepad);
    }

    private static void pressLeftBumper(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.left_bumper = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.left_bumper = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }

    private static void pressRightBumper(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.right_bumper = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.right_bumper = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }

    private static void pressCross(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.cross = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.cross = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }

    private static void pressCircle(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.circle = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.circle = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }

    private static void pressSquare(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.square = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.square = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }

    private static void pressTriangle(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.triangle = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.triangle = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }

    private static void pressShare(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.share = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.share = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }

    private static void pressOptions(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.options = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.options = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }

    private static void pressDpadUp(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.dpad_up = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.dpad_up = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }

    private static void pressDpadDown(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.dpad_down = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.dpad_down = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }

    private static void pressDpadRight(CalibrationOpMode opMode, Gamepad gamepad) {
        gamepad.dpad_right = true;
        opMode.tickLoop(DT_TWENTY_MS);
        gamepad.dpad_right = false;
        opMode.tickLoop(DT_TWENTY_MS);
    }
}
