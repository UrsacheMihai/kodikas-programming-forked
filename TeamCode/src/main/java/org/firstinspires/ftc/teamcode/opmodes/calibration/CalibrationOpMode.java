package org.firstinspires.ftc.teamcode.opmodes.calibration;

import com.google.gson.Gson;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLFieldMap;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.config.CalibrationDumpWriter;
import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.ControlsConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.HardwarePorts;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.SensorConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.kodikas.ftclib.ballistics.BallisticProfile;
import org.kodikas.ftclib.ballistics.SotmSolver;
import org.kodikas.ftclib.calibration.CameraExtrinsicSolver;
import org.kodikas.ftclib.calibration.DeadWheelSpinCalibrator;
import org.kodikas.ftclib.calibration.DriftCompensatedSpinSolver;
import org.kodikas.ftclib.calibration.DynamicSotmCalibrator;
import org.kodikas.ftclib.calibration.ImuYawScalarCalibrator;
import org.kodikas.ftclib.calibration.KinematicArcCameraSolver;
import org.kodikas.ftclib.calibration.OdometryScaleAndSkewSolver;
import org.kodikas.ftclib.calibration.OriginReconciliationSolver;
import org.kodikas.ftclib.calibration.TurretAimCalibrator;
import org.kodikas.ftclib.hardware.CachedMotor;
import org.kodikas.ftclib.hardware.CachedServo;
import org.kodikas.ftclib.hardware.KodiOpMode;
import org.kodikas.ftclib.hardware.LynxHubManager;
import org.kodikas.ftclib.hardware.PowerBudgeter;
import org.kodikas.ftclib.math.MathUtil;

@TeleOp(name = "Kodi Calibration & Inspector", group = "Calibration")
public final class CalibrationOpMode extends KodiOpMode {

    public enum InspectorPage {
        VISION_AND_COLOR_INSPECTOR,
        SERVOS_AND_MOTORS_POWER_INSPECTOR,
        PINPOINT_SPIN_OFFSET_SOLVER,
        DISTANCE_SHOT_HOOD_AND_LUT_TUNER
    }

    public enum ServoTarget {
        NONE,
        TURRET,
        HOOD,
        PLOW,
        LIMELIGHT,
        LIMELIGHT_1500US_HORN_OFF
    }

    public enum MotorTarget {
        ALL_STOP,
        FL_ONLY,
        FR_ONLY,
        BL_ONLY,
        BR_ONLY,
        DRIVE_STICK_LIVE,
        TRANSFER_AND_OUTTAKE,
        TRANSFER_ONLY,
        OUTTAKE_ONLY,
        L_FLYWHEEL,
        R_FLYWHEEL,
        BOTH_FLYWHEELS,
        SHOOT_WITH_FLYWHEELS
    }

    public enum PinpointStep {
        IMU_10S_AUDIT,
        PUSH_FORWARD_POLARITY,
        PUSH_LEFT_POLARITY,
        SPIN_TO_SOLVE_OFFSETS,
        YAW_SCALAR_MULTI_TURN,
        WALL_RAIL_SCALE_AND_SKEW,
        CORNER_4_HEADING_COR
    }

    public enum LutField {
        HOOD_PITCH,
        SCORING_POWER,
        TOF_SEC,
        DISTANCE_M
    }

    public enum Page4Mode {
        LUT_TUNING,
        TURRET_AIM_CAL,
        SOTM_STRAFE_TEFF,
        SOTM_RADIAL_DIAG,
        SOTM_SPIN_LATENCY
    }

    public interface PinpointProbe {
        void update();
        int getEncoderX();
        int getEncoderY();
        double getUnwrappedHeadingRad();
        void reset();

        default int getDeviceId() {
            return PINPOINT_EXPECTED_DEVICE_ID;
        }

        default GoBildaPinpointDriver.DeviceStatus getDeviceStatus() {
            return GoBildaPinpointDriver.DeviceStatus.READY;
        }
    }

    public interface AprilTagExtrinsicProbe {
        boolean readCameraSpaceObservation(double[] outBuf);

        default boolean readLiveTagMetrics(double[] outMetrics) {
            return false;
        }
    }

    public static final int EXTRINSIC_BUF_LEN = 5;
    public static final int EXTRINSIC_IDX_VALID = 0;
    public static final int EXTRINSIC_IDX_CAM_TO_TAG_X = 1;
    public static final int EXTRINSIC_IDX_CAM_TO_TAG_Y = 2;
    public static final int EXTRINSIC_IDX_CAM_TO_TAG_Z = 3;
    public static final int EXTRINSIC_IDX_MEASURED_PITCH_RAD = 4;

    public static final int LIVE_TAG_METRICS_LEN = 10;
    public static final int LIVE_TAG_IDX_SEEN = 0;
    public static final int LIVE_TAG_IDX_COUNT = 1;
    public static final int LIVE_TAG_IDX_BEST_ID = 2;
    public static final int LIVE_TAG_IDX_LOCKED = 3;
    public static final int LIVE_TAG_IDX_DIST_M = 4;
    public static final int LIVE_TAG_IDX_TX_DEG = 5;
    public static final int LIVE_TAG_IDX_TY_DEG = 6;
    public static final int LIVE_TAG_IDX_YAW_DEG = 7;
    public static final int LIVE_TAG_IDX_HORIZ_CAM_DIST_M = 8;
    public static final int LIVE_TAG_IDX_OPTICAL_ELEV_RAD = 9;

    public static final double COARSE_SERVO_STEP = 0.010;
    public static final double FINE_SERVO_STEP = 0.002;
    public static final double BREAKAWAY_TEST_POWER = 0.15;
    public static final double SPIN_CALIBRATION_MAX_POWER = 0.30;
    public static final double MIN_KNOT_SPACING_M = 0.05;
    public static final double USB_UPLOAD_L2_THRESHOLD = 0.50;

    public static final String POLLEN_YES_ACCESSIBLE = "YES_ACCESSIBLE";
    public static final String POLLEN_NO_OPPONENT_HALF = "NO_OPPONENT_HALF";
    public static final String POLLEN_NO_HIVE_FRAME = "NO_HIVE_FRAME";
    public static final String POLLEN_NO_WALL_BOUNDS = "NO_WALL_BOUNDS";

    public static final String COLOR_MSG_POLLEN_ENTERING = "POLLEN_ENTERING!";
    public static final String COLOR_MSG_OBJECT_NOT_YELLOW = "OBJECT_NOT_YELLOW";
    public static final String COLOR_MSG_CLEAR = "CLEAR";

    public static final String FEED_GATE_READY_FEEDING = "READY_FEEDING";
    public static final String FEED_GATE_WAITING_RPM = "WAITING_RPM";
    public static final String FEED_GATE_MANUAL_FORCE = "MANUAL_FORCE";
    public static final String FEED_GATE_READY_HOLD_CROSS = "READY_HOLD_CROSS";
    public static final String FEED_GATE_REVERSING = "REVERSING";
    public static final String FEED_GATE_IDLE = "IDLE";

    public static final String PP_HEALTH_READY = "READY";
    public static final String PP_HEALTH_CALIBRATING = "CALIBRATING";
    public static final String PP_HEALTH_FAULT_NO_PODS = "FAULT_NO_PODS_DETECTED";
    public static final String PP_HEALTH_FAULT_X_POD = "FAULT_X_POD_NOT_DETECTED";
    public static final String PP_HEALTH_FAULT_Y_POD = "FAULT_Y_POD_NOT_DETECTED";
    public static final String PP_HEALTH_FAULT_IMU_RUNAWAY = "FAULT_IMU_RUNAWAY";
    public static final String PP_HEALTH_DEAD_NACK = "DEAD_NACK_CHECK_I2C1_NOT_DIGITAL_PORT_AND_HUB";
    public static final String COLOR_HEALTH_OK_40HZ = "OK_40HZ";
    public static final String COLOR_HEALTH_DEAD_NACK = "DEAD_NACK_CHECK_I2C0_AND_HUB";
    public static final int PINPOINT_EXPECTED_DEVICE_ID = 2;

    private static final InspectorPage[] PAGES = InspectorPage.values();
    private static final ServoTarget[] SERVO_TARGETS = ServoTarget.values();
    private static final MotorTarget[] MOTOR_TARGETS = MotorTarget.values();
    private static final PinpointStep[] PINPOINT_STEPS = PinpointStep.values();
    private static final LutField[] LUT_FIELDS = LutField.values();
    private static final Page4Mode[] PAGE4_MODES = Page4Mode.values();

    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final int TWO_INT = 2;
    private static final int THREE_INT = 3;
    private static final int NEG_ONE_INT = -1;
    private static final int INVALID_TAG_ID = -1;
    private static final int FMAP_MATRIX_LEN = 16;
    private static final int ASSET_READ_BUF_SIZE = 4096;
    private static final int EOF_MARKER = -1;
    private static final int ONE_DEC = 1;
    private static final int TWO_DEC = 2;
    private static final int THREE_DEC = 3;
    private static final int FOUR_DEC = 4;
    private static final int ZERO_DEC = 0;
    private static final int INVALID_DEVICE_ID_NEG_ONE = -1;
    private static final int PINPOINT_REPROBE_INTERVAL_POLLS = 25;
    private static final int COLOR_REPROBE_INTERVAL_POLLS = 20;
    private static final int SCRATCH_DIGITS_LEN = 24;
    private static final int TEL_SB_CAPACITY = 96;
    private static final int TEL_SOLVER_SB_CAPACITY = 256;
    private static final int DEFAULT_YAW_REVOLUTIONS = 5;
    private static final int MAX_YAW_REVOLUTIONS = 10;
    private static final int MAX_FORMAT_DECIMALS = 6;
    private static final long ZERO_LONG = 0L;
    private static final long ONE_LONG = 1L;
    private static final long TEN_LONG = 10L;
    private static final long[] POW10_TABLE = new long[] {
            1L, 10L, 100L, 1_000L, 10_000L, 100_000L, 1_000_000L
    };
    private static final float ZERO_FLOAT = 0.0f;

    private static final double ZERO_DOUBLE = 0.0;
    private static final double HALF_DOUBLE = 0.5;
    private static final double ONE_DOUBLE = 1.0;
    private static final double NEG_ONE_DOUBLE = -1.0;
    private static final double DEFAULT_DT_SEC = 0.01;
    private static final double NO_NOMINAL_SLEW = 0.0;
    private static final double TIME_EPSILON_SEC = 1.0e-6;
    private static final double IMU_DURATION_EPSILON_SEC = 1.0e-4;
    private static final double IMU_AUDIT_SAMPLE_INTERVAL_SEC = 0.02;
    private static final double MIN_SPIN_HEADING_STEP_RAD = 0.005;
    private static final double MIN_SAFE_DENOM = 1.0e-4;
    private static final double STICK_AND_TRIGGER_DEADBAND = 0.05;
    private static final double MOTOR_ACTIVE_EPSILON = 1.0e-3;
    private static final double MIN_TAG_DIST_M = 0.25;
    private static final double DEFAULT_DESIRED_TAG_DIST_M = 1.50;
    private static final double REF_TAG_DISTANCE_STEP_M = 0.05;
    private static final double WALL_REF_TAG_HEIGHT_Z_M = 0.55;
    private static final double COARSE_DISTANCE_STEP_M = 0.10;
    private static final double FINE_DISTANCE_STEP_M = 0.02;
    private static final double MAX_LUT_DISTANCE_M = 5.0;
    private static final double COARSE_TOF_STEP_SEC = 0.02;
    private static final double FINE_TOF_STEP_SEC = 0.005;
    private static final double MAX_LUT_TOF_SEC = 3.0;
    private static final double COARSE_POWER_STEP = 0.02;
    private static final double FINE_POWER_STEP = 0.005;
    private static final double FLYWHEEL_POLARITY_WARN_VEL = -50.0;
    private static final double VALID_FLAG_ONE = 1.0;
    private static final double VALID_FLAG_THRESHOLD = 0.5;
    private static final double HSV_EPSILON = 1.0e-3;
    private static final double SERVO_PWM_MIN_US = 500.0;
    private static final double SERVO_PWM_SPAN_US = 2000.0;
    private static final double SERVO_CENTER_NORM = 0.50;
    private static final double TURRET_CENTER_MIN_PWM = 0.10;
    private static final double TURRET_CENTER_MAX_PWM = 0.90;
    private static final double DEFAULT_WALL_RAIL_TILES = 4.0;
    private static final double WALL_RAIL_TILE_STEP_MM =
            FieldConfig.TILE_INNER_PITCH_METERS * ChassisConfig.MM_PER_METER;
    private static final double WALL_RAIL_FINE_STEP_MM = 10.0;
    private static final double MAX_WALL_RAIL_DIST_MM = 3600.0;
    private static final double SE2_SMALL_ANGLE_RAD = 1.0e-5;
    private static final double SIX_DOUBLE = 6.0;
    private static final double TWENTY_FOUR_DOUBLE = 24.0;
    private static final double PERCENT_SCALE = 100.0;
    private static final double COR_CLOSURE_ANGLE_TOL_RAD = Math.toRadians(20.0);
    private static final double TAG_SIZE_MM = FieldConfig.APRILTAG_SIZE_M * ChassisConfig.MM_PER_METER;
    private static final double MS_PER_SEC = 1000.0;
    private static final double SOTM_CAL_DRIVE_MAX_POWER = 0.55;
    private static final double SOTM_MISS_COARSE_STEP_M = 0.05;
    private static final double SOTM_MISS_FINE_STEP_M = 0.01;
    private static final double SOTM_MISS_MAX_ABS_M = 1.0;
    private static final double MIN_RADIAL_DIST_EPS_M = 1.0e-4;

    private static final int RGB_CHANNEL_COUNT = 3;
    private static final int IDX_RED = 0;
    private static final int IDX_GREEN = 1;
    private static final int IDX_BLUE = 2;
    private static final int IDX_HUE = 0;
    private static final int IDX_SAT = 1;

    private static final char SLASH_CHAR = '/';
    private static final String SLASH_PAIR = new String(new char[] {SLASH_CHAR, SLASH_CHAR});
    private static final String URL_SCHEME_HTTP = "http:" + SLASH_PAIR;
    private static final String LIMELIGHT_WEB_UI_TEXT =
            URL_SCHEME_HTTP + "192.168.43.1:5801 | USB 172.29.0.1:5801 | Stream :5800";

    private static final String WORKER_THREAD_NAME = "KodiCalLimelightWorker";
    private static final String FIELD_MAP_TYPE_FRC = "frc";
    private static final String FIELD_MAP_TYPE_FTC = "ftc";
    private static final String FMAP_KEY_TYPE = "type";
    private static final String FMAP_KEY_FIDUCIALS = "fiducials";
    private static final String FMAP_KEY_ID = "id";
    private static final String FMAP_KEY_SIZE = "size";
    private static final String FMAP_KEY_FAMILY = "family";
    private static final String FMAP_KEY_UNIQUE = "unique";
    private static final String FMAP_KEY_TRANSFORM = "transform";

    private static final String ASSET_APRILTAG_VPR = "AprilTag_Horizon.vpr";
    private static final String ASSET_FMAP = "biobuzz_tu09.fmap";
    private static final String ASSET_POLLEN_VPR = "Pollen_Detection.vpr";
    private static final String ASSET_SNAPSCRIPT_PY = "pollen_snapscript.py";
    private static final String ASSETS_DIR_ROOT = "TeamCode/src/main/assets";
    private static final String ASSETS_DIR_LOCAL = "src/main/assets";
    private static final String ASSETS_CLASSPATH_PREFIX = "assets/";
    private static final String SNAPSHOT_PREFIX = "kodi_cal_";
    private static final String MISSING_HW_SEP = ", ";

    private static final String STATUS_YES = "YES";
    private static final String STATUS_NO = "NO";
    private static final String STATUS_NONE = "NONE";
    private static final String STATUS_OK = "OK";
    private static final String STATUS_ERR = "ERR";
    private static final String STATUS_NO_LL = "NO_LL";
    private static final String STATUS_READY = "READY";
    private static final String STATUS_BUSY = "BUSY";
    private static final String STATUS_SAVED = "SAVED";
    private static final String STATUS_SAVING = "SAVING ";
    private static final String STATUS_SAVED_PREFIX = "SAVED ";
    private static final String STATUS_CONNECTED = "CONNECTED";
    private static final String STATUS_DISCONNECTED = "DISCONNECTED";
    private static final String STATUS_UPLOADING = "UPLOADING";
    private static final String STATUS_UPLOAD_OK = "UPLOAD_OK";
    private static final String STATUS_UPLOAD_ERR = "UPLOAD_ERR";
    private static final String STATUS_NA = "N/A";
    private static final String STATUS_ACTIVE = "RUNNING";
    private static final String STATUS_PASS = "PASS";
    private static final String STATUS_WAIT = "WAIT";
    private static final String STATUS_FWD = "FWD";
    private static final String STATUS_REV = "REV";
    private static final String STATUS_REV_WARN = "REV_WARN";
    private static final String STATUS_BUDGETED = "BUDGETED";
    private static final String STATUS_RAW_BYPASS = "RAW_BYPASS";
    private static final String STATUS_BENCH_LOCK = "BENCH_LOCK_0_DEG";
    private static final String STATUS_LIVE_HIVE_AIM = "LIVE_HIVE_AIM";
    private static final String STATUS_UNDER_HIVE_INHIBIT = "UNDER_HIVE_INHIBIT";
    private static final char DIGIT_ZERO_CHAR = '0';
    private static final char MINUS_CHAR = '-';
    private static final char DOT_CHAR = '.';
    private static final char COLON_CHAR = ':';
    private static final String LONG_MIN_STR = "-9223372036854775808";
    private static final String NAN_STR = "NaN";
    private static final String NEG_INF_STR = "-Inf";
    private static final String POS_INF_STR = "Inf";
    private static final String NEG_OVR_STR = "-OVR";
    private static final String POS_OVR_STR = "OVR";
    private static final String SEP_PIPE = " | ";
    private static final String SLASH_SEP = " / ";
    private static final String UNIT_FPS = "fps";
    private static final String UNIT_DEG_C = "C";
    private static final String UNIT_US_PIPE = "us | ";
    private static final String UNIT_DEG = "deg";
    private static final String UNIT_AMPS_PIPE = "A | ";
    private static final String PREFIX_SNAP = "Snap=";
    private static final String PREFIX_UP = " | Up=";
    private static final String PREFIX_H = "H=";
    private static final String PREFIX_DEG_S = "deg S=";
    private static final String LPAREN = "(";
    private static final String COMMA_SPACE = ", ";
    private static final String RPAREN = ")";
    private static final String HSV_PREFIX = "H[";
    private static final String HSV_DOTS = "..";
    private static final String HSV_MID = "] S>=";
    private static final String HSV_V_PREFIX = " V>=";
    private static final String ENC_X_PREFIX = "X=";
    private static final String ENC_Y_PREFIX = " Y=";
    private static final String ENC_H_PREFIX = " H=";
    private static final String DRIVE_SWAP_ACTIVE_TEXT = "FL<->BL_FR<->BR_ACTIVE";
    private static final String DRIVE_SWAP_DIRECT_TEXT = "DIRECT_NO_SWAP";
    private static final char SPACE_CHAR = ' ';
    private static final String STATUS_IDLE = "IDLE";
    private static final String STATUS_ROCK = "ROCK";
    private static final String STATUS_STR = "STR";
    private static final String STATUS_CORNER = "CORNER";
    private static final String STATUS_FID = "FID";
    private static final String PREFIX_N_EQ = "N=";
    private static final String PREFIX_OPT = " Opt=";
    private static final String PREFIX_SC = " Sc=";
    private static final String PREFIX_ASYM = " Asym=";
    private static final String PREFIX_TILT = "% Tilt=";
    private static final String PREFIX_REF = " Ref=";
    private static final String PREFIX_RUNS = " Runs=";
    private static final String PREFIX_KXY = " k=";
    private static final String PREFIX_SKEW = " Skew=";
    private static final String PREFIX_S_STATE = "S=";
    private static final String PREFIX_BI_STATE = " Bi=";
    private static final String PREFIX_RMS = " Rms=";
    private static final String PREFIX_SPR = " Spr=";
    private static final String PREFIX_CREEP = " Creep=";
    private static final String PREFIX_N_SPACE = " N=";
    private static final String PREFIX_DXDY = " d=";
    private static final String PREFIX_CLS = " Cls=";
    private static final String STATUS_SCALE_ERR = "SCALE_ERR";
    private static final String PREFIX_SC_EQ = " Sc=";
    private static final String PREFIX_R2_EQ = " R2=";
    private static final String PREFIX_H_PAREN = " H=(";
    private static final String PREFIX_L_PAREN = ") L=(";
    private static final String PREFIX_UP_PAREN = ") UP=(";
    private static final String PREFIX_DN_PAREN = ") DN=(";
    private static final String UNIT_MM_SLASH = "mm";
    private static final String PREFIX_D_EQ = " D=";
    private static final String PREFIX_SIGN_EQ = "m s=";
    private static final String PREFIX_C_EQ = " C=";
    private static final String PREFIX_K_EQ = " k=";
    private static final String PREFIX_GR_EQ = " GR=";
    private static final String PREFIX_P_PAREN = " P=(";
    private static final String PREFIX_BL_EQ = ") BL=";
    private static final String PREFIX_MISS_EQ = " miss=";
    private static final String PREFIX_VY_EQ = "m vy=";
    private static final String PREFIX_VX_EQ = "m vx=";
    private static final String PREFIX_OMEGA_EQ = "m w=";
    private static final String PREFIX_TEFF_EQ = " Teff=";
    private static final String PREFIX_DT_EQ = "s dT=";
    private static final String PREFIX_L_EQ = " L=";
    private static final String PREFIX_DTRAD_EQ = " dTrad=";
    private static final String PREFIX_TAUH_EQ = "s tauH=";
    private static final String PREFIX_TAU_EQ = " tau=";
    private static final String PREFIX_DTAU_EQ = "ms dTau=";
    private static final String PREFIX_BL_MS = "ms BL=";
    private static final String UNIT_M_SPACE = "m ";
    private static final String UNIT_S_RMS = "s Rms=";
    private static final String UNIT_DEG_R2 = "deg R2=";
    private static final String UNIT_DEG_RMS = "deg Rms=";

    private static final String TEL_PAGE = "Page";
    private static final String TEL_DUMP = "DumpSaved";
    private static final String TEL_LAST_DUMP_SUMMARY = "LastDumpSummary";
    private static final String TEL_MISSING_HW = "MissingHw";
    private static final String TEL_VBATT = "Vbatt";
    private static final String TEL_LL_STATUS = "LL_Status";
    private static final String TEL_LL_WEBUI = "LL_WebUI";
    private static final String TEL_LL_OPS = "LL_Ops";
    private static final String TEL_VISION_MODE = "VisionMode";
    private static final String TEL_LL_AIM = "LL_Aim";
    private static final String TEL_TAG_SEEN = "TagSeen";
    private static final String TEL_TAG_COUNT = "TagCount";
    private static final String TEL_BEST_TAG_ID = "BestTagId";
    private static final String TEL_TAG_LOCKED = "TagLocked";
    private static final String TEL_TAG_DIST = "TagDistM";
    private static final String TEL_TAG_ANGLES = "TagAngles";
    private static final String TEL_DESIRED_DIST = "DesiredTagDistM";
    private static final String TEL_REF_TAG_Z = "RefTagHeightZM";
    private static final String TEL_LIVE_ZCAM = "LiveZCamM";
    private static final String TEL_LIVE_XCAM = "LiveXCamM";
    private static final String TEL_CAM_OBS = "CamObs";
    private static final String TEL_CAM_R2 = "CamPitchR2";
    private static final String TEL_CAM_ARC = "CamArc";
    private static final String TEL_POLLEN_SEEN = "PollenSeen";
    private static final String TEL_POLLEN_COUNT = "PollenCount";
    private static final String TEL_POLLEN_DIST = "PollenDistM";
    private static final String TEL_POLLEN_ANGLE = "PollenAngleDeg";
    private static final String TEL_POLLEN_FWD_LEFT = "PollenFwdLeftM";
    private static final String TEL_POLLEN_ACC = "PollenAccessible";
    private static final String TEL_HSV = "PollenHSV";
    private static final String TEL_COLOR_MSG = "ColorMsg";
    private static final String TEL_COLOR_DIST = "ColorDistMm";
    private static final String TEL_COLOR_HS = "ColorHS";
    private static final String TEL_COLOR_I2C_HEALTH = "Color_I2C_Health";
    private static final String TEL_PP_I2C_HEALTH = "PP_I2C_Health";
    private static final String TEL_PP_RAW_ENC = "PP_RawEnc";

    private static final String TEL_SERVO_TARGET = "ServoTarget";
    private static final String TEL_HOOD_POSE = "HoodServo";
    private static final String TEL_TURRET_POSE = "TurretServo";
    private static final String TEL_LL_POSE = "LimelightServo";
    private static final String TEL_PLOW_POSE = "PlowServo";
    private static final String TEL_PLOW_LATCH = "PlowLatch";
    private static final String TEL_HOOD_CLAMP = "HoodClamp";
    private static final String TEL_DRIVE_PORT_SWAP = "DrivePortSwap";
    private static final String TEL_MOTOR_TARGET = "MotorTarget";
    private static final String TEL_POWER_MODE = "PowerMode";
    private static final String TEL_RAW_POWER = "RawPower";
    private static final String TEL_BUDGETED_POWER = "BudgetedPower";
    private static final String TEL_TIER_SCALE = "TierScale";
    private static final String TEL_LOAD_SHED = "LoadShed";
    private static final String TEL_AMPS = "Amps";
    private static final String TEL_RPM = "RPM";
    private static final String TEL_STICKS = "Sticks(LX,LY,RX)";
    private static final String TEL_DRIVE_FL = "DriveFL";
    private static final String TEL_DRIVE_FR = "DriveFR";
    private static final String TEL_DRIVE_BL = "DriveBL";
    private static final String TEL_DRIVE_BR = "DriveBR";

    private static final String TEL_PP_STEP = "PinpointStep";
    private static final String TEL_IMU = "ImuAudit";
    private static final String TEL_IMU_DRIFT = "ImuDriftDeg";
    private static final String TEL_IMU_RMS = "ImuRmsDeg";
    private static final String TEL_FWD_DIR = "FwdPod";
    private static final String TEL_STR_DIR = "StrPod";
    private static final String TEL_SPIN_N = "SpinN";
    private static final String TEL_FWD_MM = "FwdOffMm";
    private static final String TEL_STR_MM = "StrOffMm";
    private static final String TEL_R2_FWD = "R2Fwd";
    private static final String TEL_R2_STR = "R2Str";
    private static final String TEL_YAW_CAL = "YawCal";
    private static final String TEL_WALL_CAL = "WallCal";
    private static final String TEL_DRIFT_SPIN = "DriftSpin";
    private static final String TEL_COR_ORIGIN = "CorOrigin";

    private static final String TEL_DIST_HIVE = "DistToHiveM";
    private static final String TEL_CANOPY = "UnderHiveCanopy";
    private static final String TEL_TURRET_MODE = "TurretMode";
    private static final String TEL_LUT_KNOT = "LutKnot";
    private static final String TEL_LUT_FIELD = "LutField";
    private static final String TEL_LUT_DIST = "DISTANCE_M";
    private static final String TEL_LUT_HOOD = "HOOD_PITCH";
    private static final String TEL_LUT_TOF = "TOF_SEC";
    private static final String TEL_LUT_PWR = "SCORING_POWER";
    private static final String TEL_FLY_L_RPM = "L_RPM";
    private static final String TEL_FLY_R_RPM = "R_RPM";
    private static final String TEL_FLY_READY = "Ready";
    private static final String TEL_FLY_POL = "PolarityWarn";
    private static final String TEL_FEED_GATE = "FeedGate";
    private static final String TEL_P4_MODE = "Page4Mode";
    private static final String TEL_TURRET_AIM_CAL = "TurretAimCal";
    private static final String TEL_SOTM_STRAFE = "SotmStrafe";
    private static final String TEL_SOTM_RADIAL = "SotmRadial";
    private static final String TEL_SOTM_SPIN = "SotmSpin";

    private static final class HardwarePinpointProbe implements PinpointProbe {

        private final GoBildaPinpointDriver pinpoint;
        private int cachedDeviceId = ZERO_INT;
        private GoBildaPinpointDriver.DeviceStatus cachedStatus =
                GoBildaPinpointDriver.DeviceStatus.NOT_READY;
        private int reprobeCounter = ZERO_INT;

        private HardwarePinpointProbe(GoBildaPinpointDriver pinpoint) {
            this.pinpoint = pinpoint;
            if (this.pinpoint != null) {
                try {
                    this.pinpoint.setEncoderResolution(SensorConfig.PINPOINT_POD_TYPE);
                    this.pinpoint.setEncoderDirections(
                            SensorConfig.PINPOINT_FORWARD_DIRECTION,
                            SensorConfig.PINPOINT_STRAFE_DIRECTION);
                    this.cachedDeviceId = this.pinpoint.getDeviceID();
                    this.cachedStatus = this.pinpoint.getDeviceStatus();
                } catch (RuntimeException ignored) {
                    this.cachedDeviceId = ZERO_INT;
                    this.cachedStatus = GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ;
                }
            }
        }

        @Override
        public void update() {
            if (pinpoint == null) {
                cachedDeviceId = ZERO_INT;
                cachedStatus = GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ;
                return;
            }
            try {
                pinpoint.update();
                cachedStatus = pinpoint.getDeviceStatus();
                if (cachedDeviceId <= ZERO_INT) {
                    cachedDeviceId = pinpoint.getDeviceID();
                    if (cachedDeviceId > ZERO_INT) {
                        pinpoint.setEncoderResolution(SensorConfig.PINPOINT_POD_TYPE);
                        pinpoint.setEncoderDirections(
                                SensorConfig.PINPOINT_FORWARD_DIRECTION,
                                SensorConfig.PINPOINT_STRAFE_DIRECTION);
                    }
                }
                if (cachedDeviceId <= ZERO_INT
                        || cachedStatus == null
                        || cachedStatus == GoBildaPinpointDriver.DeviceStatus.NOT_READY
                        || cachedStatus == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) {
                    reprobeCounter++;
                    if (reprobeCounter >= PINPOINT_REPROBE_INTERVAL_POLLS) {
                        reprobeCounter = ZERO_INT;
                        int freshId = pinpoint.getDeviceID();
                        cachedDeviceId = freshId;
                        if (freshId > ZERO_INT) {
                            pinpoint.setEncoderResolution(SensorConfig.PINPOINT_POD_TYPE);
                            pinpoint.setEncoderDirections(
                                    SensorConfig.PINPOINT_FORWARD_DIRECTION,
                                    SensorConfig.PINPOINT_STRAFE_DIRECTION);
                        }
                    }
                } else {
                    reprobeCounter = ZERO_INT;
                }
            } catch (RuntimeException ignored) {
                cachedDeviceId = ZERO_INT;
                cachedStatus = GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ;
            }
        }

        @Override
        public int getEncoderX() {
            if (pinpoint == null) {
                return ZERO_INT;
            }
            try {
                return pinpoint.getEncoderX();
            } catch (RuntimeException ignored) {
                return ZERO_INT;
            }
        }

        @Override
        public int getEncoderY() {
            if (pinpoint == null) {
                return ZERO_INT;
            }
            try {
                return pinpoint.getEncoderY();
            } catch (RuntimeException ignored) {
                return ZERO_INT;
            }
        }

        @Override
        public double getUnwrappedHeadingRad() {
            if (pinpoint == null) {
                return ZERO_DOUBLE;
            }
            try {
                return pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
            } catch (RuntimeException ignored) {
                return ZERO_DOUBLE;
            }
        }

        @Override
        public void reset() {
            if (pinpoint != null) {
                try {
                    pinpoint.resetPosAndIMU();
                } catch (RuntimeException ignored) {
                }
            }
        }

        @Override
        public int getDeviceId() {
            return cachedDeviceId;
        }

        @Override
        public GoBildaPinpointDriver.DeviceStatus getDeviceStatus() {
            return cachedStatus;
        }
    }

    private static final class HardwareAprilTagExtrinsicProbe implements AprilTagExtrinsicProbe {

        private final Limelight3A limelight;
        private final RobotState robotState;
        private final double[] liveMetricsBuf = new double[LIVE_TAG_METRICS_LEN];

        private HardwareAprilTagExtrinsicProbe(Limelight3A limelight, RobotState robotState) {
            this.limelight = limelight;
            this.robotState = robotState;
        }

        @Override
        public boolean readCameraSpaceObservation(double[] outBuf) {
            if (outBuf == null || outBuf.length < EXTRINSIC_BUF_LEN) {
                return false;
            }
            clearBuffer(outBuf, EXTRINSIC_BUF_LEN);
            clearBuffer(liveMetricsBuf, LIVE_TAG_METRICS_LEN);
            if (limelight == null) {
                return false;
            }
            LLResult result = limelight.getLatestResult();
            if (result == null || !result.isValid()) {
                return false;
            }
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            if (fiducials == null || fiducials.isEmpty()) {
                return false;
            }
            LLResultTypes.FiducialResult best = null;
            double bestArea = NEG_ONE_DOUBLE;
            int count = fiducials.size();
            for (int i = ZERO_INT; i < count; i++) {
                LLResultTypes.FiducialResult candidate = fiducials.get(i);
                if (candidate == null) {
                    continue;
                }
                double area = candidate.getTargetArea();
                if (area > bestArea && candidate.getTargetPoseCameraSpace() != null) {
                    bestArea = area;
                    best = candidate;
                }
            }
            if (best == null) {
                return false;
            }
            Pose3D targetInCam = best.getTargetPoseCameraSpace();
            Position pos = (targetInCam != null) ? targetInCam.getPosition() : null;
            YawPitchRollAngles orient = (targetInCam != null) ? targetInCam.getOrientation() : null;
            if (pos == null || orient == null) {
                return false;
            }
            double camRightM = (pos.unit != null) ? pos.unit.toMeters(pos.x) : pos.x;
            double camDownM = (pos.unit != null) ? pos.unit.toMeters(pos.y) : pos.y;
            double camForwardM = (pos.unit != null) ? pos.unit.toMeters(pos.z) : pos.z;
            double t6tCsPitchRad = orient.getRoll(AngleUnit.RADIANS);
            double t6tCsYawDeg = orient.getPitch(AngleUnit.DEGREES);
            double opticalRayElevRad = Math.atan2(-camDownM, Math.max(MIN_SAFE_DENOM, camForwardM));
            if (!Double.isFinite(camRightM)
                    || !Double.isFinite(camDownM)
                    || !Double.isFinite(camForwardM)
                    || !Double.isFinite(t6tCsPitchRad)
                    || !Double.isFinite(opticalRayElevRad)) {
                return false;
            }

            int tagId = best.getFiducialId();
            double tagPlanePitchRad = FieldConfig.isKnownHiveTag(tagId)
                    ? Math.toRadians(FieldConfig.HIVE_TAG_INWARD_NORMAL_PITCH_DEG)
                    : ZERO_DOUBLE;
            double trueCameraPitchRad = t6tCsPitchRad + tagPlanePitchRad;
            double cosP = Math.cos(trueCameraPitchRad);
            double sinP = Math.sin(trueCameraPitchRad);
            double camToTagX = camForwardM * cosP + camDownM * sinP;
            double camToTagY = -camRightM;
            double camToTagZ = camForwardM * sinP - camDownM * cosP;

            double txDeg = best.getTargetXDegrees();
            double tyDeg = best.getTargetYDegrees();
            if (!Double.isFinite(tyDeg) || (tyDeg == ZERO_DOUBLE && Math.abs(camDownM) > MIN_SAFE_DENOM)) {
                tyDeg = Math.toDegrees(opticalRayElevRad);
            }
            double dist3dM = Math.hypot(camRightM, Math.hypot(camDownM, camForwardM));
            double totalLatencyMs = result.getCaptureLatency()
                    + result.getTargetingLatency()
                    + result.getParseLatency();
            long stalenessMs = result.getStaleness();
            boolean timingOk = stalenessMs >= ZERO_LONG
                    && stalenessMs <= SensorConfig.VISION_MAX_STALENESS_MS
                    && totalLatencyMs >= ZERO_DOUBLE
                    && totalLatencyMs <= SensorConfig.VISION_MAX_LATENCY_MS
                    && bestArea >= SensorConfig.VISION_MIN_TAG_AREA_PERCENT;
            boolean locked = timingOk && FieldConfig.isKnownHiveTag(tagId);
            if (robotState != null && robotState.visionMeasurement.valid) {
                locked = true;
            }

            outBuf[EXTRINSIC_IDX_VALID] = VALID_FLAG_ONE;
            outBuf[EXTRINSIC_IDX_CAM_TO_TAG_X] = camToTagX;
            outBuf[EXTRINSIC_IDX_CAM_TO_TAG_Y] = camToTagY;
            outBuf[EXTRINSIC_IDX_CAM_TO_TAG_Z] = camToTagZ;
            outBuf[EXTRINSIC_IDX_MEASURED_PITCH_RAD] = trueCameraPitchRad;

            liveMetricsBuf[LIVE_TAG_IDX_SEEN] = VALID_FLAG_ONE;
            liveMetricsBuf[LIVE_TAG_IDX_COUNT] = count;
            liveMetricsBuf[LIVE_TAG_IDX_BEST_ID] = tagId;
            liveMetricsBuf[LIVE_TAG_IDX_LOCKED] = locked ? VALID_FLAG_ONE : ZERO_DOUBLE;
            liveMetricsBuf[LIVE_TAG_IDX_DIST_M] = dist3dM;
            liveMetricsBuf[LIVE_TAG_IDX_TX_DEG] = txDeg;
            liveMetricsBuf[LIVE_TAG_IDX_TY_DEG] = tyDeg;
            liveMetricsBuf[LIVE_TAG_IDX_YAW_DEG] = Double.isFinite(t6tCsYawDeg) ? t6tCsYawDeg : ZERO_DOUBLE;
            liveMetricsBuf[LIVE_TAG_IDX_HORIZ_CAM_DIST_M] = camToTagX;
            liveMetricsBuf[LIVE_TAG_IDX_OPTICAL_ELEV_RAD] = opticalRayElevRad;
            return true;
        }

        @Override
        public boolean readLiveTagMetrics(double[] outMetrics) {
            if (outMetrics == null || outMetrics.length < LIVE_TAG_METRICS_LEN) {
                return false;
            }
            if (liveMetricsBuf[LIVE_TAG_IDX_SEEN] <= VALID_FLAG_THRESHOLD) {
                return false;
            }
            System.arraycopy(liveMetricsBuf, ZERO_INT, outMetrics, ZERO_INT, LIVE_TAG_METRICS_LEN);
            return true;
        }
    }

    private static final class HardwareColorProbe
            implements IntakeTransferSubsystem.ColorProximityProbe {

        private final RevColorSensorV3 sensor;
        private boolean healthy = false;
        private int cachedDeviceId = ZERO_INT;
        private int reprobeCounter = ZERO_INT;

        private HardwareColorProbe(RevColorSensorV3 sensor) {
            this.sensor = sensor;
            if (this.sensor != null) {
                try {
                    this.sensor.setGain(SensorConfig.COLOR_SENSOR_GAIN);
                    if (this.sensor instanceof SwitchableLight) {
                        ((SwitchableLight) this.sensor).enableLight(true);
                    }
                    int devId = this.sensor.getDeviceID();
                    this.cachedDeviceId = devId;
                    this.healthy = (devId != ZERO_INT) && (devId != INVALID_DEVICE_ID_NEG_ONE);
                } catch (RuntimeException ignored) {
                    this.cachedDeviceId = ZERO_INT;
                    this.healthy = false;
                }
            }
        }

        @Override
        public double readDistanceMm() {
            if (sensor == null) {
                healthy = false;
                return Double.POSITIVE_INFINITY;
            }
            try {
                if (!healthy) {
                    reprobeCounter++;
                    if (reprobeCounter >= COLOR_REPROBE_INTERVAL_POLLS) {
                        reprobeCounter = ZERO_INT;
                        int devId = sensor.getDeviceID();
                        cachedDeviceId = devId;
                        healthy = (devId != ZERO_INT) && (devId != INVALID_DEVICE_ID_NEG_ONE);
                        if (healthy) {
                            sensor.setGain(SensorConfig.COLOR_SENSOR_GAIN);
                            if (sensor instanceof SwitchableLight) {
                                ((SwitchableLight) sensor).enableLight(true);
                            }
                        }
                    }
                }
                double distMm = sensor.getDistance(DistanceUnit.MM);
                if (sensor.rawOptical() == ZERO_INT
                        && sensor.alpha() == ZERO_INT
                        && sensor.red() == ZERO_INT
                        && sensor.green() == ZERO_INT
                        && sensor.blue() == ZERO_INT) {
                    int devId = sensor.getDeviceID();
                    cachedDeviceId = devId;
                    healthy = (devId != ZERO_INT) && (devId != INVALID_DEVICE_ID_NEG_ONE);
                    if (!healthy) {
                        return Double.NaN;
                    }
                }
                return distMm;
            } catch (RuntimeException ignored) {
                healthy = false;
                return Double.NaN;
            }
        }

        @Override
        public void readNormalizedRgbInto(float[] outRgb) {
            if (sensor == null) {
                outRgb[IDX_RED] = ZERO_FLOAT;
                outRgb[IDX_GREEN] = ZERO_FLOAT;
                outRgb[IDX_BLUE] = ZERO_FLOAT;
                return;
            }
            try {
                NormalizedRGBA rgba = sensor.getNormalizedColors();
                outRgb[IDX_RED] = rgba.red;
                outRgb[IDX_GREEN] = rgba.green;
                outRgb[IDX_BLUE] = rgba.blue;
            } catch (RuntimeException ignored) {
                healthy = false;
                outRgb[IDX_RED] = ZERO_FLOAT;
                outRgb[IDX_GREEN] = ZERO_FLOAT;
                outRgb[IDX_BLUE] = ZERO_FLOAT;
            }
        }

        @Override
        public boolean isSensorHealthy() {
            return healthy;
        }
    }

    private final DeadWheelSpinCalibrator deadWheelCalibrator = new DeadWheelSpinCalibrator();
    private final ImuYawScalarCalibrator imuYawScalarCalibrator = new ImuYawScalarCalibrator();
    private final OdometryScaleAndSkewSolver odometryScaleAndSkewSolver =
            new OdometryScaleAndSkewSolver();
    private final DriftCompensatedSpinSolver driftSpinSolver = new DriftCompensatedSpinSolver();
    private final OriginReconciliationSolver originReconciliationSolver =
            new OriginReconciliationSolver();
    private final CameraExtrinsicSolver cameraExtrinsicSolver = new CameraExtrinsicSolver();
    private final KinematicArcCameraSolver kinematicArcCameraSolver =
            new KinematicArcCameraSolver();
    private final TurretAimCalibrator turretAimCalibrator = new TurretAimCalibrator();
    private final DynamicSotmCalibrator dynamicSotmCalibrator = new DynamicSotmCalibrator();
    private final RobotState robotState = new RobotState();

    private final double[] scratchExtrinsicBuf = new double[EXTRINSIC_BUF_LEN];
    private final double[] scratchLiveTagMetrics = new double[LIVE_TAG_METRICS_LEN];
    private final double[] scratchDeskew2 = new double[TWO_INT];
    private final float[] scratchRgb = new float[RGB_CHANNEL_COUNT];
    private final float[] scratchHsv = new float[RGB_CHANNEL_COUNT];
    private final char[] scratchDigits = new char[SCRATCH_DIGITS_LEN];
    private final AtomicBoolean workerBusy = new AtomicBoolean(false);

    private final StringBuilder sbLlStatus = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbLlOps = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbLlAim = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbLlPipeline = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbTagAngles = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbPollenFwdLeft = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbHsvTuple = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbColorHs = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbPpRawEnc = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbServoHood = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbServoTurret = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbServoLimelight = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbServoPlow = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbPlowLatch = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbHoodClamp = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbSticks = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbDriveFl = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbDriveFr = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbDriveBl = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbDriveBr = new StringBuilder(TEL_SB_CAPACITY);
    private final StringBuilder sbYawCal = new StringBuilder(TEL_SOLVER_SB_CAPACITY);
    private final StringBuilder sbWallCal = new StringBuilder(TEL_SOLVER_SB_CAPACITY);
    private final StringBuilder sbDriftSpin = new StringBuilder(TEL_SOLVER_SB_CAPACITY);
    private final StringBuilder sbCorOrigin = new StringBuilder(TEL_SOLVER_SB_CAPACITY);
    private final StringBuilder sbCamArc = new StringBuilder(TEL_SOLVER_SB_CAPACITY);
    private final StringBuilder sbTurretAimCal = new StringBuilder(TEL_SOLVER_SB_CAPACITY);
    private final StringBuilder sbSotmStrafe = new StringBuilder(TEL_SOLVER_SB_CAPACITY);
    private final StringBuilder sbSotmRadial = new StringBuilder(TEL_SOLVER_SB_CAPACITY);
    private final StringBuilder sbSotmSpin = new StringBuilder(TEL_SOLVER_SB_CAPACITY);

    private File dumpFile = new File(CalibrationDumpWriter.DEFAULT_DUMP_PATH);
    private CalibrationDumpWriter.Snapshot snapshot = new CalibrationDumpWriter.Snapshot();
    private BallisticProfile activeBallisticProfile;
    private SotmSolver sotmSolver;

    private LynxHubManager hubManager;
    private PowerBudgeter powerBudgeter;

    private DcMotorEx injectedFlMotor;
    private DcMotorEx injectedFrMotor;
    private DcMotorEx injectedBlMotor;
    private DcMotorEx injectedBrMotor;
    private DcMotorEx injectedTransferMotor;
    private DcMotorEx injectedOuttakeMotor;
    private DcMotorEx injectedLeftFlywheel;
    private DcMotorEx injectedRightFlywheel;
    private boolean motorsInjected = false;

    private DcMotorEx rawFlMotor;
    private DcMotorEx rawFrMotor;
    private DcMotorEx rawBlMotor;
    private DcMotorEx rawBrMotor;
    private DcMotorEx rawTransferMotor;
    private DcMotorEx rawOuttakeMotor;
    private DcMotorEx rawLeftTurretMotor;
    private DcMotorEx rawRightTurretMotor;

    private CachedMotor flMotor;
    private CachedMotor frMotor;
    private CachedMotor blMotor;
    private CachedMotor brMotor;
    private CachedMotor transferMotor;
    private CachedMotor outtakeMotor;
    private CachedMotor leftFlywheel;
    private CachedMotor rightFlywheel;

    private CachedServo turretServo;
    private CachedServo hoodServo;
    private CachedServo plowServo;
    private CachedServo limelightServo;

    private Limelight3A rawLimelight;
    private ExecutorService backgroundExecutor;

    private PinpointProbe injectedPinpointProbe;
    private PinpointProbe pinpointProbe;
    private AprilTagExtrinsicProbe injectedAprilTagProbe;
    private AprilTagExtrinsicProbe aprilTagProbe;
    private IntakeTransferSubsystem.ColorProximityProbe injectedColorProbe;
    private IntakeTransferSubsystem.ColorProximityProbe colorProbe;
    private VisionSubsystem injectedVision;
    private VisionSubsystem vision;

    private String missingHardwareSummary = HardwarePorts.NONE_MISSING;
    private InspectorPage activePage = InspectorPage.VISION_AND_COLOR_INSPECTOR;
    private ServoTarget selectedServo = ServoTarget.NONE;
    private MotorTarget selectedMotor = MotorTarget.ALL_STOP;
    private PinpointStep pinpointStep = PinpointStep.IMU_10S_AUDIT;
    private Page4Mode page4Mode = Page4Mode.LUT_TUNING;
    private int lutKnotIndex = ZERO_INT;
    private LutField lutField = LutField.HOOD_PITCH;
    private boolean lastSaveSucceeded = false;

    private boolean prevL1 = false;
    private boolean prevR1 = false;
    private boolean prevOptions = false;
    private boolean prevCross = false;
    private boolean prevCircle = false;
    private boolean prevSquare = false;
    private boolean prevTriangle = false;
    private boolean prevShare = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;
    private boolean prevL2Pressed = false;
    private boolean prevR2Pressed = false;

    private double liveTurretPwm = TurretConfig.TURRET_CENTER_PWM;
    private double liveHoodPwm = TurretConfig.DEFAULT_LUT_HOOD_PITCHES[ZERO_INT];
    private double livePlowPwm = IntakeConfig.PLOW_LIFTED_POSITION;
    private double liveLimelightPwm = SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM;
    private double livePitchDeg = SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG;

    private double desiredTagDistM = DEFAULT_DESIRED_TAG_DIST_M;
    private double refTagRobotYM = ZERO_DOUBLE;
    private double refTagHeightZM = FieldConfig.HIVE_TAG_UP_Z_M;
    private boolean liveTagSeen = false;
    private int liveTagCount = ZERO_INT;
    private int liveBestTagId = INVALID_TAG_ID;
    private boolean liveTagLocked = false;
    private double liveTagDistM = ZERO_DOUBLE;
    private double liveTagTxDeg = ZERO_DOUBLE;
    private double liveTagTyDeg = ZERO_DOUBLE;
    private double liveTagYawDeg = ZERO_DOUBLE;
    private double liveZCamM = SensorConfig.LIMELIGHT_CAMERA_HEIGHT_M;
    private double liveXCamM = SensorConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_M;
    private boolean arcSolveLeverArm = true;
    private double committedFloorCamOffsetXM = SensorConfig.LIMELIGHT_FLOOR_CAMERA_FORWARD_OFFSET_M;
    private double committedFloorCamHeightM = SensorConfig.LIMELIGHT_FLOOR_CAMERA_HEIGHT_M;
    private double committedHingeXM = SensorConfig.LIMELIGHT_HINGE_X_M;
    private double committedHingeZM = SensorConfig.LIMELIGHT_HINGE_Z_M;
    private double committedLeverXM = SensorConfig.LIMELIGHT_LEVER_X_M;
    private double committedLeverZM = SensorConfig.LIMELIGHT_LEVER_Z_M;
    private double committedArcAnchorDatumPitchDeg = ZERO_DOUBLE;
    private double committedArcPitchSlopeDegPerPwm =
            SensorConfig.LIMELIGHT_SERVO_DIRECTION_SIGN * SensorConfig.LIMELIGHT_SERVO_SPAN_DEG;
    private boolean lastCamScaleGateFailed = false;
    private boolean llConnected = false;
    private double llFps = ZERO_DOUBLE;
    private double llTempC = ZERO_DOUBLE;
    private int snapCounter = ZERO_INT;
    private volatile String snapshotStatus = STATUS_READY;
    private volatile String uploadStatus = STATUS_READY;

    private double preCalHMin = SensorConfig.POLLEN_DEFAULT_H_MIN;
    private double preCalHMax = SensorConfig.POLLEN_DEFAULT_H_MAX;
    private double preCalPackedSV = ZERO_DOUBLE;
    private boolean hsvCalibrationRequestedLocal = false;

    private double colorPollAccumSec = SensorConfig.COLOR_SENSOR_POLL_INTERVAL_SEC;
    private long colorVerifyPollCount = ZERO_LONG;
    private double lastColorDistMm = Double.POSITIVE_INFINITY;
    private double lastColorHueDeg = ZERO_DOUBLE;
    private double lastColorSat = ZERO_DOUBLE;
    private boolean lastColorEnterActive = false;
    private boolean lastColorExitClear = true;
    private boolean lastColorYellowMatch = false;
    private String lastColorMessage = COLOR_MSG_CLEAR;

    private boolean useBudgeterOutput = true;
    private double lastRawMotorPower = ZERO_DOUBLE;
    private double lastBudgetedMotorPower = ZERO_DOUBLE;
    private double lastMotorTierScale = ONE_DOUBLE;
    private double lastMotorAmps = ZERO_DOUBLE;
    private double lastMotorRpm = ZERO_DOUBLE;
    private double lastRawStickLx = ZERO_DOUBLE;
    private double lastRawStickLy = ZERO_DOUBLE;
    private double lastRawStickRx = ZERO_DOUBLE;
    private double driveFlRaw = ZERO_DOUBLE;
    private double driveFrRaw = ZERO_DOUBLE;
    private double driveBlRaw = ZERO_DOUBLE;
    private double driveBrRaw = ZERO_DOUBLE;
    private double driveFlBudget = ZERO_DOUBLE;
    private double driveFrBudget = ZERO_DOUBLE;
    private double driveBlBudget = ZERO_DOUBLE;
    private double driveBrBudget = ZERO_DOUBLE;

    private int currentEncoderX = ZERO_INT;
    private int currentEncoderY = ZERO_INT;
    private double currentUnwrappedHeadingRad = ZERO_DOUBLE;
    private int prevPoseEncoderX = ZERO_INT;
    private int prevPoseEncoderY = ZERO_INT;
    private double prevPoseHeadingRad = ZERO_DOUBLE;
    private boolean imuAuditRunning = false;
    private double imuAuditElapsedSec = ZERO_DOUBLE;
    private double imuSampleAccumSec = ZERO_DOUBLE;
    private double imuTotalDriftRad = ZERO_DOUBLE;
    private double imuDriftRateRadPerSec = ZERO_DOUBLE;
    private double imuRmsNoiseRad = ZERO_DOUBLE;
    private boolean imuAuditPassed = false;
    private int baselineEncoderX = ZERO_INT;
    private int baselineEncoderY = ZERO_INT;
    private double latchedDeltaForwardM = ZERO_DOUBLE;
    private double latchedDeltaStrafeM = ZERO_DOUBLE;
    private boolean forwardPushLatched = false;
    private boolean strafePushLatched = false;
    private boolean spinRecording = false;
    private int spinBaselineEncoderX = ZERO_INT;
    private int spinBaselineEncoderY = ZERO_INT;
    private double spinBaselineHeadingRad = ZERO_DOUBLE;
    private double lastRecordedSpinHeadingRad = ZERO_DOUBLE;
    private double stage3YFwdRotMm = SensorConfig.PINPOINT_FORWARD_POD_SIDEWAYS_OFFSET_MM;
    private double stage3XStrRotMm = SensorConfig.PINPOINT_STRAFE_POD_FORWARD_OFFSET_MM;
    private boolean imuRockRunning = false;
    private double spinElapsedSec = ZERO_DOUBLE;
    private int prevSpinEncoderX = ZERO_INT;
    private int prevSpinEncoderY = ZERO_INT;
    private int yawTargetRevolutions = DEFAULT_YAW_REVOLUTIONS;
    private double yawRunActiveScalar = SensorConfig.PINPOINT_DEFAULT_YAW_SCALAR;
    private boolean yawScalarRecording = false;
    private double yawRunElapsedSec = ZERO_DOUBLE;
    private double yawRunStartHeadingRad = ZERO_DOUBLE;
    private boolean yawOpticalCcwLatched = false;
    private boolean yawOpticalCwLatched = false;
    private boolean yawManualCcwLatched = false;
    private boolean yawManualCwLatched = false;
    private int yawManualCcwRevs = ZERO_INT;
    private double yawManualCcwDeltaThetaRad = ZERO_DOUBLE;
    private double yawManualCcwDurationSec = ZERO_DOUBLE;
    private int yawManualCwRevs = ZERO_INT;
    private double yawManualCwDeltaThetaRad = ZERO_DOUBLE;
    private double yawManualCwDurationSec = ZERO_DOUBLE;
    private boolean wallRailStrafeAxis = false;
    private boolean wallRailRecording = false;
    private double wallRailRefDistMm =
            DEFAULT_WALL_RAIL_TILES
                    * FieldConfig.TILE_INNER_PITCH_METERS
                    * ChassisConfig.MM_PER_METER;
    private int wallRunStartEncX = ZERO_INT;
    private int wallRunStartEncY = ZERO_INT;
    private double wallRunStartHeadingRad = ZERO_DOUBLE;
    private double wallRunMaxHeadingExcursionRad = ZERO_DOUBLE;
    private boolean corFiducialMode = false;
    private boolean corFiducialRecording = false;
    private boolean corOdomSeeded = false;
    private double corTheta0Rad = ZERO_DOUBLE;
    private double corOdomXmm = ZERO_DOUBLE;
    private double corOdomYmm = ZERO_DOUBLE;
    private int corPrevEncX = ZERO_INT;
    private int corPrevEncY = ZERO_INT;
    private double corPrevHeadingRad = ZERO_DOUBLE;

    private boolean turretLiveAim = false;
    private boolean underHiveCanopy = false;
    private double liveDistToHiveM = ZERO_DOUBLE;
    private double lastLeftFlyRawPower = ZERO_DOUBLE;
    private double lastLeftFlyBudgetPower = ZERO_DOUBLE;
    private double lastLeftFlyRpm = ZERO_DOUBLE;
    private double lastRightFlyRpm = ZERO_DOUBLE;
    private double page4SpinElapsedSec = ZERO_DOUBLE;
    private boolean page4SpeedLatched = false;
    private boolean page4NominalRpmAchieved = false;
    private String page4FeedGateStatus = FEED_GATE_IDLE;
    private boolean flywheelReady = false;
    private boolean flywheelPolarityWarn = false;
    private double page2FeedSpinElapsedSec = ZERO_DOUBLE;
    private boolean page2SpeedLatched = false;
    private boolean page2NominalRpmAchieved = false;
    private int pinpointDeviceId = ZERO_INT;
    private String pinpointI2cHealth = PP_HEALTH_DEAD_NACK;
    private String colorI2cHealth = COLOR_HEALTH_DEAD_NACK;
    private String lastDumpSummary = STATUS_NA;
    private double turretAimMarkerDistM = DEFAULT_DESIRED_TAG_DIST_M;
    private int lastTurretJogApproachSign = ZERO_INT;
    private double committedTurretPivotXM = TurretConfig.TURRET_PIVOT_OFFSET_X_M;
    private double committedTurretPivotYM = TurretConfig.TURRET_PIVOT_OFFSET_Y_M;
    private double committedTurretRadPerPwm =
            Math.toRadians(TurretConfig.TURRET_SERVO_MAX_DEG / TurretConfig.TURRET_GEAR_RATIO);
    private double committedTurretBacklashHalfRad = TurretConfig.TURRET_BACKLASH_HALF_RAD;
    private double committedServoPhaseLagSec = TurretConfig.TURRET_SERVO_PHASE_LAG_SEC;
    private double committedResidualBacklashRad = TurretConfig.TURRET_BACKLASH_HALF_RAD;
    private double committedRadialHoodLeadTauSec = ZERO_DOUBLE;
    private double sotmPendingMissM = ZERO_DOUBLE;
    private boolean sotmLaunchLatched = false;
    private boolean lastSotmShotAccepted = false;
    private double sotmLatchedLateralVyMps = ZERO_DOUBLE;
    private double sotmLatchedRadialVxMps = ZERO_DOUBLE;
    private double sotmLatchedOmegaRadPerSec = ZERO_DOUBLE;
    private double sotmLatchedLosRateRadPerSec = ZERO_DOUBLE;
    private double sotmLatchedLateralAccelMps2 = ZERO_DOUBLE;
    private double sotmLatchedAngularAccelRadPerSec2 = ZERO_DOUBLE;
    private double sotmLatchedTargetDistM = DEFAULT_DESIRED_TAG_DIST_M;
    private double sotmLatchedTurretAngleRad = ZERO_DOUBLE;
    private double prevLiveTargetLateralVyMps = ZERO_DOUBLE;
    private double prevLiveOmegaRadPerSec = ZERO_DOUBLE;
    private double liveTargetLateralVyMps = ZERO_DOUBLE;
    private double liveTargetRadialVxMps = ZERO_DOUBLE;
    private double liveChassisOmegaRadPerSec = ZERO_DOUBLE;
    private double liveLosRateRadPerSec = ZERO_DOUBLE;
    private double liveLateralAccelMps2 = ZERO_DOUBLE;
    private double liveAngularAccelRadPerSec2 = ZERO_DOUBLE;

    @Override
    protected void onInit() {
        snapshot = new CalibrationDumpWriter.Snapshot();
        snapshot.sanitize();
        activeBallisticProfile = snapshot.buildBallisticProfile();
        robotState.resetForMatch(FieldConfig.Alliance.RED, FieldConfig.POSE_NUMBER_GARDEN, false);

        sotmSolver = new SotmSolver(
                activeBallisticProfile,
                TurretConfig.TURRET_PIVOT_OFFSET_X_M,
                TurretConfig.TURRET_PIVOT_OFFSET_Y_M);
        sotmSolver.setGearReduction(TurretConfig.TURRET_SERVO_MAX_DEG, TurretConfig.TURRET_GEAR_RATIO);
        sotmSolver.setAngularLimitsDeg(
                TurretConfig.TURRET_SOFT_LIMIT_DEG,
                TurretConfig.TURRET_ASSIST_ONSET_DEG,
                TurretConfig.TURRET_BLIND_SPOT_ENTER_DEG);
        sotmSolver.setBlindSpotHysteresisDeg(
                TurretConfig.TURRET_BLIND_SPOT_ENTER_DEG,
                TurretConfig.TURRET_BLIND_SPOT_EXIT_DEG);
        sotmSolver.setVelocityFilterParameters(
                TurretConfig.TURRET_VELOCITY_EMA_ALPHA,
                TurretConfig.TURRET_STATIONARY_VEL_DEADBAND_M_PER_S,
                TurretConfig.TURRET_STATIONARY_OMEGA_DEADBAND_RAD_PER_SEC);
        sotmSolver.setSchmittTolerancesDeg(
                TurretConfig.AIM_ENTER_TOLERANCE_DEG,
                TurretConfig.AIM_HOLD_TOLERANCE_DEG);
        sotmSolver.setServoPhaseLagSec(TurretConfig.TURRET_SERVO_PHASE_LAG_SEC);
        sotmSolver.setBacklashHalfAngleRad(TurretConfig.TURRET_BACKLASH_HALF_RAD);
        sotmSolver.setHeadingAssistGains(
                TurretConfig.TURRET_ASSIST_KP,
                TurretConfig.TURRET_MAX_ASSIST_OMEGA_RAD_PER_SEC);
        sotmSolver.setCenterPwm(TurretConfig.TURRET_CENTER_PWM);

        hubManager = (hardwareMap != null)
                ? new LynxHubManager(hardwareMap, ChassisConfig.HAS_EXTERNAL_SERVO_POWER_INJECTOR)
                : new LynxHubManager(ChassisConfig.HAS_EXTERNAL_SERVO_POWER_INJECTOR);
        powerBudgeter = new PowerBudgeter(ChassisConfig.HAS_EXTERNAL_SERVO_POWER_INJECTOR);
        powerBudgeter.update(hubManager);
        robotState.batteryVoltage = powerBudgeter.getCurrentBatteryVoltage();
        snapshot.batteryVoltage = robotState.batteryVoltage;

        StringBuilder missing = new StringBuilder();
        rawFlMotor = resolveMotor(ChassisConfig.resolveDriveMotorPort(HardwarePorts.FL_MOTOR), missing);
        rawFrMotor = resolveMotor(ChassisConfig.resolveDriveMotorPort(HardwarePorts.FR_MOTOR), missing);
        rawBlMotor = resolveMotor(ChassisConfig.resolveDriveMotorPort(HardwarePorts.BL_MOTOR), missing);
        rawBrMotor = resolveMotor(ChassisConfig.resolveDriveMotorPort(HardwarePorts.BR_MOTOR), missing);
        rawTransferMotor = resolveMotor(HardwarePorts.TRANSFER_MOTOR, missing);
        rawOuttakeMotor = resolveMotor(HardwarePorts.OUTTAKE_MOTOR, missing);
        rawLeftTurretMotor = resolveMotor(HardwarePorts.L_TURRET_MOTOR, missing);
        rawRightTurretMotor = resolveMotor(HardwarePorts.R_TURRET_MOTOR, missing);

        Servo rawPlowServo = resolvePort(Servo.class, HardwarePorts.PLOW_SERVO, missing);
        Servo rawTurretServo = resolvePort(Servo.class, HardwarePorts.TURRET_SERVO, missing);
        Servo rawHoodServo = resolvePort(Servo.class, HardwarePorts.HOOD_SERVO, missing);
        Servo rawLimelightServo = resolvePort(Servo.class, HardwarePorts.LIMELIGHT_SERVO, missing);

        GoBildaPinpointDriver rawPinpoint =
                resolvePort(GoBildaPinpointDriver.class, HardwarePorts.PINPOINT, missing);
        rawLimelight = resolvePort(Limelight3A.class, HardwarePorts.LIMELIGHT, missing);
        RevColorSensorV3 rawColorSensor =
                resolvePort(RevColorSensorV3.class, HardwarePorts.COLOR_SENSOR, missing);

        missingHardwareSummary = (missing.length() == ZERO_INT)
                ? HardwarePorts.NONE_MISSING
                : missing.toString();

        if (motorsInjected) {
            applyInjectedMotorsIfAny();
        }
        buildAndConfigureMotorWrappers();

        turretServo = new CachedServo(
                rawTurretServo,
                TurretConfig.TURRET_SERVO_MIN_PWM,
                TurretConfig.TURRET_SERVO_MAX_PWM,
                TurretConfig.TURRET_SERVO_REVERSED);
        turretServo.setPwmRangeUs(TurretConfig.TURRET_PWM_MIN_US, TurretConfig.TURRET_PWM_MAX_US);

        hoodServo = new CachedServo(
                rawHoodServo,
                TurretConfig.HOOD_MIN_CLAMP,
                TurretConfig.HOOD_MAX_CLAMP,
                TurretConfig.HOOD_SERVO_REVERSED);
        hoodServo.setPwmRangeUs(TurretConfig.HOOD_PWM_MIN_US, TurretConfig.HOOD_PWM_MAX_US);

        plowServo = new CachedServo(
                rawPlowServo,
                IntakeConfig.PLOW_MIN_LIMIT,
                IntakeConfig.PLOW_MAX_LIMIT,
                IntakeConfig.PLOW_REVERSED);
        plowServo.setPwmRangeUs(IntakeConfig.PLOW_PWM_MIN_US, IntakeConfig.PLOW_PWM_MAX_US);

        limelightServo = new CachedServo(
                rawLimelightServo,
                SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_REVERSED);
        limelightServo.setPwmRangeUs(
                SensorConfig.LIMELIGHT_SERVO_MIN_US,
                SensorConfig.LIMELIGHT_SERVO_MAX_US);

        pinpointProbe = (injectedPinpointProbe != null)
                ? injectedPinpointProbe
                : ((rawPinpoint != null) ? new HardwarePinpointProbe(rawPinpoint) : null);

        aprilTagProbe = (injectedAprilTagProbe != null)
                ? injectedAprilTagProbe
                : ((rawLimelight != null)
                        ? new HardwareAprilTagExtrinsicProbe(rawLimelight, robotState)
                        : null);

        colorProbe = (injectedColorProbe != null)
                ? injectedColorProbe
                : ((rawColorSensor != null) ? new HardwareColorProbe(rawColorSensor) : null);

        if (injectedVision != null) {
            vision = injectedVision;
            if (vision.getLimelightServo() != null) {
                limelightServo = vision.getLimelightServo();
            }
        } else {
            vision = new VisionSubsystem(rawLimelight, limelightServo, robotState);
        }
        vision.setAllianceFilterEnabled(false);

        deadWheelCalibrator.reset();
        imuYawScalarCalibrator.reset();
        odometryScaleAndSkewSolver.reset();
        odometryScaleAndSkewSolver.setNominalTicksPerMm(SensorConfig.PINPOINT_FOUR_BAR_TICKS_PER_MM);
        driftSpinSolver.resetAll();
        originReconciliationSolver.reset();
        cameraExtrinsicSolver.reset();
        cameraExtrinsicSolver.setTargetPitchAnglesDeg(
                snapshot.aprilTagUpPitchDeg,
                snapshot.pollenDownPitchDeg);
        arcSolveLeverArm = true;
        kinematicArcCameraSolver.reset();
        kinematicArcCameraSolver.configure(
                KinematicArcCameraSolver.DEFAULT_ANCHOR_PWM,
                SensorConfig.LIMELIGHT_LEVER_X_M,
                SensorConfig.LIMELIGHT_LEVER_Z_M,
                arcSolveLeverArm);
        committedFloorCamOffsetXM = SensorConfig.LIMELIGHT_FLOOR_CAMERA_FORWARD_OFFSET_M;
        committedFloorCamHeightM = SensorConfig.LIMELIGHT_FLOOR_CAMERA_HEIGHT_M;
        committedHingeXM = SensorConfig.LIMELIGHT_HINGE_X_M;
        committedHingeZM = SensorConfig.LIMELIGHT_HINGE_Z_M;
        committedLeverXM = SensorConfig.LIMELIGHT_LEVER_X_M;
        committedLeverZM = SensorConfig.LIMELIGHT_LEVER_Z_M;
        committedArcAnchorDatumPitchDeg = ZERO_DOUBLE;
        committedArcPitchSlopeDegPerPwm =
                SensorConfig.LIMELIGHT_SERVO_DIRECTION_SIGN * SensorConfig.LIMELIGHT_SERVO_SPAN_DEG;
        lastCamScaleGateFailed = false;
        turretAimCalibrator.reset();
        turretAimCalibrator.setNominalHardwareSpecs(
                TurretConfig.TURRET_SERVO_MAX_DEG,
                TurretConfig.TURRET_GEAR_RATIO);
        turretAimCalibrator.setFixedTurretOffsetXMeters(TurretConfig.TURRET_PIVOT_OFFSET_X_M);
        turretAimCalibrator.setFixedTurretOffsetYMeters(TurretConfig.TURRET_PIVOT_OFFSET_Y_M);
        turretAimCalibrator.setSolvePivotOffsetX(true);
        turretAimCalibrator.setSolvePivotOffsetY(true);
        dynamicSotmCalibrator.reset();

        liveTurretPwm = TurretConfig.TURRET_CENTER_PWM;
        liveHoodPwm = clampHoodSafe(snapshot.lutHoodPitches[ZERO_INT]);
        livePlowPwm = IntakeConfig.PLOW_LIFTED_POSITION;
        liveLimelightPwm = SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM;
        livePitchDeg = SensorConfig.servoNormalizedToPitchDeg(liveLimelightPwm);

        turretServo.setTargetPosition(liveTurretPwm);
        hoodServo.setTargetPosition(liveHoodPwm);
        plowServo.setTargetPosition(livePlowPwm);
        limelightServo.setTargetPosition(liveLimelightPwm);

        if (vision != null) {
            vision.setMode(VisionSubsystem.VisionMode.APRILTAG_HORIZON);
            vision.setManualPitchOverrideDeg(livePitchDeg);
        }

        ensureBackgroundExecutor();

        activePage = InspectorPage.VISION_AND_COLOR_INSPECTOR;
        selectedServo = ServoTarget.NONE;
        selectedMotor = MotorTarget.ALL_STOP;
        pinpointStep = PinpointStep.IMU_10S_AUDIT;
        page4Mode = Page4Mode.LUT_TUNING;
        lutKnotIndex = ZERO_INT;
        lutField = LutField.HOOD_PITCH;
        lastSaveSucceeded = false;
        lastDumpSummary = STATUS_NA;

        useBudgeterOutput = true;
        turretLiveAim = false;
        desiredTagDistM = DEFAULT_DESIRED_TAG_DIST_M;
        refTagHeightZM = FieldConfig.HIVE_TAG_UP_Z_M;
        colorPollAccumSec = SensorConfig.COLOR_SENSOR_POLL_INTERVAL_SEC;
        colorVerifyPollCount = ZERO_LONG;
        lastColorMessage = COLOR_MSG_CLEAR;
        colorI2cHealth = COLOR_HEALTH_DEAD_NACK;
        pinpointDeviceId = ZERO_INT;
        pinpointI2cHealth = PP_HEALTH_DEAD_NACK;
        snapshotStatus = STATUS_READY;
        uploadStatus = STATUS_READY;
        hsvCalibrationRequestedLocal = false;
        sbLlPipeline.setLength(ZERO_INT);
        sbLlPipeline.append(STATUS_NA);

        imuAuditRunning = false;
        imuAuditPassed = false;
        imuRockRunning = false;
        spinRecording = false;
        spinElapsedSec = ZERO_DOUBLE;
        prevSpinEncoderX = ZERO_INT;
        prevSpinEncoderY = ZERO_INT;
        forwardPushLatched = false;
        strafePushLatched = false;
        stage3YFwdRotMm = snapshot.pinpointForwardOffsetMm;
        stage3XStrRotMm = snapshot.pinpointStrafeOffsetMm;
        yawTargetRevolutions = DEFAULT_YAW_REVOLUTIONS;
        yawRunActiveScalar = snapshot.pinpointYawScalar;
        yawScalarRecording = false;
        yawRunElapsedSec = ZERO_DOUBLE;
        yawRunStartHeadingRad = ZERO_DOUBLE;
        yawOpticalCcwLatched = false;
        yawOpticalCwLatched = false;
        yawManualCcwLatched = false;
        yawManualCwLatched = false;
        yawManualCcwRevs = ZERO_INT;
        yawManualCcwDeltaThetaRad = ZERO_DOUBLE;
        yawManualCcwDurationSec = ZERO_DOUBLE;
        yawManualCwRevs = ZERO_INT;
        yawManualCwDeltaThetaRad = ZERO_DOUBLE;
        yawManualCwDurationSec = ZERO_DOUBLE;
        wallRailStrafeAxis = false;
        wallRailRecording = false;
        wallRailRefDistMm =
                DEFAULT_WALL_RAIL_TILES
                        * FieldConfig.TILE_INNER_PITCH_METERS
                        * ChassisConfig.MM_PER_METER;
        wallRunStartEncX = ZERO_INT;
        wallRunStartEncY = ZERO_INT;
        wallRunStartHeadingRad = ZERO_DOUBLE;
        wallRunMaxHeadingExcursionRad = ZERO_DOUBLE;
        corFiducialMode = false;
        corFiducialRecording = false;
        corOdomSeeded = false;
        corTheta0Rad = ZERO_DOUBLE;
        corOdomXmm = ZERO_DOUBLE;
        corOdomYmm = ZERO_DOUBLE;
        corPrevEncX = ZERO_INT;
        corPrevEncY = ZERO_INT;
        corPrevHeadingRad = ZERO_DOUBLE;
        page4SpinElapsedSec = ZERO_DOUBLE;
        page4SpeedLatched = false;
        page4NominalRpmAchieved = false;
        page4FeedGateStatus = FEED_GATE_IDLE;
        flywheelReady = false;
        flywheelPolarityWarn = false;
        page2FeedSpinElapsedSec = ZERO_DOUBLE;
        page2SpeedLatched = false;
        page2NominalRpmAchieved = false;
        turretAimMarkerDistM = DEFAULT_DESIRED_TAG_DIST_M;
        lastTurretJogApproachSign = ZERO_INT;
        committedTurretPivotXM = TurretConfig.TURRET_PIVOT_OFFSET_X_M;
        committedTurretPivotYM = TurretConfig.TURRET_PIVOT_OFFSET_Y_M;
        committedTurretRadPerPwm =
                Math.toRadians(TurretConfig.TURRET_SERVO_MAX_DEG / TurretConfig.TURRET_GEAR_RATIO);
        committedTurretBacklashHalfRad = TurretConfig.TURRET_BACKLASH_HALF_RAD;
        committedServoPhaseLagSec = TurretConfig.TURRET_SERVO_PHASE_LAG_SEC;
        committedResidualBacklashRad = TurretConfig.TURRET_BACKLASH_HALF_RAD;
        committedRadialHoodLeadTauSec = ZERO_DOUBLE;
        sotmPendingMissM = ZERO_DOUBLE;
        sotmLaunchLatched = false;
        lastSotmShotAccepted = false;
        sotmLatchedLateralVyMps = ZERO_DOUBLE;
        sotmLatchedRadialVxMps = ZERO_DOUBLE;
        sotmLatchedOmegaRadPerSec = ZERO_DOUBLE;
        sotmLatchedLosRateRadPerSec = ZERO_DOUBLE;
        sotmLatchedLateralAccelMps2 = ZERO_DOUBLE;
        sotmLatchedAngularAccelRadPerSec2 = ZERO_DOUBLE;
        sotmLatchedTargetDistM = DEFAULT_DESIRED_TAG_DIST_M;
        sotmLatchedTurretAngleRad = ZERO_DOUBLE;
        prevPoseHeadingRad = ZERO_DOUBLE;
        prevLiveTargetLateralVyMps = ZERO_DOUBLE;
        prevLiveOmegaRadPerSec = ZERO_DOUBLE;
        liveTargetLateralVyMps = ZERO_DOUBLE;
        liveTargetRadialVxMps = ZERO_DOUBLE;
        liveChassisOmegaRadPerSec = ZERO_DOUBLE;
        liveLosRateRadPerSec = ZERO_DOUBLE;
        liveLateralAccelMps2 = ZERO_DOUBLE;
        liveAngularAccelRadPerSec2 = ZERO_DOUBLE;

        resetButtonEdgeMemory();
        capturePinpointBaseline();
    }

    @Override
    protected void onInitLoop() {
        hubManager.clearBulkCaches();
        powerBudgeter.update(hubManager);
        robotState.batteryVoltage = powerBudgeter.getCurrentBatteryVoltage();
        robotState.loadShedActive = powerBudgeter.isLoadShedActive();
        snapshot.batteryVoltage = robotState.batteryVoltage;

        pollLimelightStatus();
        pollPinpoint();
        stepColorSensorAlways40Hz(DEFAULT_DT_SEC);

        if (telemetryCompact != null && telemetryCompact.beginTick()) {
            emitTelemetry();
            telemetryCompact.commitTick();
        }
    }

    @Override
    protected void onStart() {
        flushAllFourServos();
    }

    @Override
    protected void onLoop(double dtSeconds) {
        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > ZERO_DOUBLE)
                ? dtSeconds
                : DEFAULT_DT_SEC;

        hubManager.clearBulkCaches();
        powerBudgeter.update(hubManager);
        robotState.batteryVoltage = powerBudgeter.getCurrentBatteryVoltage();
        robotState.loadShedActive = powerBudgeter.isLoadShedActive();
        snapshot.batteryVoltage = robotState.batteryVoltage;

        boolean l1Now = readAnyButton(ControlsConfig.GamepadButton.LEFT_BUMPER);
        boolean r1Now = readAnyButton(ControlsConfig.GamepadButton.RIGHT_BUMPER);
        boolean optionsNow = readAnyButton(ControlsConfig.GamepadButton.OPTIONS);
        boolean crossNow = readAnyButton(ControlsConfig.GamepadButton.CROSS);
        boolean circleNow = readAnyButton(ControlsConfig.GamepadButton.CIRCLE);
        boolean squareNow = readAnyButton(ControlsConfig.GamepadButton.SQUARE);
        boolean triangleNow = readAnyButton(ControlsConfig.GamepadButton.TRIANGLE);
        boolean shareNow = readAnyButton(ControlsConfig.GamepadButton.SHARE);
        boolean dpadUpNow = readAnyButton(ControlsConfig.GamepadButton.DPAD_UP);
        boolean dpadDownNow = readAnyButton(ControlsConfig.GamepadButton.DPAD_DOWN);
        boolean dpadLeftNow = readAnyButton(ControlsConfig.GamepadButton.DPAD_LEFT);
        boolean dpadRightNow = readAnyButton(ControlsConfig.GamepadButton.DPAD_RIGHT);
        double l2Val = readMaxTrigger(ControlsConfig.GamepadTrigger.LEFT_TRIGGER);
        double r2Val = readMaxTrigger(ControlsConfig.GamepadTrigger.RIGHT_TRIGGER);
        boolean l2Pressed = l2Val >= ChassisConfig.SHOOT_TRIGGER_THRESHOLD;
        boolean r2Pressed = r2Val >= ChassisConfig.SHOOT_TRIGGER_THRESHOLD;

        boolean l1Rising = l1Now && !prevL1;
        boolean r1Rising = r1Now && !prevR1;
        boolean optionsRising = optionsNow && !prevOptions;
        boolean crossRising = crossNow && !prevCross;
        boolean circleRising = circleNow && !prevCircle;
        boolean squareRising = squareNow && !prevSquare;
        boolean triangleRising = triangleNow && !prevTriangle;
        boolean shareRising = shareNow && !prevShare;
        boolean dpadUpRising = dpadUpNow && !prevDpadUp;
        boolean dpadDownRising = dpadDownNow && !prevDpadDown;
        boolean dpadLeftRising = dpadLeftNow && !prevDpadLeft;
        boolean dpadRightRising = dpadRightNow && !prevDpadRight;
        boolean l2Rising = l2Pressed && !prevL2Pressed;
        boolean r2Rising = r2Pressed && !prevR2Pressed;

        if (l1Rising) {
            cyclePage(-ONE_INT, safeDt);
        } else if (r1Rising) {
            cyclePage(ONE_INT, safeDt);
        }

        if (optionsRising) {
            saveCalibrationDump();
        }

        if (activePage == InspectorPage.VISION_AND_COLOR_INSPECTOR) {
            stepPage1VisionAndColor(
                    safeDt,
                    crossRising,
                    circleRising,
                    squareRising,
                    triangleRising,
                    shareRising,
                    dpadUpRising,
                    dpadDownRising,
                    dpadLeftRising,
                    dpadRightRising,
                    l2Rising,
                    r2Rising,
                    l2Val);
        } else if (activePage == InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR) {
            stepPage2ServosAndMotors(
                    safeDt,
                    crossNow,
                    circleNow,
                    crossRising,
                    circleRising,
                    squareRising,
                    triangleRising,
                    shareRising,
                    dpadUpRising,
                    dpadDownRising,
                    dpadLeftRising,
                    dpadRightRising,
                    l2Val,
                    r2Val);
        } else if (activePage == InspectorPage.PINPOINT_SPIN_OFFSET_SOLVER) {
            stepPage3PinpointSpinSolver(
                    safeDt,
                    crossRising,
                    circleRising,
                    squareRising,
                    triangleRising,
                    shareRising,
                    dpadUpRising,
                    dpadDownRising,
                    dpadLeftRising,
                    dpadRightRising);
        } else {
            stepPage4DistanceShotLutTuner(
                    safeDt,
                    crossNow,
                    circleNow,
                    crossRising,
                    circleRising,
                    squareRising,
                    triangleRising,
                    shareRising,
                    dpadUpRising,
                    dpadDownRising,
                    dpadLeftRising,
                    dpadRightRising,
                    l2Pressed,
                    r2Pressed,
                    l2Rising,
                    r2Rising);
        }

        prevL1 = l1Now;
        prevR1 = r1Now;
        prevOptions = optionsNow;
        prevCross = crossNow;
        prevCircle = circleNow;
        prevSquare = squareNow;
        prevTriangle = triangleNow;
        prevShare = shareNow;
        prevDpadUp = dpadUpNow;
        prevDpadDown = dpadDownNow;
        prevDpadLeft = dpadLeftNow;
        prevDpadRight = dpadRightNow;
        prevL2Pressed = l2Pressed;
        prevR2Pressed = r2Pressed;

        if (telemetryCompact != null && telemetryCompact.beginTick()) {
            emitTelemetry();
            telemetryCompact.commitTick();
        }
    }

    @Override
    protected void onStop() {
        stopAllMotors(DEFAULT_DT_SEC);
        if (vision != null) {
            vision.stop();
        }
        if (backgroundExecutor != null) {
            backgroundExecutor.shutdownNow();
            backgroundExecutor = null;
        }
    }

    private void cyclePage(int directionStep, double dtSeconds) {
        int nextOrdinal = (activePage.ordinal() + directionStep + PAGES.length) % PAGES.length;
        setActivePageInternal(PAGES[nextOrdinal], dtSeconds);
    }

    private void setActivePageInternal(InspectorPage newPage, double dtSeconds) {
        if (newPage == null || newPage == activePage) {
            return;
        }
        stopAllMotors(dtSeconds);
        imuAuditRunning = false;
        imuRockRunning = false;
        spinRecording = false;
        yawScalarRecording = false;
        wallRailRecording = false;
        corFiducialRecording = false;
        page2FeedSpinElapsedSec = ZERO_DOUBLE;
        page2SpeedLatched = false;
        page2NominalRpmAchieved = false;
        page4SpinElapsedSec = ZERO_DOUBLE;
        page4SpeedLatched = false;
        page4NominalRpmAchieved = false;
        page4FeedGateStatus = FEED_GATE_IDLE;
        flywheelReady = false;
        flywheelPolarityWarn = false;
        sotmLaunchLatched = false;
        if (newPage != InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR) {
            selectedServo = ServoTarget.NONE;
            if (newPage != InspectorPage.VISION_AND_COLOR_INSPECTOR) {
                liveLimelightPwm = snapshot.limelightAprilTagServoPos;
                livePitchDeg = SensorConfig.servoNormalizedToPitchDeg(liveLimelightPwm);
                applyLimelightServoPosition(liveLimelightPwm);
            }
        }
        activePage = newPage;

        if (newPage == InspectorPage.VISION_AND_COLOR_INSPECTOR) {
            colorPollAccumSec = SensorConfig.COLOR_SENSOR_POLL_INTERVAL_SEC;
            if (vision != null) {
                vision.setAllianceFilterEnabled(false);
                if (vision.getMode() == VisionSubsystem.VisionMode.POLLEN_FLOOR) {
                    liveLimelightPwm = snapshot.limelightPollenServoPos;
                } else {
                    liveLimelightPwm = snapshot.limelightAprilTagServoPos;
                }
                livePitchDeg = SensorConfig.servoNormalizedToPitchDeg(liveLimelightPwm);
                vision.setManualPitchOverrideDeg(livePitchDeg);
            }
            applyLimelightServoPosition(liveLimelightPwm);
        } else if (newPage == InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR) {
            if (selectedServo == ServoTarget.LIMELIGHT_1500US_HORN_OFF) {
                liveLimelightPwm = SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED;
            } else {
                liveLimelightPwm = snapshot.limelightAprilTagServoPos;
            }
            livePitchDeg = SensorConfig.servoNormalizedToPitchDeg(liveLimelightPwm);
            flushAllFourServos();
        } else if (newPage == InspectorPage.PINPOINT_SPIN_OFFSET_SOLVER) {
            capturePinpointBaseline();
            if (pinpointStep == PinpointStep.CORNER_4_HEADING_COR) {
                corOdomSeeded = false;
            }
        } else if (newPage == InspectorPage.DISTANCE_SHOT_HOOD_AND_LUT_TUNER) {
            livePlowPwm = IntakeConfig.PLOW_LIFTED_POSITION;
            liveHoodPwm = clampHoodSafe(snapshot.lutHoodPitches[lutKnotIndex]);
            if (!turretLiveAim) {
                liveTurretPwm = snapshot.turretCenterPwm;
            }
            plowServo.setTargetPosition(livePlowPwm);
            hoodServo.setTargetPosition(liveHoodPwm);
            turretServo.setTargetPosition(liveTurretPwm);
            plowServo.flush();
            hoodServo.flush();
            turretServo.flush();
            prevLiveTargetLateralVyMps = ZERO_DOUBLE;
            prevLiveOmegaRadPerSec = ZERO_DOUBLE;
            capturePinpointPoseAnchor();
        }
    }

    private void stepPage1VisionAndColor(
            double dtSeconds,
            boolean crossRising,
            boolean circleRising,
            boolean squareRising,
            boolean triangleRising,
            boolean shareRising,
            boolean dpadUpRising,
            boolean dpadDownRising,
            boolean dpadLeftRising,
            boolean dpadRightRising,
            boolean l2Rising,
            boolean r2Rising,
            double l2Val) {
        stopAllMotors(dtSeconds);
        pollLimelightStatus();

        if (squareRising && vision != null) {
            VisionSubsystem.VisionMode nextMode =
                    (vision.getMode() == VisionSubsystem.VisionMode.APRILTAG_HORIZON)
                            ? VisionSubsystem.VisionMode.POLLEN_FLOOR
                            : VisionSubsystem.VisionMode.APRILTAG_HORIZON;
            liveLimelightPwm = (nextMode == VisionSubsystem.VisionMode.POLLEN_FLOOR)
                    ? snapshot.limelightPollenServoPos
                    : snapshot.limelightAprilTagServoPos;
            livePitchDeg = SensorConfig.servoNormalizedToPitchDeg(liveLimelightPwm);
            vision.setMode(nextMode);
            vision.setManualPitchOverrideDeg(livePitchDeg);
            hsvCalibrationRequestedLocal = false;
        }

        double stepDelta = computeServoStepDelta(
                dpadUpRising,
                dpadDownRising,
                dpadLeftRising,
                dpadRightRising);
        if (stepDelta != ZERO_DOUBLE) {
            double pitchAlignedPwmDelta = stepDelta * SensorConfig.LIMELIGHT_SERVO_DIRECTION_SIGN;
            liveLimelightPwm = MathUtil.clamp(
                    liveLimelightPwm + pitchAlignedPwmDelta,
                    SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                    SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
            livePitchDeg = SensorConfig.servoNormalizedToPitchDeg(liveLimelightPwm);
            if (vision != null) {
                vision.setManualPitchOverrideDeg(livePitchDeg);
                if (vision.getMode() == VisionSubsystem.VisionMode.POLLEN_FLOOR) {
                    snapshot.limelightPollenServoPos = liveLimelightPwm;
                    snapshot.pollenDownPitchDeg = livePitchDeg;
                } else {
                    snapshot.limelightAprilTagServoPos = liveLimelightPwm;
                    snapshot.aprilTagUpPitchDeg = livePitchDeg;
                }
            } else {
                snapshot.limelightAprilTagServoPos = liveLimelightPwm;
                snapshot.aprilTagUpPitchDeg = livePitchDeg;
            }
            snapshot.liveLimelightPwm = liveLimelightPwm;
        }

        if (l2Val >= USB_UPLOAD_L2_THRESHOLD && shareRising) {
            dispatchUsbAssetUpload();
        } else {
            if (shareRising) {
                boolean wasHiveHeight =
                        Math.abs(refTagHeightZM - FieldConfig.HIVE_TAG_UP_Z_M) < MIN_KNOT_SPACING_M;
                refTagHeightZM = wasHiveHeight
                        ? WALL_REF_TAG_HEIGHT_Z_M
                        : FieldConfig.HIVE_TAG_UP_Z_M;
            }
            int distDir = (r2Rising ? ONE_INT : ZERO_INT) - (l2Rising ? ONE_INT : ZERO_INT);
            if (distDir != ZERO_INT) {
                desiredTagDistM = MathUtil.clamp(
                        desiredTagDistM + distDir * REF_TAG_DISTANCE_STEP_M,
                        MIN_TAG_DIST_M,
                        MAX_LUT_DISTANCE_M);
            }
        }

        applyLimelightServoPosition(liveLimelightPwm);
        if (vision != null) {
            vision.setAllianceFilterEnabled(false);
            vision.readSensors(dtSeconds);
            vision.compute(dtSeconds);
            vision.writeActuators();
            syncHsvFromVisionIfUpdated();
        }

        boolean inPollenMode = (vision != null)
                && (vision.getMode() == VisionSubsystem.VisionMode.POLLEN_FLOOR);
        if (inPollenMode) {
            liveTagSeen = false;
            liveTagCount = ZERO_INT;
            liveBestTagId = INVALID_TAG_ID;
            liveTagLocked = false;
            if (circleRising && vision != null) {
                preCalHMin = vision.getPythonInput(SensorConfig.LLROBOT_IDX_H_MIN);
                preCalHMax = vision.getPythonInput(SensorConfig.LLROBOT_IDX_H_MAX);
                preCalPackedSV = vision.getPythonInput(SensorConfig.LLROBOT_IDX_SV_PACKED);
                hsvCalibrationRequestedLocal = true;
                vision.requestHsvCalibration();
            }
        } else {
            boolean hasObservation = pollLiveAprilTagObservation();
            if (crossRising && hasObservation) {
                latchLiveAprilTagAndRecordExtrinsicSample();
            }
            if (circleRising) {
                solveAndCommitCameraExtrinsics();
            }
        }

        if (triangleRising) {
            dispatchFieldSnapshot();
        }

        pollPinpoint();
        stepColorSensorAlways40Hz(dtSeconds);
    }

    private void stepPage2ServosAndMotors(
            double dtSeconds,
            boolean crossHeld,
            boolean circleHeld,
            boolean crossRising,
            boolean circleRising,
            boolean squareRising,
            boolean triangleRising,
            boolean shareRising,
            boolean dpadUpRising,
            boolean dpadDownRising,
            boolean dpadLeftRising,
            boolean dpadRightRising,
            double l2Val,
            double r2Val) {
        if (hubManager != null) {
            hubManager.markExpansionReadNeeded();
        }

        if (squareRising) {
            ServoTarget prev = selectedServo;
            int nextIdx = (selectedServo.ordinal() + ONE_INT) % SERVO_TARGETS.length;
            selectedServo = SERVO_TARGETS[nextIdx];
            handleServoSelectionTransition(prev, selectedServo);
        }

        double stepDelta = computeServoStepDelta(
                dpadUpRising,
                dpadDownRising,
                dpadLeftRising,
                dpadRightRising);
        if (stepDelta != ZERO_DOUBLE) {
            jogSelectedServo(stepDelta);
        }
        if (selectedMotor == MotorTarget.ALL_STOP) {
            latchPage2ServoEndpointsIfAllStop(crossRising, circleRising);
        }
        flushAllFourServos();

        if (triangleRising) {
            int nextMotor = (selectedMotor.ordinal() + ONE_INT) % MOTOR_TARGETS.length;
            selectedMotor = MOTOR_TARGETS[nextMotor];
            page2FeedSpinElapsedSec = ZERO_DOUBLE;
            page2SpeedLatched = false;
            page2NominalRpmAchieved = false;
            stopAllMotors(dtSeconds);
        }
        if (shareRising) {
            useBudgeterOutput = !useBudgeterOutput;
        }

        lastRawStickLx = (gamepad1 != null) ? gamepad1.left_stick_x : ZERO_DOUBLE;
        lastRawStickLy = (gamepad1 != null) ? gamepad1.left_stick_y : ZERO_DOUBLE;
        lastRawStickRx = (gamepad1 != null) ? gamepad1.right_stick_x : ZERO_DOUBLE;

        double baseRawCmd = computePage2MotorPowerCommand(crossHeld, circleHeld, l2Val, r2Val);
        applyPage2MotorTarget(dtSeconds, baseRawCmd);
        samplePage2MotorFeedback();
    }

    private void latchPage2ServoEndpointsIfAllStop(boolean crossRising, boolean circleRising) {
        if (selectedServo == ServoTarget.PLOW) {
            if (crossRising) {
                snapshot.plowLiftedPos = MathUtil.clamp(
                        livePlowPwm,
                        IntakeConfig.PLOW_MIN_LIMIT,
                        IntakeConfig.PLOW_MAX_LIMIT);
            }
            if (circleRising) {
                snapshot.plowDeployedPos = MathUtil.clamp(
                        livePlowPwm,
                        IntakeConfig.PLOW_MIN_LIMIT,
                        IntakeConfig.PLOW_MAX_LIMIT);
            }
        } else if (selectedServo == ServoTarget.HOOD) {
            boolean updated = false;
            if (crossRising) {
                snapshot.hoodMinClamp = MathUtil.clamp(
                        liveHoodPwm,
                        TurretConfig.HOOD_MIN_CLAMP,
                        TurretConfig.HOOD_MAX_CLAMP);
                if (snapshot.hoodMaxClamp < snapshot.hoodMinClamp) {
                    snapshot.hoodMaxClamp = snapshot.hoodMinClamp;
                }
                updated = true;
            }
            if (circleRising) {
                snapshot.hoodMaxClamp = MathUtil.clamp(
                        liveHoodPwm,
                        TurretConfig.HOOD_MIN_CLAMP,
                        TurretConfig.HOOD_MAX_CLAMP);
                if (snapshot.hoodMinClamp > snapshot.hoodMaxClamp) {
                    snapshot.hoodMinClamp = snapshot.hoodMaxClamp;
                }
                updated = true;
            }
            if (updated) {
                rebuildActiveBallisticProfile();
            }
        }
    }

    private void stepPage3PinpointSpinSolver(
            double dtSeconds,
            boolean crossRising,
            boolean circleRising,
            boolean squareRising,
            boolean triangleRising,
            boolean shareRising,
            boolean dpadUpRising,
            boolean dpadDownRising,
            boolean dpadLeftRising,
            boolean dpadRightRising) {
        stopShooterAndOuttake(dtSeconds);
        pollPinpoint();
        stepColorSensorAlways40Hz(dtSeconds);

        if (squareRising) {
            int nextStep = (pinpointStep.ordinal() + ONE_INT) % PINPOINT_STEPS.length;
            setPinpointStep(PINPOINT_STEPS[nextStep]);
        }

        if (triangleRising) {
            imuAuditRunning = false;
            imuRockRunning = false;
            spinRecording = false;
            yawScalarRecording = false;
            wallRailRecording = false;
            corFiducialRecording = false;
            if (pinpointStep == PinpointStep.IMU_10S_AUDIT) {
                deadWheelCalibrator.resetImuSamplesOnly();
                imuYawScalarCalibrator.resetStaticAudit();
                imuYawScalarCalibrator.resetRockTest();
                imuAuditElapsedSec = ZERO_DOUBLE;
                imuSampleAccumSec = ZERO_DOUBLE;
                imuAuditPassed = false;
            } else if (pinpointStep == PinpointStep.PUSH_FORWARD_POLARITY) {
                forwardPushLatched = false;
                odometryScaleAndSkewSolver.resetPolarityOnly();
            } else if (pinpointStep == PinpointStep.PUSH_LEFT_POLARITY) {
                strafePushLatched = false;
                odometryScaleAndSkewSolver.resetPolarityOnly();
            } else if (pinpointStep == PinpointStep.SPIN_TO_SOLVE_OFFSETS) {
                deadWheelCalibrator.resetSpinSamplesOnly();
                driftSpinSolver.resetAll();
            } else if (pinpointStep == PinpointStep.YAW_SCALAR_MULTI_TURN) {
                imuYawScalarCalibrator.resetOpticalCrossings();
                yawOpticalCcwLatched = false;
                yawOpticalCwLatched = false;
                yawManualCcwLatched = false;
                yawManualCwLatched = false;
            } else if (pinpointStep == PinpointStep.WALL_RAIL_SCALE_AND_SKEW) {
                odometryScaleAndSkewSolver.resetWallRunsOnly();
            } else if (pinpointStep == PinpointStep.CORNER_4_HEADING_COR) {
                originReconciliationSolver.reset();
                corOdomSeeded = false;
            }
            if (pinpointProbe != null) {
                pinpointProbe.reset();
                pollPinpoint();
            }
            capturePinpointBaseline();
        }

        double omegaCmd = ZERO_DOUBLE;
        if (pinpointStep == PinpointStep.IMU_10S_AUDIT) {
            if (shareRising) {
                if (imuRockRunning) {
                    finishImuRockTest();
                } else {
                    startImuRockTest();
                }
            }
            if (crossRising) {
                if (imuAuditRunning) {
                    imuAuditRunning = false;
                    if (imuAuditElapsedSec
                            >= DeadWheelSpinCalibrator.REQUIRED_IMU_AUDIT_DURATION_SEC
                                    - IMU_DURATION_EPSILON_SEC) {
                        finishImuDriftAudit();
                    }
                } else {
                    startImuDriftAudit();
                }
            } else if (imuAuditRunning) {
                imuAuditElapsedSec += dtSeconds;
                imuSampleAccumSec += dtSeconds;
                boolean reachedDuration = imuAuditElapsedSec
                        >= DeadWheelSpinCalibrator.REQUIRED_IMU_AUDIT_DURATION_SEC
                                - IMU_DURATION_EPSILON_SEC;
                if (reachedDuration
                        || imuSampleAccumSec >= IMU_AUDIT_SAMPLE_INTERVAL_SEC - TIME_EPSILON_SEC) {
                    deadWheelCalibrator.recordStaticImuSample(
                            imuAuditElapsedSec,
                            currentUnwrappedHeadingRad);
                    imuYawScalarCalibrator.recordStaticSample(
                            imuAuditElapsedSec,
                            currentUnwrappedHeadingRad);
                    imuSampleAccumSec = ZERO_DOUBLE;
                }
                if (reachedDuration) {
                    finishImuDriftAudit();
                }
            }
            if (imuRockRunning) {
                imuYawScalarCalibrator.recordRockSample(currentUnwrappedHeadingRad);
            }
            if (circleRising) {
                if (imuRockRunning) {
                    finishImuRockTest();
                } else {
                    finishImuDriftAudit();
                }
            }
        } else if (pinpointStep == PinpointStep.PUSH_FORWARD_POLARITY) {
            if (crossRising) {
                latchForwardPushPolarity();
            }
        } else if (pinpointStep == PinpointStep.PUSH_LEFT_POLARITY) {
            if (crossRising) {
                latchStrafePushAndDetectPolarity();
            }
        } else if (pinpointStep == PinpointStep.SPIN_TO_SOLVE_OFFSETS) {
            double rawStickX = readSpinStickX();
            double deadbanded = MathUtil.deadband(-rawStickX, ChassisConfig.JOYSTICK_DEADBAND);
            omegaCmd = deadbanded * SPIN_CALIBRATION_MAX_POWER;
            if (crossRising) {
                if (spinRecording) {
                    stopSpinRecording();
                } else {
                    startSpinRecording();
                }
            }
            if (spinRecording) {
                spinElapsedSec += dtSeconds;
                int dxTicks = currentEncoderX - prevSpinEncoderX;
                int dyTicks = currentEncoderY - prevSpinEncoderY;
                prevSpinEncoderX = currentEncoderX;
                prevSpinEncoderY = currentEncoderY;
                double fwdSign = snapshot.pinpointForwardReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE;
                double strSign = snapshot.pinpointStrafeReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE;
                double dsxMm = fwdSign * (dxTicks / getActiveTicksPerMmX());
                double dsyMm = strSign * (dyTicks / getActiveTicksPerMmY());
                OdometryScaleAndSkewSolver.ScaleAndSkewResult scaleRes =
                        odometryScaleAndSkewSolver.getResult();
                if (scaleRes.passed && scaleRes.requiresSoftwareDeskew) {
                    scaleRes.deskewInto(dsxMm, dsyMm, scratchDeskew2);
                    dsxMm = scratchDeskew2[ZERO_INT];
                    dsyMm = scratchDeskew2[ONE_INT];
                }
                driftSpinSolver.recordTick(
                        spinElapsedSec,
                        currentUnwrappedHeadingRad,
                        dsxMm,
                        dsyMm);
                recordCurrentSpinSampleIfMoved();
            }
            if (circleRising) {
                solveAndCommitSpinRegression();
            }
        } else if (pinpointStep == PinpointStep.YAW_SCALAR_MULTI_TURN) {
            double rawStickX = readSpinStickX();
            double deadbanded = MathUtil.deadband(-rawStickX, ChassisConfig.JOYSTICK_DEADBAND);
            omegaCmd = deadbanded * SPIN_CALIBRATION_MAX_POWER;
            if (dpadUpRising) {
                setYawTargetRevolutions(yawTargetRevolutions + ONE_INT);
            }
            if (dpadDownRising) {
                setYawTargetRevolutions(yawTargetRevolutions - ONE_INT);
            }
            if (crossRising) {
                if (yawScalarRecording) {
                    stopAndLatchYawScalarRun();
                } else {
                    startYawScalarRun();
                }
            }
            if (yawScalarRecording) {
                yawRunElapsedSec += dtSeconds;
                imuYawScalarCalibrator.recordHeadingSample(
                        yawRunElapsedSec,
                        currentUnwrappedHeadingRad);
                if (vision != null) {
                    vision.readSensors(dtSeconds);
                }
                if (aprilTagProbe != null) {
                    aprilTagProbe.readCameraSpaceObservation(scratchExtrinsicBuf);
                    clearBuffer(scratchLiveTagMetrics, LIVE_TAG_METRICS_LEN);
                    if (aprilTagProbe.readLiveTagMetrics(scratchLiveTagMetrics)
                            && scratchLiveTagMetrics[LIVE_TAG_IDX_SEEN] > VALID_FLAG_THRESHOLD) {
                        double latencySec = robotState.visionMeasurement.valid
                                ? robotState.visionMeasurement.latencySeconds
                                : ZERO_DOUBLE;
                        imuYawScalarCalibrator.recordOpticalTxSample(
                                yawRunElapsedSec,
                                scratchLiveTagMetrics[LIVE_TAG_IDX_TX_DEG],
                                latencySec,
                                currentUnwrappedHeadingRad);
                    }
                }
            }
            if (circleRising) {
                solveAndCommitYawScalar();
            }
        } else if (pinpointStep == PinpointStep.WALL_RAIL_SCALE_AND_SKEW) {
            if (shareRising && !wallRailRecording) {
                wallRailStrafeAxis = !wallRailStrafeAxis;
            }
            if (dpadUpRising) {
                setWallRailRefDistMm(wallRailRefDistMm + WALL_RAIL_TILE_STEP_MM);
            }
            if (dpadDownRising) {
                setWallRailRefDistMm(wallRailRefDistMm - WALL_RAIL_TILE_STEP_MM);
            }
            if (dpadRightRising) {
                setWallRailRefDistMm(wallRailRefDistMm + WALL_RAIL_FINE_STEP_MM);
            }
            if (dpadLeftRising) {
                setWallRailRefDistMm(wallRailRefDistMm - WALL_RAIL_FINE_STEP_MM);
            }
            if (crossRising) {
                if (wallRailRecording) {
                    finishWallRailRun();
                } else {
                    startWallRailRun();
                }
            }
            if (wallRailRecording) {
                wallRunMaxHeadingExcursionRad = Math.max(
                        wallRunMaxHeadingExcursionRad,
                        Math.abs(currentUnwrappedHeadingRad - wallRunStartHeadingRad));
            }
            if (circleRising) {
                solveWallRailScaleAndSkew();
            }
        } else if (pinpointStep == PinpointStep.CORNER_4_HEADING_COR) {
            if (shareRising) {
                corFiducialMode = !corFiducialMode;
                corFiducialRecording = false;
                corOdomSeeded = false;
            }
            if (corOdomSeeded) {
                integrateCorOdometryTick();
            }
            if (!corFiducialMode) {
                if (crossRising) {
                    recordCornerDatumStop();
                }
            } else {
                double rawStickX = readSpinStickX();
                double deadbanded = MathUtil.deadband(-rawStickX, ChassisConfig.JOYSTICK_DEADBAND);
                omegaCmd = deadbanded * SPIN_CALIBRATION_MAX_POWER;
                if (crossRising) {
                    if (corFiducialRecording) {
                        corFiducialRecording = false;
                    } else {
                        originReconciliationSolver.resetFiducialCircleFit();
                        corOdomXmm = ZERO_DOUBLE;
                        corOdomYmm = ZERO_DOUBLE;
                        corPrevEncX = currentEncoderX;
                        corPrevEncY = currentEncoderY;
                        corPrevHeadingRad = currentUnwrappedHeadingRad;
                        corOdomSeeded = true;
                        corFiducialRecording = true;
                    }
                }
                if (corFiducialRecording) {
                    if (vision != null) {
                        vision.readSensors(dtSeconds);
                        vision.compute(dtSeconds);
                    }
                    if (robotState.visionMeasurement.valid) {
                        originReconciliationSolver.recordFiducialSpinSample(
                                currentUnwrappedHeadingRad,
                                corOdomXmm,
                                corOdomYmm,
                                robotState.visionMeasurement.measuredFieldPose.x
                                        * ChassisConfig.MM_PER_METER,
                                robotState.visionMeasurement.measuredFieldPose.y
                                        * ChassisConfig.MM_PER_METER);
                    }
                }
            }
            if (circleRising) {
                solveAndCommitOriginReconciliation();
            }
        }

        driveInPlaceRotation(omegaCmd, dtSeconds);
    }

    private void stepPage4DistanceShotLutTuner(
            double dtSeconds,
            boolean crossHeld,
            boolean circleHeld,
            boolean crossRising,
            boolean circleRising,
            boolean squareRising,
            boolean triangleRising,
            boolean shareRising,
            boolean dpadUpRising,
            boolean dpadDownRising,
            boolean dpadLeftRising,
            boolean dpadRightRising,
            boolean l2Pressed,
            boolean r2Pressed,
            boolean l2Rising,
            boolean r2Rising) {
        if (l2Pressed && shareRising) {
            int nextMode = (page4Mode.ordinal() + ONE_INT) % PAGE4_MODES.length;
            page4Mode = PAGE4_MODES[nextMode];
            stopAllMotors(dtSeconds);
            sotmLaunchLatched = false;
        }

        updateLivePoseFromPinpointDelta(dtSeconds);

        double cosH = Math.cos(robotState.pose.heading);
        double sinH = Math.sin(robotState.pose.heading);
        double leverWorldX = committedTurretPivotXM * cosH - committedTurretPivotYM * sinH;
        double leverWorldY = committedTurretPivotXM * sinH + committedTurretPivotYM * cosH;
        double launchX = robotState.pose.x + leverWorldX;
        double launchY = robotState.pose.y + leverWorldY;
        double relX = robotState.activeHiveTarget.x - launchX;
        double relY = robotState.activeHiveTarget.y - launchY;
        liveDistToHiveM = Math.hypot(relX, relY);

        underHiveCanopy = FieldConfig.isUnderHiveCanopy(robotState.pose.x, robotState.pose.y)
                || FieldConfig.isUnderHiveCanopy(launchX, launchY);

        double safeDist = Math.max(MIN_RADIAL_DIST_EPS_M, liveDistToHiveM);
        double ux = relX / safeDist;
        double uy = relY / safeDist;
        double omega = robotState.fieldVelocity.omega;
        double vLaunchX = robotState.fieldVelocity.vx - omega * leverWorldY;
        double vLaunchY = robotState.fieldVelocity.vy + omega * leverWorldX;
        liveTargetRadialVxMps = vLaunchX * ux + vLaunchY * uy;
        liveTargetLateralVyMps = -vLaunchX * uy + vLaunchY * ux;
        liveChassisOmegaRadPerSec = omega;
        liveLosRateRadPerSec = -liveTargetLateralVyMps / safeDist;
        if (dtSeconds > TIME_EPSILON_SEC) {
            liveLateralAccelMps2 =
                    (liveTargetLateralVyMps - prevLiveTargetLateralVyMps) / dtSeconds;
            liveAngularAccelRadPerSec2 =
                    (liveChassisOmegaRadPerSec - prevLiveOmegaRadPerSec) / dtSeconds;
        } else {
            liveLateralAccelMps2 = ZERO_DOUBLE;
            liveAngularAccelRadPerSec2 = ZERO_DOUBLE;
        }
        prevLiveTargetLateralVyMps = liveTargetLateralVyMps;
        prevLiveOmegaRadPerSec = liveChassisOmegaRadPerSec;

        if (page4Mode == Page4Mode.LUT_TUNING) {
            stopDrivetrain(dtSeconds);

            if (squareRising) {
                lutKnotIndex = (lutKnotIndex + ONE_INT) % TurretConfig.LUT_KNOT_COUNT;
            }
            if (triangleRising) {
                int nextField = (lutField.ordinal() + ONE_INT) % LUT_FIELDS.length;
                lutField = LUT_FIELDS[nextField];
            }
            if (shareRising && !l2Pressed) {
                turretLiveAim = !turretLiveAim;
            }

            int coarseDir = (dpadUpRising ? ONE_INT : ZERO_INT)
                    - (dpadDownRising ? ONE_INT : ZERO_INT);
            int fineDir = (dpadRightRising ? ONE_INT : ZERO_INT)
                    - (dpadLeftRising ? ONE_INT : ZERO_INT);
            if (coarseDir != ZERO_INT || fineDir != ZERO_INT) {
                adjustActiveLutField(coarseDir, fineDir);
            }

            liveHoodPwm = clampHoodSafe(snapshot.lutHoodPitches[lutKnotIndex]);
            livePlowPwm = IntakeConfig.PLOW_LIFTED_POSITION;

            if (turretLiveAim && !underHiveCanopy) {
                sotmSolver.solve(
                        robotState.pose,
                        robotState.fieldVelocity,
                        robotState.activeHiveTarget,
                        ONE_INT,
                        false,
                        false,
                        true,
                        robotState.shotSolution);
                liveTurretPwm = robotState.shotSolution.turretServoNormalized;
            } else {
                liveTurretPwm = snapshot.turretCenterPwm;
            }

            flushPage4Servos();

            boolean canopyInhibitFlywheel = turretLiveAim && underHiveCanopy;
            boolean spinRequested = r2Pressed && !canopyInhibitFlywheel;
            stepPage4FlywheelAndFeed(
                    dtSeconds,
                    spinRequested,
                    crossHeld,
                    circleHeld,
                    l2Pressed);
        } else if (page4Mode == Page4Mode.TURRET_AIM_CAL) {
            stopShooterAndOuttake(dtSeconds);
            flywheelReady = false;
            page4SpeedLatched = false;
            page4NominalRpmAchieved = false;
            page4SpinElapsedSec = ZERO_DOUBLE;
            flywheelPolarityWarn = false;
            page4FeedGateStatus = FEED_GATE_IDLE;
            lastLeftFlyRawPower = ZERO_DOUBLE;
            lastLeftFlyBudgetPower = ZERO_DOUBLE;

            double spinStick = readSpinStickX();
            if (Math.abs(spinStick) > ChassisConfig.JOYSTICK_DEADBAND) {
                driveInPlaceRotation(-spinStick * SPIN_CALIBRATION_MAX_POWER, dtSeconds);
            } else {
                stopDrivetrain(dtSeconds);
            }

            double prevPwm = liveTurretPwm;
            double jogDelta = computeServoStepDelta(
                    dpadUpRising,
                    dpadDownRising,
                    dpadLeftRising,
                    dpadRightRising);
            if (jogDelta != ZERO_DOUBLE) {
                double newPwm = MathUtil.clamp(
                        prevPwm + jogDelta,
                        TurretConfig.TURRET_SERVO_MIN_PWM,
                        TurretConfig.TURRET_SERVO_MAX_PWM);
                if (newPwm != prevPwm) {
                    double dYaw = sotmSolver.servoNormalizedToYawRad(newPwm)
                            - sotmSolver.servoNormalizedToYawRad(prevPwm);
                    if (dYaw > ZERO_DOUBLE) {
                        lastTurretJogApproachSign = ONE_INT;
                    } else if (dYaw < ZERO_DOUBLE) {
                        lastTurretJogApproachSign = NEG_ONE_INT;
                    }
                    liveTurretPwm = newPwm;
                }
            }

            if (!shareRising) {
                int distDir = (r2Rising ? ONE_INT : ZERO_INT) - (l2Rising ? ONE_INT : ZERO_INT);
                if (distDir != ZERO_INT) {
                    turretAimMarkerDistM = MathUtil.clamp(
                            turretAimMarkerDistM + distDir * REF_TAG_DISTANCE_STEP_M,
                            MIN_TAG_DIST_M,
                            MAX_LUT_DISTANCE_M);
                }
            }

            if (squareRising) {
                boolean next = !(turretAimCalibrator.isSolvePivotOffsetX()
                        && turretAimCalibrator.isSolvePivotOffsetY());
                turretAimCalibrator.setSolvePivotOffsetX(next);
                turretAimCalibrator.setSolvePivotOffsetY(next);
            }
            if (triangleRising) {
                turretAimCalibrator.reset();
                lastTurretJogApproachSign = ZERO_INT;
            }
            if (crossRising) {
                recordTurretAimObservation(
                        currentUnwrappedHeadingRad,
                        liveTurretPwm,
                        turretAimMarkerDistM,
                        lastTurretJogApproachSign);
            }
            if (circleRising) {
                solveAndCommitTurretAim();
            }

            liveHoodPwm = clampHoodSafe(snapshot.lutHoodPitches[lutKnotIndex]);
            livePlowPwm = IntakeConfig.PLOW_LIFTED_POSITION;
            flushPage4Servos();
        } else {
            if (page4Mode == Page4Mode.SOTM_SPIN_LATENCY) {
                double turnCmd = readSotmSpinCommand();
                if (Math.abs(turnCmd) > ChassisConfig.JOYSTICK_DEADBAND) {
                    driveInPlaceRotation(turnCmd * SPIN_CALIBRATION_MAX_POWER, dtSeconds);
                } else {
                    stopDrivetrain(dtSeconds);
                }
            } else {
                driveSotmCalMecanum(dtSeconds);
            }

            int coarseDir = (dpadUpRising ? ONE_INT : ZERO_INT)
                    - (dpadDownRising ? ONE_INT : ZERO_INT);
            int fineDir = (dpadRightRising ? ONE_INT : ZERO_INT)
                    - (dpadLeftRising ? ONE_INT : ZERO_INT);
            if (coarseDir != ZERO_INT || fineDir != ZERO_INT) {
                double missDelta =
                        coarseDir * SOTM_MISS_COARSE_STEP_M + fineDir * SOTM_MISS_FINE_STEP_M;
                sotmPendingMissM = MathUtil.clamp(
                        sotmPendingMissM + missDelta,
                        -SOTM_MISS_MAX_ABS_M,
                        SOTM_MISS_MAX_ABS_M);
            }

            if (squareRising) {
                lutKnotIndex = (lutKnotIndex + ONE_INT) % TurretConfig.LUT_KNOT_COUNT;
            }
            if (triangleRising) {
                if (page4Mode == Page4Mode.SOTM_STRAFE_TEFF) {
                    dynamicSotmCalibrator.resetStrafe();
                } else if (page4Mode == Page4Mode.SOTM_RADIAL_DIAG) {
                    dynamicSotmCalibrator.resetRadial();
                } else if (page4Mode == Page4Mode.SOTM_SPIN_LATENCY) {
                    dynamicSotmCalibrator.resetSpin();
                }
                sotmPendingMissM = ZERO_DOUBLE;
                sotmLaunchLatched = false;
                lastSotmShotAccepted = false;
            }

            liveHoodPwm = clampHoodSafe(snapshot.lutHoodPitches[lutKnotIndex]);
            livePlowPwm = IntakeConfig.PLOW_LIFTED_POSITION;
            if (!underHiveCanopy) {
                sotmSolver.solve(
                        robotState.pose,
                        robotState.fieldVelocity,
                        robotState.activeHiveTarget,
                        dtSeconds,
                        ONE_INT,
                        false,
                        false,
                        true,
                        robotState.shotSolution);
                liveTurretPwm = robotState.shotSolution.turretServoNormalized;
            } else {
                liveTurretPwm = snapshot.turretCenterPwm;
            }
            flushPage4Servos();

            boolean spinRequested = r2Pressed && !underHiveCanopy;
            double transferTarget = stepPage4FlywheelAndFeed(
                    dtSeconds,
                    spinRequested,
                    crossHeld,
                    circleHeld && r2Pressed,
                    l2Pressed);

            if (transferTarget > ZERO_DOUBLE) {
                sotmLatchedLateralVyMps = liveTargetLateralVyMps;
                sotmLatchedRadialVxMps = liveTargetRadialVxMps;
                sotmLatchedOmegaRadPerSec = liveChassisOmegaRadPerSec;
                sotmLatchedLosRateRadPerSec = liveLosRateRadPerSec;
                sotmLatchedLateralAccelMps2 = liveLateralAccelMps2;
                sotmLatchedAngularAccelRadPerSec2 = liveAngularAccelRadPerSec2;
                sotmLatchedTargetDistM = liveDistToHiveM;
                sotmLatchedTurretAngleRad = sotmSolver.servoNormalizedToYawRad(liveTurretPwm);
                sotmLaunchLatched = true;
            }

            if (!r2Pressed && crossRising) {
                double useVy = sotmLaunchLatched
                        ? sotmLatchedLateralVyMps
                        : liveTargetLateralVyMps;
                double useVx = sotmLaunchLatched
                        ? sotmLatchedRadialVxMps
                        : liveTargetRadialVxMps;
                double useOmega = sotmLaunchLatched
                        ? sotmLatchedOmegaRadPerSec
                        : liveChassisOmegaRadPerSec;
                double useLosRate = sotmLaunchLatched
                        ? sotmLatchedLosRateRadPerSec
                        : liveLosRateRadPerSec;
                double useLatAccel = sotmLaunchLatched
                        ? sotmLatchedLateralAccelMps2
                        : liveLateralAccelMps2;
                double useAngAccel = sotmLaunchLatched
                        ? sotmLatchedAngularAccelRadPerSec2
                        : liveAngularAccelRadPerSec2;
                double useDist = sotmLaunchLatched
                        ? sotmLatchedTargetDistM
                        : liveDistToHiveM;
                double useTurretAngle = sotmLaunchLatched
                        ? sotmLatchedTurretAngleRad
                        : sotmSolver.servoNormalizedToYawRad(liveTurretPwm);
                if (page4Mode == Page4Mode.SOTM_STRAFE_TEFF) {
                    recordSotmStrafeShot(useVy, useOmega, useLatAccel, sotmPendingMissM);
                } else if (page4Mode == Page4Mode.SOTM_RADIAL_DIAG) {
                    recordSotmRadialShot(useVx, sotmPendingMissM);
                } else if (page4Mode == Page4Mode.SOTM_SPIN_LATENCY) {
                    recordSotmSpinShot(
                            useOmega,
                            useLosRate,
                            useDist,
                            useTurretAngle,
                            useAngAccel,
                            sotmPendingMissM);
                }
                sotmLaunchLatched = false;
            }

            if (!r2Pressed && circleRising) {
                if (page4Mode == Page4Mode.SOTM_STRAFE_TEFF) {
                    solveAndCommitSotmStrafeTeff();
                } else if (page4Mode == Page4Mode.SOTM_RADIAL_DIAG) {
                    solveSotmRadialDiagnostic();
                } else if (page4Mode == Page4Mode.SOTM_SPIN_LATENCY) {
                    solveAndCommitSotmSpinLatency();
                }
            }
        }
    }

    private void flushPage4Servos() {
        turretServo.setTargetPosition(liveTurretPwm);
        hoodServo.setTargetPosition(liveHoodPwm);
        plowServo.setTargetPosition(livePlowPwm);
        turretServo.flush();
        hoodServo.flush();
        plowServo.flush();

        snapshot.liveTurretPwm = liveTurretPwm;
        snapshot.liveHoodPwm = liveHoodPwm;
        snapshot.livePlowPwm = livePlowPwm;
    }

    private double stepPage4FlywheelAndFeed(
            double dtSeconds,
            boolean spinRequested,
            boolean crossHeld,
            boolean reverseRequested,
            boolean l2Pressed) {
        if (spinRequested && hubManager != null) {
            hubManager.markExpansionReadNeeded();
        }
        double flywheelTarget = spinRequested
                ? MathUtil.clamp(snapshot.lutScoringPowers[lutKnotIndex], ZERO_DOUBLE, ONE_DOUBLE)
                : ZERO_DOUBLE;

        double rawLeftVel = (rawLeftTurretMotor != null) ? rawLeftTurretMotor.getVelocity() : ZERO_DOUBLE;
        double rawRightVel = (rawRightTurretMotor != null) ? rawRightTurretMotor.getVelocity() : ZERO_DOUBLE;
        lastLeftFlyRpm = ticksPerSecToRpm(rawLeftVel, TurretConfig.FLYWHEEL_TICKS_PER_REV);
        lastRightFlyRpm = ticksPerSecToRpm(rawRightVel, TurretConfig.FLYWHEEL_TICKS_PER_REV);
        flywheelPolarityWarn = (rawLeftVel < FLYWHEEL_POLARITY_WARN_VEL)
                || (rawRightVel < FLYWHEEL_POLARITY_WARN_VEL);

        if (!spinRequested || flywheelPolarityWarn || flywheelTarget <= ZERO_DOUBLE) {
            flywheelReady = false;
            page4SpeedLatched = false;
            page4NominalRpmAchieved = false;
            page4SpinElapsedSec = ZERO_DOUBLE;
        } else {
            page4SpinElapsedSec += dtSeconds;
            if (rawLeftTurretMotor != null && rawRightTurretMotor != null) {
                double safeVolt = (Double.isFinite(robotState.batteryVoltage)
                        && robotState.batteryVoltage > ZERO_DOUBLE)
                        ? robotState.batteryVoltage
                        : TurretConfig.FLYWHEEL_NOMINAL_BATTERY_VOLTAGE;
                double voltCap = MathUtil.clamp(
                        (safeVolt / TurretConfig.FLYWHEEL_NOMINAL_BATTERY_VOLTAGE)
                                * TurretConfig.FLYWHEEL_SATURATED_LOAD_FACTOR,
                        TurretConfig.FLYWHEEL_MIN_VOLTAGE_POWER_CAP,
                        ONE_DOUBLE);
                double effectiveTargetRpm = Math.min(flywheelTarget, voltCap)
                        * TurretConfig.FLYWHEEL_MAX_RPM;
                double maxRpm = Math.max(lastLeftFlyRpm, lastRightFlyRpm);
                double minRpm = Math.min(lastLeftFlyRpm, lastRightFlyRpm);
                double minSpinRpm = ticksPerSecToRpm(
                        Math.abs(FLYWHEEL_POLARITY_WARN_VEL),
                        TurretConfig.FLYWHEEL_TICKS_PER_REV);
                boolean balanced = (maxRpm > minSpinRpm)
                        && (((maxRpm - minRpm) / maxRpm) <= TurretConfig.FLYWHEEL_ASYMMETRY_FAULT_FRAC);
                double enterMinRpm = effectiveTargetRpm
                        * (ONE_DOUBLE - TurretConfig.FLYWHEEL_RPM_ENTER_TOLERANCE_FRAC);
                double activeTolFrac = page4SpeedLatched
                        ? TurretConfig.FLYWHEEL_RPM_HOLD_TOLERANCE_FRAC
                        : TurretConfig.FLYWHEEL_RPM_ENTER_TOLERANCE_FRAC;
                double activeMinRpm = effectiveTargetRpm * (ONE_DOUBLE - activeTolFrac);
                if (balanced && (lastLeftFlyRpm >= enterMinRpm) && (lastRightFlyRpm >= enterMinRpm)) {
                    page4NominalRpmAchieved = true;
                }
                boolean bothAtActiveTarget = (lastLeftFlyRpm >= activeMinRpm)
                        && (lastRightFlyRpm >= activeMinRpm);
                boolean spinupFallbackReady = !page4NominalRpmAchieved
                        && (page4SpinElapsedSec >= TurretConfig.FLYWHEEL_MAX_SPINUP_WAIT_SEC)
                        && (minRpm >= TurretConfig.FLYWHEEL_MIN_VIABLE_SCORING_RPM);
                flywheelReady = balanced && (bothAtActiveTarget || spinupFallbackReady);
                page4SpeedLatched = flywheelReady;
            } else {
                flywheelReady = page4SpinElapsedSec >= TurretConfig.FLYWHEEL_BOOST_SETTLE_SEC;
                page4SpeedLatched = flywheelReady;
            }
        }

        double transferTarget = ZERO_DOUBLE;
        double outtakeTarget = ZERO_DOUBLE;
        boolean manualForceFeed = spinRequested && l2Pressed && crossHeld && !reverseRequested;
        if (reverseRequested) {
            transferTarget = -IntakeConfig.TRANSFER_REVERSE_POWER;
            outtakeTarget = -IntakeConfig.OUTTAKE_REVERSE_POWER;
            page4FeedGateStatus = FEED_GATE_REVERSING;
        } else if (manualForceFeed) {
            transferTarget = IntakeConfig.TRANSFER_FEED_POWER;
            outtakeTarget = IntakeConfig.OUTTAKE_FEED_POWER;
            page4FeedGateStatus = FEED_GATE_MANUAL_FORCE;
        } else if (spinRequested && crossHeld) {
            if (flywheelReady) {
                transferTarget = IntakeConfig.TRANSFER_FEED_POWER;
                outtakeTarget = IntakeConfig.OUTTAKE_FEED_POWER;
                page4FeedGateStatus = FEED_GATE_READY_FEEDING;
            } else {
                page4FeedGateStatus = FEED_GATE_WAITING_RPM;
            }
        } else if (spinRequested) {
            page4FeedGateStatus = flywheelReady ? FEED_GATE_READY_HOLD_CROSS : FEED_GATE_WAITING_RPM;
        } else {
            page4FeedGateStatus = FEED_GATE_IDLE;
        }

        lastLeftFlyRawPower = flywheelTarget;
        lastLeftFlyBudgetPower = powerBudgeter.computeBudgetedPower(
                leftFlywheel.getPriorityTier(),
                flywheelTarget,
                leftFlywheel.getLastAppliedPower(),
                dtSeconds,
                leftFlywheel.getMaxSlewRatePerSec());

        leftFlywheel.setTargetPower(flywheelTarget);
        rightFlywheel.setTargetPower(flywheelTarget);
        transferMotor.setTargetPower(transferTarget);
        outtakeMotor.setTargetPower(outtakeTarget);
        leftFlywheel.flush(dtSeconds);
        rightFlywheel.flush(dtSeconds);
        transferMotor.flush(dtSeconds);
        outtakeMotor.flush(dtSeconds);

        snapshot.leftFlywheelRpm = lastLeftFlyRpm;
        snapshot.rightFlywheelRpm = lastRightFlyRpm;
        return transferTarget;
    }

    private void driveSotmCalMecanum(double dtSeconds) {
        double vx = ControlsConfig.readForward(gamepad1) * SOTM_CAL_DRIVE_MAX_POWER;
        double vy = ControlsConfig.readStrafe(gamepad1) * SOTM_CAL_DRIVE_MAX_POWER;
        double omega = ControlsConfig.readTurn(gamepad1) * SOTM_CAL_DRIVE_MAX_POWER;
        if (vx == ZERO_DOUBLE && vy == ZERO_DOUBLE && omega == ZERO_DOUBLE) {
            stopDrivetrain(dtSeconds);
            return;
        }
        double vyComp = vy * ChassisConfig.LATERAL_MULTIPLIER;
        double flRaw = vx - vyComp - omega;
        double frRaw = vx + vyComp + omega;
        double blRaw = vx + vyComp - omega;
        double brRaw = vx - vyComp + omega;
        double maxMag = Math.max(
                ONE_DOUBLE,
                Math.max(
                        Math.max(Math.abs(flRaw), Math.abs(frRaw)),
                        Math.max(Math.abs(blRaw), Math.abs(brRaw))));
        flMotor.setTargetPower(flRaw / maxMag);
        frMotor.setTargetPower(frRaw / maxMag);
        blMotor.setTargetPower(blRaw / maxMag);
        brMotor.setTargetPower(brRaw / maxMag);
        flMotor.flush(dtSeconds);
        frMotor.flush(dtSeconds);
        blMotor.flush(dtSeconds);
        brMotor.flush(dtSeconds);
    }

    private double readSotmSpinCommand() {
        double turn = ControlsConfig.readTurn(gamepad1);
        if (Math.abs(turn) > ChassisConfig.JOYSTICK_DEADBAND) {
            return turn;
        }
        return -readSpinStickX();
    }

    private void pollLimelightStatus() {
        sbLlPipeline.setLength(ZERO_INT);
        if (rawLimelight == null) {
            llConnected = false;
            llFps = ZERO_DOUBLE;
            sbLlPipeline.append(STATUS_NA);
            llTempC = ZERO_DOUBLE;
            return;
        }
        llConnected = rawLimelight.isConnected();
        LLStatus status = rawLimelight.getStatus();
        if (status != null) {
            llFps = status.getFps();
            llTempC = status.getTemp();
            String pType = (status.getPipelineType() != null) ? status.getPipelineType() : STATUS_NA;
            appendSignedLong(sbLlPipeline, status.getPipelineIndex());
            sbLlPipeline.append(COLON_CHAR);
            sbLlPipeline.append(pType);
        } else {
            llFps = ZERO_DOUBLE;
            llTempC = ZERO_DOUBLE;
            sbLlPipeline.append(STATUS_NA);
        }
    }

    private boolean pollLiveAprilTagObservation() {
        liveTagSeen = false;
        liveTagCount = ZERO_INT;
        liveBestTagId = INVALID_TAG_ID;
        liveTagLocked = false;
        liveTagDistM = ZERO_DOUBLE;
        liveTagTxDeg = ZERO_DOUBLE;
        liveTagTyDeg = ZERO_DOUBLE;
        liveTagYawDeg = ZERO_DOUBLE;

        if (aprilTagProbe == null) {
            return false;
        }
        clearBuffer(scratchExtrinsicBuf, EXTRINSIC_BUF_LEN);
        boolean ok = aprilTagProbe.readCameraSpaceObservation(scratchExtrinsicBuf);
        if (!ok || scratchExtrinsicBuf[EXTRINSIC_IDX_VALID] <= VALID_FLAG_THRESHOLD) {
            return false;
        }

        liveTagSeen = true;
        double camToTagX = scratchExtrinsicBuf[EXTRINSIC_IDX_CAM_TO_TAG_X];
        double camToTagY = scratchExtrinsicBuf[EXTRINSIC_IDX_CAM_TO_TAG_Y];
        double camToTagZ = scratchExtrinsicBuf[EXTRINSIC_IDX_CAM_TO_TAG_Z];
        double horizCamToTagDistM = Math.max(MIN_SAFE_DENOM, camToTagX);

        clearBuffer(scratchLiveTagMetrics, LIVE_TAG_METRICS_LEN);
        if (aprilTagProbe.readLiveTagMetrics(scratchLiveTagMetrics)) {
            liveTagCount = (int) Math.round(scratchLiveTagMetrics[LIVE_TAG_IDX_COUNT]);
            liveBestTagId = (int) Math.round(scratchLiveTagMetrics[LIVE_TAG_IDX_BEST_ID]);
            liveTagLocked = scratchLiveTagMetrics[LIVE_TAG_IDX_LOCKED] > VALID_FLAG_THRESHOLD;
            liveTagDistM = scratchLiveTagMetrics[LIVE_TAG_IDX_DIST_M];
            liveTagTxDeg = scratchLiveTagMetrics[LIVE_TAG_IDX_TX_DEG];
            liveTagTyDeg = scratchLiveTagMetrics[LIVE_TAG_IDX_TY_DEG];
            liveTagYawDeg = scratchLiveTagMetrics[LIVE_TAG_IDX_YAW_DEG];
            if (scratchLiveTagMetrics[LIVE_TAG_IDX_HORIZ_CAM_DIST_M] > MIN_SAFE_DENOM) {
                horizCamToTagDistM = scratchLiveTagMetrics[LIVE_TAG_IDX_HORIZ_CAM_DIST_M];
            }
        } else {
            liveTagCount = ONE_INT;
            liveBestTagId = robotState.visionMeasurement.valid
                    ? robotState.visionMeasurement.tagId
                    : INVALID_TAG_ID;
            liveTagLocked = robotState.visionMeasurement.valid;
            liveTagDistM = Math.hypot(camToTagX, Math.hypot(camToTagY, camToTagZ));
            liveTagTxDeg = Math.toDegrees(Math.atan2(camToTagY, horizCamToTagDistM));
            liveTagTyDeg = Math.toDegrees(Math.atan2(camToTagZ, horizCamToTagDistM)) - livePitchDeg;
            liveTagYawDeg = ZERO_DOUBLE;
        }

        liveZCamM = refTagHeightZM
                - horizCamToTagDistM * Math.tan(Math.toRadians(livePitchDeg + liveTagTyDeg));
        liveXCamM = desiredTagDistM - horizCamToTagDistM;
        return true;
    }

    private void latchLiveAprilTagAndRecordExtrinsicSample() {
        double camToTagX = scratchExtrinsicBuf[EXTRINSIC_IDX_CAM_TO_TAG_X];
        double camToTagY = scratchExtrinsicBuf[EXTRINSIC_IDX_CAM_TO_TAG_Y];
        double camToTagZ = scratchExtrinsicBuf[EXTRINSIC_IDX_CAM_TO_TAG_Z];
        double measuredPitchRad = scratchExtrinsicBuf[EXTRINSIC_IDX_MEASURED_PITCH_RAD];

        snapshot.camOffsetXM = desiredTagDistM - camToTagX;
        snapshot.camOffsetYM = refTagRobotYM - camToTagY;
        snapshot.camHeightM = refTagHeightZM - camToTagZ;
        liveXCamM = snapshot.camOffsetXM;
        liveZCamM = snapshot.camHeightM;
        if (vision != null) {
            vision.setCameraExtrinsicsOverride(
                    snapshot.camOffsetXM,
                    snapshot.camOffsetYM,
                    snapshot.camHeightM);
        }

        cameraExtrinsicSolver.recordObservation(
                liveLimelightPwm,
                desiredTagDistM,
                refTagRobotYM,
                refTagHeightZM,
                camToTagX,
                camToTagY,
                camToTagZ,
                measuredPitchRad,
                ZERO_DOUBLE);

        double cosP = Math.cos(measuredPitchRad);
        double sinP = Math.sin(measuredPitchRad);
        double camRightM = -camToTagY;
        double camDownM = camToTagX * sinP - camToTagZ * cosP;
        double camForwardM = camToTagX * cosP + camToTagZ * sinP;
        kinematicArcCameraSolver.recordCameraSpaceObs(
                liveLimelightPwm,
                desiredTagDistM,
                refTagRobotYM,
                refTagHeightZM,
                camRightM,
                camDownM,
                camForwardM,
                measuredPitchRad,
                ZERO_DOUBLE,
                SensorConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_M);
    }

    public boolean recordCameraArcObservation(
            double servoPwm,
            double tagRobotXM,
            double tagRobotYM,
            double tagHeightZM,
            double camRightM,
            double camDownM,
            double camForwardM,
            double pnpRelPitchRad,
            double tagNormalPitchRad) {
        return kinematicArcCameraSolver.recordCameraSpaceObs(
                servoPwm,
                tagRobotXM,
                tagRobotYM,
                tagHeightZM,
                camRightM,
                camDownM,
                camForwardM,
                pnpRelPitchRad,
                tagNormalPitchRad,
                SensorConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_M);
    }

    public void resetCameraSolvers() {
        cameraExtrinsicSolver.reset();
        kinematicArcCameraSolver.reset();
        kinematicArcCameraSolver.configure(
                KinematicArcCameraSolver.DEFAULT_ANCHOR_PWM,
                SensorConfig.LIMELIGHT_LEVER_X_M,
                SensorConfig.LIMELIGHT_LEVER_Z_M,
                arcSolveLeverArm);
        lastCamScaleGateFailed = false;
    }

    public KinematicArcCameraSolver.ArcCameraResult solveAndCommitKinematicArcExtrinsics() {
        kinematicArcCameraSolver.configure(
                kinematicArcCameraSolver.getAnchorPwm(),
                SensorConfig.LIMELIGHT_LEVER_X_M,
                SensorConfig.LIMELIGHT_LEVER_Z_M,
                arcSolveLeverArm);
        KinematicArcCameraSolver.ArcCameraResult arcRes = kinematicArcCameraSolver.solve(
                Math.toRadians(snapshot.aprilTagUpPitchDeg),
                Math.toRadians(snapshot.pollenDownPitchDeg),
                SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
        boolean scaleOk = Double.isFinite(arcRes.tagSizeScaleRatio)
                && Math.abs(arcRes.tagSizeScaleRatio - ONE_DOUBLE)
                        <= KinematicArcCameraSolver.MAX_SCALE_RATIO_ERR;
        lastCamScaleGateFailed =
                (arcRes.observationCount >= KinematicArcCameraSolver.MIN_OBS) && !scaleOk;
        if (arcRes.passed) {
            snapshot.camOffsetXM = arcRes.aprilTagXCamM;
            snapshot.camOffsetYM = arcRes.yCamM;
            snapshot.camHeightM = arcRes.aprilTagZCamM;
            committedFloorCamOffsetXM = arcRes.floorXCamM;
            committedFloorCamHeightM = arcRes.floorZCamM;
            committedHingeXM = arcRes.xHingeM;
            committedHingeZM = arcRes.zHingeM;
            committedLeverXM = arcRes.leverXM;
            committedLeverZM = arcRes.leverZM;
            snapshot.floorCamOffsetXM = committedFloorCamOffsetXM;
            snapshot.floorCamHeightM = committedFloorCamHeightM;
            snapshot.limelightHingeXM = committedHingeXM;
            snapshot.limelightHingeZM = committedHingeZM;
            snapshot.limelightLeverXM = committedLeverXM;
            snapshot.limelightLeverZM = committedLeverZM;
            committedArcAnchorDatumPitchDeg = Math.toDegrees(arcRes.datumPitchRad);
            committedArcPitchSlopeDegPerPwm = Math.toDegrees(arcRes.pitchSlopeRadPerPwm);
            double datumAt50Rad = arcRes.evaluatePitchRad(
                    SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED,
                    kinematicArcCameraSolver.getAnchorPwm());
            snapshot.limelightDatumOffsetDeg = Math.toDegrees(datumAt50Rad);
            snapshot.limelightServoSpanDeg = Math.abs(committedArcPitchSlopeDegPerPwm);
            snapshot.limelightServoDirSign =
                    (arcRes.pitchSlopeRadPerPwm >= ZERO_DOUBLE) ? ONE_DOUBLE : NEG_ONE_DOUBLE;
            snapshot.limelightAprilTagServoPos = MathUtil.clamp(
                    arcRes.aprilTagServoPwm,
                    SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                    SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
            snapshot.limelightPollenServoPos = MathUtil.clamp(
                    arcRes.floorServoPwm,
                    SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                    SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
            liveZCamM = snapshot.camHeightM;
            liveXCamM = snapshot.camOffsetXM;
            if (vision != null) {
                vision.setCameraExtrinsicsOverride(
                        snapshot.camOffsetXM,
                        snapshot.camOffsetYM,
                        snapshot.camHeightM);
                vision.setFloorCameraExtrinsicsOverride(
                        committedFloorCamOffsetXM,
                        committedFloorCamHeightM);
            }
        }
        return arcRes;
    }

    public CameraExtrinsicSolver.CameraExtrinsicResult solveAndCommitCameraExtrinsics() {
        cameraExtrinsicSolver.setTargetPitchAnglesDeg(
                snapshot.aprilTagUpPitchDeg,
                snapshot.pollenDownPitchDeg);
        CameraExtrinsicSolver.CameraExtrinsicResult res = cameraExtrinsicSolver.solve();
        if (kinematicArcCameraSolver.getObservationCount() >= KinematicArcCameraSolver.MIN_OBS) {
            KinematicArcCameraSolver.ArcCameraResult arcRes =
                    solveAndCommitKinematicArcExtrinsics();
            if (!arcRes.passed && !lastCamScaleGateFailed && res.valid) {
                commitLegacyCameraExtrinsics(res);
            }
        } else if (res.valid) {
            commitLegacyCameraExtrinsics(res);
        }
        return res;
    }

    private void commitLegacyCameraExtrinsics(CameraExtrinsicSolver.CameraExtrinsicResult res) {
        snapshot.camOffsetXM = res.xCamMeters;
        snapshot.camOffsetYM = res.yCamMeters;
        snapshot.camHeightM = res.zCamMeters;
        snapshot.limelightDatumOffsetDeg = Math.toDegrees(res.datumPitchOffsetRad);
        snapshot.limelightServoSpanDeg = Math.abs(Math.toDegrees(res.pitchSlopeRadPerPwm));
        snapshot.limelightServoDirSign =
                (res.pitchSlopeRadPerPwm >= ZERO_DOUBLE) ? ONE_DOUBLE : NEG_ONE_DOUBLE;
        snapshot.limelightAprilTagServoPos = MathUtil.clamp(
                res.aprilTagUpServoPwm,
                SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
        snapshot.limelightPollenServoPos = MathUtil.clamp(
                res.floorDownServoPwm,
                SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
        liveZCamM = snapshot.camHeightM;
        liveXCamM = snapshot.camOffsetXM;
        if (vision != null) {
            vision.setCameraExtrinsicsOverride(
                    snapshot.camOffsetXM,
                    snapshot.camOffsetYM,
                    snapshot.camHeightM);
        }
    }

    private void syncHsvFromVisionIfUpdated() {
        if (robotState.hsvCalibrationUpdated) {
            snapshot.pollenHMin = robotState.calibratedHMin;
            snapshot.pollenHMax = robotState.calibratedHMax;
            snapshot.pollenSMin = robotState.calibratedSMin;
            snapshot.pollenVMin = robotState.calibratedVMin;
            robotState.hsvCalibrationUpdated = false;
            hsvCalibrationRequestedLocal = false;
            return;
        }
        if (!hsvCalibrationRequestedLocal || vision == null) {
            return;
        }
        double hMin = vision.getPythonInput(SensorConfig.LLROBOT_IDX_H_MIN);
        double hMax = vision.getPythonInput(SensorConfig.LLROBOT_IDX_H_MAX);
        double packedSV = vision.getPythonInput(SensorConfig.LLROBOT_IDX_SV_PACKED);
        boolean changed = Math.abs(hMin - preCalHMin) > HSV_EPSILON
                || Math.abs(hMax - preCalHMax) > HSV_EPSILON
                || Math.abs(packedSV - preCalPackedSV) > HSV_EPSILON;
        if (changed) {
            double sMin = Math.floor(packedSV / SensorConfig.LLROBOT_SV_PACK_SCALE);
            double vMin = packedSV - (sMin * SensorConfig.LLROBOT_SV_PACK_SCALE);
            snapshot.pollenHMin = hMin;
            snapshot.pollenHMax = hMax;
            snapshot.pollenSMin = sMin;
            snapshot.pollenVMin = vMin;
            robotState.calibratedHMin = hMin;
            robotState.calibratedHMax = hMax;
            robotState.calibratedSMin = sMin;
            robotState.calibratedVMin = vMin;
            hsvCalibrationRequestedLocal = false;
        }
    }

    private void stepColorSensorAlways40Hz(double dtSeconds) {
        colorPollAccumSec += dtSeconds;
        if (colorPollAccumSec < SensorConfig.COLOR_SENSOR_POLL_INTERVAL_SEC - TIME_EPSILON_SEC) {
            return;
        }
        colorPollAccumSec = ZERO_DOUBLE;
        if (colorProbe == null) {
            lastColorDistMm = Double.POSITIVE_INFINITY;
            lastColorEnterActive = false;
            lastColorExitClear = true;
            lastColorYellowMatch = false;
            lastColorMessage = COLOR_MSG_CLEAR;
            colorI2cHealth = COLOR_HEALTH_DEAD_NACK;
            return;
        }

        colorVerifyPollCount++;
        double distMm = colorProbe.readDistanceMm();
        lastColorDistMm = distMm;
        boolean sensorHealthy = colorProbe.isSensorHealthy();
        colorI2cHealth = (sensorHealthy
                && Double.isFinite(distMm)
                && distMm > SensorConfig.COLOR_SENSOR_MIN_VALID_DISTANCE_MM)
                ? COLOR_HEALTH_OK_40HZ
                : COLOR_HEALTH_DEAD_NACK;

        if (!Double.isFinite(distMm)
                || distMm <= SensorConfig.COLOR_SENSOR_MIN_VALID_DISTANCE_MM
                || distMm > SensorConfig.POLLEN_ENTER_DISTANCE_MM) {
            lastColorEnterActive = false;
            lastColorExitClear = !Double.isFinite(distMm)
                    || distMm >= SensorConfig.POLLEN_EXIT_DISTANCE_MM;
            lastColorYellowMatch = false;
            lastColorMessage = COLOR_MSG_CLEAR;
            return;
        }

        colorProbe.readNormalizedRgbInto(scratchRgb);
        IntakeTransferSubsystem.rgbToHsvInto(
                scratchRgb[IDX_RED],
                scratchRgb[IDX_GREEN],
                scratchRgb[IDX_BLUE],
                scratchHsv);
        lastColorHueDeg = scratchHsv[IDX_HUE];
        lastColorSat = scratchHsv[IDX_SAT];

        lastColorEnterActive = true;
        lastColorExitClear = false;
        lastColorYellowMatch = lastColorHueDeg >= SensorConfig.POLLEN_MIN_HUE_DEG
                && lastColorHueDeg <= SensorConfig.POLLEN_MAX_HUE_DEG
                && lastColorSat >= SensorConfig.POLLEN_MIN_SATURATION;
        lastColorMessage = lastColorYellowMatch
                ? COLOR_MSG_POLLEN_ENTERING
                : COLOR_MSG_OBJECT_NOT_YELLOW;
    }

    private void dispatchFieldSnapshot() {
        if (rawLimelight == null) {
            snapshotStatus = STATUS_NO_LL;
            return;
        }
        if (!workerBusy.compareAndSet(false, true)) {
            snapshotStatus = STATUS_BUSY;
            return;
        }
        snapCounter++;
        final String snapName = SNAPSHOT_PREFIX + snapCounter;
        snapshotStatus = STATUS_SAVING + snapName;
        ensureBackgroundExecutor();
        backgroundExecutor.submit(() -> {
            try {
                boolean ok = rawLimelight.captureSnapshot(snapName);
                snapshotStatus = ok ? (STATUS_SAVED_PREFIX + snapName) : STATUS_ERR;
            } catch (RuntimeException ex) {
                snapshotStatus = STATUS_ERR;
            } finally {
                workerBusy.set(false);
            }
        });
    }

    private void dispatchUsbAssetUpload() {
        if (rawLimelight == null) {
            uploadStatus = STATUS_NO_LL;
            return;
        }
        if (!workerBusy.compareAndSet(false, true)) {
            uploadStatus = STATUS_BUSY;
            return;
        }
        uploadStatus = STATUS_UPLOADING;
        ensureBackgroundExecutor();
        backgroundExecutor.submit(() -> {
            try {
                String aprilTagVpr = readLimelightAssetText(ASSET_APRILTAG_VPR);
                String fmapJson = readLimelightAssetText(ASSET_FMAP);
                String pollenVpr = readLimelightAssetText(ASSET_POLLEN_VPR);
                String snapscriptPy = readLimelightAssetText(ASSET_SNAPSCRIPT_PY);
                LLFieldMap fieldMap = buildFieldMapFromJson(fmapJson);
                if (aprilTagVpr == null
                        || pollenVpr == null
                        || snapscriptPy == null
                        || fieldMap == null
                        || !fieldMap.isValid()) {
                    uploadStatus = STATUS_UPLOAD_ERR;
                    return;
                }
                boolean okAt = rawLimelight.uploadPipeline(
                        aprilTagVpr,
                        Integer.valueOf(SensorConfig.LIMELIGHT_PIPELINE_APRILTAG));
                boolean okFm = rawLimelight.uploadFieldmap(
                        fieldMap,
                        Integer.valueOf(SensorConfig.LIMELIGHT_PIPELINE_APRILTAG));
                boolean okPv = rawLimelight.uploadPipeline(
                        pollenVpr,
                        Integer.valueOf(SensorConfig.LIMELIGHT_PIPELINE_POLLEN));
                boolean okPy = rawLimelight.uploadPython(
                        snapscriptPy,
                        Integer.valueOf(SensorConfig.LIMELIGHT_PIPELINE_POLLEN));
                uploadStatus = (okAt && okFm && okPv && okPy)
                        ? STATUS_UPLOAD_OK
                        : STATUS_UPLOAD_ERR;
            } catch (RuntimeException ex) {
                uploadStatus = STATUS_UPLOAD_ERR;
            } finally {
                workerBusy.set(false);
            }
        });
    }

    public static LLFieldMap buildFieldMapFromJson(String fmapJson) {
        if (fmapJson == null || fmapJson.trim().isEmpty()) {
            return null;
        }
        JsonObject root = new Gson().fromJson(fmapJson, JsonObject.class);
        if (root == null
                || !root.has(FMAP_KEY_FIDUCIALS)
                || !root.get(FMAP_KEY_FIDUCIALS).isJsonArray()) {
            return null;
        }
        JsonArray fiducialsJson = root.getAsJsonArray(FMAP_KEY_FIDUCIALS);
        List<LLFieldMap.Fiducial> fiducialList = new ArrayList<>();
        for (int i = ZERO_INT; i < fiducialsJson.size(); i++) {
            JsonObject fObj = fiducialsJson.get(i).getAsJsonObject();
            int id = fObj.get(FMAP_KEY_ID).getAsInt();
            double sizeMm = fObj.get(FMAP_KEY_SIZE).getAsDouble();
            String family = fObj.get(FMAP_KEY_FAMILY).getAsString();
            boolean isUnique = !fObj.has(FMAP_KEY_UNIQUE)
                    || fObj.get(FMAP_KEY_UNIQUE).getAsInt() != ZERO_INT;
            JsonArray trArr = fObj.getAsJsonArray(FMAP_KEY_TRANSFORM);
            List<Double> transform16 = new ArrayList<>(FMAP_MATRIX_LEN);
            for (int j = ZERO_INT; j < trArr.size(); j++) {
                transform16.add(Double.valueOf(trArr.get(j).getAsDouble()));
            }
            fiducialList.add(new LLFieldMap.Fiducial(id, sizeMm, family, transform16, isUnique));
        }
        String fieldType = FIELD_MAP_TYPE_FRC;
        if (root.has(FMAP_KEY_TYPE)) {
            String parsedType = root.get(FMAP_KEY_TYPE).getAsString();
            if (FIELD_MAP_TYPE_FTC.equals(parsedType)) {
                fieldType = FIELD_MAP_TYPE_FTC;
            }
        }
        return new LLFieldMap(fiducialList, fieldType);
    }

    private String readLimelightAssetText(String fileName) {
        File sdcardFile = new File(SensorConfig.LIMELIGHT_SDCARD_DIR, fileName);
        if (sdcardFile.isFile()) {
            String text = readFileUtf8(sdcardFile);
            if (text != null) {
                return text;
            }
        }
        if (hardwareMap != null && hardwareMap.appContext != null) {
            try (InputStream is = hardwareMap.appContext.getAssets().open(fileName)) {
                String text = readStreamUtf8(is);
                if (text != null) {
                    return text;
                }
            } catch (Exception ignored) {
            }
        }
        ClassLoader cl = CalibrationOpMode.class.getClassLoader();
        if (cl != null) {
            try (InputStream is = cl.getResourceAsStream(fileName)) {
                String text = readStreamUtf8(is);
                if (text != null) {
                    return text;
                }
            } catch (Exception ignored) {
            }
            try (InputStream is = cl.getResourceAsStream(ASSETS_CLASSPATH_PREFIX + fileName)) {
                String text = readStreamUtf8(is);
                if (text != null) {
                    return text;
                }
            } catch (Exception ignored) {
            }
        }
        File rootAsset = new File(ASSETS_DIR_ROOT, fileName);
        if (rootAsset.isFile()) {
            return readFileUtf8(rootAsset);
        }
        File localAsset = new File(ASSETS_DIR_LOCAL, fileName);
        if (localAsset.isFile()) {
            return readFileUtf8(localAsset);
        }
        return null;
    }

    private static String readFileUtf8(File file) {
        try (FileInputStream fis = new FileInputStream(file)) {
            return readStreamUtf8(fis);
        } catch (IOException ignored) {
            return null;
        }
    }

    private static String readStreamUtf8(InputStream is) throws IOException {
        if (is == null) {
            return null;
        }
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        byte[] buf = new byte[ASSET_READ_BUF_SIZE];
        int n;
        while ((n = is.read(buf)) != EOF_MARKER) {
            out.write(buf, ZERO_INT, n);
        }
        return new String(out.toByteArray(), StandardCharsets.UTF_8);
    }

    public static String classifyPollenAccessibility(
            double robotX,
            double robotY,
            double robotHeadingRad,
            double pollenFwdM,
            double pollenLeftM,
            FieldConfig.Alliance alliance) {
        if (!Double.isFinite(robotX)
                || !Double.isFinite(robotY)
                || !Double.isFinite(robotHeadingRad)
                || !Double.isFinite(pollenFwdM)
                || !Double.isFinite(pollenLeftM)) {
            return POLLEN_NO_WALL_BOUNDS;
        }
        double cosH = Math.cos(robotHeadingRad);
        double sinH = Math.sin(robotHeadingRad);
        double ballX = robotX + (pollenFwdM * cosH - pollenLeftM * sinH);
        double ballY = robotY + (pollenFwdM * sinH + pollenLeftM * cosH);
        if (!FieldConfig.isInsideFieldBounds(ballX, ballY)) {
            return POLLEN_NO_WALL_BOUNDS;
        }
        if (FieldConfig.isUnderHiveCanopy(ballX, ballY)) {
            return POLLEN_NO_HIVE_FRAME;
        }
        if (alliance == FieldConfig.Alliance.RED
                && ballX > (FieldConfig.ALLIANCE_MIDLINE_X_M - ChassisConfig.HALF_LENGTH_C1_M)) {
            return POLLEN_NO_OPPONENT_HALF;
        }
        if (alliance == FieldConfig.Alliance.BLUE
                && ballX < (FieldConfig.ALLIANCE_MIDLINE_X_M + ChassisConfig.HALF_LENGTH_C1_M)) {
            return POLLEN_NO_OPPONENT_HALF;
        }
        return POLLEN_YES_ACCESSIBLE;
    }

    private void handleServoSelectionTransition(ServoTarget prev, ServoTarget next) {
        if (prev == ServoTarget.LIMELIGHT_1500US_HORN_OFF
                && next != ServoTarget.LIMELIGHT_1500US_HORN_OFF) {
            liveLimelightPwm = snapshot.limelightAprilTagServoPos;
            livePitchDeg = SensorConfig.servoNormalizedToPitchDeg(liveLimelightPwm);
        }
        if (next == ServoTarget.LIMELIGHT_1500US_HORN_OFF) {
            liveLimelightPwm = SensorConfig.LIMELIGHT_SERVO_DATUM_NORMALIZED;
            livePitchDeg = SensorConfig.servoNormalizedToPitchDeg(liveLimelightPwm);
        }
    }

    private void jogSelectedServo(double stepDelta) {
        if (selectedServo == ServoTarget.TURRET) {
            liveTurretPwm = MathUtil.clamp(
                    liveTurretPwm + stepDelta,
                    TurretConfig.TURRET_SERVO_MIN_PWM,
                    TurretConfig.TURRET_SERVO_MAX_PWM);
            snapshot.liveTurretPwm = liveTurretPwm;
            snapshot.turretCenterPwm = MathUtil.clamp(
                    liveTurretPwm,
                    TURRET_CENTER_MIN_PWM,
                    TURRET_CENTER_MAX_PWM);
        } else if (selectedServo == ServoTarget.HOOD) {
            liveHoodPwm = clampHoodSafe(liveHoodPwm + stepDelta);
            snapshot.liveHoodPwm = liveHoodPwm;
        } else if (selectedServo == ServoTarget.PLOW) {
            livePlowPwm = MathUtil.clamp(
                    livePlowPwm + stepDelta,
                    IntakeConfig.PLOW_MIN_LIMIT,
                    IntakeConfig.PLOW_MAX_LIMIT);
            snapshot.livePlowPwm = livePlowPwm;
        } else if (selectedServo == ServoTarget.LIMELIGHT) {
            liveLimelightPwm = MathUtil.clamp(
                    liveLimelightPwm + stepDelta,
                    SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                    SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
            livePitchDeg = SensorConfig.servoNormalizedToPitchDeg(liveLimelightPwm);
            snapshot.liveLimelightPwm = liveLimelightPwm;
        }
    }

    private void applyLimelightServoPosition(double normPos) {
        double clamped = MathUtil.clamp(
                normPos,
                SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
        liveLimelightPwm = clamped;
        snapshot.liveLimelightPwm = clamped;
        if (limelightServo != null) {
            limelightServo.setTargetPosition(clamped);
            limelightServo.flush();
        }
        if (vision != null && vision.getLimelightServo() != null && vision.getLimelightServo() != limelightServo) {
            vision.getLimelightServo().setTargetPosition(clamped);
            vision.getLimelightServo().flush();
        }
    }

    private void flushAllFourServos() {
        liveTurretPwm = MathUtil.clamp(
                liveTurretPwm,
                TurretConfig.TURRET_SERVO_MIN_PWM,
                TurretConfig.TURRET_SERVO_MAX_PWM);
        liveHoodPwm = clampHoodSafe(liveHoodPwm);
        livePlowPwm = MathUtil.clamp(
                livePlowPwm,
                IntakeConfig.PLOW_MIN_LIMIT,
                IntakeConfig.PLOW_MAX_LIMIT);
        liveLimelightPwm = MathUtil.clamp(
                liveLimelightPwm,
                SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);

        turretServo.setTargetPosition(liveTurretPwm);
        hoodServo.setTargetPosition(liveHoodPwm);
        plowServo.setTargetPosition(livePlowPwm);
        limelightServo.setTargetPosition(liveLimelightPwm);
        turretServo.flush();
        hoodServo.flush();
        plowServo.flush();
        limelightServo.flush();

        snapshot.liveTurretPwm = liveTurretPwm;
        snapshot.liveHoodPwm = liveHoodPwm;
        snapshot.livePlowPwm = livePlowPwm;
        snapshot.liveLimelightPwm = liveLimelightPwm;
    }

    private double computePage2MotorPowerCommand(
            boolean crossHeld,
            boolean circleHeld,
            double l2Val,
            double r2Val) {
        if (crossHeld) {
            return BREAKAWAY_TEST_POWER;
        }
        if (circleHeld) {
            if (selectedMotor == MotorTarget.TRANSFER_AND_OUTTAKE
                    || selectedMotor == MotorTarget.TRANSFER_ONLY
                    || selectedMotor == MotorTarget.OUTTAKE_ONLY
                    || selectedMotor == MotorTarget.SHOOT_WITH_FLYWHEELS) {
                return -IntakeConfig.OUTTAKE_REVERSE_POWER;
            }
            return -BREAKAWAY_TEST_POWER;
        }
        double triggerDelta = ZERO_DOUBLE;
        if (r2Val > STICK_AND_TRIGGER_DEADBAND) {
            triggerDelta += r2Val;
        }
        if (l2Val > STICK_AND_TRIGGER_DEADBAND) {
            triggerDelta -= l2Val;
        }
        return MathUtil.clamp(triggerDelta, NEG_ONE_DOUBLE, ONE_DOUBLE);
    }

    private void applyPage2MotorTarget(double dtSeconds, double baseRawCmd) {
        double flRaw = ZERO_DOUBLE;
        double frRaw = ZERO_DOUBLE;
        double blRaw = ZERO_DOUBLE;
        double brRaw = ZERO_DOUBLE;
        double trRaw = ZERO_DOUBLE;
        double outRaw = ZERO_DOUBLE;
        double lfRaw = ZERO_DOUBLE;
        double rfRaw = ZERO_DOUBLE;

        if (selectedMotor == MotorTarget.FL_ONLY) {
            flRaw = baseRawCmd;
        } else if (selectedMotor == MotorTarget.FR_ONLY) {
            frRaw = baseRawCmd;
        } else if (selectedMotor == MotorTarget.BL_ONLY) {
            blRaw = baseRawCmd;
        } else if (selectedMotor == MotorTarget.BR_ONLY) {
            brRaw = baseRawCmd;
        } else if (selectedMotor == MotorTarget.DRIVE_STICK_LIVE) {
            double vx = ControlsConfig.readForward(gamepad1);
            double vy = ControlsConfig.readStrafe(gamepad1);
            double omega = ControlsConfig.readTurn(gamepad1);
            double vyComp = vy * ChassisConfig.LATERAL_MULTIPLIER;
            flRaw = vx - vyComp - omega;
            frRaw = vx + vyComp + omega;
            blRaw = vx + vyComp - omega;
            brRaw = vx - vyComp + omega;
            double maxMag = Math.max(
                    ONE_DOUBLE,
                    Math.max(
                            Math.max(Math.abs(flRaw), Math.abs(frRaw)),
                            Math.max(Math.abs(blRaw), Math.abs(brRaw))));
            flRaw /= maxMag;
            frRaw /= maxMag;
            blRaw /= maxMag;
            brRaw /= maxMag;
        } else if (selectedMotor == MotorTarget.TRANSFER_AND_OUTTAKE) {
            if (baseRawCmd > ZERO_DOUBLE) {
                lfRaw = Math.max(baseRawCmd, TurretConfig.FLYWHEEL_WARM_IDLE_POWER);
                rfRaw = lfRaw;
                page2FeedSpinElapsedSec += dtSeconds;
                page2SpeedLatched = page2FeedSpinElapsedSec >= TurretConfig.FLYWHEEL_BOOST_SETTLE_SEC;
                if (page2SpeedLatched) {
                    trRaw = baseRawCmd;
                    outRaw = baseRawCmd;
                }
            } else {
                page2FeedSpinElapsedSec = ZERO_DOUBLE;
                page2SpeedLatched = false;
                page2NominalRpmAchieved = false;
                trRaw = baseRawCmd;
                outRaw = baseRawCmd;
            }
        } else if (selectedMotor == MotorTarget.TRANSFER_ONLY) {
            page2FeedSpinElapsedSec = ZERO_DOUBLE;
            page2SpeedLatched = false;
            page2NominalRpmAchieved = false;
            trRaw = baseRawCmd;
        } else if (selectedMotor == MotorTarget.OUTTAKE_ONLY) {
            page2FeedSpinElapsedSec = ZERO_DOUBLE;
            page2SpeedLatched = false;
            page2NominalRpmAchieved = false;
            outRaw = baseRawCmd;
        } else if (selectedMotor == MotorTarget.L_FLYWHEEL) {
            page2FeedSpinElapsedSec = ZERO_DOUBLE;
            page2SpeedLatched = false;
            page2NominalRpmAchieved = false;
            lfRaw = baseRawCmd;
        } else if (selectedMotor == MotorTarget.R_FLYWHEEL) {
            page2FeedSpinElapsedSec = ZERO_DOUBLE;
            page2SpeedLatched = false;
            page2NominalRpmAchieved = false;
            rfRaw = baseRawCmd;
        } else if (selectedMotor == MotorTarget.BOTH_FLYWHEELS) {
            page2FeedSpinElapsedSec = ZERO_DOUBLE;
            page2SpeedLatched = false;
            page2NominalRpmAchieved = false;
            lfRaw = baseRawCmd;
            rfRaw = baseRawCmd;
        } else if (selectedMotor == MotorTarget.SHOOT_WITH_FLYWHEELS) {
            if (baseRawCmd > ZERO_DOUBLE) {
                double knotPower = MathUtil.clamp(
                        snapshot.lutScoringPowers[lutKnotIndex],
                        ZERO_DOUBLE,
                        ONE_DOUBLE);
                double flyCmd = Math.max(baseRawCmd, knotPower);
                lfRaw = flyCmd;
                rfRaw = flyCmd;
                page2FeedSpinElapsedSec += dtSeconds;
                boolean shootReady;
                if (rawLeftTurretMotor != null && rawRightTurretMotor != null) {
                    double rawLeftVel = rawLeftTurretMotor.getVelocity();
                    double rawRightVel = rawRightTurretMotor.getVelocity();
                    double lRpm = ticksPerSecToRpm(rawLeftVel, TurretConfig.FLYWHEEL_TICKS_PER_REV);
                    double rRpm = ticksPerSecToRpm(rawRightVel, TurretConfig.FLYWHEEL_TICKS_PER_REV);
                    boolean polWarn = (rawLeftVel < FLYWHEEL_POLARITY_WARN_VEL)
                            || (rawRightVel < FLYWHEEL_POLARITY_WARN_VEL);
                    if (polWarn) {
                        shootReady = false;
                        page2SpeedLatched = false;
                        page2NominalRpmAchieved = false;
                    } else {
                        double safeVolt = (Double.isFinite(robotState.batteryVoltage)
                                && robotState.batteryVoltage > ZERO_DOUBLE)
                                ? robotState.batteryVoltage
                                : TurretConfig.FLYWHEEL_NOMINAL_BATTERY_VOLTAGE;
                        double voltCap = MathUtil.clamp(
                                (safeVolt / TurretConfig.FLYWHEEL_NOMINAL_BATTERY_VOLTAGE)
                                        * TurretConfig.FLYWHEEL_SATURATED_LOAD_FACTOR,
                                TurretConfig.FLYWHEEL_MIN_VOLTAGE_POWER_CAP,
                                ONE_DOUBLE);
                        double effectiveTargetRpm = Math.min(flyCmd, voltCap)
                                * TurretConfig.FLYWHEEL_MAX_RPM;
                        double maxRpm = Math.max(lRpm, rRpm);
                        double minRpm = Math.min(lRpm, rRpm);
                        double minSpinRpm = ticksPerSecToRpm(
                                Math.abs(FLYWHEEL_POLARITY_WARN_VEL),
                                TurretConfig.FLYWHEEL_TICKS_PER_REV);
                        boolean balanced = (maxRpm > minSpinRpm)
                                && (((maxRpm - minRpm) / maxRpm)
                                        <= TurretConfig.FLYWHEEL_ASYMMETRY_FAULT_FRAC);
                        double enterMinRpm = effectiveTargetRpm
                                * (ONE_DOUBLE - TurretConfig.FLYWHEEL_RPM_ENTER_TOLERANCE_FRAC);
                        double activeTolFrac = page2SpeedLatched
                                ? TurretConfig.FLYWHEEL_RPM_HOLD_TOLERANCE_FRAC
                                : TurretConfig.FLYWHEEL_RPM_ENTER_TOLERANCE_FRAC;
                        double activeMinRpm = effectiveTargetRpm * (ONE_DOUBLE - activeTolFrac);
                        if (balanced && (lRpm >= enterMinRpm) && (rRpm >= enterMinRpm)) {
                            page2NominalRpmAchieved = true;
                        }
                        boolean bothAtActiveTarget = (lRpm >= activeMinRpm) && (rRpm >= activeMinRpm);
                        boolean spinupFallbackReady = !page2NominalRpmAchieved
                                && (page2FeedSpinElapsedSec >= TurretConfig.FLYWHEEL_MAX_SPINUP_WAIT_SEC)
                                && (minRpm >= TurretConfig.FLYWHEEL_MIN_VIABLE_SCORING_RPM);
                        shootReady = balanced && (bothAtActiveTarget || spinupFallbackReady);
                        page2SpeedLatched = shootReady;
                    }
                } else {
                    shootReady = page2FeedSpinElapsedSec >= TurretConfig.FLYWHEEL_BOOST_SETTLE_SEC;
                    page2SpeedLatched = shootReady;
                }
                if (shootReady) {
                    trRaw = IntakeConfig.TRANSFER_FEED_POWER;
                    outRaw = IntakeConfig.OUTTAKE_FEED_POWER;
                }
            } else if (baseRawCmd < ZERO_DOUBLE) {
                page2FeedSpinElapsedSec = ZERO_DOUBLE;
                page2SpeedLatched = false;
                page2NominalRpmAchieved = false;
                lfRaw = ZERO_DOUBLE;
                rfRaw = ZERO_DOUBLE;
                trRaw = baseRawCmd;
                outRaw = baseRawCmd;
            } else {
                page2FeedSpinElapsedSec = ZERO_DOUBLE;
                page2SpeedLatched = false;
                page2NominalRpmAchieved = false;
            }
        } else {
            page2FeedSpinElapsedSec = ZERO_DOUBLE;
            page2SpeedLatched = false;
            page2NominalRpmAchieved = false;
        }

        driveFlRaw = flRaw;
        driveFrRaw = frRaw;
        driveBlRaw = blRaw;
        driveBrRaw = brRaw;

        driveFlBudget = computeBudgetedPreview(flMotor, flRaw, dtSeconds);
        driveFrBudget = computeBudgetedPreview(frMotor, frRaw, dtSeconds);
        driveBlBudget = computeBudgetedPreview(blMotor, blRaw, dtSeconds);
        driveBrBudget = computeBudgetedPreview(brMotor, brRaw, dtSeconds);
        double trBudget = computeBudgetedPreview(transferMotor, trRaw, dtSeconds);
        double outBudget = computeBudgetedPreview(outtakeMotor, outRaw, dtSeconds);
        double lfBudget = computeBudgetedPreview(leftFlywheel, lfRaw, dtSeconds);
        double rfBudget = computeBudgetedPreview(rightFlywheel, rfRaw, dtSeconds);

        flushPage2Motor(flMotor, flRaw, dtSeconds);
        flushPage2Motor(frMotor, frRaw, dtSeconds);
        flushPage2Motor(blMotor, blRaw, dtSeconds);
        flushPage2Motor(brMotor, brRaw, dtSeconds);
        flushPage2Motor(transferMotor, trRaw, dtSeconds);
        flushPage2Motor(outtakeMotor, outRaw, dtSeconds);
        flushPage2Motor(leftFlywheel, lfRaw, dtSeconds);
        flushPage2Motor(rightFlywheel, rfRaw, dtSeconds);

        if (selectedMotor == MotorTarget.FL_ONLY) {
            lastRawMotorPower = flRaw;
            lastBudgetedMotorPower = driveFlBudget;
            lastMotorTierScale = powerBudgeter.getTierScale(flMotor.getPriorityTier());
        } else if (selectedMotor == MotorTarget.FR_ONLY) {
            lastRawMotorPower = frRaw;
            lastBudgetedMotorPower = driveFrBudget;
            lastMotorTierScale = powerBudgeter.getTierScale(frMotor.getPriorityTier());
        } else if (selectedMotor == MotorTarget.BL_ONLY) {
            lastRawMotorPower = blRaw;
            lastBudgetedMotorPower = driveBlBudget;
            lastMotorTierScale = powerBudgeter.getTierScale(blMotor.getPriorityTier());
        } else if (selectedMotor == MotorTarget.BR_ONLY) {
            lastRawMotorPower = brRaw;
            lastBudgetedMotorPower = driveBrBudget;
            lastMotorTierScale = powerBudgeter.getTierScale(brMotor.getPriorityTier());
        } else if (selectedMotor == MotorTarget.TRANSFER_AND_OUTTAKE
                || selectedMotor == MotorTarget.TRANSFER_ONLY) {
            lastRawMotorPower = trRaw;
            lastBudgetedMotorPower = trBudget;
            lastMotorTierScale = powerBudgeter.getTierScale(transferMotor.getPriorityTier());
        } else if (selectedMotor == MotorTarget.OUTTAKE_ONLY) {
            lastRawMotorPower = outRaw;
            lastBudgetedMotorPower = outBudget;
            lastMotorTierScale = powerBudgeter.getTierScale(outtakeMotor.getPriorityTier());
        } else if (selectedMotor == MotorTarget.L_FLYWHEEL
                || selectedMotor == MotorTarget.BOTH_FLYWHEELS
                || selectedMotor == MotorTarget.SHOOT_WITH_FLYWHEELS) {
            lastRawMotorPower = lfRaw;
            lastBudgetedMotorPower = lfBudget;
            lastMotorTierScale = powerBudgeter.getTierScale(leftFlywheel.getPriorityTier());
        } else if (selectedMotor == MotorTarget.R_FLYWHEEL) {
            lastRawMotorPower = rfRaw;
            lastBudgetedMotorPower = rfBudget;
            lastMotorTierScale = powerBudgeter.getTierScale(rightFlywheel.getPriorityTier());
        } else {
            lastRawMotorPower = ZERO_DOUBLE;
            lastBudgetedMotorPower = ZERO_DOUBLE;
            lastMotorTierScale = powerBudgeter.getDrivetrainScale();
        }
    }

    private void samplePage2MotorFeedback() {
        double flAmps = readMotorAmps(rawFlMotor);
        double frAmps = readMotorAmps(rawFrMotor);
        double blAmps = readMotorAmps(rawBlMotor);
        double brAmps = readMotorAmps(rawBrMotor);
        double flRpm = readMotorRpm(rawFlMotor, ChassisConfig.DRIVETRAIN_ENCODER_TICKS_PER_REV);
        double frRpm = readMotorRpm(rawFrMotor, ChassisConfig.DRIVETRAIN_ENCODER_TICKS_PER_REV);
        double blRpm = readMotorRpm(rawBlMotor, ChassisConfig.DRIVETRAIN_ENCODER_TICKS_PER_REV);
        double brRpm = readMotorRpm(rawBrMotor, ChassisConfig.DRIVETRAIN_ENCODER_TICKS_PER_REV);
        double trAmps = readMotorAmps(rawTransferMotor);
        double outAmps = readMotorAmps(rawOuttakeMotor);
        double lfAmps = readMotorAmps(rawLeftTurretMotor);
        double rfAmps = readMotorAmps(rawRightTurretMotor);
        double trRpm = readMotorRpm(rawTransferMotor, TurretConfig.FLYWHEEL_TICKS_PER_REV);
        double outRpm = readMotorRpm(rawOuttakeMotor, TurretConfig.FLYWHEEL_TICKS_PER_REV);
        double lfRpm = readMotorRpm(rawLeftTurretMotor, TurretConfig.FLYWHEEL_TICKS_PER_REV);
        double rfRpm = readMotorRpm(rawRightTurretMotor, TurretConfig.FLYWHEEL_TICKS_PER_REV);

        if (Math.abs(driveFlRaw) > MOTOR_ACTIVE_EPSILON) {
            snapshot.flAmps = flAmps;
            snapshot.flRpm = flRpm;
        }
        if (Math.abs(driveFrRaw) > MOTOR_ACTIVE_EPSILON) {
            snapshot.frAmps = frAmps;
            snapshot.frRpm = frRpm;
        }
        if (Math.abs(driveBlRaw) > MOTOR_ACTIVE_EPSILON) {
            snapshot.blAmps = blAmps;
            snapshot.blRpm = blRpm;
        }
        if (Math.abs(driveBrRaw) > MOTOR_ACTIVE_EPSILON) {
            snapshot.brAmps = brAmps;
            snapshot.brRpm = brRpm;
        }

        if (selectedMotor == MotorTarget.FL_ONLY) {
            lastMotorAmps = flAmps;
            lastMotorRpm = flRpm;
        } else if (selectedMotor == MotorTarget.FR_ONLY) {
            lastMotorAmps = frAmps;
            lastMotorRpm = frRpm;
        } else if (selectedMotor == MotorTarget.BL_ONLY) {
            lastMotorAmps = blAmps;
            lastMotorRpm = blRpm;
        } else if (selectedMotor == MotorTarget.BR_ONLY) {
            lastMotorAmps = brAmps;
            lastMotorRpm = brRpm;
        } else if (selectedMotor == MotorTarget.TRANSFER_AND_OUTTAKE) {
            lastMotorAmps = Math.max(trAmps, outAmps);
            lastMotorRpm = outRpm;
        } else if (selectedMotor == MotorTarget.TRANSFER_ONLY) {
            lastMotorAmps = trAmps;
            lastMotorRpm = trRpm;
        } else if (selectedMotor == MotorTarget.OUTTAKE_ONLY) {
            lastMotorAmps = outAmps;
            lastMotorRpm = outRpm;
        } else if (selectedMotor == MotorTarget.L_FLYWHEEL) {
            lastMotorAmps = lfAmps;
            lastMotorRpm = lfRpm;
            snapshot.leftFlywheelRpm = lfRpm;
        } else if (selectedMotor == MotorTarget.R_FLYWHEEL) {
            lastMotorAmps = rfAmps;
            lastMotorRpm = rfRpm;
            snapshot.rightFlywheelRpm = rfRpm;
        } else if (selectedMotor == MotorTarget.BOTH_FLYWHEELS
                || selectedMotor == MotorTarget.SHOOT_WITH_FLYWHEELS) {
            lastMotorAmps = Math.max(lfAmps, rfAmps);
            lastMotorRpm = (lfRpm + rfRpm) * HALF_DOUBLE;
            snapshot.leftFlywheelRpm = lfRpm;
            snapshot.rightFlywheelRpm = rfRpm;
        } else {
            lastMotorAmps = ZERO_DOUBLE;
            lastMotorRpm = ZERO_DOUBLE;
        }
    }

    private double computeBudgetedPreview(CachedMotor motor, double rawPower, double dtSeconds) {
        if (motor == null) {
            return ZERO_DOUBLE;
        }
        return powerBudgeter.computeBudgetedPower(
                motor.getPriorityTier(),
                rawPower,
                motor.getLastAppliedPower(),
                dtSeconds,
                motor.getMaxSlewRatePerSec());
    }

    private void flushPage2Motor(CachedMotor motor, double rawPower, double dtSeconds) {
        if (motor == null) {
            return;
        }
        motor.setTargetPower(rawPower);
        if (useBudgeterOutput) {
            motor.flush(dtSeconds);
        } else {
            motor.flush(dtSeconds, null);
        }
    }

    private static double readMotorAmps(DcMotorEx motor) {
        if (motor == null) {
            return ZERO_DOUBLE;
        }
        double amps = motor.getCurrent(CurrentUnit.AMPS);
        return Double.isFinite(amps) ? amps : ZERO_DOUBLE;
    }

    private static double readMotorRpm(DcMotorEx motor, double ticksPerRev) {
        if (motor == null || ticksPerRev <= ZERO_DOUBLE) {
            return ZERO_DOUBLE;
        }
        return ticksPerSecToRpm(motor.getVelocity(), ticksPerRev);
    }

    private static double ticksPerSecToRpm(double velTicksPerSec, double ticksPerRev) {
        if (!Double.isFinite(velTicksPerSec) || ticksPerRev <= ZERO_DOUBLE) {
            return ZERO_DOUBLE;
        }
        return (Math.abs(velTicksPerSec) / ticksPerRev) * ChassisConfig.SECONDS_PER_MINUTE;
    }

    public void adjustActiveLutField(int coarseSteps, int fineSteps) {
        if (lutField == LutField.HOOD_PITCH) {
            double delta = coarseSteps * COARSE_SERVO_STEP + fineSteps * FINE_SERVO_STEP;
            snapshot.lutHoodPitches[lutKnotIndex] = clampHoodSafe(
                    snapshot.lutHoodPitches[lutKnotIndex] + delta);
        } else if (lutField == LutField.DISTANCE_M) {
            double delta = coarseSteps * COARSE_DISTANCE_STEP_M + fineSteps * FINE_DISTANCE_STEP_M;
            double minDist = (lutKnotIndex == ZERO_INT)
                    ? MIN_KNOT_SPACING_M
                    : (snapshot.lutDistancesM[lutKnotIndex - ONE_INT] + MIN_KNOT_SPACING_M);
            double maxDist = (lutKnotIndex == TurretConfig.LUT_KNOT_COUNT - ONE_INT)
                    ? MAX_LUT_DISTANCE_M
                    : (snapshot.lutDistancesM[lutKnotIndex + ONE_INT] - MIN_KNOT_SPACING_M);
            snapshot.lutDistancesM[lutKnotIndex] = MathUtil.clamp(
                    snapshot.lutDistancesM[lutKnotIndex] + delta,
                    minDist,
                    maxDist);
        } else if (lutField == LutField.TOF_SEC) {
            double delta = coarseSteps * COARSE_TOF_STEP_SEC + fineSteps * FINE_TOF_STEP_SEC;
            snapshot.lutTofSec[lutKnotIndex] = MathUtil.clamp(
                    snapshot.lutTofSec[lutKnotIndex] + delta,
                    BallisticProfile.MIN_TOF_SECONDS,
                    MAX_LUT_TOF_SEC);
        } else {
            double delta = coarseSteps * COARSE_POWER_STEP + fineSteps * FINE_POWER_STEP;
            snapshot.lutScoringPowers[lutKnotIndex] = MathUtil.clamp(
                    snapshot.lutScoringPowers[lutKnotIndex] + delta,
                    ZERO_DOUBLE,
                    ONE_DOUBLE);
        }
        rebuildActiveBallisticProfile();
    }

    private void rebuildActiveBallisticProfile() {
        snapshot.sanitize();
        if (activeBallisticProfile == null) {
            activeBallisticProfile = snapshot.buildBallisticProfile();
            if (sotmSolver != null) {
                sotmSolver.setProfile(activeBallisticProfile);
            }
            return;
        }
        activeBallisticProfile.setHoodSafetyClamps(snapshot.hoodMinClamp, snapshot.hoodMaxClamp);
        activeBallisticProfile.setWarmIdlePower(TurretConfig.FLYWHEEL_WARM_IDLE_POWER);
        activeBallisticProfile.updateTable(
                snapshot.lutDistancesM,
                snapshot.lutHoodPitches,
                snapshot.lutTofSec,
                snapshot.lutScoringPowers);
    }

    private void pollPinpoint() {
        if (pinpointProbe == null) {
            pinpointDeviceId = ZERO_INT;
            pinpointI2cHealth = PP_HEALTH_DEAD_NACK;
            return;
        }
        pinpointProbe.update();
        currentEncoderX = pinpointProbe.getEncoderX();
        currentEncoderY = pinpointProbe.getEncoderY();
        double heading = pinpointProbe.getUnwrappedHeadingRad();
        if (Double.isFinite(heading)) {
            currentUnwrappedHeadingRad = heading;
        }
        int devId = pinpointProbe.getDeviceId();
        pinpointDeviceId = devId;
        GoBildaPinpointDriver.DeviceStatus status = pinpointProbe.getDeviceStatus();
        if (devId <= ZERO_INT
                || status == null
                || status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ
                || status == GoBildaPinpointDriver.DeviceStatus.NOT_READY) {
            pinpointI2cHealth = PP_HEALTH_DEAD_NACK;
        } else if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpointI2cHealth = PP_HEALTH_READY;
        } else if (status == GoBildaPinpointDriver.DeviceStatus.CALIBRATING) {
            pinpointI2cHealth = PP_HEALTH_CALIBRATING;
        } else if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED) {
            pinpointI2cHealth = PP_HEALTH_FAULT_NO_PODS;
        } else if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_X_POD_NOT_DETECTED) {
            pinpointI2cHealth = PP_HEALTH_FAULT_X_POD;
        } else if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED) {
            pinpointI2cHealth = PP_HEALTH_FAULT_Y_POD;
        } else if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_IMU_RUNAWAY) {
            pinpointI2cHealth = PP_HEALTH_FAULT_IMU_RUNAWAY;
        } else {
            pinpointI2cHealth = PP_HEALTH_DEAD_NACK;
        }
    }

    private void capturePinpointPoseAnchor() {
        pollPinpoint();
        prevPoseEncoderX = currentEncoderX;
        prevPoseEncoderY = currentEncoderY;
        prevPoseHeadingRad = currentUnwrappedHeadingRad;
    }

    private void updateLivePoseFromPinpointDelta(double dtSeconds) {
        if (pinpointProbe == null) {
            return;
        }
        pollPinpoint();
        int dxTicks = currentEncoderX - prevPoseEncoderX;
        int dyTicks = currentEncoderY - prevPoseEncoderY;
        double dHeadingRad = currentUnwrappedHeadingRad - prevPoseHeadingRad;
        prevPoseEncoderX = currentEncoderX;
        prevPoseEncoderY = currentEncoderY;
        prevPoseHeadingRad = currentUnwrappedHeadingRad;
        if (dxTicks != ZERO_INT
                || dyTicks != ZERO_INT
                || Math.abs(dHeadingRad) > TIME_EPSILON_SEC) {
            double fwdSign = snapshot.pinpointForwardReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE;
            double strSign = snapshot.pinpointStrafeReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE;
            double dFwdM = fwdSign * ticksToMeters(dxTicks);
            double dLeftM = strSign * ticksToMeters(dyTicks);
            double heading = currentUnwrappedHeadingRad;
            double cosH = Math.cos(heading);
            double sinH = Math.sin(heading);
            double dFieldX = dFwdM * cosH - dLeftM * sinH;
            double dFieldY = dFwdM * sinH + dLeftM * cosH;
            robotState.pose.x += dFieldX;
            robotState.pose.y += dFieldY;
            robotState.pose.heading = MathUtil.wrapAngleRad(heading);
            if (dtSeconds > TIME_EPSILON_SEC) {
                robotState.fieldVelocity.set(
                        dFieldX / dtSeconds,
                        dFieldY / dtSeconds,
                        dHeadingRad / dtSeconds);
            }
        }
    }

    private void recordCurrentSpinSampleIfMoved() {
        double deltaHeadingRad = currentUnwrappedHeadingRad - spinBaselineHeadingRad;
        if (Math.abs(deltaHeadingRad - lastRecordedSpinHeadingRad) < MIN_SPIN_HEADING_STEP_RAD) {
            return;
        }
        double fwdSign = snapshot.pinpointForwardReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE;
        double strSign = snapshot.pinpointStrafeReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE;
        double deltaSxMm = fwdSign * ticksToMm(currentEncoderX - spinBaselineEncoderX);
        double deltaSyMm = strSign * ticksToMm(currentEncoderY - spinBaselineEncoderY);
        if (deadWheelCalibrator.recordSpinSample(deltaHeadingRad, deltaSxMm, deltaSyMm)) {
            lastRecordedSpinHeadingRad = deltaHeadingRad;
        }
    }

    private double getActiveTicksPerMmX() {
        OdometryScaleAndSkewSolver.ScaleAndSkewResult scaleRes =
                odometryScaleAndSkewSolver.getResult();
        return scaleRes.passed ? scaleRes.ticksPerMmX : SensorConfig.PINPOINT_FOUR_BAR_TICKS_PER_MM;
    }

    private double getActiveTicksPerMmY() {
        OdometryScaleAndSkewSolver.ScaleAndSkewResult scaleRes =
                odometryScaleAndSkewSolver.getResult();
        return scaleRes.passed ? scaleRes.ticksPerMmY : SensorConfig.PINPOINT_FOUR_BAR_TICKS_PER_MM;
    }

    private void integrateCorOdometryTick() {
        int dxTicks = currentEncoderX - corPrevEncX;
        int dyTicks = currentEncoderY - corPrevEncY;
        double dth = currentUnwrappedHeadingRad - corPrevHeadingRad;
        double fwdSign = snapshot.pinpointForwardReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE;
        double strSign = snapshot.pinpointStrafeReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE;
        double dsxMm = fwdSign * (dxTicks / getActiveTicksPerMmX());
        double dsyMm = strSign * (dyTicks / getActiveTicksPerMmY());
        double corrDsx = dsxMm + stage3YFwdRotMm * dth;
        double corrDsy = dsyMm - stage3XStrRotMm * dth;
        double bodyDx;
        double bodyDy;
        OdometryScaleAndSkewSolver.ScaleAndSkewResult scaleRes =
                odometryScaleAndSkewSolver.getResult();
        if (scaleRes.passed && scaleRes.requiresSoftwareDeskew) {
            scaleRes.deskewInto(corrDsx, corrDsy, scratchDeskew2);
            bodyDx = scratchDeskew2[ZERO_INT];
            bodyDy = scratchDeskew2[ONE_INT];
        } else {
            bodyDx = corrDsx;
            bodyDy = corrDsy;
        }
        double s;
        double c;
        if (Math.abs(dth) < SE2_SMALL_ANGLE_RAD) {
            double d2 = dth * dth;
            s = ONE_DOUBLE - (d2 / SIX_DOUBLE);
            c = HALF_DOUBLE * dth - ((dth * d2) / TWENTY_FOUR_DOUBLE);
        } else {
            s = Math.sin(dth) / dth;
            c = (ONE_DOUBLE - Math.cos(dth)) / dth;
        }
        double ldx = s * bodyDx - c * bodyDy;
        double ldy = c * bodyDx + s * bodyDy;
        double ch = Math.cos(corPrevHeadingRad);
        double sh = Math.sin(corPrevHeadingRad);
        corOdomXmm += ldx * ch - ldy * sh;
        corOdomYmm += ldx * sh + ldy * ch;
        corPrevEncX = currentEncoderX;
        corPrevEncY = currentEncoderY;
        corPrevHeadingRad = currentUnwrappedHeadingRad;
    }

    public void startImuDriftAudit() {
        imuRockRunning = false;
        if (deadWheelCalibrator.getImuSampleCount() > ZERO_INT) {
            deadWheelCalibrator.resetImuSamplesOnly();
        }
        imuYawScalarCalibrator.resetStaticAudit();
        imuAuditRunning = true;
        imuAuditElapsedSec = ZERO_DOUBLE;
        imuSampleAccumSec = ZERO_DOUBLE;
        imuAuditPassed = false;
        pollPinpoint();
        deadWheelCalibrator.recordStaticImuSample(ZERO_DOUBLE, currentUnwrappedHeadingRad);
        imuYawScalarCalibrator.recordStaticSample(ZERO_DOUBLE, currentUnwrappedHeadingRad);
    }

    public DeadWheelSpinCalibrator.SpinCalibrationResult finishImuDriftAudit() {
        imuAuditRunning = false;
        DeadWheelSpinCalibrator.SpinCalibrationResult res =
                deadWheelCalibrator.evaluateStaticImuAudit();
        imuYawScalarCalibrator.evaluateStaticAudit();
        imuTotalDriftRad = res.imuTotalDriftRad;
        imuDriftRateRadPerSec = res.imuDriftRateRadPerSec;
        imuRmsNoiseRad = res.imuRmsNoiseRad;
        imuAuditPassed = res.imuAuditPassed;
        snapshot.imuAuditPassed = res.imuAuditPassed;
        snapshot.imuDriftDeg = Math.toDegrees(res.imuTotalDriftRad);
        return res;
    }

    public void startImuRockTest() {
        imuAuditRunning = false;
        imuYawScalarCalibrator.resetRockTest();
        pollPinpoint();
        imuYawScalarCalibrator.recordRockSample(currentUnwrappedHeadingRad);
        imuRockRunning = true;
    }

    public ImuYawScalarCalibrator.YawScalarResult finishImuRockTest() {
        imuRockRunning = false;
        return imuYawScalarCalibrator.evaluateRockTest(
                ImuYawScalarCalibrator.DEFAULT_APPLIED_ROCK_PEAK_TO_PEAK_RAD);
    }

    public void capturePinpointBaseline() {
        pollPinpoint();
        baselineEncoderX = currentEncoderX;
        baselineEncoderY = currentEncoderY;
        spinBaselineEncoderX = currentEncoderX;
        spinBaselineEncoderY = currentEncoderY;
        spinBaselineHeadingRad = currentUnwrappedHeadingRad;
        lastRecordedSpinHeadingRad = ZERO_DOUBLE;
    }

    public double latchForwardPushPolarity() {
        pollPinpoint();
        int deltaFwdTicks = currentEncoderX - baselineEncoderX;
        int deltaStrTicks = currentEncoderY - baselineEncoderY;
        odometryScaleAndSkewSolver.recordForwardAxisPush(deltaFwdTicks, deltaStrTicks);
        latchedDeltaForwardM = ticksToMeters(deltaFwdTicks);
        if (Math.abs(latchedDeltaForwardM) >= DeadWheelSpinCalibrator.MIN_PUSH_DISPLACEMENT_METERS) {
            forwardPushLatched = true;
            baselineEncoderX = currentEncoderX;
            baselineEncoderY = currentEncoderY;
            pinpointStep = PinpointStep.PUSH_LEFT_POLARITY;
            if (strafePushLatched) {
                applyPolarityPushMeters(latchedDeltaForwardM, latchedDeltaStrafeM);
            }
        }
        return latchedDeltaForwardM;
    }

    public boolean latchStrafePushAndDetectPolarity() {
        pollPinpoint();
        int deltaFwdTicks = currentEncoderX - baselineEncoderX;
        int deltaStrTicks = currentEncoderY - baselineEncoderY;
        odometryScaleAndSkewSolver.recordStrafeAxisPush(deltaFwdTicks, deltaStrTicks);
        latchedDeltaStrafeM = ticksToMeters(deltaStrTicks);
        strafePushLatched = true;
        if (!forwardPushLatched) {
            return false;
        }
        return applyPolarityPushMeters(latchedDeltaForwardM, latchedDeltaStrafeM);
    }

    public boolean applyPolarityPushMeters(double deltaForwardM, double deltaStrafeM) {
        boolean valid = deadWheelCalibrator.detectPolarity(deltaForwardM, deltaStrafeM);
        if (valid) {
            DeadWheelSpinCalibrator.SpinCalibrationResult res = deadWheelCalibrator.getResult();
            snapshot.pinpointForwardReversed =
                    res.forwardPodDirection == DeadWheelSpinCalibrator.EncoderDirection.REVERSED;
            snapshot.pinpointStrafeReversed =
                    res.strafePodDirection == DeadWheelSpinCalibrator.EncoderDirection.REVERSED;
            odometryScaleAndSkewSolver.setPodPolarities(
                    snapshot.pinpointForwardReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE,
                    snapshot.pinpointStrafeReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE);
            pinpointStep = PinpointStep.SPIN_TO_SOLVE_OFFSETS;
            capturePinpointBaseline();
        }
        return valid;
    }

    public void startSpinRecording() {
        if (deadWheelCalibrator.getSpinSampleCount() > ZERO_INT) {
            deadWheelCalibrator.resetSpinSamplesOnly();
        }
        driftSpinSolver.reset();
        capturePinpointBaseline();
        spinElapsedSec = ZERO_DOUBLE;
        prevSpinEncoderX = currentEncoderX;
        prevSpinEncoderY = currentEncoderY;
        driftSpinSolver.recordTick(ZERO_DOUBLE, currentUnwrappedHeadingRad, ZERO_DOUBLE, ZERO_DOUBLE);
        spinRecording = true;
    }

    public void stopSpinRecording() {
        spinRecording = false;
        latchActiveDriftSpinIfPassed();
    }

    private void latchActiveDriftSpinIfPassed() {
        DriftCompensatedSpinSolver.SpinFitResult fit = driftSpinSolver.solve();
        if (fit.passed) {
            if (fit.signedTurnRad > ZERO_DOUBLE) {
                driftSpinSolver.latchCurrentAsCcw();
            } else if (fit.signedTurnRad < ZERO_DOUBLE) {
                driftSpinSolver.latchCurrentAsCw();
            }
        }
    }

    public DeadWheelSpinCalibrator.SpinCalibrationResult solveAndCommitSpinRegression() {
        spinRecording = false;
        DeadWheelSpinCalibrator.SpinCalibrationResult res =
                deadWheelCalibrator.solveSpinRegression();
        DriftCompensatedSpinSolver.SpinFitResult driftFit = driftSpinSolver.solve();
        if (driftFit.passed) {
            if (driftFit.signedTurnRad > ZERO_DOUBLE) {
                driftSpinSolver.latchCurrentAsCcw();
            } else if (driftFit.signedTurnRad < ZERO_DOUBLE) {
                driftSpinSolver.latchCurrentAsCw();
            }
        }
        DriftCompensatedSpinSolver.BidirectionalSpinResult biRes =
                driftSpinSolver.solveBidirectional();
        if (res.regressionPassed) {
            snapshot.spinR2Forward = res.r2Forward;
            snapshot.spinR2Strafe = res.r2Strafe;
        }
        if (biRes.passed) {
            snapshot.pinpointForwardOffsetMm = biRes.yFwdRotMm;
            snapshot.pinpointStrafeOffsetMm = biRes.xStrafeRotMm;
            stage3YFwdRotMm = biRes.yFwdRotMm;
            stage3XStrRotMm = biRes.xStrafeRotMm;
        } else if (driftFit.passed) {
            snapshot.pinpointForwardOffsetMm = driftFit.yFwdMm;
            snapshot.pinpointStrafeOffsetMm = driftFit.xStrafeMm;
            stage3YFwdRotMm = driftFit.yFwdMm;
            stage3XStrRotMm = driftFit.xStrafeMm;
        } else if (res.regressionPassed) {
            snapshot.pinpointForwardOffsetMm = res.yFwdOffset;
            snapshot.pinpointStrafeOffsetMm = res.xStrafeOffset;
            stage3YFwdRotMm = res.yFwdOffset;
            stage3XStrRotMm = res.xStrafeOffset;
        }
        return res;
    }

    public void startYawScalarRun() {
        pollPinpoint();
        if (!yawOpticalCcwLatched
                && !yawOpticalCwLatched
                && !yawManualCcwLatched
                && !yawManualCwLatched) {
            yawRunActiveScalar = snapshot.pinpointYawScalar;
        }
        yawRunElapsedSec = ZERO_DOUBLE;
        yawRunStartHeadingRad = currentUnwrappedHeadingRad;
        imuYawScalarCalibrator.resetOpticalCrossings();
        imuYawScalarCalibrator.recordHeadingSample(ZERO_DOUBLE, currentUnwrappedHeadingRad);
        yawScalarRecording = true;
    }

    public void stopAndLatchYawScalarRun() {
        pollPinpoint();
        yawScalarRecording = false;
        ImuYawScalarCalibrator.YawScalarResult r = imuYawScalarCalibrator.getResult();
        if (r.opticalFullRevolutions >= ImuYawScalarCalibrator.MIN_REVOLUTIONS) {
            if (r.opticalDeltaThetaRad > ZERO_DOUBLE
                    && imuYawScalarCalibrator.latchOpticalAsCcw()) {
                yawOpticalCcwLatched = true;
            } else if (r.opticalDeltaThetaRad < ZERO_DOUBLE
                    && imuYawScalarCalibrator.latchOpticalAsCw()) {
                yawOpticalCwLatched = true;
            }
        }
        double deltaTheta = currentUnwrappedHeadingRad - yawRunStartHeadingRad;
        if (deltaTheta > ZERO_DOUBLE) {
            yawManualCcwRevs = yawTargetRevolutions;
            yawManualCcwDeltaThetaRad = deltaTheta;
            yawManualCcwDurationSec = yawRunElapsedSec;
            yawManualCcwLatched = true;
        } else if (deltaTheta < ZERO_DOUBLE) {
            yawManualCwRevs = yawTargetRevolutions;
            yawManualCwDeltaThetaRad = deltaTheta;
            yawManualCwDurationSec = yawRunElapsedSec;
            yawManualCwLatched = true;
        }
    }

    public ImuYawScalarCalibrator.YawScalarResult solveAndCommitYawScalar() {
        if (yawScalarRecording) {
            stopAndLatchYawScalarRun();
        }
        double staticBias = imuYawScalarCalibrator.getResult().staticBiasRadPerSec;
        ImuYawScalarCalibrator.YawScalarResult res = imuYawScalarCalibrator.getResult();
        boolean solved = false;
        if (yawOpticalCcwLatched && yawOpticalCwLatched) {
            res = imuYawScalarCalibrator.solveFromLatchedOptical(
                    yawRunActiveScalar,
                    staticBias);
            solved = true;
        } else if (yawManualCcwLatched && yawManualCwLatched) {
            res = imuYawScalarCalibrator.solveBidirectional(
                    yawRunActiveScalar,
                    yawManualCcwRevs,
                    yawManualCcwDeltaThetaRad,
                    yawManualCcwDurationSec,
                    yawManualCwRevs,
                    yawManualCwDeltaThetaRad,
                    yawManualCwDurationSec,
                    staticBias);
            solved = true;
        }
        if (solved && res.scalarPassed) {
            snapshot.pinpointYawScalar = res.combinedScalar;
        }
        return res;
    }

    public void startWallRailRun() {
        pollPinpoint();
        wallRunStartEncX = currentEncoderX;
        wallRunStartEncY = currentEncoderY;
        wallRunStartHeadingRad = currentUnwrappedHeadingRad;
        wallRunMaxHeadingExcursionRad = ZERO_DOUBLE;
        wallRailRecording = true;
    }

    public boolean finishWallRailRun() {
        pollPinpoint();
        wallRailRecording = false;
        wallRunMaxHeadingExcursionRad = Math.max(
                wallRunMaxHeadingExcursionRad,
                Math.abs(currentUnwrappedHeadingRad - wallRunStartHeadingRad));
        int deltaFwd = currentEncoderX - wallRunStartEncX;
        int deltaStr = currentEncoderY - wallRunStartEncY;
        double deltaHeading = currentUnwrappedHeadingRad - wallRunStartHeadingRad;
        if (!odometryScaleAndSkewSolver.getResult().polarityValid) {
            double fwdSign = snapshot.pinpointForwardReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE;
            double strSign = snapshot.pinpointStrafeReversed ? NEG_ONE_DOUBLE : ONE_DOUBLE;
            odometryScaleAndSkewSolver.setPodPolarities(fwdSign, strSign);
        }
        if (wallRailStrafeAxis) {
            return odometryScaleAndSkewSolver.recordStrafeWallRun(
                    wallRailRefDistMm,
                    deltaFwd,
                    deltaStr,
                    deltaHeading,
                    wallRunMaxHeadingExcursionRad);
        }
        return odometryScaleAndSkewSolver.recordForwardWallRun(
                wallRailRefDistMm,
                deltaFwd,
                deltaStr,
                deltaHeading,
                wallRunMaxHeadingExcursionRad);
    }

    public OdometryScaleAndSkewSolver.ScaleAndSkewResult solveWallRailScaleAndSkew() {
        if (wallRailRecording) {
            finishWallRailRun();
        }
        OdometryScaleAndSkewSolver.ScaleAndSkewResult res =
                odometryScaleAndSkewSolver.solve(stage3YFwdRotMm, stage3XStrRotMm);
        if (res.passed) {
            snapshot.pinpointCustomTicksPerMm = res.ticksPerMmMean;
            snapshot.pinpointUseCustomTicksPerMm = true;
            snapshot.pinpointPodSkewFwdRad = res.fwdSkewRad;
            snapshot.pinpointPodSkewStrRad = res.strSkewRad;
        }
        return res;
    }

    public boolean recordCornerDatumStop() {
        pollPinpoint();
        if (corOdomSeeded) {
            integrateCorOdometryTick();
        }
        double halfL = ChassisConfig.LENGTH_C1_RETRACTED_MM * HALF_DOUBLE;
        double halfW = ChassisConfig.CHASSIS_WIDTH_MM * HALF_DOUBLE;
        boolean alongX = Math.abs(Math.cos(currentUnwrappedHeadingRad))
                >= Math.abs(Math.sin(currentUnwrappedHeadingRad));
        double trueGeomXmm = alongX ? halfL : halfW;
        double trueGeomYmm = alongX ? halfW : halfL;
        if (!corOdomSeeded) {
            originReconciliationSolver.reset(currentUnwrappedHeadingRad);
            corTheta0Rad = currentUnwrappedHeadingRad;
            corOdomXmm = trueGeomXmm;
            corOdomYmm = trueGeomYmm;
            corPrevEncX = currentEncoderX;
            corPrevEncY = currentEncoderY;
            corPrevHeadingRad = currentUnwrappedHeadingRad;
            corOdomSeeded = true;
            return true;
        }
        boolean isClosure = (originReconciliationSolver.getCornerStopCount() >= ONE_INT)
                && (Math.abs(MathUtil.wrapAngleRad(currentUnwrappedHeadingRad - corTheta0Rad))
                        <= COR_CLOSURE_ANGLE_TOL_RAD);
        return originReconciliationSolver.recordCornerStop(
                currentUnwrappedHeadingRad,
                corOdomXmm,
                corOdomYmm,
                trueGeomXmm,
                trueGeomYmm,
                isClosure);
    }

    public OriginReconciliationSolver.Result solveAndCommitOriginReconciliation() {
        corFiducialRecording = false;
        OriginReconciliationSolver.Result res = corFiducialMode
                ? originReconciliationSolver.solveFiducialCircleFit(stage3YFwdRotMm, stage3XStrRotMm)
                : originReconciliationSolver.solve(stage3YFwdRotMm, stage3XStrRotMm);
        if (res.passed) {
            snapshot.pinpointForwardOffsetMm = res.yFwdGeomMm;
            snapshot.pinpointStrafeOffsetMm = res.xStrGeomMm;
        }
        return res;
    }

    private double readSpinStickX() {
        if (gamepad1 != null && Math.abs(gamepad1.left_stick_x) > ChassisConfig.JOYSTICK_DEADBAND) {
            return gamepad1.left_stick_x;
        }
        if (gamepad2 != null) {
            return gamepad2.left_stick_x;
        }
        return (gamepad1 != null) ? gamepad1.left_stick_x : ZERO_DOUBLE;
    }

    private void driveInPlaceRotation(double omegaNorm, double dtSeconds) {
        double clamped = MathUtil.clamp(omegaNorm, NEG_ONE_DOUBLE, ONE_DOUBLE);
        flMotor.setTargetPower(-clamped);
        frMotor.setTargetPower(clamped);
        blMotor.setTargetPower(-clamped);
        brMotor.setTargetPower(clamped);
        flMotor.flush(dtSeconds);
        frMotor.flush(dtSeconds);
        blMotor.flush(dtSeconds);
        brMotor.flush(dtSeconds);
    }

    private void stopDrivetrain(double dtSeconds) {
        if (flMotor != null) {
            flMotor.setTargetPower(ZERO_DOUBLE);
            flMotor.flush(dtSeconds);
        }
        if (frMotor != null) {
            frMotor.setTargetPower(ZERO_DOUBLE);
            frMotor.flush(dtSeconds);
        }
        if (blMotor != null) {
            blMotor.setTargetPower(ZERO_DOUBLE);
            blMotor.flush(dtSeconds);
        }
        if (brMotor != null) {
            brMotor.setTargetPower(ZERO_DOUBLE);
            brMotor.flush(dtSeconds);
        }
    }

    private void stopShooterAndOuttake(double dtSeconds) {
        if (leftFlywheel != null) {
            leftFlywheel.setTargetPower(ZERO_DOUBLE);
            leftFlywheel.flush(dtSeconds);
        }
        if (rightFlywheel != null) {
            rightFlywheel.setTargetPower(ZERO_DOUBLE);
            rightFlywheel.flush(dtSeconds);
        }
        if (transferMotor != null) {
            transferMotor.setTargetPower(ZERO_DOUBLE);
            transferMotor.flush(dtSeconds);
        }
        if (outtakeMotor != null) {
            outtakeMotor.setTargetPower(ZERO_DOUBLE);
            outtakeMotor.flush(dtSeconds);
        }
    }

    private void stopAllMotors(double dtSeconds) {
        stopDrivetrain(dtSeconds);
        stopShooterAndOuttake(dtSeconds);
    }

    private void buildAndConfigureMotorWrappers() {
        flMotor = new CachedMotor(rawFlMotor, PowerBudgeter.PriorityTier.DRIVETRAIN, powerBudgeter);
        frMotor = new CachedMotor(rawFrMotor, PowerBudgeter.PriorityTier.DRIVETRAIN, powerBudgeter);
        blMotor = new CachedMotor(rawBlMotor, PowerBudgeter.PriorityTier.DRIVETRAIN, powerBudgeter);
        brMotor = new CachedMotor(rawBrMotor, PowerBudgeter.PriorityTier.DRIVETRAIN, powerBudgeter);
        flMotor.configure(
                ChassisConfig.FL_DIRECTION,
                ChassisConfig.DRIVETRAIN_RUN_MODE,
                ChassisConfig.DRIVETRAIN_ZERO_POWER);
        frMotor.configure(
                ChassisConfig.FR_DIRECTION,
                ChassisConfig.DRIVETRAIN_RUN_MODE,
                ChassisConfig.DRIVETRAIN_ZERO_POWER);
        blMotor.configure(
                ChassisConfig.BL_DIRECTION,
                ChassisConfig.DRIVETRAIN_RUN_MODE,
                ChassisConfig.DRIVETRAIN_ZERO_POWER);
        brMotor.configure(
                ChassisConfig.BR_DIRECTION,
                ChassisConfig.DRIVETRAIN_RUN_MODE,
                ChassisConfig.DRIVETRAIN_ZERO_POWER);

        transferMotor = new CachedMotor(
                rawTransferMotor,
                PowerBudgeter.PriorityTier.AUXILIARY,
                powerBudgeter,
                IntakeConfig.TRANSFER_STARTUP_SLEW_PER_SEC);
        transferMotor.configure(
                IntakeConfig.TRANSFER_DIRECTION,
                IntakeConfig.TRANSFER_RUN_MODE,
                IntakeConfig.TRANSFER_ZERO_POWER);

        outtakeMotor = new CachedMotor(
                rawOuttakeMotor,
                PowerBudgeter.PriorityTier.DRIVETRAIN,
                powerBudgeter,
                IntakeConfig.OUTTAKE_SLEW_PER_SEC);
        outtakeMotor.configure(
                IntakeConfig.OUTTAKE_DIRECTION,
                IntakeConfig.OUTTAKE_RUN_MODE,
                IntakeConfig.OUTTAKE_ZERO_POWER);

        leftFlywheel = new CachedMotor(
                rawLeftTurretMotor,
                PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS,
                powerBudgeter,
                NO_NOMINAL_SLEW);
        rightFlywheel = new CachedMotor(
                rawRightTurretMotor,
                PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS,
                powerBudgeter,
                NO_NOMINAL_SLEW);
        leftFlywheel.configure(
                TurretConfig.L_TURRET_DIRECTION,
                TurretConfig.FLYWHEEL_RUN_MODE,
                TurretConfig.FLYWHEEL_ZERO_POWER);
        rightFlywheel.configure(
                TurretConfig.R_TURRET_DIRECTION,
                TurretConfig.FLYWHEEL_RUN_MODE,
                TurretConfig.FLYWHEEL_ZERO_POWER);
    }

    private void applyInjectedMotorsIfAny() {
        if (!motorsInjected) {
            return;
        }
        rawFlMotor = injectedFlMotor;
        rawFrMotor = injectedFrMotor;
        rawBlMotor = injectedBlMotor;
        rawBrMotor = injectedBrMotor;
        rawTransferMotor = injectedTransferMotor;
        rawOuttakeMotor = injectedOuttakeMotor;
        rawLeftTurretMotor = injectedLeftFlywheel;
        rawRightTurretMotor = injectedRightFlywheel;
    }

    private DcMotorEx resolveMotor(String portName, StringBuilder missing) {
        return resolvePort(DcMotorEx.class, portName, missing);
    }

    private <T> T resolvePort(Class<? extends T> type, String portName, StringBuilder missing) {
        T dev = HardwarePorts.resolveDevice(hardwareMap, type, portName);
        if (dev == null) {
            if (missing.length() > ZERO_INT) {
                missing.append(MISSING_HW_SEP);
            }
            missing.append(portName);
        }
        return dev;
    }

    private boolean readAnyButton(ControlsConfig.GamepadButton button) {
        return ControlsConfig.readButton(gamepad1, button)
                || ControlsConfig.readButton(gamepad2, button);
    }

    private double readMaxTrigger(ControlsConfig.GamepadTrigger trigger) {
        return Math.max(
                ControlsConfig.readTrigger(gamepad1, trigger),
                ControlsConfig.readTrigger(gamepad2, trigger));
    }

    private void ensureBackgroundExecutor() {
        if (backgroundExecutor == null || backgroundExecutor.isShutdown()) {
            backgroundExecutor = Executors.newSingleThreadExecutor(runnable -> {
                Thread thread = new Thread(runnable, WORKER_THREAD_NAME);
                thread.setDaemon(true);
                return thread;
            });
        }
    }

    private void emitTelemetry() {
        telemetryCompact.addData(TEL_PAGE, activePage);
        telemetryCompact.addData(TEL_DUMP, lastSaveSucceeded ? STATUS_OK : STATUS_NO);
        telemetryCompact.addData(TEL_LAST_DUMP_SUMMARY, lastDumpSummary);
        telemetryCompact.addData(TEL_MISSING_HW, missingHardwareSummary);
        telemetryCompact.addDouble(TEL_VBATT, powerBudgeter.getCurrentBatteryVoltage(), TWO_DEC);

        if (activePage == InspectorPage.VISION_AND_COLOR_INSPECTOR) {
            formatLlStatusInto(sbLlStatus);
            formatLlOpsInto(sbLlOps);
            formatLlAimInto(sbLlAim);
            telemetryCompact.addData(TEL_LL_STATUS, sbLlStatus);
            telemetryCompact.addData(TEL_LL_WEBUI, LIMELIGHT_WEB_UI_TEXT);
            telemetryCompact.addData(TEL_LL_OPS, sbLlOps);
            telemetryCompact.addData(
                    TEL_VISION_MODE,
                    (vision != null) ? vision.getMode() : VisionSubsystem.VisionMode.APRILTAG_HORIZON);
            telemetryCompact.addData(TEL_LL_AIM, sbLlAim);

            boolean pollenMode = (vision != null)
                    && (vision.getMode() == VisionSubsystem.VisionMode.POLLEN_FLOOR);
            if (!pollenMode) {
                formatTripleInto(sbTagAngles, liveTagTxDeg, liveTagTyDeg, liveTagYawDeg, TWO_DEC);
                telemetryCompact.addData(TEL_TAG_SEEN, liveTagSeen ? STATUS_YES : STATUS_NO);
                telemetryCompact.addInt(TEL_TAG_COUNT, liveTagCount);
                telemetryCompact.addInt(TEL_BEST_TAG_ID, liveBestTagId);
                telemetryCompact.addData(TEL_TAG_LOCKED, liveTagLocked ? STATUS_YES : STATUS_NO);
                telemetryCompact.addDouble(TEL_TAG_DIST, liveTagDistM, THREE_DEC);
                telemetryCompact.addData(TEL_TAG_ANGLES, sbTagAngles);
                telemetryCompact.addDouble(TEL_DESIRED_DIST, desiredTagDistM, TWO_DEC);
                telemetryCompact.addDouble(TEL_REF_TAG_Z, refTagHeightZM, FOUR_DEC);
                telemetryCompact.addDouble(TEL_LIVE_ZCAM, liveZCamM, FOUR_DEC);
                telemetryCompact.addDouble(TEL_LIVE_XCAM, liveXCamM, FOUR_DEC);
                telemetryCompact.addInt(TEL_CAM_OBS, cameraExtrinsicSolver.getObservationCount());
                telemetryCompact.addDouble(
                        TEL_CAM_R2,
                        cameraExtrinsicSolver.getResult().pitchR2,
                        FOUR_DEC);
                formatCamArcInto(sbCamArc);
                telemetryCompact.addData(TEL_CAM_ARC, sbCamArc);
            } else {
                double pFwd = robotState.pollenRobotRelative.x;
                double pLeft = robotState.pollenRobotRelative.y;
                double pDist = robotState.pollenVisible ? Math.hypot(pFwd, pLeft) : ZERO_DOUBLE;
                double pAngleDeg = robotState.pollenVisible
                        ? Math.toDegrees(Math.atan2(pLeft, pFwd))
                        : ZERO_DOUBLE;
                String accessible = robotState.pollenVisible
                        ? classifyPollenAccessibility(
                                robotState.pose.x,
                                robotState.pose.y,
                                robotState.pose.heading,
                                pFwd,
                                pLeft,
                                robotState.alliance)
                        : STATUS_NONE;
                formatPairInto(sbPollenFwdLeft, pFwd, pLeft, THREE_DEC);
                formatHsvTupleInto(
                        sbHsvTuple,
                        snapshot.pollenHMin,
                        snapshot.pollenHMax,
                        snapshot.pollenSMin,
                        snapshot.pollenVMin);
                telemetryCompact.addData(TEL_POLLEN_SEEN, robotState.pollenVisible ? STATUS_YES : STATUS_NO);
                telemetryCompact.addInt(TEL_POLLEN_COUNT, robotState.pollenVisibleCount);
                telemetryCompact.addDouble(TEL_POLLEN_DIST, pDist, THREE_DEC);
                telemetryCompact.addDouble(TEL_POLLEN_ANGLE, pAngleDeg, TWO_DEC);
                telemetryCompact.addData(TEL_POLLEN_FWD_LEFT, sbPollenFwdLeft);
                telemetryCompact.addData(TEL_POLLEN_ACC, accessible);
                telemetryCompact.addData(TEL_HSV, sbHsvTuple);
            }
            formatColorHsInto(sbColorHs, lastColorHueDeg, lastColorSat);
            formatPpRawEncInto(sbPpRawEnc);
            telemetryCompact.addData(TEL_COLOR_MSG, lastColorMessage);
            telemetryCompact.addDouble(TEL_COLOR_DIST, lastColorDistMm, ONE_DEC);
            telemetryCompact.addData(TEL_COLOR_HS, sbColorHs);
            telemetryCompact.addData(TEL_COLOR_I2C_HEALTH, colorI2cHealth);
            telemetryCompact.addData(TEL_PP_I2C_HEALTH, pinpointI2cHealth);
            telemetryCompact.addData(TEL_PP_RAW_ENC, sbPpRawEnc);
        } else if (activePage == InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR) {
            double hoodClamped = hoodServo.getLastClampedPosition();
            double turretClamped = turretServo.getLastClampedPosition();
            double llClamped = limelightServo.getLastClampedPosition();
            double plowClamped = plowServo.getLastClampedPosition();
            double hoodDeg = (hoodClamped - SERVO_CENTER_NORM) * TurretConfig.TURRET_SERVO_MAX_DEG;
            double turretDeg = Math.toDegrees(sotmSolver.servoNormalizedToYawRad(turretClamped));
            double llDeg = SensorConfig.servoNormalizedToPitchDeg(llClamped);
            double plowDeg = (plowClamped - IntakeConfig.PLOW_PARALLEL_POSITION)
                    * TurretConfig.TURRET_SERVO_MAX_DEG;

            formatServoPoseInto(sbServoHood, hoodClamped, hoodDeg);
            formatServoPoseInto(sbServoTurret, turretClamped, turretDeg);
            formatServoPoseInto(sbServoLimelight, llClamped, llDeg);
            formatServoPoseInto(sbServoPlow, plowClamped, plowDeg);
            formatSlashPairInto(sbPlowLatch, snapshot.plowLiftedPos, snapshot.plowDeployedPos, FOUR_DEC);
            formatSlashPairInto(sbHoodClamp, snapshot.hoodMinClamp, snapshot.hoodMaxClamp, THREE_DEC);
            formatTripleInto(sbSticks, lastRawStickLx, lastRawStickLy, lastRawStickRx, THREE_DEC);

            telemetryCompact.addData(TEL_SERVO_TARGET, selectedServo);
            telemetryCompact.addData(TEL_HOOD_POSE, sbServoHood);
            telemetryCompact.addData(TEL_TURRET_POSE, sbServoTurret);
            telemetryCompact.addData(TEL_LL_POSE, sbServoLimelight);
            telemetryCompact.addData(TEL_PLOW_POSE, sbServoPlow);
            telemetryCompact.addData(TEL_PLOW_LATCH, sbPlowLatch);
            telemetryCompact.addData(TEL_HOOD_CLAMP, sbHoodClamp);

            telemetryCompact.addData(
                    TEL_DRIVE_PORT_SWAP,
                    isDrivePortSwapActive() ? DRIVE_SWAP_ACTIVE_TEXT : DRIVE_SWAP_DIRECT_TEXT);
            telemetryCompact.addData(TEL_MOTOR_TARGET, selectedMotor);
            telemetryCompact.addData(TEL_POWER_MODE, useBudgeterOutput ? STATUS_BUDGETED : STATUS_RAW_BYPASS);
            telemetryCompact.addDouble(TEL_RAW_POWER, lastRawMotorPower, THREE_DEC);
            telemetryCompact.addDouble(TEL_BUDGETED_POWER, lastBudgetedMotorPower, THREE_DEC);
            telemetryCompact.addDouble(TEL_TIER_SCALE, lastMotorTierScale, THREE_DEC);
            telemetryCompact.addData(TEL_LOAD_SHED, powerBudgeter.isLoadShedActive() ? STATUS_YES : STATUS_NO);
            telemetryCompact.addDouble(TEL_AMPS, lastMotorAmps, TWO_DEC);
            telemetryCompact.addDouble(TEL_RPM, lastMotorRpm, ONE_DEC);
            telemetryCompact.addData(TEL_STICKS, sbSticks);

            if (selectedMotor == MotorTarget.DRIVE_STICK_LIVE) {
                formatDriveWheelInto(sbDriveFl, driveFlRaw, driveFlBudget, snapshot.flAmps, snapshot.flRpm);
                formatDriveWheelInto(sbDriveFr, driveFrRaw, driveFrBudget, snapshot.frAmps, snapshot.frRpm);
                formatDriveWheelInto(sbDriveBl, driveBlRaw, driveBlBudget, snapshot.blAmps, snapshot.blRpm);
                formatDriveWheelInto(sbDriveBr, driveBrRaw, driveBrBudget, snapshot.brAmps, snapshot.brRpm);
                telemetryCompact.addData(TEL_DRIVE_FL, sbDriveFl);
                telemetryCompact.addData(TEL_DRIVE_FR, sbDriveFr);
                telemetryCompact.addData(TEL_DRIVE_BL, sbDriveBl);
                telemetryCompact.addData(TEL_DRIVE_BR, sbDriveBr);
            }
        } else if (activePage == InspectorPage.PINPOINT_SPIN_OFFSET_SOLVER) {
            DeadWheelSpinCalibrator.SpinCalibrationResult res = deadWheelCalibrator.getResult();
            formatPpRawEncInto(sbPpRawEnc);
            telemetryCompact.addData(TEL_PP_I2C_HEALTH, pinpointI2cHealth);
            telemetryCompact.addData(TEL_PP_RAW_ENC, sbPpRawEnc);
            telemetryCompact.addData(TEL_COLOR_I2C_HEALTH, colorI2cHealth);
            telemetryCompact.addData(TEL_PP_STEP, pinpointStep);
            telemetryCompact.addData(
                    TEL_IMU,
                    imuAuditRunning ? STATUS_ACTIVE : (imuAuditPassed ? STATUS_PASS : STATUS_WAIT));
            telemetryCompact.addDouble(TEL_IMU_DRIFT, Math.toDegrees(imuTotalDriftRad), THREE_DEC);
            telemetryCompact.addDouble(TEL_IMU_RMS, Math.toDegrees(imuRmsNoiseRad), THREE_DEC);
            telemetryCompact.addData(
                    TEL_FWD_DIR,
                    snapshot.pinpointForwardReversed ? STATUS_REV : STATUS_FWD);
            telemetryCompact.addData(
                    TEL_STR_DIR,
                    snapshot.pinpointStrafeReversed ? STATUS_REV : STATUS_FWD);
            telemetryCompact.addInt(TEL_SPIN_N, deadWheelCalibrator.getSpinSampleCount());
            telemetryCompact.addDouble(TEL_FWD_MM, snapshot.pinpointForwardOffsetMm, TWO_DEC);
            telemetryCompact.addDouble(TEL_STR_MM, snapshot.pinpointStrafeOffsetMm, TWO_DEC);
            telemetryCompact.addDouble(TEL_R2_FWD, res.r2Forward, FOUR_DEC);
            telemetryCompact.addDouble(TEL_R2_STR, res.r2Strafe, FOUR_DEC);
            formatYawCalInto(sbYawCal);
            formatWallCalInto(sbWallCal);
            formatDriftSpinInto(sbDriftSpin);
            formatCorOriginInto(sbCorOrigin);
            telemetryCompact.addData(TEL_YAW_CAL, sbYawCal);
            telemetryCompact.addData(TEL_WALL_CAL, sbWallCal);
            telemetryCompact.addData(TEL_DRIFT_SPIN, sbDriftSpin);
            telemetryCompact.addData(TEL_COR_ORIGIN, sbCorOrigin);
        } else {
            String turretModeStr = (!turretLiveAim && page4Mode == Page4Mode.LUT_TUNING)
                    ? STATUS_BENCH_LOCK
                    : (underHiveCanopy ? STATUS_UNDER_HIVE_INHIBIT : STATUS_LIVE_HIVE_AIM);
            telemetryCompact.addData(TEL_P4_MODE, page4Mode);
            telemetryCompact.addDouble(TEL_DIST_HIVE, liveDistToHiveM, THREE_DEC);
            telemetryCompact.addData(TEL_CANOPY, underHiveCanopy ? STATUS_YES : STATUS_NO);
            telemetryCompact.addData(TEL_TURRET_MODE, turretModeStr);
            telemetryCompact.addInt(TEL_LUT_KNOT, lutKnotIndex);
            telemetryCompact.addData(TEL_LUT_FIELD, lutField);
            telemetryCompact.addDouble(TEL_LUT_DIST, snapshot.lutDistancesM[lutKnotIndex], TWO_DEC);
            telemetryCompact.addDouble(TEL_LUT_HOOD, snapshot.lutHoodPitches[lutKnotIndex], THREE_DEC);
            telemetryCompact.addDouble(TEL_LUT_TOF, snapshot.lutTofSec[lutKnotIndex], THREE_DEC);
            telemetryCompact.addDouble(TEL_LUT_PWR, snapshot.lutScoringPowers[lutKnotIndex], THREE_DEC);
            telemetryCompact.addDouble(TEL_RAW_POWER, lastLeftFlyRawPower, THREE_DEC);
            telemetryCompact.addDouble(TEL_BUDGETED_POWER, lastLeftFlyBudgetPower, THREE_DEC);
            telemetryCompact.addDouble(TEL_FLY_L_RPM, lastLeftFlyRpm, ONE_DEC);
            telemetryCompact.addDouble(TEL_FLY_R_RPM, lastRightFlyRpm, ONE_DEC);
            telemetryCompact.addData(TEL_FLY_READY, flywheelReady ? STATUS_YES : STATUS_NO);
            telemetryCompact.addData(TEL_FLY_POL, flywheelPolarityWarn ? STATUS_REV_WARN : STATUS_OK);
            telemetryCompact.addData(TEL_FEED_GATE, page4FeedGateStatus);
            formatTurretAimCalInto(sbTurretAimCal);
            formatSotmStrafeInto(sbSotmStrafe);
            formatSotmRadialInto(sbSotmRadial);
            formatSotmSpinInto(sbSotmSpin);
            telemetryCompact.addData(TEL_TURRET_AIM_CAL, sbTurretAimCal);
            telemetryCompact.addData(TEL_SOTM_STRAFE, sbSotmStrafe);
            telemetryCompact.addData(TEL_SOTM_RADIAL, sbSotmRadial);
            telemetryCompact.addData(TEL_SOTM_SPIN, sbSotmSpin);
        }
    }

    private void formatLlStatusInto(StringBuilder sb) {
        sb.setLength(ZERO_INT);
        if (rawLimelight == null) {
            sb.append(STATUS_NO_LL);
        } else {
            sb.append(llConnected ? STATUS_CONNECTED : STATUS_DISCONNECTED);
        }
        sb.append(SEP_PIPE);
        appendFixedDouble(sb, llFps, ONE_DEC);
        sb.append(UNIT_FPS);
        sb.append(SEP_PIPE);
        sb.append(sbLlPipeline);
        sb.append(SEP_PIPE);
        appendFixedDouble(sb, llTempC, ONE_DEC);
        sb.append(UNIT_DEG_C);
    }

    private void formatLlOpsInto(StringBuilder sb) {
        sb.setLength(ZERO_INT);
        sb.append(PREFIX_SNAP);
        sb.append(snapshotStatus);
        sb.append(PREFIX_UP);
        sb.append(uploadStatus);
    }

    private void formatLlAimInto(StringBuilder sb) {
        sb.setLength(ZERO_INT);
        appendFixedDouble(sb, liveLimelightPwm, THREE_DEC);
        sb.append(SEP_PIPE);
        appendFixedDouble(sb, livePitchDeg, TWO_DEC);
        sb.append(UNIT_DEG);
    }

    private void formatColorHsInto(StringBuilder sb, double hueDeg, double sat) {
        sb.setLength(ZERO_INT);
        sb.append(PREFIX_H);
        appendFixedDouble(sb, hueDeg, ONE_DEC);
        sb.append(PREFIX_DEG_S);
        appendFixedDouble(sb, sat, TWO_DEC);
    }

    private void formatPpRawEncInto(StringBuilder sb) {
        sb.setLength(ZERO_INT);
        sb.append(ENC_X_PREFIX);
        appendSignedLong(sb, currentEncoderX);
        sb.append(ENC_Y_PREFIX);
        appendSignedLong(sb, currentEncoderY);
        sb.append(ENC_H_PREFIX);
        appendFixedDouble(sb, Math.toDegrees(currentUnwrappedHeadingRad), ONE_DEC);
        sb.append(UNIT_DEG);
    }

    private void formatServoPoseInto(StringBuilder sb, double normPos, double physDeg) {
        double us = SERVO_PWM_MIN_US
                + SERVO_PWM_SPAN_US * MathUtil.clamp(normPos, ZERO_DOUBLE, ONE_DOUBLE);
        sb.setLength(ZERO_INT);
        appendFixedDouble(sb, normPos, THREE_DEC);
        sb.append(SEP_PIPE);
        appendFixedDouble(sb, us, ZERO_DEC);
        sb.append(UNIT_US_PIPE);
        appendFixedDouble(sb, physDeg, ONE_DEC);
        sb.append(UNIT_DEG);
    }

    private void formatPairInto(StringBuilder sb, double a, double b, int decimals) {
        sb.setLength(ZERO_INT);
        sb.append(LPAREN);
        appendFixedDouble(sb, a, decimals);
        sb.append(COMMA_SPACE);
        appendFixedDouble(sb, b, decimals);
        sb.append(RPAREN);
    }

    private void formatSlashPairInto(StringBuilder sb, double a, double b, int decimals) {
        sb.setLength(ZERO_INT);
        appendFixedDouble(sb, a, decimals);
        sb.append(SLASH_SEP);
        appendFixedDouble(sb, b, decimals);
    }

    private void formatTripleInto(StringBuilder sb, double a, double b, double c, int decimals) {
        sb.setLength(ZERO_INT);
        sb.append(LPAREN);
        appendFixedDouble(sb, a, decimals);
        sb.append(COMMA_SPACE);
        appendFixedDouble(sb, b, decimals);
        sb.append(COMMA_SPACE);
        appendFixedDouble(sb, c, decimals);
        sb.append(RPAREN);
    }

    private void formatHsvTupleInto(
            StringBuilder sb,
            double hMin,
            double hMax,
            double sMin,
            double vMin) {
        sb.setLength(ZERO_INT);
        sb.append(HSV_PREFIX);
        appendFixedDouble(sb, hMin, ONE_DEC);
        sb.append(HSV_DOTS);
        appendFixedDouble(sb, hMax, ONE_DEC);
        sb.append(HSV_MID);
        appendFixedDouble(sb, sMin, ZERO_DEC);
        sb.append(HSV_V_PREFIX);
        appendFixedDouble(sb, vMin, ZERO_DEC);
    }

    private void formatDriveWheelInto(
            StringBuilder sb,
            double raw,
            double budgeted,
            double amps,
            double rpm) {
        sb.setLength(ZERO_INT);
        appendFixedDouble(sb, raw, TWO_DEC);
        sb.append(SEP_PIPE);
        appendFixedDouble(sb, budgeted, TWO_DEC);
        sb.append(SEP_PIPE);
        appendFixedDouble(sb, amps, TWO_DEC);
        sb.append(UNIT_AMPS_PIPE);
        appendFixedDouble(sb, rpm, ZERO_DEC);
    }

    private void formatYawCalInto(StringBuilder sb) {
        ImuYawScalarCalibrator.YawScalarResult r = imuYawScalarCalibrator.getResult();
        sb.setLength(ZERO_INT);
        sb.append(PREFIX_N_EQ);
        appendSignedLong(sb, yawTargetRevolutions);
        sb.append(SPACE_CHAR);
        sb.append(yawScalarRecording ? STATUS_ACTIVE : (imuRockRunning ? STATUS_ROCK : STATUS_IDLE));
        sb.append(PREFIX_OPT);
        appendSignedLong(sb, r.opticalCrossingCount);
        sb.append(SLASH_CHAR);
        appendSignedLong(sb, r.opticalFullRevolutions);
        sb.append(PREFIX_SC);
        appendFixedDouble(sb, r.combinedScalar, FOUR_DEC);
        sb.append(PREFIX_ASYM);
        appendFixedDouble(sb, r.asymmetryFraction * PERCENT_SCALE, TWO_DEC);
        sb.append(PREFIX_TILT);
        appendFixedDouble(sb, r.estimatedTiltDeg, TWO_DEC);
        sb.append(SPACE_CHAR);
        sb.append(r.scalarPassed ? STATUS_PASS : STATUS_WAIT);
    }

    private void formatWallCalInto(StringBuilder sb) {
        OdometryScaleAndSkewSolver.ScaleAndSkewResult r = odometryScaleAndSkewSolver.getResult();
        sb.setLength(ZERO_INT);
        sb.append(wallRailStrafeAxis ? STATUS_STR : STATUS_FWD);
        if (wallRailRecording) {
            sb.append(SPACE_CHAR);
            sb.append(STATUS_ACTIVE);
        }
        sb.append(PREFIX_REF);
        appendFixedDouble(sb, wallRailRefDistMm, ONE_DEC);
        sb.append(PREFIX_RUNS);
        appendSignedLong(sb, odometryScaleAndSkewSolver.getForwardWallRunCount());
        sb.append(SLASH_CHAR);
        appendSignedLong(sb, odometryScaleAndSkewSolver.getStrafeWallRunCount());
        sb.append(PREFIX_KXY);
        appendFixedDouble(sb, r.ticksPerMmX, THREE_DEC);
        sb.append(SLASH_CHAR);
        appendFixedDouble(sb, r.ticksPerMmY, THREE_DEC);
        sb.append(PREFIX_SKEW);
        appendFixedDouble(sb, Math.toDegrees(r.fwdSkewRad), TWO_DEC);
        sb.append(SLASH_CHAR);
        appendFixedDouble(sb, Math.toDegrees(r.strSkewRad), TWO_DEC);
        sb.append(SPACE_CHAR);
        sb.append(r.faultCode.name());
        sb.append(SPACE_CHAR);
        sb.append(r.passed ? STATUS_PASS : STATUS_WAIT);
    }

    private void formatDriftSpinInto(StringBuilder sb) {
        DriftCompensatedSpinSolver.SpinFitResult single = driftSpinSolver.getSingleDirectionResult();
        DriftCompensatedSpinSolver.BidirectionalSpinResult bi =
                driftSpinSolver.getBidirectionalResult();
        sb.setLength(ZERO_INT);
        sb.append(PREFIX_S_STATE);
        sb.append(single.passed ? STATUS_PASS : STATUS_WAIT);
        sb.append(PREFIX_BI_STATE);
        sb.append(bi.passed ? STATUS_PASS : STATUS_WAIT);
        sb.append(PREFIX_RMS);
        appendFixedDouble(sb, single.rmsResidualMm, TWO_DEC);
        sb.append(PREFIX_SPR);
        appendFixedDouble(sb, bi.maxDirectionSpreadMm, TWO_DEC);
        sb.append(PREFIX_CREEP);
        appendFixedDouble(sb, bi.creepCxMmPerRad, TWO_DEC);
        sb.append(SLASH_CHAR);
        appendFixedDouble(sb, bi.creepCyMmPerRad, TWO_DEC);
    }

    private void formatCorOriginInto(StringBuilder sb) {
        OriginReconciliationSolver.Result r = originReconciliationSolver.getResult();
        int count = corFiducialMode
                ? originReconciliationSolver.getFiducialSampleCount()
                : originReconciliationSolver.getCornerStopCount();
        sb.setLength(ZERO_INT);
        sb.append(corFiducialMode ? STATUS_FID : STATUS_CORNER);
        if (corFiducialRecording) {
            sb.append(SPACE_CHAR);
            sb.append(STATUS_ACTIVE);
        }
        sb.append(PREFIX_N_SPACE);
        appendSignedLong(sb, count);
        sb.append(PREFIX_DXDY);
        appendFixedDouble(sb, r.dxCorMm, TWO_DEC);
        sb.append(SLASH_CHAR);
        appendFixedDouble(sb, r.dyCorMm, TWO_DEC);
        sb.append(PREFIX_RMS);
        appendFixedDouble(sb, r.rmsResidualMm, TWO_DEC);
        sb.append(PREFIX_CLS);
        appendFixedDouble(sb, r.closureErrorMm, TWO_DEC);
        sb.append(SPACE_CHAR);
        sb.append(r.passed ? STATUS_PASS : STATUS_WAIT);
    }

    private void formatCamArcInto(StringBuilder sb) {
        KinematicArcCameraSolver.ArcCameraResult r = kinematicArcCameraSolver.getResult();
        sb.setLength(ZERO_INT);
        sb.append(PREFIX_N_EQ);
        appendSignedLong(sb, kinematicArcCameraSolver.getObservationCount());
        sb.append(PREFIX_SC_EQ);
        appendFixedDouble(sb, r.tagSizeScaleRatio, THREE_DEC);
        sb.append(SLASH_CHAR);
        appendFixedDouble(sb, TAG_SIZE_MM, TWO_DEC);
        sb.append(UNIT_MM_SLASH);
        sb.append(PREFIX_R2_EQ);
        appendFixedDouble(sb, r.pitchR2, FOUR_DEC);
        sb.append(PREFIX_H_PAREN);
        appendFixedDouble(sb, r.xHingeM, THREE_DEC);
        sb.append(COMMA_SPACE);
        appendFixedDouble(sb, r.zHingeM, THREE_DEC);
        sb.append(PREFIX_L_PAREN);
        appendFixedDouble(sb, r.leverXM, THREE_DEC);
        sb.append(COMMA_SPACE);
        appendFixedDouble(sb, r.leverZM, THREE_DEC);
        sb.append(PREFIX_UP_PAREN);
        appendFixedDouble(sb, r.aprilTagXCamM, THREE_DEC);
        sb.append(COMMA_SPACE);
        appendFixedDouble(sb, r.aprilTagZCamM, THREE_DEC);
        sb.append(PREFIX_DN_PAREN);
        appendFixedDouble(sb, r.floorXCamM, THREE_DEC);
        sb.append(COMMA_SPACE);
        appendFixedDouble(sb, r.floorZCamM, THREE_DEC);
        sb.append(RPAREN);
        sb.append(SPACE_CHAR);
        sb.append(lastCamScaleGateFailed
                ? STATUS_SCALE_ERR
                : (r.passed ? STATUS_PASS : STATUS_WAIT));
    }

    private void formatTurretAimCalInto(StringBuilder sb) {
        TurretAimCalibrator.TurretCalibrationResult r = turretAimCalibrator.getResult();
        sb.setLength(ZERO_INT);
        sb.append(PREFIX_N_EQ);
        appendSignedLong(sb, turretAimCalibrator.getObservationCount());
        sb.append(PREFIX_D_EQ);
        appendFixedDouble(sb, turretAimMarkerDistM, TWO_DEC);
        sb.append(PREFIX_SIGN_EQ);
        appendSignedLong(sb, lastTurretJogApproachSign);
        sb.append(PREFIX_C_EQ);
        appendFixedDouble(sb, r.centerPwm, FOUR_DEC);
        sb.append(PREFIX_K_EQ);
        appendFixedDouble(sb, r.effectiveRadPerPwm, THREE_DEC);
        sb.append(PREFIX_GR_EQ);
        appendFixedDouble(sb, r.measuredGearRatio, THREE_DEC);
        sb.append(PREFIX_P_PAREN);
        appendFixedDouble(sb, r.turretOffsetXMeters, THREE_DEC);
        sb.append(COMMA_SPACE);
        appendFixedDouble(sb, r.turretOffsetYMeters, THREE_DEC);
        sb.append(PREFIX_BL_EQ);
        appendFixedDouble(sb, r.fullBacklashDeg, TWO_DEC);
        sb.append(UNIT_DEG_R2);
        appendFixedDouble(sb, r.r2Fit, FOUR_DEC);
        sb.append(SPACE_CHAR);
        sb.append(r.valid ? STATUS_PASS : STATUS_WAIT);
    }

    private void formatSotmStrafeInto(StringBuilder sb) {
        DynamicSotmCalibrator.StrafeTofResult r = dynamicSotmCalibrator.getStrafeResult();
        sb.setLength(ZERO_INT);
        sb.append(PREFIX_N_EQ);
        appendSignedLong(sb, dynamicSotmCalibrator.getStrafeShotCount());
        sb.append(PREFIX_MISS_EQ);
        appendFixedDouble(sb, sotmPendingMissM, TWO_DEC);
        sb.append(PREFIX_VY_EQ);
        appendFixedDouble(sb, liveTargetLateralVyMps, TWO_DEC);
        sb.append(PREFIX_TEFF_EQ);
        appendFixedDouble(sb, r.solvedTeffSec, THREE_DEC);
        sb.append(PREFIX_DT_EQ);
        appendFixedDouble(sb, r.deltaTeffSec, THREE_DEC);
        sb.append(UNIT_S_RMS);
        appendFixedDouble(sb, r.rmsMissMeters, THREE_DEC);
        sb.append(UNIT_M_SPACE);
        sb.append(r.passed ? STATUS_PASS : STATUS_WAIT);
    }

    private void formatSotmRadialInto(StringBuilder sb) {
        DynamicSotmCalibrator.RadialDiagnosticResult r = dynamicSotmCalibrator.getRadialResult();
        sb.setLength(ZERO_INT);
        sb.append(PREFIX_N_EQ);
        appendSignedLong(sb, dynamicSotmCalibrator.getRadialShotCount());
        sb.append(PREFIX_MISS_EQ);
        appendFixedDouble(sb, sotmPendingMissM, TWO_DEC);
        sb.append(PREFIX_VX_EQ);
        appendFixedDouble(sb, liveTargetRadialVxMps, TWO_DEC);
        sb.append(PREFIX_L_EQ);
        appendFixedDouble(sb, r.lipschitzConstant, THREE_DEC);
        sb.append(PREFIX_DTRAD_EQ);
        appendFixedDouble(sb, r.deltaTradSec, THREE_DEC);
        sb.append(PREFIX_TAUH_EQ);
        appendFixedDouble(sb, r.recommendedHoodLeadTauSec, THREE_DEC);
        sb.append(SPACE_CHAR);
        sb.append(r.classification.name());
        sb.append(SPACE_CHAR);
        sb.append(r.passed ? STATUS_PASS : STATUS_WAIT);
    }

    private void formatSotmSpinInto(StringBuilder sb) {
        DynamicSotmCalibrator.SpinLatencyResult r = dynamicSotmCalibrator.getSpinResult();
        sb.setLength(ZERO_INT);
        sb.append(PREFIX_N_EQ);
        appendSignedLong(sb, dynamicSotmCalibrator.getSpinShotCount());
        sb.append(PREFIX_MISS_EQ);
        appendFixedDouble(sb, sotmPendingMissM, TWO_DEC);
        sb.append(PREFIX_OMEGA_EQ);
        appendFixedDouble(sb, liveChassisOmegaRadPerSec, TWO_DEC);
        sb.append(PREFIX_TAU_EQ);
        appendFixedDouble(sb, r.solvedTauSec * MS_PER_SEC, ONE_DEC);
        sb.append(PREFIX_DTAU_EQ);
        appendFixedDouble(sb, r.deltaTauSec * MS_PER_SEC, ONE_DEC);
        sb.append(PREFIX_BL_MS);
        appendFixedDouble(sb, r.residualFullBacklashDeg, TWO_DEC);
        sb.append(UNIT_DEG_RMS);
        appendFixedDouble(sb, r.rmsMissMeters, THREE_DEC);
        sb.append(UNIT_M_SPACE);
        sb.append(r.passed ? STATUS_PASS : STATUS_WAIT);
    }

    private void appendUnsignedLong(StringBuilder sb, long value) {
        if (value == ZERO_LONG) {
            sb.append(DIGIT_ZERO_CHAR);
            return;
        }
        int pos = scratchDigits.length;
        long v = value;
        while (v > ZERO_LONG && pos > ZERO_INT) {
            long q = v / TEN_LONG;
            int digit = (int) (v - q * TEN_LONG);
            scratchDigits[--pos] = (char) (DIGIT_ZERO_CHAR + digit);
            v = q;
        }
        sb.append(scratchDigits, pos, scratchDigits.length - pos);
    }

    private void appendSignedLong(StringBuilder sb, long value) {
        if (value == Long.MIN_VALUE) {
            sb.append(LONG_MIN_STR);
            return;
        }
        if (value < ZERO_LONG) {
            sb.append(MINUS_CHAR);
            appendUnsignedLong(sb, -value);
        } else {
            appendUnsignedLong(sb, value);
        }
    }

    private void appendFixedDouble(StringBuilder sb, double value, int decimals) {
        if (Double.isNaN(value)) {
            sb.append(NAN_STR);
            return;
        }
        if (Double.isInfinite(value)) {
            sb.append((value < ZERO_DOUBLE) ? NEG_INF_STR : POS_INF_STR);
            return;
        }
        int safeDecimals = (decimals < ZERO_DEC)
                ? ZERO_DEC
                : ((decimals > MAX_FORMAT_DECIMALS) ? MAX_FORMAT_DECIMALS : decimals);
        long scale = POW10_TABLE[safeDecimals];
        boolean neg = value < ZERO_DOUBLE;
        double absVal = neg ? -value : value;
        if (absVal > (double) (Long.MAX_VALUE / scale - ONE_LONG)) {
            sb.append(neg ? NEG_OVR_STR : POS_OVR_STR);
            return;
        }
        long scaled = Math.round(absVal * scale);
        if (neg && scaled > ZERO_LONG) {
            sb.append(MINUS_CHAR);
        }
        long intPart = scaled / scale;
        long fracPart = scaled - intPart * scale;
        appendUnsignedLong(sb, intPart);
        if (safeDecimals > ZERO_DEC) {
            sb.append(DOT_CHAR);
            long padCheck = scale / TEN_LONG;
            while (padCheck > ONE_LONG && fracPart < padCheck) {
                sb.append(DIGIT_ZERO_CHAR);
                padCheck /= TEN_LONG;
            }
            appendUnsignedLong(sb, fracPart);
        }
    }

    public boolean saveCalibrationDump() {
        if (snapshot == null) {
            lastSaveSucceeded = false;
            return false;
        }
        snapshot.liveTurretPwm = liveTurretPwm;
        snapshot.liveHoodPwm = liveHoodPwm;
        snapshot.liveLimelightPwm = liveLimelightPwm;
        snapshot.livePlowPwm = livePlowPwm;
        snapshot.batteryVoltage = powerBudgeter.getCurrentBatteryVoltage();
        snapshot.sanitize();
        lastSaveSucceeded = CalibrationDumpWriter.writeToFile(dumpFile, snapshot);
        String fwdDir = snapshot.pinpointForwardReversed ? STATUS_REV : STATUS_FWD;
        String strDir = snapshot.pinpointStrafeReversed ? STATUS_REV : STATUS_FWD;
        lastDumpSummary = String.format(
                java.util.Locale.US,
                "PP=(%.2f,%.2f,%s,%s) Plow=(%.4f/%.4f) Tur=%.4f Hood=[%.3f,%.3f] Cam=(%.4f,%.4f) LL=(%.4f/%.4f) HSV=[%.1f..%.1f,%.0f,%.0f]",
                snapshot.pinpointForwardOffsetMm,
                snapshot.pinpointStrafeOffsetMm,
                fwdDir,
                strDir,
                snapshot.plowLiftedPos,
                snapshot.plowDeployedPos,
                snapshot.turretCenterPwm,
                snapshot.hoodMinClamp,
                snapshot.hoodMaxClamp,
                snapshot.camOffsetXM,
                snapshot.camHeightM,
                snapshot.limelightAprilTagServoPos,
                snapshot.limelightPollenServoPos,
                snapshot.pollenHMin,
                snapshot.pollenHMax,
                snapshot.pollenSMin,
                snapshot.pollenVMin);
        return lastSaveSucceeded;
    }

    private static double computeServoStepDelta(
            boolean upRising,
            boolean downRising,
            boolean leftRising,
            boolean rightRising) {
        double delta = ZERO_DOUBLE;
        if (upRising) {
            delta += COARSE_SERVO_STEP;
        }
        if (downRising) {
            delta -= COARSE_SERVO_STEP;
        }
        if (rightRising) {
            delta += FINE_SERVO_STEP;
        }
        if (leftRising) {
            delta -= FINE_SERVO_STEP;
        }
        return delta;
    }

    private static double clampHoodSafe(double value) {
        return MathUtil.clamp(value, TurretConfig.HOOD_MIN_CLAMP, TurretConfig.HOOD_MAX_CLAMP);
    }

    private static double ticksToMm(int deltaTicks) {
        return deltaTicks / SensorConfig.PINPOINT_FOUR_BAR_TICKS_PER_MM;
    }

    private static double ticksToMeters(int deltaTicks) {
        return ticksToMm(deltaTicks) / ChassisConfig.MM_PER_METER;
    }

    private static void clearBuffer(double[] buf, int length) {
        for (int i = ZERO_INT; i < length; i++) {
            buf[i] = ZERO_DOUBLE;
        }
    }

    private void resetButtonEdgeMemory() {
        prevL1 = false;
        prevR1 = false;
        prevOptions = false;
        prevCross = false;
        prevCircle = false;
        prevSquare = false;
        prevTriangle = false;
        prevShare = false;
        prevDpadUp = false;
        prevDpadDown = false;
        prevDpadLeft = false;
        prevDpadRight = false;
        prevL2Pressed = false;
        prevR2Pressed = false;
    }

    public void setDumpFileForTest(File file) {
        if (file != null) {
            this.dumpFile = file;
        }
    }

    public void setGamepadForTest(Gamepad testGamepad) {
        this.gamepad1 = testGamepad;
    }

    public void setGamepad2ForTest(Gamepad testGamepad2) {
        this.gamepad2 = testGamepad2;
    }

    public void setPinpointProbeForTest(PinpointProbe probe) {
        this.injectedPinpointProbe = probe;
        this.pinpointProbe = probe;
    }

    public void setAprilTagProbeForTest(AprilTagExtrinsicProbe probe) {
        this.injectedAprilTagProbe = probe;
        this.aprilTagProbe = probe;
    }

    public void setColorProbeForTest(IntakeTransferSubsystem.ColorProximityProbe probe) {
        this.injectedColorProbe = probe;
        this.colorProbe = probe;
    }

    public void setVisionForTest(VisionSubsystem testVision) {
        this.injectedVision = testVision;
        this.vision = testVision;
        if (testVision != null && testVision.getLimelightServo() != null) {
            this.limelightServo = testVision.getLimelightServo();
        }
    }

    public void setMotorsForTest(
            DcMotorEx fl,
            DcMotorEx fr,
            DcMotorEx bl,
            DcMotorEx br,
            DcMotorEx transfer,
            DcMotorEx outtake,
            DcMotorEx leftFly,
            DcMotorEx rightFly) {
        this.injectedFlMotor = fl;
        this.injectedFrMotor = fr;
        this.injectedBlMotor = bl;
        this.injectedBrMotor = br;
        this.injectedTransferMotor = transfer;
        this.injectedOuttakeMotor = outtake;
        this.injectedLeftFlywheel = leftFly;
        this.injectedRightFlywheel = rightFly;
        this.motorsInjected = true;
        if (isInitialized()) {
            applyInjectedMotorsIfAny();
            buildAndConfigureMotorWrappers();
        }
    }

    public InspectorPage getActivePage() {
        return activePage;
    }

    public void setActivePage(InspectorPage page) {
        setActivePageInternal(page, DEFAULT_DT_SEC);
    }

    public ServoTarget getSelectedServo() {
        return selectedServo;
    }

    public void setSelectedServo(ServoTarget target) {
        if (target != null) {
            ServoTarget prev = this.selectedServo;
            this.selectedServo = target;
            handleServoSelectionTransition(prev, target);
        }
    }

    public MotorTarget getSelectedMotor() {
        return selectedMotor;
    }

    public void setSelectedMotor(MotorTarget target) {
        if (target != null) {
            this.selectedMotor = target;
            page2FeedSpinElapsedSec = ZERO_DOUBLE;
            page2SpeedLatched = false;
            page2NominalRpmAchieved = false;
            stopAllMotors(DEFAULT_DT_SEC);
        }
    }

    public PinpointStep getPinpointStep() {
        return pinpointStep;
    }

    public void setPinpointStep(PinpointStep step) {
        if (step == null) {
            return;
        }
        imuAuditRunning = false;
        imuRockRunning = false;
        spinRecording = false;
        yawScalarRecording = false;
        wallRailRecording = false;
        corFiducialRecording = false;
        pinpointStep = step;
        if (step == PinpointStep.PUSH_FORWARD_POLARITY
                || step == PinpointStep.PUSH_LEFT_POLARITY
                || step == PinpointStep.SPIN_TO_SOLVE_OFFSETS
                || step == PinpointStep.YAW_SCALAR_MULTI_TURN
                || step == PinpointStep.WALL_RAIL_SCALE_AND_SKEW
                || step == PinpointStep.CORNER_4_HEADING_COR) {
            capturePinpointBaseline();
            if (step == PinpointStep.CORNER_4_HEADING_COR) {
                corOdomSeeded = false;
            }
        }
    }

    public int getLutKnotIndex() {
        return lutKnotIndex;
    }

    public void setLutKnotIndex(int index) {
        if (index >= ZERO_INT && index < TurretConfig.LUT_KNOT_COUNT) {
            lutKnotIndex = index;
        }
    }

    public LutField getLutField() {
        return lutField;
    }

    public void setLutField(LutField field) {
        if (field != null) {
            lutField = field;
        }
    }

    public CalibrationDumpWriter.Snapshot getSnapshot() {
        return snapshot;
    }

    public DeadWheelSpinCalibrator getDeadWheelCalibrator() {
        return deadWheelCalibrator;
    }

    public ImuYawScalarCalibrator getImuYawScalarCalibrator() {
        return imuYawScalarCalibrator;
    }

    public OdometryScaleAndSkewSolver getOdometryScaleAndSkewSolver() {
        return odometryScaleAndSkewSolver;
    }

    public DriftCompensatedSpinSolver getDriftCompensatedSpinSolver() {
        return driftSpinSolver;
    }

    public OriginReconciliationSolver getOriginReconciliationSolver() {
        return originReconciliationSolver;
    }

    public CameraExtrinsicSolver getCameraExtrinsicSolver() {
        return cameraExtrinsicSolver;
    }

    public BallisticProfile getActiveBallisticProfile() {
        return activeBallisticProfile;
    }

    public boolean isLastSaveSucceeded() {
        return lastSaveSucceeded;
    }

    public String getLastColorMessage() {
        return lastColorMessage;
    }

    public CachedMotor getFlMotor() {
        return flMotor;
    }

    public CachedMotor getFrMotor() {
        return frMotor;
    }

    public CachedMotor getBlMotor() {
        return blMotor;
    }

    public CachedMotor getBrMotor() {
        return brMotor;
    }

    public CachedMotor getTransferMotor() {
        return transferMotor;
    }

    public CachedMotor getOuttakeMotor() {
        return outtakeMotor;
    }

    public CachedMotor getLeftFlywheel() {
        return leftFlywheel;
    }

    public CachedMotor getRightFlywheel() {
        return rightFlywheel;
    }

    public CachedServo getTurretServo() {
        return turretServo;
    }

    public CachedServo getHoodServo() {
        return hoodServo;
    }

    public CachedServo getPlowServo() {
        return plowServo;
    }

    public CachedServo getLimelightServo() {
        return limelightServo;
    }

    public VisionSubsystem getVision() {
        return vision;
    }

    public RobotState getRobotState() {
        return robotState;
    }

    public LynxHubManager getHubManager() {
        return hubManager;
    }

    public PowerBudgeter getPowerBudgeter() {
        return powerBudgeter;
    }

    public String getMissingHardwareSummary() {
        return missingHardwareSummary;
    }

    public double getLiveLimelightPwm() {
        return liveLimelightPwm;
    }

    public void setLiveLimelightPwm(double pwm) {
        if (Double.isFinite(pwm)) {
            liveLimelightPwm = MathUtil.clamp(
                    pwm,
                    SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                    SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
            livePitchDeg = SensorConfig.servoNormalizedToPitchDeg(liveLimelightPwm);
        }
    }

    public double getLivePitchDeg() {
        return livePitchDeg;
    }

    public double getDesiredTagDistM() {
        return desiredTagDistM;
    }

    public void setDesiredTagDistM(double distM) {
        if (Double.isFinite(distM)) {
            desiredTagDistM = MathUtil.clamp(distM, MIN_TAG_DIST_M, MAX_LUT_DISTANCE_M);
        }
    }

    public double getRefTagHeightZM() {
        return refTagHeightZM;
    }

    public void setRefTagHeightZM(double zMeters) {
        if (Double.isFinite(zMeters)) {
            refTagHeightZM = zMeters;
        }
    }

    public double getLiveZCamM() {
        return liveZCamM;
    }

    public double getLiveXCamM() {
        return liveXCamM;
    }

    public boolean isLiveTagSeen() {
        return liveTagSeen;
    }

    public int getLiveTagCount() {
        return liveTagCount;
    }

    public int getLiveBestTagId() {
        return liveBestTagId;
    }

    public boolean isLiveTagLocked() {
        return liveTagLocked;
    }

    public double getLiveTagDistM() {
        return liveTagDistM;
    }

    public double getLiveTagTxDeg() {
        return liveTagTxDeg;
    }

    public double getLiveTagTyDeg() {
        return liveTagTyDeg;
    }

    public double getLiveTagYawDeg() {
        return liveTagYawDeg;
    }

    public boolean isUseBudgeterOutput() {
        return useBudgeterOutput;
    }

    public void setUseBudgeterOutput(boolean useBudgeterOutput) {
        this.useBudgeterOutput = useBudgeterOutput;
    }

    public double getLastRawMotorPower() {
        return lastRawMotorPower;
    }

    public double getLastBudgetedMotorPower() {
        return lastBudgetedMotorPower;
    }

    public double getLastMotorAmps() {
        return lastMotorAmps;
    }

    public double getLastMotorRpm() {
        return lastMotorRpm;
    }

    public boolean isTurretLiveAim() {
        return turretLiveAim;
    }

    public void setTurretLiveAim(boolean turretLiveAim) {
        this.turretLiveAim = turretLiveAim;
    }

    public boolean isUnderHiveCanopy() {
        return underHiveCanopy;
    }

    public double getLiveDistToHiveM() {
        return liveDistToHiveM;
    }

    public boolean isImuAuditRunning() {
        return imuAuditRunning;
    }

    public boolean isImuAuditPassed() {
        return imuAuditPassed;
    }

    public double getImuTotalDriftRad() {
        return imuTotalDriftRad;
    }

    public double getImuRmsNoiseRad() {
        return imuRmsNoiseRad;
    }

    public boolean isSpinRecording() {
        return spinRecording;
    }

    public boolean isImuRockRunning() {
        return imuRockRunning;
    }

    public boolean isYawScalarRecording() {
        return yawScalarRecording;
    }

    public int getYawTargetRevolutions() {
        return yawTargetRevolutions;
    }

    public void setYawTargetRevolutions(int revolutions) {
        yawTargetRevolutions = Math.max(
                ImuYawScalarCalibrator.MIN_REVOLUTIONS,
                Math.min(MAX_YAW_REVOLUTIONS, revolutions));
    }

    public boolean isWallRailRecording() {
        return wallRailRecording;
    }

    public boolean isWallRailStrafeAxis() {
        return wallRailStrafeAxis;
    }

    public double getWallRailRefDistMm() {
        return wallRailRefDistMm;
    }

    public void setWallRailRefDistMm(double distMm) {
        if (Double.isFinite(distMm)) {
            wallRailRefDistMm = MathUtil.clamp(
                    distMm,
                    OdometryScaleAndSkewSolver.MIN_WALL_RUN_DISTANCE_MM,
                    MAX_WALL_RAIL_DIST_MM);
        }
    }

    public boolean isCorFiducialMode() {
        return corFiducialMode;
    }

    public boolean isCorFiducialRecording() {
        return corFiducialRecording;
    }

    public boolean isCorOdomSeeded() {
        return corOdomSeeded;
    }

    public double getStage3YFwdRotMm() {
        return stage3YFwdRotMm;
    }

    public double getStage3XStrRotMm() {
        return stage3XStrRotMm;
    }

    public double getLastColorDistMm() {
        return lastColorDistMm;
    }

    public double getLastColorHueDeg() {
        return lastColorHueDeg;
    }

    public double getLastColorSat() {
        return lastColorSat;
    }

    public long getColorVerifyPollCount() {
        return colorVerifyPollCount;
    }

    public String getSnapshotStatus() {
        return snapshotStatus;
    }

    public String getUploadStatus() {
        return uploadStatus;
    }

    public boolean isFlywheelReady() {
        return flywheelReady;
    }

    public boolean isFlywheelPolarityWarn() {
        return flywheelPolarityWarn;
    }

    public boolean isDrivePortSwapActive() {
        return ChassisConfig.SWAP_FRONT_BACK_DRIVE_PORTS;
    }

    public String getPage4FeedGateStatus() {
        return page4FeedGateStatus;
    }

    public String getPinpointI2cHealth() {
        return pinpointI2cHealth;
    }

    public int getPinpointDeviceId() {
        return pinpointDeviceId;
    }

    public int getCurrentEncoderX() {
        return currentEncoderX;
    }

    public int getCurrentEncoderY() {
        return currentEncoderY;
    }

    public double getCurrentHeadingDeg() {
        return Math.toDegrees(currentUnwrappedHeadingRad);
    }

    public String getColorI2cHealth() {
        return colorI2cHealth;
    }

    public String getLastDumpSummary() {
        return lastDumpSummary;
    }

    public KinematicArcCameraSolver getKinematicArcCameraSolver() {
        return kinematicArcCameraSolver;
    }

    public boolean isArcSolveLeverArm() {
        return arcSolveLeverArm;
    }

    public void setArcSolveLeverArm(boolean solveLeverArm) {
        this.arcSolveLeverArm = solveLeverArm;
        kinematicArcCameraSolver.configure(
                kinematicArcCameraSolver.getAnchorPwm(),
                SensorConfig.LIMELIGHT_LEVER_X_M,
                SensorConfig.LIMELIGHT_LEVER_Z_M,
                this.arcSolveLeverArm);
    }

    public boolean isCameraTagScaleRatioValid() {
        KinematicArcCameraSolver.ArcCameraResult res = kinematicArcCameraSolver.getResult();
        return !lastCamScaleGateFailed
                && res.observationCount >= KinematicArcCameraSolver.MIN_OBS
                && Double.isFinite(res.tagSizeScaleRatio)
                && Math.abs(res.tagSizeScaleRatio - ONE_DOUBLE)
                        <= KinematicArcCameraSolver.MAX_SCALE_RATIO_ERR;
    }

    public boolean isLastCamScaleGateFailed() {
        return lastCamScaleGateFailed;
    }

    public double getCommittedFloorCamOffsetXM() {
        return committedFloorCamOffsetXM;
    }

    public double getCommittedFloorCamHeightM() {
        return committedFloorCamHeightM;
    }

    public double getCommittedHingeXM() {
        return committedHingeXM;
    }

    public double getCommittedHingeZM() {
        return committedHingeZM;
    }

    public double getCommittedLeverXM() {
        return committedLeverXM;
    }

    public double getCommittedLeverZM() {
        return committedLeverZM;
    }

    public double getCommittedArcAnchorDatumPitchDeg() {
        return committedArcAnchorDatumPitchDeg;
    }

    public double getCommittedArcPitchSlopeDegPerPwm() {
        return committedArcPitchSlopeDegPerPwm;
    }

    public Page4Mode getPage4Mode() {
        return page4Mode;
    }

    public void setPage4Mode(Page4Mode mode) {
        if (mode != null) {
            this.page4Mode = mode;
            stopAllMotors(DEFAULT_DT_SEC);
            this.sotmLaunchLatched = false;
        }
    }

    public TurretAimCalibrator getTurretAimCalibrator() {
        return turretAimCalibrator;
    }

    public DynamicSotmCalibrator getDynamicSotmCalibrator() {
        return dynamicSotmCalibrator;
    }

    public SotmSolver getSotmSolver() {
        return sotmSolver;
    }

    public double getTurretAimMarkerDistM() {
        return turretAimMarkerDistM;
    }

    public void setTurretAimMarkerDistM(double distM) {
        if (Double.isFinite(distM)) {
            turretAimMarkerDistM = MathUtil.clamp(distM, MIN_TAG_DIST_M, MAX_LUT_DISTANCE_M);
        }
    }

    public int getLastTurretJogApproachSign() {
        return lastTurretJogApproachSign;
    }

    public double getSotmPendingMissM() {
        return sotmPendingMissM;
    }

    public void setSotmPendingMissM(double missM) {
        if (Double.isFinite(missM)) {
            sotmPendingMissM = MathUtil.clamp(missM, -SOTM_MISS_MAX_ABS_M, SOTM_MISS_MAX_ABS_M);
        }
    }

    public boolean isLastSotmShotAccepted() {
        return lastSotmShotAccepted;
    }

    public boolean isSotmLaunchLatched() {
        return sotmLaunchLatched;
    }

    public boolean recordTurretAimObservation(
            double robotHeadingRad,
            double servoPwmNormalized,
            double targetDistanceMeters,
            int approachDirectionSign) {
        return turretAimCalibrator.recordObservation(
                robotHeadingRad,
                servoPwmNormalized,
                targetDistanceMeters,
                approachDirectionSign);
    }

    public TurretAimCalibrator.TurretCalibrationResult solveAndCommitTurretAim() {
        TurretAimCalibrator.TurretCalibrationResult res = turretAimCalibrator.solve();
        if (res.valid) {
            snapshot.turretCenterPwm = MathUtil.clamp(
                    res.centerPwm,
                    TURRET_CENTER_MIN_PWM,
                    TURRET_CENTER_MAX_PWM);
            snapshot.turretGearRatio = res.measuredGearRatio;
            committedTurretPivotXM = res.turretOffsetXMeters;
            committedTurretPivotYM = res.turretOffsetYMeters;
            committedTurretRadPerPwm = res.effectiveRadPerPwm;
            committedTurretBacklashHalfRad = res.backlashHalfAngleRad;
            snapshot.turretPivotOffsetXM = committedTurretPivotXM;
            snapshot.turretPivotOffsetYM = committedTurretPivotYM;
            snapshot.turretBacklashHalfRad = committedTurretBacklashHalfRad;
            if (sotmSolver != null) {
                sotmSolver.setCenterPwm(snapshot.turretCenterPwm);
                sotmSolver.setGearReduction(
                        TurretConfig.TURRET_SERVO_MAX_DEG,
                        snapshot.turretGearRatio);
                sotmSolver.setTurretPivotOffset(
                        committedTurretPivotXM,
                        committedTurretPivotYM);
                sotmSolver.setBacklashHalfAngleRad(committedTurretBacklashHalfRad);
            }
        }
        return res;
    }

    public boolean recordSotmStrafeShot(
            double lateralVyMps,
            double omegaRadPerSec,
            double lateralAccelMps2,
            double signedMissLeftMeters) {
        lastSotmShotAccepted = dynamicSotmCalibrator.recordStrafeShot(
                lateralVyMps,
                omegaRadPerSec,
                lateralAccelMps2,
                signedMissLeftMeters);
        return lastSotmShotAccepted;
    }

    public DynamicSotmCalibrator.StrafeTofResult solveAndCommitSotmStrafeTeff() {
        DynamicSotmCalibrator.StrafeTofResult res =
                dynamicSotmCalibrator.solveStrafeTeff(snapshot.lutTofSec[lutKnotIndex]);
        if (res.passed) {
            snapshot.lutTofSec[lutKnotIndex] = MathUtil.clamp(
                    res.solvedTeffSec,
                    BallisticProfile.MIN_TOF_SECONDS,
                    MAX_LUT_TOF_SEC);
            rebuildActiveBallisticProfile();
        }
        return res;
    }

    public boolean recordSotmRadialShot(double radialVxMps, double signedDistanceMissMeters) {
        lastSotmShotAccepted =
                dynamicSotmCalibrator.recordRadialShot(radialVxMps, signedDistanceMissMeters);
        return lastSotmShotAccepted;
    }

    public DynamicSotmCalibrator.RadialDiagnosticResult solveSotmRadialDiagnostic() {
        double maxSlope = ZERO_DOUBLE;
        for (int i = ZERO_INT; i < snapshot.lutDistancesM.length - ONE_INT; i++) {
            double dd = snapshot.lutDistancesM[i + ONE_INT] - snapshot.lutDistancesM[i];
            if (dd > MIN_SAFE_DENOM) {
                double slope = Math.abs(snapshot.lutTofSec[i + ONE_INT] - snapshot.lutTofSec[i]) / dd;
                if (slope > maxSlope) {
                    maxSlope = slope;
                }
            }
        }
        DynamicSotmCalibrator.RadialDiagnosticResult res =
                dynamicSotmCalibrator.solveRadialDiagnostic(
                        ChassisConfig.MAX_FREE_SPEED_M_PER_S,
                        maxSlope);
        if (res.passed) {
            committedRadialHoodLeadTauSec = res.recommendedHoodLeadTauSec;
        }
        return res;
    }

    public boolean recordSotmSpinShot(
            double omegaRadPerSec,
            double losRateRadPerSec,
            double targetDistMeters,
            double turretAngleRad,
            double angularAccelRadPerSec2,
            double signedMissLeftMeters) {
        lastSotmShotAccepted = dynamicSotmCalibrator.recordSpinShot(
                omegaRadPerSec,
                losRateRadPerSec,
                targetDistMeters,
                turretAngleRad,
                angularAccelRadPerSec2,
                signedMissLeftMeters);
        return lastSotmShotAccepted;
    }

    public DynamicSotmCalibrator.SpinLatencyResult solveAndCommitSotmSpinLatency() {
        DynamicSotmCalibrator.SpinLatencyResult res =
                dynamicSotmCalibrator.solveSpinLatency(committedServoPhaseLagSec);
        if (res.passed) {
            committedServoPhaseLagSec = res.solvedTauSec;
            committedResidualBacklashRad = res.residualBacklashRad;
            snapshot.turretServoPhaseLagSec = committedServoPhaseLagSec;
            if (sotmSolver != null) {
                sotmSolver.setServoPhaseLagSec(committedServoPhaseLagSec);
            }
        }
        return res;
    }

    public double getCommittedTurretPivotXM() {
        return committedTurretPivotXM;
    }

    public double getCommittedTurretPivotYM() {
        return committedTurretPivotYM;
    }

    public double getCommittedTurretRadPerPwm() {
        return committedTurretRadPerPwm;
    }

    public double getCommittedTurretBacklashHalfRad() {
        return committedTurretBacklashHalfRad;
    }

    public double getCommittedServoPhaseLagSec() {
        return committedServoPhaseLagSec;
    }

    public double getCommittedResidualBacklashRad() {
        return committedResidualBacklashRad;
    }

    public double getCommittedRadialHoodLeadTauSec() {
        return committedRadialHoodLeadTauSec;
    }
}
