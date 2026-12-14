package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Proxy;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.stream.Stream;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.AutoTrajectories;
import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.MatchSession;
import org.firstinspires.ftc.teamcode.config.SensorConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.BioBuzzAutoEngine;
import org.firstinspires.ftc.teamcode.opmodes.auto.BluePartnerAuto;
import org.firstinspires.ftc.teamcode.opmodes.auto.BlueSoloAuto;
import org.firstinspires.ftc.teamcode.opmodes.auto.RedPartnerAuto;
import org.firstinspires.ftc.teamcode.opmodes.auto.RedSoloAuto;
import org.firstinspires.ftc.teamcode.opmodes.teleop.BioBuzzTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.BioBuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;
import org.kodikas.ftclib.hardware.PowerBudgeter;
import org.kodikas.ftclib.hardware.TelemetryCompact;
import org.kodikas.ftclib.kodipursuit.ArcLengthTable;
import org.kodikas.ftclib.kodipursuit.BezierCurve;
import org.kodikas.ftclib.kodipursuit.KodiPathChain;
import org.kodikas.ftclib.kodipursuit.KodiPathSegment;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Twist2d;
import org.kodikas.ftclib.math.Vec2d;

public final class BioBuzzFullMatchSimulationTest {

    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final int TWO_INT = 2;
    private static final int THREE_INT = 3;
    private static final int FOUR_INT = 4;
    private static final int FIVE_INT = 5;
    private static final int SIX_INT = 6;
    private static final int EIGHT_INT = 8;
    private static final int TWELVE_INT = 12;
    private static final int SIXTEEN_INT = 16;
    private static final int TWENTY_INT = 20;
    private static final int TWENTY_FOUR_INT = 24;
    private static final int FORTY_INT = 40;
    private static final int AUTO_CONSOLE_TELEMETRY_PACKET_COUNT = 300;
    private static final int TELEOP_CONSOLE_TELEMETRY_PACKET_COUNT = 1200;

    private static final long ZERO_LONG = 0L;

    private static final double ZERO_DOUBLE = 0.0;
    private static final double HALF_DOUBLE = 0.5;
    private static final double QUARTER_DOUBLE = 0.25;
    private static final double ONE_DOUBLE = 1.0;
    private static final double NEG_ONE_DOUBLE = -1.0;

    private static final double SIM_LOOP_HZ = 150.0;
    private static final double SIM_DT_SEC = ONE_DOUBLE / SIM_LOOP_HZ;
    private static final double AUTO_DURATION_SEC = 30.0;
    private static final double TELEOP_DURATION_SEC = 120.0;
    private static final double FULL_MATCH_DURATION_SEC = AUTO_DURATION_SEC + TELEOP_DURATION_SEC;
    private static final int AUTO_TOTAL_TICKS = 4500;
    private static final int TELEOP_TOTAL_TICKS = 18000;
    private static final int REPLAY_SAMPLE_STRIDE = 3;

    private static final double BATTERY_START_VOLTAGE_V = 13.4;
    private static final double BATTERY_END_NOMINAL_VOLTAGE_V = 8.35;
    private static final double BATTERY_BROWNOUT_BURST_START_SEC = 144.0;
    private static final double BATTERY_MIN_SAG_VOLTAGE_V = 7.52;
    private static final double BATTERY_INTERNAL_RESISTANCE_DROP_V = 0.24;
    private static final double BATTERY_ASSERT_BELOW_EIGHT_POINT_TWO_V = 8.15;

    private static final double DRIVE_MOTOR_TIME_CONSTANT_SEC = 0.010;
    private static final double FLYWHEEL_MOTOR_TIME_CONSTANT_SEC = 0.045;
    private static final double AIR_DRAG_RATE_PER_SEC = 0.32;
    private static final double PARTNER_SIM_TIP_TIME_SEC = 4.50;
    private static final double GRAVITY_M_PER_S2 = 9.80665;
    private static final double POSE_HANDOFF_EPS_M = 1.0e-6;
    private static final double SERVO_YAW_EPS_RAD = 1.0e-5;
    private static final double MAX_ALLOWED_ESD_GLITCH_POSE_ERROR_M = 0.002;
    private static final double MAX_ALLOWED_AUTO_CROSS_TRACK_ERROR_M = 0.240;

    private static final int NAN_FAULT_INJECTION_TICK = 180;
    private static final int ESD_JUMP_FAULT_INJECTION_TICK = 420;
    private static final double ESD_JUMP_OFFSET_X_M = 0.44;
    private static final double ESD_JUMP_OFFSET_Y_M = 0.33;

    private static final double PLOW_POS_TOLERANCE = 0.02;
    private static final double FLOWER_DISLODGE_RADIUS_M = 0.14;
    private static final double FLOWER_DISLODGE_HEADING_TOL_RAD = 0.25;
    private static final double INTAKE_MOUTH_MIN_DX_M = -0.055;
    private static final double INTAKE_MOUTH_MAX_DX_M = 0.095;
    private static final double INTAKE_MOUTH_HALF_WIDTH_Y_M = 0.128;
    private static final double INTAKE_ACTIVE_MOTOR_THRESHOLD = 0.10;
    private static final double LOADING_ZONE_RELOAD_CLEAR_DIST_M = 0.40;

    private static final double COLOR_DIST_CLEAR_MM = 60.0;
    private static final double COLOR_DIST_BALL_PRESENT_MM = 22.0;
    private static final float POLLEN_YELLOW_R = 0.92f;
    private static final float POLLEN_YELLOW_G = 0.78f;
    private static final float POLLEN_YELLOW_B = 0.12f;
    private static final int WAVEFORM_POLLS_HOLD_LOW = 1;
    private static final int WAVEFORM_POLLS_BETWEEN_BALLS = 3;

    private static final double GARDEN_BALL_1_X_M = 0.06;
    private static final double GARDEN_BALL_1_Y_M = 0.0355;
    private static final double GARDEN_BALL_2_X_M = 0.14;
    private static final double GARDEN_BALL_2_Y_M = 0.0355;
    private static final double GARDEN_BALL_3_X_M = 0.22;
    private static final double GARDEN_BALL_3_Y_M = 0.0355;
    private static final double GARDEN_BALL_4_X_M = 0.30;
    private static final double GARDEN_BALL_4_Y_M = 0.0355;

    private static final double AUDIENCE_DISLODGED_X_1_M = 0.50;
    private static final double AUDIENCE_DISLODGED_X_2_M = 0.43;
    private static final double AUDIENCE_DISLODGED_X_3_M = 0.36;
    private static final double AUDIENCE_DISLODGED_X_4_M = 0.29;

    private static final double SCORING_DISLODGED_Y_1_M = 3.0857;
    private static final double SCORING_DISLODGED_Y_2_M = 3.1557;
    private static final double SCORING_DISLODGED_Y_3_M = 3.2257;
    private static final double SCORING_DISLODGED_Y_4_M = 3.2957;

    private static final double SOLO_LZ_BALL_1_X_M = 0.25;
    private static final double SOLO_LZ_BALL_2_X_M = 0.20;
    private static final double SOLO_LZ_BALL_3_X_M = 0.14;
    private static final double SOLO_LZ_BALL_4_X_M = 0.08;

    private static final double TELEOP_LZ_TARGET_X_M = 0.20;
    private static final double TELEOP_LZ_STAGE_X_M = 0.52;
    private static final double TELEOP_LZ_STAGE_TOL_M = 0.06;
    private static final double TELEOP_LZ_ALIGN_HEADING_TOL_RAD = 0.35;
    private static final double TELEOP_MIN_FIRE_X_M = 0.72;
    private static final double TELEOP_LZ_TARGET_Y_M = FieldConfig.RED_LOADING_ZONE_Y_M;
    private static final double TELEOP_LZ_HEADING_RAD = Math.PI;
    private static final double TELEOP_SHOT_BASE_X_M = 0.88;
    private static final double TELEOP_SHOT_BASE_Y_M = 2.48;
    private static final double TELEOP_SHOT_AUDIENCE_BASE_Y_M = 1.32;
    private static final double TELEOP_SHOT_STRAFE_AMP_Y_M = 0.14;
    private static final double TELEOP_SHOT_STRAFE_FREQ_RAD_PER_S = 1.65;
    private static final double TELEOP_SHOT_HEADING_RAD = -0.35;
    private static final double TELEOP_SHOT_AUDIENCE_HEADING_RAD = 0.20;
    private static final double TELEOP_SLOW_MODE_RADIUS_M = 0.28;
    private static final double TELEOP_DRIVER_KP_POS = 3.20;
    private static final double TELEOP_DRIVER_KP_HEADING = 2.60;
    private static final float TELEOP_TRIGGER_FIRE = 0.85f;
    private static final float ZERO_FLOAT = 0.0f;
    private static final int TELEOP_TAP_TICKS = 6;
    private static final int TELEOP_HOLD_TICKS = 48;
    private static final int TELEOP_TAP_COOLDOWN_TICKS = 45;

    private static final double HIVE_LANDING_MARGIN_M = 0.025;
    private static final double PARTNER_CORRIDOR_TOL_M = 0.04;

    private static final double VALID_LATENCY_MS = 18.0;
    private static final long VALID_STALENESS_MS = 10L;
    private static final double VALID_TAG_AREA = 1.6;
    private static final double VALID_TAG_DIST_M = 1.5;

    private static final String SESSION_FILE_NAME = "match_state.json";
    private static final String TEAMCODE_MAIN_DIR = "src/main/java";
    private static final String TEAMCODE_TEST_DIR = "src/test/java";
    private static final String JAVA_EXT = ".java";
    private static final String TELEMETRY_METHOD_SET_INTERVAL = "setMsTransmissionInterval";
    private static final String TELEMETRY_METHOD_ADD_DATA = "addData";
    private static final String TELEMETRY_METHOD_UPDATE = "update";
    private static final String TELEMETRY_KEY_POSE = "Pose";
    private static final String TELEMETRY_KEY_INTAKE = "Intake";
    private static final String TELEMETRY_KEY_HIVE = "Hive";
    private static final String TELEMETRY_KEY_TURRET = "Turret";
    private static final String TELEMETRY_KEY_BATT = "Batt";
    private static final String TELEMETRY_KEY_LOOP_HZ = "LoopHz";
    private static final String[] REQUIRED_CONSOLE_TELEMETRY_KEYS = new String[] {
            TELEMETRY_KEY_POSE,
            TELEMETRY_KEY_INTAKE,
            TELEMETRY_KEY_HIVE,
            TELEMETRY_KEY_TURRET,
            TELEMETRY_KEY_BATT,
            TELEMETRY_KEY_LOOP_HZ
    };

    @Rule
    public TemporaryFolder tempFolder = new TemporaryFolder();

    private enum PollenStage {
        STAGED_IN_FLOWER,
        ON_FLOOR,
        CAPTURED_IN_TRANSFER,
        COUNTED_BY_SENSOR
    }

    private enum PollenSource {
        GARDEN,
        AUDIENCE_FLOWER,
        SCORING_FLOWER,
        LOADING_ZONE
    }

    private static final class FieldPollenBall {

        private final PollenSource source;
        private double x;
        private double y;
        private PollenStage stage;

        private FieldPollenBall(PollenSource source, double x, double y, PollenStage stage) {
            this.source = source;
            this.x = x;
            this.y = y;
            this.stage = stage;
        }
    }

    private static final class LaunchedProjectileRecord {

        private final double launchTimeSec;
        private final double launchX;
        private final double launchY;
        private final double launchZ;
        private final double landX;
        private final double landY;
        private final double landZ;
        private final double targetX;
        private final double targetY;
        private final double targetZ;
        private final double tofSec;
        private final double radialErrorM;
        private final FieldConfig.HiveCell targetCell;
        private final boolean hitCellOpening;

        private LaunchedProjectileRecord(
                double launchTimeSec,
                double launchX,
                double launchY,
                double launchZ,
                double landX,
                double landY,
                double landZ,
                double targetX,
                double targetY,
                double targetZ,
                double tofSec,
                double radialErrorM,
                FieldConfig.HiveCell targetCell,
                boolean hitCellOpening) {
            this.launchTimeSec = launchTimeSec;
            this.launchX = launchX;
            this.launchY = launchY;
            this.launchZ = launchZ;
            this.landX = landX;
            this.landY = landY;
            this.landZ = landZ;
            this.targetX = targetX;
            this.targetY = targetY;
            this.targetZ = targetZ;
            this.tofSec = tofSec;
            this.radialErrorM = radialErrorM;
            this.targetCell = targetCell;
            this.hitCellOpening = hitCellOpening;
        }
    }

    private static final class ConsoleTelemetryPacket {

        private final double timeSec;
        private final Map<String, String> fields;

        private ConsoleTelemetryPacket(double timeSec, Map<String, String> fields) {
            this.timeSec = timeSec;
            this.fields = fields;
        }
    }

    private static final class ConsoleTelemetryCapture {

        private final List<ConsoleTelemetryPacket> packets = new ArrayList<>();
        private final Map<String, String> pendingFields = new LinkedHashMap<>();
        private int configuredIntervalMs = ZERO_INT;
        private boolean capturing = false;
        private double currentTimeSec = ZERO_DOUBLE;
        private final Telemetry proxy;

        private ConsoleTelemetryCapture() {
            this.proxy = (Telemetry) Proxy.newProxyInstance(
                    Telemetry.class.getClassLoader(),
                    new Class<?>[] {Telemetry.class},
                    (p, method, args) -> {
                        String name = method.getName();
                        if (TELEMETRY_METHOD_SET_INTERVAL.equals(name)
                                && args != null
                                && args.length > ZERO_INT) {
                            configuredIntervalMs = (Integer) args[ZERO_INT];
                        } else if (TELEMETRY_METHOD_ADD_DATA.equals(name) && args != null) {
                            if (args.length == TWO_INT) {
                                pendingFields.put(
                                        String.valueOf(args[ZERO_INT]),
                                        String.valueOf(args[ONE_INT]));
                            } else if (args.length == THREE_INT) {
                                String key = String.valueOf(args[ZERO_INT]);
                                String fmt = String.valueOf(args[ONE_INT]);
                                Object rawArg = args[TWO_INT];
                                String formatted = (rawArg instanceof Object[])
                                        ? String.format(Locale.US, fmt, (Object[]) rawArg)
                                        : String.format(Locale.US, fmt, rawArg);
                                pendingFields.put(key, formatted);
                            }
                        } else if (TELEMETRY_METHOD_UPDATE.equals(name)) {
                            if (capturing) {
                                packets.add(new ConsoleTelemetryPacket(
                                        currentTimeSec,
                                        new LinkedHashMap<>(pendingFields)));
                            }
                            pendingFields.clear();
                            return true;
                        }
                        return null;
                    });
        }

        private void beginCapturing() {
            pendingFields.clear();
            capturing = true;
        }
    }

    private static final class TelemetryFrameRecord {

        private final double timeSec;
        private final double x;
        private final double y;
        private final double headingRad;
        private final double vxField;
        private final double vyField;
        private final double omega;
        private final double turretYawRad;
        private final double hoodPitch;
        private final double flywheelPower;
        private final boolean plowDeployed;
        private final String intakeState;
        private final int pollenCount;
        private final int scoredPollenCount;
        private final String activeHiveCell;
        private final boolean hiveTipped;
        private final double batteryVoltage;
        private final double crossTrackErrorM;
        private final int hiveTipCount;
        private final int currentCellPollenCount;

        private TelemetryFrameRecord(
                double timeSec,
                double x,
                double y,
                double headingRad,
                double vxField,
                double vyField,
                double omega,
                double turretYawRad,
                double hoodPitch,
                double flywheelPower,
                boolean plowDeployed,
                String intakeState,
                int pollenCount,
                int scoredPollenCount,
                String activeHiveCell,
                boolean hiveTipped,
                double batteryVoltage,
                double crossTrackErrorM,
                int hiveTipCount,
                int currentCellPollenCount) {
            this.timeSec = timeSec;
            this.x = x;
            this.y = y;
            this.headingRad = headingRad;
            this.vxField = vxField;
            this.vyField = vyField;
            this.omega = omega;
            this.turretYawRad = turretYawRad;
            this.hoodPitch = hoodPitch;
            this.flywheelPower = flywheelPower;
            this.plowDeployed = plowDeployed;
            this.intakeState = intakeState;
            this.pollenCount = pollenCount;
            this.scoredPollenCount = scoredPollenCount;
            this.activeHiveCell = activeHiveCell;
            this.hiveTipped = hiveTipped;
            this.batteryVoltage = batteryVoltage;
            this.crossTrackErrorM = crossTrackErrorM;
            this.hiveTipCount = hiveTipCount;
            this.currentCellPollenCount = currentCellPollenCount;
        }
    }

    private static final class SimulationRunReport {

        private final String name;
        private final FieldConfig.Alliance alliance;
        private final double completionTimeSec;
        private final int finalScoredPollen;
        private final int finalHiveTipCount;
        private final int finalCellPollenCount;
        private final int projectilesLaunched;
        private final int projectilesHit;
        private final double maxCrossTrackErrorM;
        private final double maxBallisticErrorM;
        private final double meanBallisticErrorM;
        private final double minBatteryVoltageV;
        private final double endBatteryVoltageV;
        private final double minYCoordM;
        private final double maxYCoordM;
        private final boolean audienceFlowerDislodged;
        private final boolean scoringFlowerDislodged;
        private final boolean hiveTipped;
        private final int esdGlitchCount;
        private final double maxEsdPoseErrorM;
        private final long totalColorSensorPolls;
        private final long forbiddenIdleOrFullOrFeedPolls;
        private final List<TelemetryFrameRecord> frames;
        private final List<LaunchedProjectileRecord> projectiles;
        private final List<ConsoleTelemetryPacket> consoleTelemetry;

        private SimulationRunReport(
                String name,
                FieldConfig.Alliance alliance,
                double completionTimeSec,
                int finalScoredPollen,
                int finalHiveTipCount,
                int finalCellPollenCount,
                int projectilesLaunched,
                int projectilesHit,
                double maxCrossTrackErrorM,
                double maxBallisticErrorM,
                double meanBallisticErrorM,
                double minBatteryVoltageV,
                double endBatteryVoltageV,
                double minYCoordM,
                double maxYCoordM,
                boolean audienceFlowerDislodged,
                boolean scoringFlowerDislodged,
                boolean hiveTipped,
                int esdGlitchCount,
                double maxEsdPoseErrorM,
                long totalColorSensorPolls,
                long forbiddenIdleOrFullOrFeedPolls,
                List<TelemetryFrameRecord> frames,
                List<LaunchedProjectileRecord> projectiles,
                List<ConsoleTelemetryPacket> consoleTelemetry) {
            this.name = name;
            this.alliance = alliance;
            this.completionTimeSec = completionTimeSec;
            this.finalScoredPollen = finalScoredPollen;
            this.finalHiveTipCount = finalHiveTipCount;
            this.finalCellPollenCount = finalCellPollenCount;
            this.projectilesLaunched = projectilesLaunched;
            this.projectilesHit = projectilesHit;
            this.maxCrossTrackErrorM = maxCrossTrackErrorM;
            this.maxBallisticErrorM = maxBallisticErrorM;
            this.meanBallisticErrorM = meanBallisticErrorM;
            this.minBatteryVoltageV = minBatteryVoltageV;
            this.endBatteryVoltageV = endBatteryVoltageV;
            this.minYCoordM = minYCoordM;
            this.maxYCoordM = maxYCoordM;
            this.audienceFlowerDislodged = audienceFlowerDislodged;
            this.scoringFlowerDislodged = scoringFlowerDislodged;
            this.hiveTipped = hiveTipped;
            this.esdGlitchCount = esdGlitchCount;
            this.maxEsdPoseErrorM = maxEsdPoseErrorM;
            this.totalColorSensorPolls = totalColorSensorPolls;
            this.forbiddenIdleOrFullOrFeedPolls = forbiddenIdleOrFullOrFeedPolls;
            this.frames = frames;
            this.projectiles = projectiles;
            this.consoleTelemetry = consoleTelemetry;
        }
    }

    private static final class WaveformColorProbe implements IntakeTransferSubsystem.ColorProximityProbe {

        private int queuedBallTriggers = ZERO_INT;
        private int holdLowPollsRemaining = ZERO_INT;
        private int clearPollsRemaining = ZERO_INT;
        private double currentDistanceMm = COLOR_DIST_CLEAR_MM;

        private void enqueueCapturedBall() {
            queuedBallTriggers += ONE_INT;
        }

        private void resetQueue() {
            queuedBallTriggers = ZERO_INT;
            holdLowPollsRemaining = ZERO_INT;
            clearPollsRemaining = ZERO_INT;
            currentDistanceMm = COLOR_DIST_CLEAR_MM;
        }

        @Override
        public double readDistanceMm() {
            if (holdLowPollsRemaining > ZERO_INT) {
                holdLowPollsRemaining -= ONE_INT;
                currentDistanceMm = COLOR_DIST_BALL_PRESENT_MM;
                if (holdLowPollsRemaining == ZERO_INT) {
                    clearPollsRemaining = WAVEFORM_POLLS_BETWEEN_BALLS;
                }
                return currentDistanceMm;
            }
            if (clearPollsRemaining > ZERO_INT) {
                clearPollsRemaining -= ONE_INT;
                currentDistanceMm = COLOR_DIST_CLEAR_MM;
                return currentDistanceMm;
            }
            if (queuedBallTriggers > ZERO_INT) {
                queuedBallTriggers -= ONE_INT;
                holdLowPollsRemaining = WAVEFORM_POLLS_HOLD_LOW - ONE_INT;
                if (holdLowPollsRemaining == ZERO_INT) {
                    clearPollsRemaining = WAVEFORM_POLLS_BETWEEN_BALLS;
                }
                currentDistanceMm = COLOR_DIST_BALL_PRESENT_MM;
                return currentDistanceMm;
            }
            currentDistanceMm = COLOR_DIST_CLEAR_MM;
            return currentDistanceMm;
        }

        @Override
        public void readNormalizedRgbInto(float[] outRgb) {
            outRgb[ZERO_INT] = POLLEN_YELLOW_R;
            outRgb[ONE_INT] = POLLEN_YELLOW_G;
            outRgb[TWO_INT] = POLLEN_YELLOW_B;
        }
    }

    private static final class SimulatedFlywheelMotor {

        private double commandedPower = ZERO_DOUBLE;
        private double rpm = ZERO_DOUBLE;
        private boolean motorEnabled = true;
        private DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;
        private final DcMotorEx proxy;

        private SimulatedFlywheelMotor() {
            this.proxy = (DcMotorEx) Proxy.newProxyInstance(
                    DcMotorEx.class.getClassLoader(),
                    new Class<?>[] {DcMotorEx.class},
                    (p, method, args) -> {
                        String name = method.getName();
                        if ("setPower".equals(name) && args != null && args.length > ZERO_INT) {
                            commandedPower = MathUtil.clamp(
                                    ((Number) args[ZERO_INT]).doubleValue(),
                                    NEG_ONE_DOUBLE,
                                    ONE_DOUBLE);
                            return null;
                        }
                        if ("getPower".equals(name)) {
                            return commandedPower;
                        }
                        if ("setDirection".equals(name) && args != null && args.length > ZERO_INT) {
                            direction = (DcMotorSimple.Direction) args[ZERO_INT];
                            return null;
                        }
                        if ("getDirection".equals(name)) {
                            return direction;
                        }
                        if ("setMotorEnable".equals(name)) {
                            motorEnabled = true;
                            return null;
                        }
                        if ("setMotorDisable".equals(name)) {
                            motorEnabled = false;
                            return null;
                        }
                        if ("isMotorEnabled".equals(name)) {
                            return motorEnabled;
                        }
                        if ("getVelocity".equals(name) && (args == null || args.length == ZERO_INT)) {
                            return (rpm * TurretConfig.FLYWHEEL_TICKS_PER_REV)
                                    / TurretConfig.FLYWHEEL_SECONDS_PER_MINUTE;
                        }
                        if ("getCurrentPosition".equals(name)) {
                            return ZERO_INT;
                        }
                        Class<?> rt = method.getReturnType();
                        if (rt == boolean.class) {
                            return false;
                        }
                        if (rt == int.class) {
                            return ZERO_INT;
                        }
                        if (rt == long.class) {
                            return ZERO_LONG;
                        }
                        if (rt == double.class) {
                            return ZERO_DOUBLE;
                        }
                        if (rt == float.class) {
                            return ZERO_FLOAT;
                        }
                        return null;
                    });
        }

        private void step(double dtSeconds, double batteryVoltageV) {
            double targetRpm = ZERO_DOUBLE;
            if (motorEnabled) {
                double effectiveVolts = commandedPower * Math.max(ZERO_DOUBLE, batteryVoltageV);
                targetRpm = Math.max(
                        ZERO_DOUBLE,
                        (effectiveVolts / PowerBudgeter.NOMINAL_VOLTAGE) * TurretConfig.FLYWHEEL_MAX_RPM);
            }
            double alpha = dtSeconds / (FLYWHEEL_MOTOR_TIME_CONSTANT_SEC + dtSeconds);
            rpm += alpha * (targetRpm - rpm);
        }

        private double getRpm() {
            return rpm;
        }
    }

    private static final class VirtualFieldAndPlant {

        private final FieldConfig.Alliance alliance;
        private final boolean partnerRoutine;
        private final WaveformColorProbe colorProbe;
        private final SimulatedFlywheelMotor leftFlywheelSim;
        private final SimulatedFlywheelMotor rightFlywheelSim;
        private final List<FieldPollenBall> balls = new ArrayList<>();
        private final List<LaunchedProjectileRecord> projectiles = new ArrayList<>();
        private final List<TelemetryFrameRecord> frames = new ArrayList<>();
        private final KodiPathChain[] referenceChains;

        private final Pose2d truePose = new Pose2d();
        private final Twist2d scratchTwist = new Twist2d();
        private final Vec2d scratchQuery = new Vec2d();
        private final Vec2d scratchCurvePt = new Vec2d();

        private double vxRobotActual = ZERO_DOUBLE;
        private double vyRobotActual = ZERO_DOUBLE;
        private double omegaActual = ZERO_DOUBLE;
        private double pinpointOffsetX = ZERO_DOUBLE;
        private double pinpointOffsetY = ZERO_DOUBLE;

        private boolean audienceFlowerDislodged = false;
        private boolean scoringFlowerDislodged = false;
        private boolean partnerTipDelivered = false;

        private boolean feedingInProgress = false;
        private int currentVolleyBallCount = ZERO_INT;
        private int currentVolleyLaunchedBalls = ZERO_INT;
        private FieldConfig.HiveCell activeVolleyTargetCell = FieldConfig.HiveCell.AUDIENCE;
        private final Vec2d activeVolleyTargetPos = new Vec2d();

        private double maxCrossTrackErrorM = ZERO_DOUBLE;
        private double maxBallisticErrorM = ZERO_DOUBLE;
        private double sumBallisticErrorM = ZERO_DOUBLE;
        private double minBatteryVoltageV = BATTERY_START_VOLTAGE_V;
        private double minYCoordM = Double.POSITIVE_INFINITY;
        private double maxYCoordM = Double.NEGATIVE_INFINITY;
        private double maxEsdPoseErrorM = ZERO_DOUBLE;
        private long forbiddenPollCount = ZERO_LONG;

        private VirtualFieldAndPlant(
                FieldConfig.Alliance alliance,
                boolean partnerRoutine,
                WaveformColorProbe colorProbe,
                SimulatedFlywheelMotor leftFlywheelSim,
                SimulatedFlywheelMotor rightFlywheelSim,
                Pose2d initialPose,
                KodiPathChain[] referenceChains) {
            this.alliance = alliance;
            this.partnerRoutine = partnerRoutine;
            this.colorProbe = colorProbe;
            this.leftFlywheelSim = leftFlywheelSim;
            this.rightFlywheelSim = rightFlywheelSim;
            this.referenceChains = referenceChains;
            this.truePose.copyFrom(initialPose);
            stageInitialFieldPollen();
        }

        private double mirrorCoordIfNeeded(double redCoord) {
            return (alliance == FieldConfig.Alliance.BLUE)
                    ? (FieldConfig.FIELD_SIZE_METERS - redCoord)
                    : redCoord;
        }

        private void stageInitialFieldPollen() {
            balls.clear();
            balls.add(new FieldPollenBall(
                    PollenSource.GARDEN,
                    mirrorCoordIfNeeded(GARDEN_BALL_1_X_M),
                    mirrorCoordIfNeeded(GARDEN_BALL_1_Y_M),
                    PollenStage.ON_FLOOR));
            balls.add(new FieldPollenBall(
                    PollenSource.GARDEN,
                    mirrorCoordIfNeeded(GARDEN_BALL_2_X_M),
                    mirrorCoordIfNeeded(GARDEN_BALL_2_Y_M),
                    PollenStage.ON_FLOOR));
            balls.add(new FieldPollenBall(
                    PollenSource.GARDEN,
                    mirrorCoordIfNeeded(GARDEN_BALL_3_X_M),
                    mirrorCoordIfNeeded(GARDEN_BALL_3_Y_M),
                    PollenStage.ON_FLOOR));
            balls.add(new FieldPollenBall(
                    PollenSource.GARDEN,
                    mirrorCoordIfNeeded(GARDEN_BALL_4_X_M),
                    mirrorCoordIfNeeded(GARDEN_BALL_4_Y_M),
                    PollenStage.ON_FLOOR));

            double audFlowerX = (alliance == FieldConfig.Alliance.BLUE)
                    ? FieldConfig.FLOWER_BLUE_AUDIENCE_X_M
                    : FieldConfig.FLOWER_RED_AUDIENCE_X_M;
            double audFlowerY = (alliance == FieldConfig.Alliance.BLUE)
                    ? FieldConfig.FLOWER_BLUE_AUDIENCE_Y_M
                    : FieldConfig.FLOWER_RED_AUDIENCE_Y_M;
            for (int i = ZERO_INT; i < FieldConfig.FLOWER_STAGED_POLLEN_COUNT; i++) {
                balls.add(new FieldPollenBall(
                        PollenSource.AUDIENCE_FLOWER,
                        audFlowerX,
                        audFlowerY,
                        PollenStage.STAGED_IN_FLOWER));
            }

            double scorFlowerX = (alliance == FieldConfig.Alliance.BLUE)
                    ? FieldConfig.FLOWER_BLUE_SCORING_X_M
                    : FieldConfig.FLOWER_RED_SCORING_X_M;
            double scorFlowerY = (alliance == FieldConfig.Alliance.BLUE)
                    ? FieldConfig.FLOWER_BLUE_SCORING_Y_M
                    : FieldConfig.FLOWER_RED_SCORING_Y_M;
            for (int i = ZERO_INT; i < FieldConfig.FLOWER_STAGED_POLLEN_COUNT; i++) {
                balls.add(new FieldPollenBall(
                        PollenSource.SCORING_FLOWER,
                        scorFlowerX,
                        scorFlowerY,
                        PollenStage.STAGED_IN_FLOWER));
            }
        }

        private void stageLoadingZonePollen() {
            double lzY = mirrorCoordIfNeeded(FieldConfig.RED_LOADING_ZONE_Y_M);
            balls.add(new FieldPollenBall(
                    PollenSource.LOADING_ZONE,
                    mirrorCoordIfNeeded(SOLO_LZ_BALL_1_X_M),
                    lzY,
                    PollenStage.ON_FLOOR));
            balls.add(new FieldPollenBall(
                    PollenSource.LOADING_ZONE,
                    mirrorCoordIfNeeded(SOLO_LZ_BALL_2_X_M),
                    lzY,
                    PollenStage.ON_FLOOR));
            balls.add(new FieldPollenBall(
                    PollenSource.LOADING_ZONE,
                    mirrorCoordIfNeeded(SOLO_LZ_BALL_3_X_M),
                    lzY,
                    PollenStage.ON_FLOOR));
            balls.add(new FieldPollenBall(
                    PollenSource.LOADING_ZONE,
                    mirrorCoordIfNeeded(SOLO_LZ_BALL_4_X_M),
                    lzY,
                    PollenStage.ON_FLOOR));
        }

        private void reloadLoadingZoneIfClear(RobotState state) {
            if (state.pollenCount > ZERO_INT
                    || state.intakeState == IntakeState.FEEDINGTOTURRET
                    || colorProbe.queuedBallTriggers > ZERO_INT) {
                return;
            }
            int remainingLzFloorBalls = ZERO_INT;
            for (int i = ZERO_INT; i < balls.size(); i++) {
                FieldPollenBall b = balls.get(i);
                if (b.source == PollenSource.LOADING_ZONE && b.stage == PollenStage.ON_FLOOR) {
                    remainingLzFloorBalls += ONE_INT;
                }
            }
            if (remainingLzFloorBalls > ZERO_INT) {
                return;
            }
            double lzCenterX = mirrorCoordIfNeeded(AutoTrajectories.SOLO_LOADING_SWEEP_END_X_M);
            double lzCenterY = mirrorCoordIfNeeded(FieldConfig.RED_LOADING_ZONE_Y_M);
            double distFromLz = Math.hypot(truePose.x - lzCenterX, truePose.y - lzCenterY);
            if (distFromLz >= LOADING_ZONE_RELOAD_CLEAR_DIST_M) {
                stageLoadingZonePollen();
            }
        }

        private double computeBatteryVoltage(BioBuzzRobot robot, double matchTimeSec) {
            double progress = MathUtil.clamp(
                    matchTimeSec / FULL_MATCH_DURATION_SEC,
                    ZERO_DOUBLE,
                    ONE_DOUBLE);
            double openCircuitV = BATTERY_START_VOLTAGE_V
                    - progress * (BATTERY_START_VOLTAGE_V - BATTERY_END_NOMINAL_VOLTAGE_V);

            double totalMotorLoad = QUARTER_DOUBLE * (
                    Math.abs(robot.getDrivetrain().getFlMotor().getLastAppliedPower())
                    + Math.abs(robot.getDrivetrain().getFrMotor().getLastAppliedPower())
                    + Math.abs(robot.getDrivetrain().getBlMotor().getLastAppliedPower())
                    + Math.abs(robot.getDrivetrain().getBrMotor().getLastAppliedPower()))
                    + HALF_DOUBLE * (
                    Math.abs(robot.getTurret().getLeftFlywheel().getLastAppliedPower())
                    + Math.abs(robot.getTurret().getRightFlywheel().getLastAppliedPower()))
                    + HALF_DOUBLE * (
                    Math.abs(robot.getIntakeTransfer().getTransferMotor().getLastAppliedPower())
                    + Math.abs(robot.getIntakeTransfer().getOuttakeMotor().getLastAppliedPower()));

            double sagV = openCircuitV - BATTERY_INTERNAL_RESISTANCE_DROP_V * (totalMotorLoad / THREE_INT);
            if (matchTimeSec >= BATTERY_BROWNOUT_BURST_START_SEC) {
                double burstFrac = MathUtil.clamp(
                        (matchTimeSec - BATTERY_BROWNOUT_BURST_START_SEC)
                                / (FULL_MATCH_DURATION_SEC - BATTERY_BROWNOUT_BURST_START_SEC),
                        ZERO_DOUBLE,
                        ONE_DOUBLE);
                sagV = sagV * (ONE_DOUBLE - burstFrac) + BATTERY_MIN_SAG_VOLTAGE_V * burstFrac;
            }
            if (sagV < minBatteryVoltageV) {
                minBatteryVoltageV = sagV;
            }
            return sagV;
        }

        private void stepPhysicsPreTick(BioBuzzRobot robot, double matchTimeSec) {
            double vBatt = computeBatteryVoltage(robot, matchTimeSec);
            robot.getHubManager().setSimulatedBatteryVoltage(vBatt);
            if (partnerRoutine
                    && !partnerTipDelivered
                    && matchTimeSec >= PARTNER_SIM_TIP_TIME_SEC) {
                partnerTipDelivered = true;
                FieldConfig.HiveCell flippedCell = (alliance == FieldConfig.Alliance.BLUE)
                        ? FieldConfig.HiveCell.AUDIENCE
                        : FieldConfig.HiveCell.SCORING;
                robot.getRobotState().confirmExternalHiveTipToCell(flippedCell);
            }
        }

        private void stepPhysicsPostTick(
                BioBuzzRobot robot,
                double dtSeconds,
                double matchTimeSec,
                int tickIndex,
                boolean enableFaultInjection,
                long pollsBeforeTick,
                IntakeState stateBeforeTick) {
            RobotState state = robot.getRobotState();

            long pollsAfterTick = state.colorSensorPollCount;
            IntakeState stateAfterTick = state.intakeState;
            boolean allowedBefore = (stateBeforeTick == IntakeState.INTAKE
                    || stateBeforeTick == IntakeState.REVERSING);
            boolean allowedAfter = (stateAfterTick == IntakeState.INTAKE
                    || stateAfterTick == IntakeState.REVERSING);
            if (!allowedBefore && !allowedAfter && pollsAfterTick > pollsBeforeTick) {
                forbiddenPollCount += (pollsAfterTick - pollsBeforeTick);
            }

            double turretServoPos = robot.getTurret().getTurretServo().getLastClampedPosition();
            assertEquals(
                    state.shotSolution.turretServoNormalized,
                    turretServoPos,
                    SERVO_YAW_EPS_RAD);
            double phaseLeadMag = Math.abs(state.shotSolution.phaseLeadRad);
            if (phaseLeadMag <= SERVO_YAW_EPS_RAD) {
                double servoDecodedYawRad =
                        robot.getTurret().getSotmSolver().servoNormalizedToYawRad(turretServoPos);
                assertEquals(
                        state.shotSolution.turretYawRad,
                        servoDecodedYawRad,
                        SERVO_YAW_EPS_RAD);
            }

            evaluateBallisticLaunches(robot, matchTimeSec);
            leftFlywheelSim.step(dtSeconds, state.batteryVoltage);
            rightFlywheelSim.step(dtSeconds, state.batteryVoltage);

            double uFL = robot.getDrivetrain().getFlMotor().getLastAppliedPower();
            double uFR = robot.getDrivetrain().getFrMotor().getLastAppliedPower();
            double uBL = robot.getDrivetrain().getBlMotor().getLastAppliedPower();
            double uBR = robot.getDrivetrain().getBrMotor().getLastAppliedPower();

            double vxNorm = QUARTER_DOUBLE * (uFL + uFR + uBL + uBR);
            double vyComp = QUARTER_DOUBLE * (-uFL + uFR + uBL - uBR);
            double vyNorm = vyComp / ChassisConfig.LATERAL_MULTIPLIER;
            double omegaNorm = QUARTER_DOUBLE * (-uFL + uFR - uBL + uBR);

            double targetVxRobot = vxNorm * ChassisConfig.MAX_FREE_SPEED_M_PER_S;
            double targetVyRobot = vyNorm * ChassisConfig.MAX_FREE_SPEED_M_PER_S;
            double targetOmega = omegaNorm * ChassisConfig.MAX_OMEGA_RAD_PER_SEC;

            double alpha = dtSeconds / (DRIVE_MOTOR_TIME_CONSTANT_SEC + dtSeconds);
            vxRobotActual += alpha * (targetVxRobot - vxRobotActual);
            vyRobotActual += alpha * (targetVyRobot - vyRobotActual);
            omegaActual += alpha * (targetOmega - omegaActual);

            scratchTwist.set(
                    vxRobotActual * dtSeconds,
                    vyRobotActual * dtSeconds,
                    omegaActual * dtSeconds);
            scratchTwist.expInto(truePose, truePose);

            double cosH = Math.cos(truePose.heading);
            double sinH = Math.sin(truePose.heading);
            double vxField = vxRobotActual * cosH - vyRobotActual * sinH;
            double vyField = vxRobotActual * sinH + vyRobotActual * cosH;

            if (enableFaultInjection && tickIndex == NAN_FAULT_INJECTION_TICK) {
                robot.getLocalization().injectSimulatedOdometry(
                        Double.NaN,
                        Double.NaN,
                        Double.NaN,
                        vxField,
                        vyField,
                        omegaActual,
                        dtSeconds);
                double errNan = Math.hypot(
                        state.pose.x - truePose.x,
                        state.pose.y - truePose.y);
                if (errNan > maxEsdPoseErrorM) {
                    maxEsdPoseErrorM = errNan;
                }
            } else if (enableFaultInjection && tickIndex == ESD_JUMP_FAULT_INJECTION_TICK) {
                pinpointOffsetX += ESD_JUMP_OFFSET_X_M;
                pinpointOffsetY += ESD_JUMP_OFFSET_Y_M;
                robot.getLocalization().injectSimulatedOdometry(
                        truePose.x + pinpointOffsetX,
                        truePose.y + pinpointOffsetY,
                        truePose.heading,
                        vxField,
                        vyField,
                        omegaActual,
                        dtSeconds);
                double errJump = Math.hypot(
                        state.pose.x - truePose.x,
                        state.pose.y - truePose.y);
                if (errJump > maxEsdPoseErrorM) {
                    maxEsdPoseErrorM = errJump;
                }
            } else {
                robot.getLocalization().injectSimulatedOdometry(
                        truePose.x + pinpointOffsetX,
                        truePose.y + pinpointOffsetY,
                        truePose.heading,
                        vxField,
                        vyField,
                        omegaActual,
                        dtSeconds);
            }

            if (state.pose.y < minYCoordM) {
                minYCoordM = state.pose.y;
            }
            if (state.pose.y > maxYCoordM) {
                maxYCoordM = state.pose.y;
            }

            evaluateFlowerDislodgeAndPollenIntake(robot);

            double crossTrackM = computeMinReferenceDistance(state.pose.x, state.pose.y);
            if (crossTrackM > maxCrossTrackErrorM) {
                maxCrossTrackErrorM = crossTrackM;
            }

            if (tickIndex % REPLAY_SAMPLE_STRIDE == ZERO_INT) {
                frames.add(new TelemetryFrameRecord(
                        matchTimeSec,
                        state.pose.x,
                        state.pose.y,
                        state.pose.heading,
                        state.fieldVelocity.vx,
                        state.fieldVelocity.vy,
                        state.fieldVelocity.omega,
                        state.estimatedTurretYawRad,
                        robot.getTurret().getHoodServo().getLastClampedPosition(),
                        robot.getTurret().getLeftFlywheel().getLastAppliedPower(),
                        Math.abs(robot.getIntakeTransfer().getPlowServo().getLastClampedPosition()
                                - IntakeConfig.PLOW_DEPLOYED_POSITION) <= PLOW_POS_TOLERANCE,
                        state.intakeState.name(),
                        state.pollenCount,
                        state.scoredPollenCount,
                        state.activeHiveCell.name(),
                        state.hiveTipped,
                        state.batteryVoltage,
                        crossTrackM,
                        state.hiveTipCount,
                        state.currentCellPollenCount));
            }
        }

        private void evaluateFlowerDislodgeAndPollenIntake(BioBuzzRobot robot) {
            RobotState state = robot.getRobotState();
            boolean plowPhysicallyDeployed =
                    Math.abs(robot.getIntakeTransfer().getPlowServo().getLastClampedPosition()
                            - IntakeConfig.PLOW_DEPLOYED_POSITION) <= PLOW_POS_TOLERANCE
                    && state.plowDeployed;

            if (plowPhysicallyDeployed && !audienceFlowerDislodged) {
                double enterX = mirrorCoordIfNeeded(AutoTrajectories.AUDIENCE_FLOWER_ENTER_X_M);
                double enterY = mirrorCoordIfNeeded(AutoTrajectories.AUDIENCE_FLOWER_Y_M);
                double reqHeading = (alliance == FieldConfig.Alliance.BLUE)
                        ? FieldConfig.FLOWER_BLUE_SCORING_ENTRY_HEADING_RAD
                        : FieldConfig.FLOWER_RED_AUDIENCE_ENTRY_HEADING_RAD;
                double dist = Math.hypot(truePose.x - enterX, truePose.y - enterY);
                double headingErr = Math.abs(MathUtil.angleDiffRad(reqHeading, truePose.heading));
                if (dist <= FLOWER_DISLODGE_RADIUS_M && headingErr <= FLOWER_DISLODGE_HEADING_TOL_RAD) {
                    audienceFlowerDislodged = true;
                    double[] xs = new double[] {
                            AUDIENCE_DISLODGED_X_1_M,
                            AUDIENCE_DISLODGED_X_2_M,
                            AUDIENCE_DISLODGED_X_3_M,
                            AUDIENCE_DISLODGED_X_4_M
                    };
                    int idx = ZERO_INT;
                    for (int i = ZERO_INT; i < balls.size(); i++) {
                        FieldPollenBall b = balls.get(i);
                        if (b.source == PollenSource.AUDIENCE_FLOWER
                                && b.stage == PollenStage.STAGED_IN_FLOWER) {
                            b.x = mirrorCoordIfNeeded(xs[idx % xs.length]);
                            b.y = enterY;
                            b.stage = PollenStage.ON_FLOOR;
                            idx += ONE_INT;
                        }
                    }
                }
            }

            if (plowPhysicallyDeployed && !scoringFlowerDislodged) {
                double enterX = mirrorCoordIfNeeded(AutoTrajectories.SCORING_FLOWER_X_M);
                double enterY = mirrorCoordIfNeeded(AutoTrajectories.SCORING_FLOWER_ENTER_Y_M);
                double reqHeading = (alliance == FieldConfig.Alliance.BLUE)
                        ? FieldConfig.FLOWER_BLUE_AUDIENCE_ENTRY_HEADING_RAD
                        : FieldConfig.FLOWER_RED_SCORING_ENTRY_HEADING_RAD;
                double dist = Math.hypot(truePose.x - enterX, truePose.y - enterY);
                double headingErr = Math.abs(MathUtil.angleDiffRad(reqHeading, truePose.heading));
                if (dist <= FLOWER_DISLODGE_RADIUS_M && headingErr <= FLOWER_DISLODGE_HEADING_TOL_RAD) {
                    scoringFlowerDislodged = true;
                    double[] ys = new double[] {
                            SCORING_DISLODGED_Y_1_M,
                            SCORING_DISLODGED_Y_2_M,
                            SCORING_DISLODGED_Y_3_M,
                            SCORING_DISLODGED_Y_4_M
                    };
                    int idx = ZERO_INT;
                    for (int i = ZERO_INT; i < balls.size(); i++) {
                        FieldPollenBall b = balls.get(i);
                        if (b.source == PollenSource.SCORING_FLOWER
                                && b.stage == PollenStage.STAGED_IN_FLOWER) {
                            b.x = enterX;
                            b.y = mirrorCoordIfNeeded(ys[idx % ys.length]);
                            b.stage = PollenStage.ON_FLOOR;
                            idx += ONE_INT;
                        }
                    }
                }
            }

            boolean intakeRunning = state.intakeState == IntakeState.INTAKE
                    && robot.getIntakeTransfer().getTransferMotor().getLastAppliedPower()
                            > INTAKE_ACTIVE_MOTOR_THRESHOLD;
            if (intakeRunning) {
                double cosH = Math.cos(truePose.heading);
                double sinH = Math.sin(truePose.heading);
                double frontBumperOffset = ChassisConfig.LENGTH_C1_RETRACTED_M * HALF_DOUBLE;
                double mouthX = truePose.x + frontBumperOffset * cosH;
                double mouthY = truePose.y + frontBumperOffset * sinH;
                int inFlightOrCounted = state.pollenCount + colorProbe.queuedBallTriggers;
                for (int i = ZERO_INT; i < balls.size(); i++) {
                    if (inFlightOrCounted >= FieldConfig.MAX_POLLEN_COUNT) {
                        break;
                    }
                    FieldPollenBall b = balls.get(i);
                    if (b.stage == PollenStage.ON_FLOOR) {
                        double dfx = b.x - mouthX;
                        double dfy = b.y - mouthY;
                        double dxMouth = dfx * cosH + dfy * sinH;
                        double dyMouth = -dfx * sinH + dfy * cosH;
                        if (dxMouth >= INTAKE_MOUTH_MIN_DX_M
                                && dxMouth <= INTAKE_MOUTH_MAX_DX_M
                                && Math.abs(dyMouth) <= INTAKE_MOUTH_HALF_WIDTH_Y_M) {
                            b.stage = PollenStage.CAPTURED_IN_TRANSFER;
                            colorProbe.enqueueCapturedBall();
                            inFlightOrCounted += ONE_INT;
                        }
                    }
                }
            }
        }

        private void evaluateBallisticLaunches(BioBuzzRobot robot, double matchTimeSec) {
            RobotState state = robot.getRobotState();
            if (state.intakeState == IntakeState.FEEDINGTOTURRET) {
                if (!feedingInProgress) {
                    feedingInProgress = true;
                    currentVolleyBallCount = Math.max(ONE_INT, state.pollenCount);
                    currentVolleyLaunchedBalls = ZERO_INT;
                    activeVolleyTargetCell = state.activeHiveCell;
                    FieldConfig.getHiveTargetInto(
                            alliance,
                            activeVolleyTargetCell,
                            activeVolleyTargetPos);
                }
                double stepDisp = IntakeConfig.L_TRANSFER_CLEAR_M / currentVolleyBallCount;
                while (currentVolleyLaunchedBalls < currentVolleyBallCount
                        && state.outtakeFeedDisplacementM
                                >= (currentVolleyLaunchedBalls + ONE_INT) * stepDisp) {
                    launchSingleProjectile(robot, matchTimeSec);
                    currentVolleyLaunchedBalls += ONE_INT;
                }
            } else if (feedingInProgress) {
                while (currentVolleyLaunchedBalls < currentVolleyBallCount) {
                    launchSingleProjectile(robot, matchTimeSec);
                    currentVolleyLaunchedBalls += ONE_INT;
                }
                feedingInProgress = false;
                currentVolleyBallCount = ZERO_INT;
                currentVolleyLaunchedBalls = ZERO_INT;
                colorProbe.resetQueue();
                for (int i = ZERO_INT; i < balls.size(); i++) {
                    FieldPollenBall b = balls.get(i);
                    if (b.stage == PollenStage.CAPTURED_IN_TRANSFER) {
                        b.stage = PollenStage.COUNTED_BY_SENSOR;
                    }
                }
            }
        }

        private void launchSingleProjectile(BioBuzzRobot robot, double matchTimeSec) {
            RobotState state = robot.getRobotState();
            double cosH = Math.cos(truePose.heading);
            double sinH = Math.sin(truePose.heading);
            double offsetX = TurretConfig.TURRET_PIVOT_OFFSET_X_M;
            double offsetY = TurretConfig.TURRET_PIVOT_OFFSET_Y_M;
            double rotOffsetX = offsetX * cosH - offsetY * sinH;
            double rotOffsetY = offsetX * sinH + offsetY * cosH;

            double launchX = truePose.x + rotOffsetX;
            double launchY = truePose.y + rotOffsetY;
            double launchZ = ChassisConfig.CHASSIS_HEIGHT_M;

            double vxField = vxRobotActual * cosH - vyRobotActual * sinH;
            double vyField = vxRobotActual * sinH + vyRobotActual * cosH;
            double launchVx = vxField - omegaActual * rotOffsetY;
            double launchVy = vyField + omegaActual * rotOffsetX;

            double virtDist = Math.max(
                    POSE_HANDOFF_EPS_M,
                    state.shotSolution.virtualDistanceMeters);
            double tof = state.shotSolution.timeOfFlightSeconds;

            double measuredAvgRpm = HALF_DOUBLE * (leftFlywheelSim.getRpm() + rightFlywheelSim.getRpm());
            double effectiveFlywheelPower = measuredAvgRpm / TurretConfig.FLYWHEEL_MAX_RPM;
            double expectedFlywheelPower = robot.getTurret().getBallisticProfile()
                    .computeTargetFlywheelPower(virtDist, ONE_INT, false);
            double speedRatio = (expectedFlywheelPower > ZERO_DOUBLE)
                    ? (effectiveFlywheelPower / expectedFlywheelPower)
                    : ONE_DOUBLE;

            double expDrag = Math.exp(-AIR_DRAG_RATE_PER_SEC * tof);
            double tEff = (ONE_DOUBLE - expDrag) / AIR_DRAG_RATE_PER_SEC;
            double gOverCd = GRAVITY_M_PER_S2 / AIR_DRAG_RATE_PER_SEC;

            double horizontalMuzzleSpeed = (virtDist / tEff) * speedRatio;
            double launchAzimuthFieldRad = truePose.heading + state.estimatedTurretYawRad;
            double vx0 = horizontalMuzzleSpeed * Math.cos(launchAzimuthFieldRad) + launchVx;
            double vy0 = horizontalMuzzleSpeed * Math.sin(launchAzimuthFieldRad) + launchVy;

            double landX = launchX + vx0 * tEff;
            double landY = launchY + vy0 * tEff;

            double targetZ = FieldConfig.HIVE_OPENING_CENTER_Z_M;
            double hoodRawPos = robot.getTurret().getHoodServo().getLastClampedPosition();
            double hoodActual = robot.getTurret().getHoodServo().isReversed()
                    ? (ONE_DOUBLE - hoodRawPos)
                    : hoodRawPos;
            double hoodExpected = MathUtil.clamp(
                    robot.getTurret().getBallisticProfile().evaluateHoodPitch(virtDist),
                    TurretConfig.HOOD_MIN_CLAMP,
                    TurretConfig.HOOD_MAX_CLAMP);
            double hoodRatio = (hoodExpected > ZERO_DOUBLE)
                    ? (hoodActual / hoodExpected)
                    : ONE_DOUBLE;
            double vzCal = (((targetZ - launchZ) + gOverCd * tof) / tEff) - gOverCd;
            double vz0 = vzCal * hoodRatio * speedRatio;
            double landZ = launchZ + (vz0 + gOverCd) * tEff - gOverCd * tof;

            double dxErr = landX - activeVolleyTargetPos.x;
            double dyErr = landY - activeVolleyTargetPos.y;
            double radialErr = Math.hypot(dxErr, dyErr);

            double halfDepth = HALF_DOUBLE * FieldConfig.HIVE_CELL_DEPTH_M + HIVE_LANDING_MARGIN_M;
            double halfWidth = HALF_DOUBLE * FieldConfig.HIVE_CELL_WIDTH_M + HIVE_LANDING_MARGIN_M;
            double halfHeight = HALF_DOUBLE * FieldConfig.HIVE_CELL_HEIGHT_M + HIVE_LANDING_MARGIN_M;

            boolean onEntranceSide =
                    FieldConfig.isOnHiveCellEntranceSide(activeVolleyTargetCell, launchY);
            boolean hitOpening = onEntranceSide
                    && Math.abs(dxErr) <= halfWidth
                    && Math.abs(dyErr) <= halfDepth
                    && Math.abs(landZ - targetZ) <= halfHeight;

            if (radialErr > maxBallisticErrorM) {
                maxBallisticErrorM = radialErr;
            }
            sumBallisticErrorM += radialErr;

            projectiles.add(new LaunchedProjectileRecord(
                    matchTimeSec,
                    launchX,
                    launchY,
                    launchZ,
                    landX,
                    landY,
                    landZ,
                    activeVolleyTargetPos.x,
                    activeVolleyTargetPos.y,
                    targetZ,
                    tof,
                    radialErr,
                    activeVolleyTargetCell,
                    hitOpening));
        }

        private double computeMinReferenceDistance(double x, double y) {
            if (referenceChains == null || referenceChains.length == ZERO_INT) {
                return ZERO_DOUBLE;
            }
            scratchQuery.set(x, y);
            double bestDist = Double.POSITIVE_INFINITY;
            for (int c = ZERO_INT; c < referenceChains.length; c++) {
                KodiPathChain chain = referenceChains[c];
                for (int s = ZERO_INT; s < chain.size(); s++) {
                    KodiPathSegment seg = chain.getSegment(s);
                    BezierCurve curve = seg.curve;
                    ArcLengthTable table = seg.arcLengthTable;
                    double t = table.projectGlobal(curve, scratchQuery);
                    curve.evalInto(t, scratchCurvePt);
                    double d = Math.hypot(x - scratchCurvePt.x, y - scratchCurvePt.y);
                    if (d < bestDist) {
                        bestDist = d;
                    }
                }
            }
            return Double.isFinite(bestDist) ? bestDist : ZERO_DOUBLE;
        }

        private SimulationRunReport buildReport(
                String name,
                BioBuzzRobot robot,
                double completionSec,
                List<ConsoleTelemetryPacket> consoleTelemetry) {
            RobotState state = robot.getRobotState();
            int hitCount = ZERO_INT;
            for (int i = ZERO_INT; i < projectiles.size(); i++) {
                if (projectiles.get(i).hitCellOpening) {
                    hitCount += ONE_INT;
                }
            }
            double meanErr = projectiles.isEmpty()
                    ? ZERO_DOUBLE
                    : (sumBallisticErrorM / projectiles.size());
            return new SimulationRunReport(
                    name,
                    alliance,
                    completionSec,
                    state.scoredPollenCount,
                    state.hiveTipCount,
                    state.currentCellPollenCount,
                    projectiles.size(),
                    hitCount,
                    maxCrossTrackErrorM,
                    maxBallisticErrorM,
                    meanErr,
                    minBatteryVoltageV,
                    state.batteryVoltage,
                    minYCoordM,
                    maxYCoordM,
                    audienceFlowerDislodged,
                    scoringFlowerDislodged,
                    state.hiveTipped,
                    state.esdGlitchCount,
                    maxEsdPoseErrorM,
                    state.colorSensorPollCount,
                    forbiddenPollCount,
                    frames,
                    projectiles,
                    consoleTelemetry);
        }
    }

    @Test
    public void verifyZeroCommentsAcrossAllTeamCodeSourceAndTestFiles() throws IOException {
        String lineCommentToken = new String(new char[] {'/', '/'});
        String blockCommentToken = new String(new char[] {'/', '*'});
        verifyDirectoryHasZeroCommentTokens(
                Paths.get(TEAMCODE_MAIN_DIR),
                lineCommentToken,
                blockCommentToken);
        verifyDirectoryHasZeroCommentTokens(
                Paths.get(TEAMCODE_TEST_DIR),
                lineCommentToken,
                blockCommentToken);
    }

    @Test
    public void simulateFull150SecondMatchAndAllFourAutoPresets() throws IOException {
        File sessionFile = tempFolder.newFile(SESSION_FILE_NAME);

        SimulationRunReport redSoloReport = runAutonomousSimulation(
                new RedSoloAuto(),
                AutoTrajectories.buildSolo(FieldConfig.Alliance.RED).allChains(),
                FieldConfig.RED_AUDIENCE_TAG_IDS[ZERO_INT],
                true,
                sessionFile);

        assertEquals(SIXTEEN_INT, redSoloReport.finalScoredPollen);
        assertEquals(TWO_INT, redSoloReport.finalHiveTipCount);
        assertEquals(FOUR_INT, redSoloReport.finalCellPollenCount);
        assertEquals(SIXTEEN_INT, redSoloReport.projectilesLaunched);
        assertEquals(SIXTEEN_INT, redSoloReport.projectilesHit);
        assertTrue(redSoloReport.audienceFlowerDislodged);
        assertTrue(redSoloReport.scoringFlowerDislodged);
        assertTrue(redSoloReport.hiveTipped);
        assertEquals(TWO_INT, redSoloReport.esdGlitchCount);
        assertTrue(redSoloReport.maxEsdPoseErrorM < MAX_ALLOWED_ESD_GLITCH_POSE_ERROR_M);
        assertTrue(redSoloReport.maxCrossTrackErrorM < MAX_ALLOWED_AUTO_CROSS_TRACK_ERROR_M);
        assertEquals(ZERO_LONG, redSoloReport.forbiddenIdleOrFullOrFeedPolls);
        assertTrue(redSoloReport.completionTimeSec < AUTO_DURATION_SEC);
        verifyConsoleTelemetryPackets(
                redSoloReport.consoleTelemetry,
                AUTO_CONSOLE_TELEMETRY_PACKET_COUNT);

        for (int i = ZERO_INT; i < FOUR_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.AUDIENCE,
                    redSoloReport.projectiles.get(i).targetCell);
            assertTrue(redSoloReport.projectiles.get(i).hitCellOpening);
        }
        for (int i = FOUR_INT; i < TWELVE_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.SCORING,
                    redSoloReport.projectiles.get(i).targetCell);
            assertTrue(redSoloReport.projectiles.get(i).hitCellOpening);
        }
        for (int i = TWELVE_INT; i < SIXTEEN_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.AUDIENCE,
                    redSoloReport.projectiles.get(i).targetCell);
            assertTrue(redSoloReport.projectiles.get(i).hitCellOpening);
        }

        MatchSession.SessionData savedSession = MatchSession.loadFromFile(sessionFile);
        assertTrue(savedSession.hasAutoEndPose());
        assertEquals(FieldConfig.Alliance.RED, savedSession.resolveAlliance());
        assertEquals(FieldConfig.POSE_NUMBER_GARDEN, savedSession.getPoseNumber());

        SimulationRunReport teleOpReport = runTeleOpFullMatchContinuation(
                savedSession,
                redSoloReport.endBatteryVoltageV);

        assertEquals(TWENTY_FOUR_INT, teleOpReport.finalScoredPollen);
        assertEquals(THREE_INT, teleOpReport.finalHiveTipCount);
        assertEquals(
                FIVE_INT,
                redSoloReport.finalHiveTipCount + teleOpReport.finalHiveTipCount);
        assertEquals(FOUR_INT, teleOpReport.finalCellPollenCount);
        assertEquals(TWENTY_FOUR_INT, teleOpReport.projectilesLaunched);
        assertEquals(TWENTY_FOUR_INT, teleOpReport.projectilesHit);
        assertTrue(teleOpReport.hiveTipped);
        assertEquals(ZERO_LONG, teleOpReport.forbiddenIdleOrFullOrFeedPolls);
        assertTrue(teleOpReport.minBatteryVoltageV < BATTERY_ASSERT_BELOW_EIGHT_POINT_TWO_V);
        verifyConsoleTelemetryPackets(
                teleOpReport.consoleTelemetry,
                TELEOP_CONSOLE_TELEMETRY_PACKET_COUNT);
        for (int i = ZERO_INT; i < FOUR_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.AUDIENCE,
                    teleOpReport.projectiles.get(i).targetCell);
            assertTrue(teleOpReport.projectiles.get(i).hitCellOpening);
        }
        for (int i = FOUR_INT; i < TWELVE_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.SCORING,
                    teleOpReport.projectiles.get(i).targetCell);
            assertTrue(teleOpReport.projectiles.get(i).hitCellOpening);
        }
        for (int i = TWELVE_INT; i < TWENTY_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.AUDIENCE,
                    teleOpReport.projectiles.get(i).targetCell);
            assertTrue(teleOpReport.projectiles.get(i).hitCellOpening);
        }
        for (int i = TWENTY_INT; i < TWENTY_FOUR_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.SCORING,
                    teleOpReport.projectiles.get(i).targetCell);
            assertTrue(teleOpReport.projectiles.get(i).hitCellOpening);
        }

        int totalMatchPollenScored = redSoloReport.finalScoredPollen + teleOpReport.finalScoredPollen;
        assertEquals(FORTY_INT, totalMatchPollenScored);

        File blueSoloSessionFile = tempFolder.newFile("blue_solo_pose.json");
        SimulationRunReport blueSoloReport = runAutonomousSimulation(
                new BlueSoloAuto(),
                AutoTrajectories.buildSolo(FieldConfig.Alliance.BLUE).allChains(),
                FieldConfig.BLUE_SCORING_TAG_IDS[ZERO_INT],
                false,
                blueSoloSessionFile);

        assertEquals(SIXTEEN_INT, blueSoloReport.finalScoredPollen);
        assertEquals(TWO_INT, blueSoloReport.finalHiveTipCount);
        assertEquals(FOUR_INT, blueSoloReport.finalCellPollenCount);
        assertEquals(SIXTEEN_INT, blueSoloReport.projectilesLaunched);
        assertEquals(SIXTEEN_INT, blueSoloReport.projectilesHit);
        assertTrue(blueSoloReport.audienceFlowerDislodged);
        assertTrue(blueSoloReport.scoringFlowerDislodged);
        assertTrue(blueSoloReport.hiveTipped);
        assertEquals(ZERO_LONG, blueSoloReport.forbiddenIdleOrFullOrFeedPolls);
        verifyConsoleTelemetryPackets(
                blueSoloReport.consoleTelemetry,
                AUTO_CONSOLE_TELEMETRY_PACKET_COUNT);
        for (int i = ZERO_INT; i < FOUR_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.SCORING,
                    blueSoloReport.projectiles.get(i).targetCell);
        }
        for (int i = FOUR_INT; i < TWELVE_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.AUDIENCE,
                    blueSoloReport.projectiles.get(i).targetCell);
        }
        for (int i = TWELVE_INT; i < SIXTEEN_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.SCORING,
                    blueSoloReport.projectiles.get(i).targetCell);
        }

        File redPartnerSessionFile = tempFolder.newFile("red_partner_pose.json");
        SimulationRunReport redPartnerReport = runAutonomousSimulation(
                new RedPartnerAuto(),
                AutoTrajectories.buildPartner(FieldConfig.Alliance.RED).allChains(),
                FieldConfig.RED_AUDIENCE_TAG_IDS[ZERO_INT],
                false,
                redPartnerSessionFile);

        assertEquals(EIGHT_INT, redPartnerReport.finalScoredPollen);
        assertEquals(TWO_INT, redPartnerReport.finalHiveTipCount);
        assertEquals(ZERO_INT, redPartnerReport.finalCellPollenCount);
        assertEquals(EIGHT_INT, redPartnerReport.projectilesLaunched);
        assertEquals(EIGHT_INT, redPartnerReport.projectilesHit);
        assertFalse(redPartnerReport.audienceFlowerDislodged);
        assertTrue(redPartnerReport.scoringFlowerDislodged);
        assertTrue(redPartnerReport.hiveTipped);
        assertTrue(redPartnerReport.minYCoordM
                >= FieldConfig.PARTNER_RED_MIN_Y_M - PARTNER_CORRIDOR_TOL_M);
        assertEquals(ZERO_LONG, redPartnerReport.forbiddenIdleOrFullOrFeedPolls);
        verifyConsoleTelemetryPackets(
                redPartnerReport.consoleTelemetry,
                AUTO_CONSOLE_TELEMETRY_PACKET_COUNT);
        for (int i = ZERO_INT; i < EIGHT_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.SCORING,
                    redPartnerReport.projectiles.get(i).targetCell);
        }

        File bluePartnerSessionFile = tempFolder.newFile("blue_partner_pose.json");
        SimulationRunReport bluePartnerReport = runAutonomousSimulation(
                new BluePartnerAuto(),
                AutoTrajectories.buildPartner(FieldConfig.Alliance.BLUE).allChains(),
                FieldConfig.BLUE_SCORING_TAG_IDS[ZERO_INT],
                false,
                bluePartnerSessionFile);

        assertEquals(EIGHT_INT, bluePartnerReport.finalScoredPollen);
        assertEquals(TWO_INT, bluePartnerReport.finalHiveTipCount);
        assertEquals(ZERO_INT, bluePartnerReport.finalCellPollenCount);
        assertEquals(EIGHT_INT, bluePartnerReport.projectilesLaunched);
        assertEquals(EIGHT_INT, bluePartnerReport.projectilesHit);
        assertFalse(bluePartnerReport.audienceFlowerDislodged);
        assertTrue(bluePartnerReport.scoringFlowerDislodged);
        assertTrue(bluePartnerReport.hiveTipped);
        assertTrue(bluePartnerReport.maxYCoordM
                <= FieldConfig.PARTNER_BLUE_MAX_Y_M + PARTNER_CORRIDOR_TOL_M);
        assertEquals(ZERO_LONG, bluePartnerReport.forbiddenIdleOrFullOrFeedPolls);
        verifyConsoleTelemetryPackets(
                bluePartnerReport.consoleTelemetry,
                AUTO_CONSOLE_TELEMETRY_PACKET_COUNT);
        for (int i = ZERO_INT; i < EIGHT_INT; i++) {
            assertEquals(
                    FieldConfig.HiveCell.AUDIENCE,
                    bluePartnerReport.projectiles.get(i).targetCell);
        }

        printSummaryReport(
                redSoloReport,
                blueSoloReport,
                redPartnerReport,
                bluePartnerReport,
                teleOpReport);
    }

    private SimulationRunReport runAutonomousSimulation(
            BioBuzzAutoEngine autoOpMode,
            KodiPathChain[] referenceChains,
            int initialTagId,
            boolean injectEsdFaults,
            File sessionFile) {
        FieldConfig.Alliance alliance = autoOpMode.getAlliance();
        boolean isPartner = (autoOpMode.getRoutine() == BioBuzzAutoEngine.AutoRoutine.PARTNER);
        int startPoseNumber = autoOpMode.getStartPoseNumber();

        WaveformColorProbe probe = new WaveformColorProbe();
        SimulatedFlywheelMotor leftFlywheelSim = new SimulatedFlywheelMotor();
        SimulatedFlywheelMotor rightFlywheelSim = new SimulatedFlywheelMotor();
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                probe,
                leftFlywheelSim.proxy,
                rightFlywheelSim.proxy,
                alliance,
                startPoseNumber,
                true,
                null);
        RobotState state = robot.getRobotState();

        ConsoleTelemetryCapture telemetryCapture = new ConsoleTelemetryCapture();
        autoOpMode.telemetry = telemetryCapture.proxy;
        autoOpMode.setRobotForTest(robot);
        autoOpMode.setSessionFileForTest(sessionFile);
        autoOpMode.initialize();
        assertEquals(
                TelemetryCompact.DEFAULT_TRANSMISSION_INTERVAL_MS,
                telemetryCapture.configuredIntervalMs);

        double obsX = state.pose.x - FieldConfig.FIELD_HALF_METERS;
        double obsY = state.pose.y - FieldConfig.FIELD_HALF_METERS;

        assertTrue(robot.getVision().processAprilTagObservation(
                obsX,
                obsY,
                state.pose.heading,
                VALID_LATENCY_MS,
                VALID_STALENESS_MS,
                VALID_TAG_AREA,
                VALID_TAG_DIST_M,
                initialTagId));
        autoOpMode.tickInitLoop();
        assertTrue(state.initialHiveTagConfirmed);

        VirtualFieldAndPlant plant = new VirtualFieldAndPlant(
                alliance,
                isPartner,
                probe,
                leftFlywheelSim,
                rightFlywheelSim,
                state.pose,
                referenceChains);

        telemetryCapture.beginCapturing();
        autoOpMode.startMatch();

        double completionTimeSec = AUTO_DURATION_SEC;
        boolean recordedCompletion = false;

        for (int tick = ZERO_INT; tick < AUTO_TOTAL_TICKS; tick++) {
            double matchTimeSec = tick * SIM_DT_SEC;
            telemetryCapture.currentTimeSec = matchTimeSec;
            plant.stepPhysicsPreTick(robot, matchTimeSec);

            long pollsBefore = state.colorSensorPollCount;
            IntakeState intakeBefore = state.intakeState;

            autoOpMode.tickLoop(SIM_DT_SEC);

            plant.stepPhysicsPostTick(
                    robot,
                    SIM_DT_SEC,
                    matchTimeSec,
                    tick,
                    injectEsdFaults,
                    pollsBefore,
                    intakeBefore);

            if (!recordedCompletion && autoOpMode.isAutoFinished()) {
                completionTimeSec = (tick + ONE_INT) * SIM_DT_SEC;
                recordedCompletion = true;
            }
        }

        assertTrue(
                String.format(
                        Locale.US,
                        "Auto unfinished for %s: scored=%d pollen=%d intake=%s hive=%s pose=(%.3f,%.3f,%.3f)",
                        autoOpMode.getClass().getSimpleName(),
                        state.scoredPollenCount,
                        state.pollenCount,
                        state.intakeState,
                        state.activeHiveCell,
                        state.pose.x,
                        state.pose.y,
                        state.pose.heading),
                autoOpMode.isAutoFinished());
        double finalAutoX = state.pose.x;
        double finalAutoY = state.pose.y;
        double finalAutoHeading = state.pose.heading;

        autoOpMode.stopMatch();
        assertTrue(autoOpMode.isAutoPoseSaved());

        MatchSession.SessionData verifyLoaded = MatchSession.loadFromFile(sessionFile);
        assertTrue(verifyLoaded.hasAutoEndPose());
        assertEquals(finalAutoX, verifyLoaded.endPose.x, POSE_HANDOFF_EPS_M);
        assertEquals(finalAutoY, verifyLoaded.endPose.y, POSE_HANDOFF_EPS_M);
        assertEquals(finalAutoHeading, verifyLoaded.endPose.headingRad, POSE_HANDOFF_EPS_M);

        return plant.buildReport(
                autoOpMode.getClass().getSimpleName(),
                robot,
                completionTimeSec,
                telemetryCapture.packets);
    }

    private SimulationRunReport runTeleOpFullMatchContinuation(
            MatchSession.SessionData handoffSession,
            double autoEndBatteryVoltageV) {
        WaveformColorProbe probe = new WaveformColorProbe();
        SimulatedFlywheelMotor leftFlywheelSim = new SimulatedFlywheelMotor();
        SimulatedFlywheelMotor rightFlywheelSim = new SimulatedFlywheelMotor();
        BioBuzzRobot robot = new BioBuzzRobot(
                handoffSession,
                probe,
                leftFlywheelSim.proxy,
                rightFlywheelSim.proxy,
                handoffSession.resolveAlliance(),
                handoffSession.getPoseNumber(),
                false,
                null);
        RobotState state = robot.getRobotState();

        assertEquals(handoffSession.endPose.x, state.pose.x, POSE_HANDOFF_EPS_M);
        assertEquals(handoffSession.endPose.y, state.pose.y, POSE_HANDOFF_EPS_M);
        assertEquals(handoffSession.endPose.headingRad, state.pose.heading, POSE_HANDOFF_EPS_M);
        assertTrue(autoEndBatteryVoltageV > PowerBudgeter.NOMINAL_VOLTAGE);

        Gamepad gamepad = new Gamepad();
        ConsoleTelemetryCapture telemetryCapture = new ConsoleTelemetryCapture();
        BioBuzzTeleOp teleOp = new BioBuzzTeleOp();
        teleOp.telemetry = telemetryCapture.proxy;
        teleOp.setRobotForTest(robot);
        teleOp.setGamepadForTest(gamepad);
        teleOp.initialize();
        assertEquals(
                TelemetryCompact.DEFAULT_TRANSMISSION_INTERVAL_MS,
                telemetryCapture.configuredIntervalMs);
        telemetryCapture.beginCapturing();
        teleOp.startMatch();

        VirtualFieldAndPlant plant = new VirtualFieldAndPlant(
                handoffSession.resolveAlliance(),
                false,
                probe,
                leftFlywheelSim,
                rightFlywheelSim,
                state.pose,
                null);
        plant.stageLoadingZonePollen();

        int crossTapTicksRemaining = ZERO_INT;
        int crossCooldownTicks = ZERO_INT;
        int circleSequenceTick = ZERO_INT;
        int reverseSequenceTick = ZERO_INT;
        boolean verifiedPlowDeploy = false;
        boolean verifiedPlowRetract = false;
        boolean verifiedReverseIntake = false;
        boolean verifiedLoadShed = false;
        boolean stagedOutsideLzForCycle = false;

        for (int tick = ZERO_INT; tick < TELEOP_TOTAL_TICKS; tick++) {
            double matchTimeSec = AUTO_DURATION_SEC + tick * SIM_DT_SEC;
            telemetryCapture.currentTimeSec = matchTimeSec;
            plant.stepPhysicsPreTick(robot, matchTimeSec);
            plant.reloadLoadingZoneIfClear(state);

            gamepad.left_stick_y = ZERO_FLOAT;
            gamepad.left_stick_x = ZERO_FLOAT;
            gamepad.right_stick_x = ZERO_FLOAT;
            gamepad.right_bumper = false;
            gamepad.cross = false;
            gamepad.circle = false;
            gamepad.right_trigger = ZERO_FLOAT;

            if (crossCooldownTicks > ZERO_INT) {
                crossCooldownTicks -= ONE_INT;
            }

            if (state.scoredPollenCount < TWENTY_FOUR_INT) {
                if (state.pollenCount < FieldConfig.MAX_POLLEN_COUNT
                        && state.intakeState != IntakeState.FEEDINGTOTURRET) {
                    if (crossTapTicksRemaining > ZERO_INT) {
                        gamepad.cross = true;
                        crossTapTicksRemaining -= ONE_INT;
                    } else if (state.intakeState == IntakeState.IDLE
                            && crossCooldownTicks == ZERO_INT) {
                        crossTapTicksRemaining = TELEOP_TAP_TICKS;
                        crossCooldownTicks = TELEOP_TAP_COOLDOWN_TICKS;
                        gamepad.cross = true;
                    }

                    boolean belowLoadingCorridor =
                            state.pose.y < (TELEOP_LZ_TARGET_Y_M - TELEOP_SLOW_MODE_RADIUS_M);
                    double dHeading = MathUtil.angleDiffRad(
                            TELEOP_LZ_HEADING_RAD,
                            state.pose.heading);
                    if (!belowLoadingCorridor
                            && state.pose.x >= TELEOP_LZ_STAGE_X_M - TELEOP_LZ_STAGE_TOL_M
                            && Math.abs(dHeading) <= TELEOP_LZ_ALIGN_HEADING_TOL_RAD) {
                        stagedOutsideLzForCycle = true;
                    }
                    double intakeTargetX = belowLoadingCorridor
                            ? TELEOP_SHOT_BASE_X_M
                            : (stagedOutsideLzForCycle ? TELEOP_LZ_TARGET_X_M : TELEOP_LZ_STAGE_X_M);
                    double dx = intakeTargetX - state.pose.x;
                    double dy = TELEOP_LZ_TARGET_Y_M - state.pose.y;
                    double dist = Math.hypot(dx, dy);
                    double cmdX = dx;
                    double cmdY = dy;
                    if (state.driveCentricity == ChassisConfig.DriveCentricity.ROBOT_CENTRIC) {
                        double cosH = Math.cos(state.pose.heading);
                        double sinH = Math.sin(state.pose.heading);
                        cmdX = dx * cosH + dy * sinH;
                        cmdY = -dx * sinH + dy * cosH;
                    }

                    gamepad.right_bumper = (dist <= TELEOP_SLOW_MODE_RADIUS_M);
                    gamepad.left_stick_y = (float) MathUtil.clamp(
                            -TELEOP_DRIVER_KP_POS * cmdX,
                            NEG_ONE_DOUBLE,
                            ONE_DOUBLE);
                    gamepad.left_stick_x = (float) MathUtil.clamp(
                            -TELEOP_DRIVER_KP_POS * cmdY,
                            NEG_ONE_DOUBLE,
                            ONE_DOUBLE);
                    gamepad.right_stick_x = (float) MathUtil.clamp(
                            -TELEOP_DRIVER_KP_HEADING * dHeading,
                            NEG_ONE_DOUBLE,
                            ONE_DOUBLE);
                } else {
                    stagedOutsideLzForCycle = false;
                    boolean targetScoringSide =
                            (state.activeHiveCell == FieldConfig.HiveCell.SCORING);
                    double baseShotY = targetScoringSide
                            ? TELEOP_SHOT_BASE_Y_M
                            : TELEOP_SHOT_AUDIENCE_BASE_Y_M;
                    double targetShotHeading = targetScoringSide
                            ? TELEOP_SHOT_HEADING_RAD
                            : TELEOP_SHOT_AUDIENCE_HEADING_RAD;
                    double strafeTargetY = baseShotY
                            + TELEOP_SHOT_STRAFE_AMP_Y_M
                                    * Math.sin(TELEOP_SHOT_STRAFE_FREQ_RAD_PER_S * matchTimeSec);
                    double dx = TELEOP_SHOT_BASE_X_M - state.pose.x;
                    double dy = strafeTargetY - state.pose.y;
                    double dHeading = MathUtil.angleDiffRad(
                            targetShotHeading,
                            state.pose.heading);
                    double cmdX = dx;
                    double cmdY = dy;
                    if (state.driveCentricity == ChassisConfig.DriveCentricity.ROBOT_CENTRIC) {
                        double cosH = Math.cos(state.pose.heading);
                        double sinH = Math.sin(state.pose.heading);
                        cmdX = dx * cosH + dy * sinH;
                        cmdY = -dx * sinH + dy * cosH;
                    }

                    gamepad.left_stick_y = (float) MathUtil.clamp(
                            -TELEOP_DRIVER_KP_POS * cmdX,
                            NEG_ONE_DOUBLE,
                            ONE_DOUBLE);
                    gamepad.left_stick_x = (float) MathUtil.clamp(
                            -TELEOP_DRIVER_KP_POS * cmdY,
                            NEG_ONE_DOUBLE,
                            ONE_DOUBLE);
                    gamepad.right_stick_x = (float) MathUtil.clamp(
                            -TELEOP_DRIVER_KP_HEADING * dHeading,
                            NEG_ONE_DOUBLE,
                            ONE_DOUBLE);
                    if (state.pose.x >= TELEOP_MIN_FIRE_X_M
                            && FieldConfig.isOnHiveCellEntranceSide(
                                    state.activeHiveCell,
                                    state.pose.y)) {
                        gamepad.right_trigger = TELEOP_TRIGGER_FIRE;
                    }
                }
            } else {
                if (circleSequenceTick < TELEOP_TAP_TICKS) {
                    gamepad.circle = true;
                    circleSequenceTick += ONE_INT;
                } else if (circleSequenceTick == TELEOP_TAP_TICKS) {
                    gamepad.circle = false;
                    circleSequenceTick += ONE_INT;
                } else if (circleSequenceTick < TELEOP_TAP_TICKS + TELEOP_HOLD_TICKS) {
                    if (state.plowDeployed) {
                        verifiedPlowDeploy = true;
                    }
                    gamepad.circle = true;
                    circleSequenceTick += ONE_INT;
                } else if (reverseSequenceTick < TELEOP_HOLD_TICKS) {
                    if (!state.plowDeployed && verifiedPlowDeploy) {
                        verifiedPlowRetract = true;
                    }
                    gamepad.cross = true;
                    reverseSequenceTick += ONE_INT;
                    if (state.intakeState == IntakeState.REVERSING) {
                        verifiedReverseIntake = true;
                    }
                }
            }

            long pollsBefore = state.colorSensorPollCount;
            IntakeState intakeBefore = state.intakeState;

            teleOp.tickLoop(SIM_DT_SEC);

            plant.stepPhysicsPostTick(
                    robot,
                    SIM_DT_SEC,
                    matchTimeSec,
                    tick,
                    false,
                    pollsBefore,
                    intakeBefore);

            if (state.loadShedActive) {
                verifiedLoadShed = true;
            }
        }

        teleOp.stopMatch();

        assertTrue(verifiedPlowDeploy);
        assertTrue(verifiedPlowRetract);
        assertTrue(verifiedReverseIntake);
        assertTrue(verifiedLoadShed);

        return plant.buildReport(
                teleOp.getClass().getSimpleName(),
                robot,
                TELEOP_DURATION_SEC,
                telemetryCapture.packets);
    }

    private static void verifyConsoleTelemetryPackets(
            List<ConsoleTelemetryPacket> packets,
            int expectedPacketCount) {
        assertEquals(expectedPacketCount, packets.size());
        for (int i = ZERO_INT; i < packets.size(); i++) {
            ConsoleTelemetryPacket packet = packets.get(i);
            for (int k = ZERO_INT; k < REQUIRED_CONSOLE_TELEMETRY_KEYS.length; k++) {
                String key = REQUIRED_CONSOLE_TELEMETRY_KEYS[k];
                assertTrue(packet.fields.containsKey(key));
                String val = packet.fields.get(key);
                assertTrue(val != null && !val.isEmpty());
            }
        }
    }

    private static void verifyDirectoryHasZeroCommentTokens(
            Path rootDir,
            String lineCommentToken,
            String blockCommentToken) throws IOException {
        assertTrue(Files.exists(rootDir));
        try (Stream<Path> stream = Files.walk(rootDir)) {
            List<Path> javaFiles = new ArrayList<>();
            stream.filter(p -> Files.isRegularFile(p) && p.toString().endsWith(JAVA_EXT))
                    .forEach(javaFiles::add);
            assertFalse(javaFiles.isEmpty());
            for (int i = ZERO_INT; i < javaFiles.size(); i++) {
                Path file = javaFiles.get(i);
                String content = new String(Files.readAllBytes(file), StandardCharsets.UTF_8);
                assertFalse(
                        file.toString(),
                        content.contains(lineCommentToken));
                assertFalse(
                        file.toString(),
                        content.contains(blockCommentToken));
            }
        }
    }

    private static void printSummaryReport(
            SimulationRunReport redSolo,
            SimulationRunReport blueSolo,
            SimulationRunReport redPartner,
            SimulationRunReport bluePartner,
            SimulationRunReport teleOp) {
        SimulationRunReport[] reports = new SimulationRunReport[] {
                redSolo, blueSolo, redPartner, bluePartner, teleOp
        };
        System.out.println("=== BIOBUZZ 150HZ CLOSED-LOOP TEAMCODE SIMULATION REPORT ===");
        for (int i = ZERO_INT; i < reports.length; i++) {
            SimulationRunReport r = reports[i];
            System.out.printf(
                    Locale.US,
                    "[%s] time=%.2fs scored=%d/%d hits=%d maxCTE=%.4fm maxBallisticErr=%.4fm meanBallisticErr=%.4fm minVbatt=%.2fV esdGlitches=%d maxEsdErr=%.5fm polls=%d forbiddenPolls=%d minY=%.3fm maxY=%.3fm%n",
                    r.name,
                    r.completionTimeSec,
                    r.finalScoredPollen,
                    r.projectilesLaunched,
                    r.projectilesHit,
                    r.maxCrossTrackErrorM,
                    r.maxBallisticErrorM,
                    r.meanBallisticErrorM,
                    r.minBatteryVoltageV,
                    r.esdGlitchCount,
                    r.maxEsdPoseErrorM,
                    r.totalColorSensorPolls,
                    r.forbiddenIdleOrFullOrFeedPolls,
                    r.minYCoordM,
                    r.maxYCoordM);
        }
        System.out.printf(
                Locale.US,
                "TOTAL 150-SECOND FULL MATCH SCORE (RedSoloAuto + BioBuzzTeleOp): %d pollen scored (%d/40 hits)%n",
                redSolo.finalScoredPollen + teleOp.finalScoredPollen,
                redSolo.projectilesHit + teleOp.projectilesHit);
    }
}
