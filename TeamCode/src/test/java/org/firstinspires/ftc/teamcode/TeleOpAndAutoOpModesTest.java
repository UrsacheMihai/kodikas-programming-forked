package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Proxy;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.ShootVolleyCommand;
import org.firstinspires.ftc.teamcode.commands.VisionForageAndScoreCommand;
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
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;
import org.kodikas.ftclib.hardware.TelemetryCompact;
import org.kodikas.ftclib.math.MathUtil;

public final class TeleOpAndAutoOpModesTest {

    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final int TWO_INT = 2;
    private static final int THREE_INT = 3;
    private static final int FOUR_INT = 4;
    private static final int EIGHT_INT = 8;
    private static final int TWELVE_INT = 12;
    private static final int TAP_HOLD_TICKS = 5;
    private static final int SUSTAINED_HOLD_TICKS = 24;
    private static final int FULL_EMPTY_REVERSE_HOLD_TICKS = 80;
    private static final int INIT_LOOP_IDLE_TICKS = 5;
    private static final int POLL_ENTER_TICKS = 4;
    private static final int POLL_CLEAR_TICKS = 7;
    private static final int MAX_SHOOT_TICKS = 400;
    private static final int MAX_AUTO_TICKS = 4000;
    private static final int MAX_FEED_TIMEOUT_TICKS = 150;
    private static final int BLANKOUT_CHECK_TICKS = 10;
    private static final int MAX_FORAGE_SCAN_TICKS = 220;
    private static final int PARTNER_SIM_TIP_TICK = 450;
    private static final double MIN_POST_BLANKOUT_SCAN_SEC = 0.50;
    private static final double FORAGE_OPEN_POSE_X_M = 0.90;
    private static final double FORAGE_OPEN_POSE_Y_M = 0.80;
    private static final int TELEMETRY_RAPID_TICK_COUNT = 20;
    private static final double CUSTOM_HSV_H_MIN = 19.5;
    private static final double CUSTOM_HSV_H_MAX = 31.5;
    private static final double CUSTOM_HSV_S_MIN = 152.0;
    private static final double CUSTOM_HSV_V_MIN = 88.0;

    private static final double ZERO_DOUBLE = 0.0;
    private static final double ONE_DOUBLE = 1.0;
    private static final double QUARTER = 0.25;
    private static final double EPS = 1.0e-5;
    private static final double DT_TWENTY_MS = 0.020;
    private static final double DT_TEN_MS = 0.010;

    private static final float ZERO_FLOAT = 0.0f;
    private static final float STICK_FWD_INPUT = -0.8f;
    private static final float STICK_LEFT_INPUT = -0.5f;
    private static final float STICK_CCW_INPUT = -0.6f;
    private static final float TRIGGER_SHOOT_INPUT = 0.8f;

    private static final double TELEOP_AIM_X_M = 0.84;
    private static final double TELEOP_AIM_Y_M = 1.4366;
    private static final double TELEOP_BLIND_SPOT_HEADING_RAD = Math.PI;
    private static final double DIST_CLEAR_MM = 65.0;
    private static final double DIST_ENTER_MM = 28.0;
    private static final float YELLOW_R = 0.90f;
    private static final float YELLOW_G = 0.70f;
    private static final float YELLOW_B = 0.10f;

    private static final double VALID_LATENCY_MS = 20.0;
    private static final long ZERO_LONG = 0L;
    private static final long VALID_STALENESS_MS = 10L;
    private static final double VALID_TAG_AREA = 1.5;
    private static final double VALID_TAG_DIST_M = 1.6;
    private static final int RED_SCORING_TAG_ID = FieldConfig.RED_SCORING_TAG_IDS[ZERO_INT];

    private static final String EXPECTED_GROUP = "BIOBUZZ";
    private static final String EXPECTED_PRESELECT_TELEOP = "BioBuzz TeleOp";
    private static final String SESSION_FILE_NAME = "match_state.json";
    private static final String METHOD_SET_INTERVAL = "setMsTransmissionInterval";
    private static final String METHOD_UPDATE = "update";

    @Rule
    public TemporaryFolder tempFolder = new TemporaryFolder();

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
    public void verifyBioBuzzTeleOpAllSixPlayStationControlsAndAutomation() {
        MockColorProbe probe = new MockColorProbe();
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                probe,
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                false);
        RobotState state = robot.getRobotState();
        robot.getLocalization().resetPose(TELEOP_AIM_X_M, TELEOP_AIM_Y_M, ZERO_DOUBLE);

        int[] configuredIntervalMs = new int[] {ZERO_INT};
        int[] telemetryUpdateCount = new int[] {ZERO_INT};
        Telemetry proxyTelemetry = (Telemetry) Proxy.newProxyInstance(
                Telemetry.class.getClassLoader(),
                new Class<?>[] {Telemetry.class},
                (proxy, method, args) -> {
                    String name = method.getName();
                    if (METHOD_SET_INTERVAL.equals(name) && args != null && args.length > ZERO_INT) {
                        configuredIntervalMs[ZERO_INT] = (Integer) args[ZERO_INT];
                    } else if (METHOD_UPDATE.equals(name)) {
                        telemetryUpdateCount[ZERO_INT] += ONE_INT;
                        return true;
                    }
                    return null;
                });

        Gamepad gamepad = new Gamepad();
        BioBuzzTeleOp teleOp = new BioBuzzTeleOp();
        teleOp.telemetry = proxyTelemetry;
        teleOp.setRobotForTest(robot);
        teleOp.setGamepadForTest(gamepad);
        teleOp.initialize();
        assertFalse(robot.getTurret().getTurretServo().isFlushedOnce());
        assertFalse(robot.getTurret().getHoodServo().isFlushedOnce());
        assertFalse(robot.getIntakeTransfer().getPlowServo().isFlushedOnce());
        assertFalse(robot.getVision().getLimelightServo().isFlushedOnce());
        teleOp.startMatch();

        assertEquals(TelemetryCompact.DEFAULT_TRANSMISSION_INTERVAL_MS, configuredIntervalMs[ZERO_INT]);

        teleOp.tickLoop(DT_TWENTY_MS);
        assertEquals(ZERO_DOUBLE, state.commandedFlywheelPower, EPS);

        gamepad.left_stick_y = STICK_FWD_INPUT;
        gamepad.left_stick_x = STICK_LEFT_INPUT;
        teleOp.tickLoop(DT_TWENTY_MS);
        double expectedVx = MathUtil.cubicCurve(
                -STICK_FWD_INPUT,
                ChassisConfig.JOYSTICK_DEADBAND,
                ChassisConfig.TRANSLATION_CUBIC_WEIGHT);
        double expectedVy = MathUtil.cubicCurve(
                -STICK_LEFT_INPUT,
                ChassisConfig.JOYSTICK_DEADBAND,
                ChassisConfig.TRANSLATION_CUBIC_WEIGHT);
        assertTrue(state.desiredDriveInput.vx > ZERO_DOUBLE);
        assertTrue(state.desiredDriveInput.vy > ZERO_DOUBLE);
        assertEquals(expectedVx, state.desiredDriveInput.vx, EPS);
        assertEquals(expectedVy, state.desiredDriveInput.vy, EPS);

        gamepad.right_stick_x = STICK_CCW_INPUT;
        teleOp.tickLoop(DT_TWENTY_MS);
        double expectedOmega = MathUtil.cubicCurve(
                -STICK_CCW_INPUT,
                ChassisConfig.JOYSTICK_DEADBAND,
                ChassisConfig.TURN_CUBIC_WEIGHT);
        assertTrue(state.desiredDriveInput.omega > ZERO_DOUBLE);
        assertEquals(expectedOmega, state.desiredDriveInput.omega, EPS);

        gamepad.left_stick_y = ZERO_FLOAT;
        gamepad.left_stick_x = STICK_LEFT_INPUT;
        gamepad.right_stick_x = ZERO_FLOAT;
        gamepad.right_bumper = false;
        teleOp.tickLoop(DT_TWENTY_MS);
        assertFalse(state.slowModeActive);
        double normalWheelFr = state.wheelPowerFR;
        double rawNormalFr = expectedVy * ChassisConfig.LATERAL_MULTIPLIER;
        assertEquals(ChassisConfig.applyStaticFeedforward(rawNormalFr), normalWheelFr, EPS);
        assertTrue(normalWheelFr > ZERO_DOUBLE);

        gamepad.right_bumper = true;
        teleOp.tickLoop(DT_TWENTY_MS);
        assertTrue(state.slowModeActive);
        assertEquals(
                ChassisConfig.applyStaticFeedforward(rawNormalFr * ChassisConfig.SLOW_MODE_SCALE),
                state.wheelPowerFR,
                EPS);

        gamepad.left_stick_x = ZERO_FLOAT;
        gamepad.right_bumper = false;
        teleOp.tickLoop(DT_TWENTY_MS);

        tapCross(teleOp, gamepad);
        assertEquals(IntakeState.INTAKE, state.intakeState);
        assertEquals(TurretConfig.FLYWHEEL_WARM_IDLE_POWER, state.commandedFlywheelPower, EPS);

        tapCross(teleOp, gamepad);
        assertEquals(IntakeState.IDLE, state.intakeState);

        tapCross(teleOp, gamepad);
        assertEquals(IntakeState.INTAKE, state.intakeState);
        robot.getIntakeTransfer().setPollenCount(FOUR_INT);
        teleOp.tickLoop(DT_TWENTY_MS);
        assertEquals(IntakeState.FULL, state.intakeState);
        assertEquals(FOUR_INT, state.pollenCount);

        tapCross(teleOp, gamepad);
        assertEquals(IntakeState.FULL, state.intakeState);
        assertEquals(FOUR_INT, state.pollenCount);

        gamepad.cross = true;
        for (int i = ZERO_INT; i < SUSTAINED_HOLD_TICKS; i++) {
            teleOp.tickLoop(DT_TWENTY_MS);
        }
        assertEquals(IntakeState.REVERSING, state.intakeState);
        assertEquals(THREE_INT, state.pollenCount);
        gamepad.cross = false;
        teleOp.tickLoop(DT_TWENTY_MS);
        assertEquals(IntakeState.IDLE, state.intakeState);

        tapCross(teleOp, gamepad);
        assertEquals(IntakeState.INTAKE, state.intakeState);

        tapCross(teleOp, gamepad);
        assertEquals(IntakeState.IDLE, state.intakeState);
        assertTrue(state.colorSensorPollCount > ZERO_LONG);
        long pollsAfterIntakeAndReverse = state.colorSensorPollCount;
        teleOp.tickLoop(DT_TWENTY_MS);
        assertEquals(pollsAfterIntakeAndReverse, state.colorSensorPollCount);

        tapCircle(teleOp, gamepad);
        assertTrue(state.plowDeployed);
        assertEquals(
                IntakeConfig.PLOW_DEPLOYED_POSITION,
                robot.getIntakeTransfer().getPlowServo().getLastWrittenPosition(),
                EPS);

        tapCircle(teleOp, gamepad);
        assertFalse(state.plowDeployed);
        assertEquals(
                IntakeConfig.PLOW_LIFTED_POSITION,
                robot.getIntakeTransfer().getPlowServo().getLastWrittenPosition(),
                EPS);

        tapCircle(teleOp, gamepad);
        assertTrue(state.plowDeployed);

        gamepad.circle = true;
        for (int i = ZERO_INT; i < SUSTAINED_HOLD_TICKS; i++) {
            teleOp.tickLoop(DT_TWENTY_MS);
        }
        assertFalse(state.plowDeployed);
        gamepad.circle = false;
        teleOp.tickLoop(DT_TWENTY_MS);
        assertFalse(state.plowDeployed);
        assertEquals(
                IntakeConfig.PLOW_LIFTED_POSITION,
                robot.getIntakeTransfer().getPlowServo().getLastWrittenPosition(),
                EPS);

        robot.getLocalization().resetPose(
                TELEOP_AIM_X_M,
                TELEOP_AIM_Y_M,
                TELEOP_BLIND_SPOT_HEADING_RAD);
        robot.getIntakeTransfer().setPollenCount(FOUR_INT);
        teleOp.tickLoop(DT_TWENTY_MS);
        assertTrue(state.shotSolution.inRearBlindSpot);

        gamepad.right_trigger = TRIGGER_SHOOT_INPUT;
        boolean observedBlindSpotAssist = false;
        boolean observedFeeding = false;
        boolean observedVolleyCleared = false;

        for (int tick = ZERO_INT; tick < MAX_SHOOT_TICKS; tick++) {
            teleOp.tickLoop(DT_TWENTY_MS);
            integrateWheelKinematics(robot, DT_TWENTY_MS);
            if (state.shootRequested
                    && Math.abs(state.shotSolution.headingAssistOmegaRadPerSec) > EPS) {
                observedBlindSpotAssist = true;
            }
            if (state.intakeState == IntakeState.FEEDINGTOTURRET) {
                observedFeeding = true;
            }
            if (observedFeeding
                    && state.intakeState == IntakeState.IDLE
                    && state.pollenCount == ZERO_INT
                    && state.scoredPollenCount == FOUR_INT) {
                observedVolleyCleared = true;
                break;
            }
        }

        assertTrue(observedBlindSpotAssist);
        assertTrue(observedFeeding);
        assertTrue(observedVolleyCleared);
        assertEquals(ZERO_INT, state.pollenCount);
        assertEquals(FOUR_INT, state.scoredPollenCount);
        assertEquals(pollsAfterIntakeAndReverse, state.colorSensorPollCount);

        gamepad.right_trigger = ZERO_FLOAT;
        teleOp.tickLoop(DT_TWENTY_MS);
        assertFalse(state.shootRequested);

        assertEquals(FieldConfig.HiveCell.SCORING, state.activeHiveCell);
        assertEquals(FieldConfig.HIVE_SCORING_CELL_Y_M, state.activeHiveTarget.y, EPS);
        gamepad.triangle = true;
        teleOp.tickLoop(DT_TWENTY_MS);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, state.activeHiveCell);
        assertEquals(FieldConfig.RED_HIVE_TARGET_X_M, state.activeHiveTarget.x, EPS);
        assertEquals(FieldConfig.HIVE_AUDIENCE_CELL_Y_M, state.activeHiveTarget.y, EPS);
        teleOp.tickLoop(DT_TWENTY_MS);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, state.activeHiveCell);
        gamepad.triangle = false;
        teleOp.tickLoop(DT_TWENTY_MS);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, state.activeHiveCell);
        gamepad.triangle = true;
        teleOp.tickLoop(DT_TWENTY_MS);
        assertEquals(FieldConfig.HiveCell.SCORING, state.activeHiveCell);
        assertEquals(FieldConfig.HIVE_SCORING_CELL_Y_M, state.activeHiveTarget.y, EPS);
        gamepad.triangle = false;
        teleOp.tickLoop(DT_TWENTY_MS);

        int updatesBeforeBurst = telemetryUpdateCount[ZERO_INT];
        for (int i = ZERO_INT; i < TELEMETRY_RAPID_TICK_COUNT; i++) {
            teleOp.tickLoop(DT_TWENTY_MS);
        }
        int updatesAfterBurst = telemetryUpdateCount[ZERO_INT];
        assertTrue(updatesAfterBurst - updatesBeforeBurst < TELEMETRY_RAPID_TICK_COUNT);

        teleOp.stopMatch();
    }

    @Test
    public void verifyFourAutoPresetsAnnotationsInitialTagCheckHiveTipAndPoseHandoff()
            throws IOException {
        RedSoloAuto redSolo = new RedSoloAuto();
        BlueSoloAuto blueSolo = new BlueSoloAuto();
        RedPartnerAuto redPartner = new RedPartnerAuto();
        BluePartnerAuto bluePartner = new BluePartnerAuto();

        verifyPresetMetadata(
                redSolo,
                FieldConfig.Alliance.RED,
                BioBuzzAutoEngine.AutoRoutine.SOLO,
                FieldConfig.POSE_NUMBER_GARDEN);
        verifyPresetMetadata(
                blueSolo,
                FieldConfig.Alliance.BLUE,
                BioBuzzAutoEngine.AutoRoutine.SOLO,
                FieldConfig.POSE_NUMBER_GARDEN);
        verifyPresetMetadata(
                redPartner,
                FieldConfig.Alliance.RED,
                BioBuzzAutoEngine.AutoRoutine.PARTNER,
                FieldConfig.POSE_NUMBER_SCORING);
        verifyPresetMetadata(
                bluePartner,
                FieldConfig.Alliance.BLUE,
                BioBuzzAutoEngine.AutoRoutine.PARTNER,
                FieldConfig.POSE_NUMBER_SCORING);

        File sessionFile = tempFolder.newFile(SESSION_FILE_NAME);
        MockColorProbe probe = new MockColorProbe();
        BioBuzzRobot autoRobot = new BioBuzzRobot(
                null,
                probe,
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_SCORING,
                true);
        RobotState autoState = autoRobot.getRobotState();
        assertEquals(FieldConfig.HiveCell.AUDIENCE, autoState.activeHiveCell);

        redPartner.telemetry = null;
        redPartner.setRobotForTest(autoRobot);
        redPartner.setSessionFileForTest(sessionFile);
        redPartner.initialize();

        assertTrue(autoRobot.getVision().processAprilTagObservation(
                FieldConfig.RED_START_POSE_2_X_M - FieldConfig.FIELD_HALF_METERS,
                FieldConfig.RED_START_POSE_2_Y_M - FieldConfig.FIELD_HALF_METERS,
                FieldConfig.RED_START_POSE_2_HEADING_RAD,
                VALID_LATENCY_MS,
                VALID_STALENESS_MS,
                VALID_TAG_AREA,
                VALID_TAG_DIST_M,
                FieldConfig.RED_AUDIENCE_TAG_IDS[ZERO_INT]));
        redPartner.tickInitLoop();

        assertTrue(autoState.initialHiveTagConfirmed);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, autoState.activeHiveCell);

        redPartner.startMatch();

        boolean observedWaitBeforePartnerTip = false;
        boolean observedPartnerTipSync = false;
        boolean observedVolley1 = false;
        boolean observedPlowDeployed = false;
        boolean observedVolley2AndTip2 = false;
        int intakeCycleTick = ZERO_INT;

        for (int tick = ZERO_INT; tick < MAX_AUTO_TICKS; tick++) {
            if (tick < PARTNER_SIM_TIP_TICK) {
                assertEquals(ZERO_INT, autoState.scoredPollenCount);
                observedWaitBeforePartnerTip = true;
            } else if (tick == PARTNER_SIM_TIP_TICK) {
                autoState.confirmExternalHiveTipToCell(FieldConfig.HiveCell.SCORING);
                observedPartnerTipSync = true;
            }

            if (autoState.intakeState == IntakeState.INTAKE) {
                int period = POLL_ENTER_TICKS + POLL_CLEAR_TICKS;
                int phase = intakeCycleTick % period;
                probe.setDistanceMm((phase < POLL_ENTER_TICKS) ? DIST_ENTER_MM : DIST_CLEAR_MM);
                intakeCycleTick++;
            } else {
                probe.setDistanceMm(DIST_CLEAR_MM);
                intakeCycleTick = ZERO_INT;
            }

            redPartner.tickLoop(DT_TEN_MS);
            integrateWheelKinematics(autoRobot, DT_TEN_MS);

            if (autoState.scoredPollenCount == FOUR_INT
                    && autoState.hiveTipCount == ONE_INT
                    && autoState.currentCellPollenCount == FOUR_INT
                    && autoState.activeHiveCell == FieldConfig.HiveCell.SCORING) {
                observedVolley1 = true;
            }
            if (autoState.plowDeployed) {
                observedPlowDeployed = true;
            }
            if (autoState.scoredPollenCount == EIGHT_INT
                    && autoState.hiveTipCount == TWO_INT
                    && autoState.currentCellPollenCount == ZERO_INT
                    && autoState.activeHiveCell == FieldConfig.HiveCell.AUDIENCE) {
                observedVolley2AndTip2 = true;
            }
            if (redPartner.isAutoFinished()) {
                break;
            }
        }

        assertTrue(observedWaitBeforePartnerTip);
        assertTrue(observedPartnerTipSync);
        assertTrue(observedVolley1);
        assertTrue(observedPlowDeployed);
        assertTrue(observedVolley2AndTip2);
        assertTrue(redPartner.isAutoFinished());
        assertEquals(EIGHT_INT, autoState.scoredPollenCount);
        assertEquals(TWO_INT, autoState.hiveTipCount);
        assertEquals(ZERO_INT, autoState.currentCellPollenCount);
        assertTrue(autoState.hiveTipped);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, autoState.activeHiveCell);

        double expectedEndX = autoState.pose.x;
        double expectedEndY = autoState.pose.y;
        double expectedEndHeading = autoState.pose.heading;

        redPartner.stopMatch();
        assertTrue(redPartner.isAutoPoseSaved());

        MatchSession.SessionData loadedSession = MatchSession.loadFromFile(sessionFile);
        assertTrue(loadedSession.hasAutoEndPose());
        assertEquals(FieldConfig.Alliance.RED, loadedSession.resolveAlliance());
        assertEquals(FieldConfig.POSE_NUMBER_SCORING, loadedSession.getPoseNumber());
        assertEquals(expectedEndX, loadedSession.endPose.x, EPS);
        assertEquals(expectedEndY, loadedSession.endPose.y, EPS);
        assertEquals(expectedEndHeading, loadedSession.endPose.headingRad, EPS);

        BioBuzzRobot teleOpRobot = new BioBuzzRobot(
                loadedSession,
                new MockColorProbe(),
                loadedSession.resolveAlliance(),
                loadedSession.getPoseNumber(),
                false);
        RobotState teleOpState = teleOpRobot.getRobotState();
        assertEquals(expectedEndX, teleOpState.pose.x, EPS);
        assertEquals(expectedEndY, teleOpState.pose.y, EPS);
        assertEquals(expectedEndHeading, teleOpState.pose.heading, EPS);
    }

    @Test
    public void verifyPureCodeDeterministicInitAndZeroTeleOpInitServoWrites() {
        RedSoloAuto redSolo = new RedSoloAuto();
        redSolo.telemetry = null;
        redSolo.initialize();

        BioBuzzRobot autoRobot = redSolo.getRobot();
        assertTrue(autoRobot.getTurret().getTurretServo().isFlushedOnce());
        assertTrue(autoRobot.getTurret().getHoodServo().isFlushedOnce());
        assertTrue(autoRobot.getIntakeTransfer().getPlowServo().isFlushedOnce());
        assertTrue(autoRobot.getVision().getLimelightServo().isFlushedOnce());
        assertEquals(
                TurretConfig.TURRET_CENTER_PWM,
                autoRobot.getTurret().getTurretServo().getLastWrittenPosition(),
                EPS);
        assertEquals(
                TurretConfig.DEFAULT_LUT_HOOD_PITCHES[ZERO_INT],
                autoRobot.getTurret().getHoodServo().getTargetPosition(),
                EPS);
        assertEquals(
                ONE_DOUBLE - TurretConfig.DEFAULT_LUT_HOOD_PITCHES[ZERO_INT],
                autoRobot.getTurret().getHoodServo().getLastWrittenPosition(),
                EPS);
        assertEquals(
                IntakeConfig.PLOW_LIFTED_POSITION,
                autoRobot.getIntakeTransfer().getPlowServo().getLastWrittenPosition(),
                EPS);
        assertEquals(
                SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM,
                autoRobot.getVision().getLimelightServo().getLastWrittenPosition(),
                EPS);

        redSolo.tickInitLoop();
        redSolo.startMatch();
        assertFalse(autoRobot.getTurret().getTurretServo().isSoftStartActive());
        assertFalse(autoRobot.getTurret().getHoodServo().isSoftStartActive());
        assertFalse(autoRobot.getIntakeTransfer().getPlowServo().isSoftStartActive());
        assertFalse(autoRobot.getVision().getLimelightServo().isSoftStartActive());
        redSolo.stopMatch();

        Gamepad teleOpGamepad1 = new Gamepad();
        BioBuzzTeleOp teleOp = new BioBuzzTeleOp();
        teleOp.telemetry = null;
        teleOp.setGamepadForTest(teleOpGamepad1);
        teleOp.initialize();

        BioBuzzRobot teleOpRobot = teleOp.getRobot();
        assertFalse(teleOpRobot.getTurret().getTurretServo().isFlushedOnce());
        assertFalse(teleOpRobot.getTurret().getHoodServo().isFlushedOnce());
        assertFalse(teleOpRobot.getIntakeTransfer().getPlowServo().isFlushedOnce());
        assertFalse(teleOpRobot.getVision().getLimelightServo().isFlushedOnce());

        for (int i = ZERO_INT; i < INIT_LOOP_IDLE_TICKS; i++) {
            teleOp.tickInitLoop();
        }
        assertFalse(teleOpRobot.getTurret().getTurretServo().isFlushedOnce());
        assertFalse(teleOpRobot.getTurret().getHoodServo().isFlushedOnce());
        assertFalse(teleOpRobot.getIntakeTransfer().getPlowServo().isFlushedOnce());
        assertFalse(teleOpRobot.getVision().getLimelightServo().isFlushedOnce());

        teleOp.startMatch();
        teleOp.tickLoop(DT_TWENTY_MS);
        assertTrue(teleOpRobot.getTurret().getTurretServo().isFlushedOnce());
        assertTrue(teleOpRobot.getTurret().getHoodServo().isFlushedOnce());
        assertTrue(teleOpRobot.getIntakeTransfer().getPlowServo().isFlushedOnce());
        assertTrue(teleOpRobot.getVision().getLimelightServo().isFlushedOnce());

        RobotState teleOpState = teleOpRobot.getRobotState();
        teleOpRobot.getIntakeTransfer().setPollenCount(THREE_INT);
        teleOpGamepad1.cross = true;
        boolean observedCoupledReverse = false;
        for (int i = ZERO_INT; i < FULL_EMPTY_REVERSE_HOLD_TICKS; i++) {
            teleOp.tickLoop(DT_TWENTY_MS);
            if (teleOpState.intakeState == IntakeState.REVERSING) {
                assertEquals(
                        -IntakeConfig.TRANSFER_REVERSE_POWER,
                        teleOpRobot.getIntakeTransfer().getTransferMotor().getTargetPower(),
                        EPS);
                assertEquals(
                        -IntakeConfig.OUTTAKE_REVERSE_POWER,
                        teleOpRobot.getIntakeTransfer().getOuttakeMotor().getTargetPower(),
                        EPS);
                observedCoupledReverse = true;
            }
        }
        assertTrue(observedCoupledReverse);
        assertEquals(ZERO_INT, teleOpState.pollenCount);
        teleOpGamepad1.cross = false;
        teleOp.tickLoop(DT_TWENTY_MS);
        assertEquals(IntakeState.IDLE, teleOpState.intakeState);
        teleOp.stopMatch();
    }

    @Test
    public void verifyInitLoopGamepad1AllianceSelectorWithoutAutoSession() throws IOException {
        File sessionFile = tempFolder.newFile("manual_init_alliance.json");
        Gamepad gp1 = new Gamepad();
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                false);
        BioBuzzTeleOp teleOp = new BioBuzzTeleOp();
        teleOp.telemetry = null;
        teleOp.setRobotForTest(robot);
        teleOp.setGamepadForTest(gp1);
        teleOp.setSessionFileForTest(sessionFile);
        teleOp.initialize();

        RobotState rs = robot.getRobotState();
        rs.calibratedHMin = CUSTOM_HSV_H_MIN;
        rs.calibratedHMax = CUSTOM_HSV_H_MAX;
        rs.calibratedSMin = CUSTOM_HSV_S_MIN;
        rs.calibratedVMin = CUSTOM_HSV_V_MIN;

        assertEquals(FieldConfig.Alliance.RED, rs.alliance);
        gp1.dpad_right = true;
        teleOp.tickInitLoop();
        gp1.dpad_right = false;
        teleOp.tickInitLoop();
        assertEquals(FieldConfig.Alliance.BLUE, rs.alliance);
        assertEquals(FieldConfig.HiveCell.SCORING, rs.activeHiveCell);
        assertEquals(CUSTOM_HSV_H_MIN, rs.calibratedHMin, EPS);
        assertEquals(CUSTOM_HSV_H_MAX, rs.calibratedHMax, EPS);
        assertEquals(CUSTOM_HSV_S_MIN, rs.calibratedSMin, EPS);
        assertEquals(CUSTOM_HSV_V_MIN, rs.calibratedVMin, EPS);
        MatchSession.SessionData savedBlue = MatchSession.loadFromFile(sessionFile);
        assertEquals(FieldConfig.Alliance.BLUE, savedBlue.resolveAlliance());
        assertFalse(savedBlue.hasAutoEndPose());
        assertEquals(rs.pose.x, savedBlue.beginningPose.x, EPS);

        gp1.dpad_left = true;
        teleOp.tickInitLoop();
        gp1.dpad_left = false;
        teleOp.tickInitLoop();
        assertEquals(FieldConfig.Alliance.RED, rs.alliance);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, rs.activeHiveCell);
        assertEquals(CUSTOM_HSV_H_MIN, rs.calibratedHMin, EPS);
        assertEquals(CUSTOM_HSV_H_MAX, rs.calibratedHMax, EPS);
        assertEquals(CUSTOM_HSV_S_MIN, rs.calibratedSMin, EPS);
        assertEquals(CUSTOM_HSV_V_MIN, rs.calibratedVMin, EPS);
        MatchSession.SessionData savedRed = MatchSession.loadFromFile(sessionFile);
        assertEquals(FieldConfig.Alliance.RED, savedRed.resolveAlliance());
        assertFalse(savedRed.hasAutoEndPose());
        assertEquals(rs.pose.x, savedRed.beginningPose.x, EPS);
        teleOp.stopMatch();
    }

    @Test
    public void verifyPartnerAutoTimeoutPreDislodgesScoringFlowerAndParksWithoutIllegalShot()
            throws IOException {
        File sessionFile = tempFolder.newFile("partner_timeout_pose.json");
        BioBuzzRobot autoRobot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_SCORING,
                true);
        RobotState autoState = autoRobot.getRobotState();

        RedPartnerAuto redPartner = new RedPartnerAuto();
        redPartner.telemetry = null;
        redPartner.setRobotForTest(autoRobot);
        redPartner.setSessionFileForTest(sessionFile);
        redPartner.initialize();
        redPartner.startMatch();

        boolean observedPreDislodgePlow = false;
        boolean everEnteredIntake = false;
        for (int tick = ZERO_INT; tick < MAX_AUTO_TICKS; tick++) {
            redPartner.tickLoop(DT_TEN_MS);
            integrateWheelKinematics(autoRobot, DT_TEN_MS);
            if (autoState.plowDeployed) {
                observedPreDislodgePlow = true;
            }
            if (autoState.intakeState == IntakeState.INTAKE) {
                everEnteredIntake = true;
            }
            if (redPartner.isAutoFinished()) {
                break;
            }
        }

        assertTrue(observedPreDislodgePlow);
        assertFalse(everEnteredIntake);
        assertTrue(redPartner.isAutoFinished());
        assertEquals(ZERO_INT, autoState.scoredPollenCount);
        assertEquals(FOUR_INT, autoState.pollenCount);
        assertEquals(FieldConfig.HiveCell.AUDIENCE, autoState.activeHiveCell);
        redPartner.stopMatch();
    }

    @Test
    public void verifyShootVolleyCommandBoundedFeedingTimeoutPreventsHang() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        robot.getLocalization().resetPose(TELEOP_AIM_X_M, TELEOP_AIM_Y_M, ZERO_DOUBLE);
        robot.getIntakeTransfer().setPollenCount(FOUR_INT);

        ShootVolleyCommand shootCommand = new ShootVolleyCommand(
                robot.getIntakeTransfer(),
                state,
                TurretConfig.AUTO_SHOOT_TIMEOUT_SEC);
        robot.getScheduler().schedule(shootCommand);

        boolean enteredFeeding = false;
        for (int tick = ZERO_INT; tick < MAX_SHOOT_TICKS; tick++) {
            robot.tick(DT_TWENTY_MS);
            if (state.intakeState == IntakeState.FEEDINGTOTURRET) {
                enteredFeeding = true;
                break;
            }
        }
        assertTrue(enteredFeeding);
        assertFalse(shootCommand.isFinished());

        state.turretForceStow = true;
        double feedingWaitSec = ZERO_DOUBLE;
        boolean finishedByTimeout = false;
        for (int tick = ZERO_INT; tick < MAX_FEED_TIMEOUT_TICKS; tick++) {
            robot.tick(DT_TWENTY_MS);
            feedingWaitSec += DT_TWENTY_MS;
            if (shootCommand.isFinished()) {
                finishedByTimeout = true;
                break;
            }
        }
        assertTrue(finishedByTimeout);
        assertTrue(feedingWaitSec <= TurretConfig.AUTO_FEED_TIMEOUT_SEC + DT_TWENTY_MS + EPS);
        assertEquals(IntakeState.IDLE, robot.getIntakeTransfer().getState());
        assertFalse(state.shootRequested);
    }

    @Test
    public void verifyVisionForageAndScoreCommandPausesScanDuringPitchBlankout() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        VisionSubsystem vision = robot.getVision();
        state.matchElapsedSec = ZERO_DOUBLE;
        robot.getLocalization().resetPose(FORAGE_OPEN_POSE_X_M, FORAGE_OPEN_POSE_Y_M, ZERO_DOUBLE);

        VisionForageAndScoreCommand forageCommand = new VisionForageAndScoreCommand(
                robot.getDrivetrain(),
                robot.getIntakeTransfer(),
                vision,
                state,
                false);
        robot.getScheduler().schedule(forageCommand);
        assertTrue(vision.isBlankoutActive());

        for (int tick = ZERO_INT; tick < BLANKOUT_CHECK_TICKS; tick++) {
            robot.tick(DT_TEN_MS);
            assertTrue(vision.isBlankoutActive());
            assertEquals(ZERO_DOUBLE, state.desiredDriveInput.omega, EPS);
            assertEquals(ZERO_DOUBLE, state.wheelPowerFR, EPS);
            assertFalse(forageCommand.isFinished());
        }

        boolean observedSearchOmegaAfterBlankout = false;
        double postBlankoutElapsedSec = ZERO_DOUBLE;
        for (int tick = ZERO_INT; tick < MAX_AUTO_TICKS; tick++) {
            boolean wasBlanked = vision.isBlankoutActive();
            robot.tick(DT_TEN_MS);
            integrateWheelKinematics(robot, DT_TEN_MS);
            if (!wasBlanked && !vision.isBlankoutActive()) {
                postBlankoutElapsedSec += DT_TEN_MS;
                if (Math.abs(state.desiredDriveInput.omega) > EPS) {
                    observedSearchOmegaAfterBlankout = true;
                }
            }
            if (forageCommand.isFinished()) {
                break;
            }
        }
        assertTrue(
                "omega=" + observedSearchOmegaAfterBlankout
                        + " finished=" + forageCommand.isFinished()
                        + " pose=" + state.pose.x + "," + state.pose.y + "," + state.pose.heading
                        + " intake=" + state.intakeState + " pollen=" + state.pollenCount,
                observedSearchOmegaAfterBlankout);
        assertTrue(forageCommand.isFinished());
        assertTrue(postBlankoutElapsedSec >= MIN_POST_BLANKOUT_SCAN_SEC);
    }

    private static void verifyPresetMetadata(
            BioBuzzAutoEngine autoOpMode,
            FieldConfig.Alliance expectedAlliance,
            BioBuzzAutoEngine.AutoRoutine expectedRoutine,
            int expectedPoseNumber) {
        Autonomous annotation = autoOpMode.getClass().getAnnotation(Autonomous.class);
        assertNotNull(annotation);
        assertEquals(EXPECTED_GROUP, annotation.group());
        assertEquals(EXPECTED_PRESELECT_TELEOP, annotation.preselectTeleOp());
        assertEquals(expectedAlliance, autoOpMode.getAlliance());
        assertEquals(expectedRoutine, autoOpMode.getRoutine());
        assertEquals(expectedPoseNumber, autoOpMode.getStartPoseNumber());
    }

    private static void tapCross(BioBuzzTeleOp teleOp, Gamepad gamepad) {
        gamepad.cross = true;
        for (int i = ZERO_INT; i < TAP_HOLD_TICKS; i++) {
            teleOp.tickLoop(DT_TWENTY_MS);
        }
        gamepad.cross = false;
        teleOp.tickLoop(DT_TWENTY_MS);
    }

    private static void tapCircle(BioBuzzTeleOp teleOp, Gamepad gamepad) {
        gamepad.circle = true;
        for (int i = ZERO_INT; i < TAP_HOLD_TICKS; i++) {
            teleOp.tickLoop(DT_TWENTY_MS);
        }
        gamepad.circle = false;
        teleOp.tickLoop(DT_TWENTY_MS);
    }

    private static void integrateWheelKinematics(BioBuzzRobot robot, double dtSeconds) {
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
