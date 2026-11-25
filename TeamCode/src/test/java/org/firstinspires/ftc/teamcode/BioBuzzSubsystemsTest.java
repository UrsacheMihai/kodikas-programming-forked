package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.lang.reflect.Proxy;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.firstinspires.ftc.teamcode.config.ChassisConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.HardwarePorts;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.SensorConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.BioBuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.junit.Test;
import org.kodikas.ftclib.hardware.PowerBudgeter;
import org.kodikas.ftclib.math.Pose2d;

public class BioBuzzSubsystemsTest {

    private static final double EPS = 1.0e-5;
    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final int TWO_INT = 2;
    private static final int THREE_INT = 3;
    private static final int FOUR_INT = 4;
    private static final int EIGHT_INT = 8;
    private static final int TEN_INT = 10;
    private static final int TWELVE_INT = 12;
    private static final int TWENTY_INT = 20;
    private static final int THIRTY_INT = 30;
    private static final int FORTY_TWO_INT = 42;
    private static final long ZERO_LONG = 0L;
    private static final double ZERO_DOUBLE = 0.0;
    private static final double ONE_DOUBLE = 1.0;
    private static final double DT_TEN_MS = 0.010;
    private static final double DT_TWENTY_FIVE_MS = 0.025;
    private static final double SIM_STEP_X_M = 0.05;
    private static final double SIM_GLITCH_JUMP_M = 1.25;
    private static final double SMALL_VISION_OFFSET_M = 0.10;
    private static final double SHORT_BLANKOUT_SEC = 0.05;
    private static final double VALID_LATENCY_SEC = 0.02;
    private static final double VALID_LATENCY_MS = 20.0;
    private static final long VALID_STALENESS_MS = 10L;
    private static final double VALID_TAG_AREA = 1.5;
    private static final double VALID_TAG_DIST_M = 1.4;
    private static final int RED_TAG_ID = 34;
    private static final double DROOP_VOLTAGE = 10.5;
    private static final double SAGGED_BATTERY_VOLTAGE = 10.2;
    private static final double MEASURED_SAGGED_RPM = 4850.0;
    private static final double TEN_PERCENT_DROP_SCALE = 0.90;
    private static final double STALLED_MOTOR_RPM = 1000.0;
    private static final double FAR_SHOT_POWER = 0.94;
    private static final double FAR_SHOT_POSE_X_M = 0.20;
    private static final double FAR_SHOT_TARGET_X_M = 3.60;
    private static final String METHOD_GET_VELOCITY = "getVelocity";
    private static final double TEST_AIM_POSE_X_M = 0.65;
    private static final double TEST_AIM_POSE_Y_M = 1.4366;
    private static final double TEST_REAR_HEADING_RAD = Math.PI;
    private static final double DRIVE_FWD_FULL = 1.0;
    private static final double DRIVE_STRAFE_FULL = 1.0;
    private static final double DRIVE_OMEGA_FULL = 1.0;
    private static final double DRIVE_HALF = 0.5;
    private static final double DIST_CLEAR_MM = 65.0;
    private static final double DIST_ENTER_MM = 28.0;
    private static final float YELLOW_R = 0.90f;
    private static final float YELLOW_G = 0.70f;
    private static final float YELLOW_B = 0.10f;
    private static final float BLUE_R = 0.10f;
    private static final float BLUE_G = 0.20f;
    private static final float BLUE_B = 0.90f;

    private static final class MockColorProbe implements IntakeTransferSubsystem.ColorProximityProbe {

        private double distanceMm = DIST_CLEAR_MM;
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
            outRgb[ONE_INT + ONE_INT] = blue;
        }
    }

    @Test
    public void verifyLocalizationEsdGuardAndAdvisoryVisionFusion() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        Pose2d startPose = new Pose2d();
        startPose.copyFrom(state.pose);

        assertTrue(robot.getLocalization().injectSimulatedOdometry(
                startPose.x + SIM_STEP_X_M,
                startPose.y,
                startPose.heading,
                ZERO_DOUBLE,
                ZERO_DOUBLE,
                ZERO_DOUBLE,
                DT_TEN_MS));
        assertEquals(ZERO_INT, state.esdGlitchCount);

        assertFalse(robot.getLocalization().injectSimulatedOdometry(
                startPose.x + SIM_GLITCH_JUMP_M,
                startPose.y,
                startPose.heading,
                ZERO_DOUBLE,
                ZERO_DOUBLE,
                ZERO_DOUBLE,
                DT_TEN_MS));
        assertEquals(ONE_INT, state.esdGlitchCount);

        assertFalse(robot.getLocalization().injectSimulatedOdometry(
                Double.NaN,
                startPose.y,
                startPose.heading,
                ZERO_DOUBLE,
                ZERO_DOUBLE,
                ZERO_DOUBLE,
                DT_TEN_MS));
        assertEquals(ONE_INT + ONE_INT, state.esdGlitchCount);

        state.timeSinceCameraPitchMoveSec = SHORT_BLANKOUT_SEC;
        state.visionMeasurement.set(
                state.pose.x + SMALL_VISION_OFFSET_M,
                state.pose.y,
                state.pose.heading,
                VALID_LATENCY_SEC,
                VALID_TAG_AREA,
                VALID_TAG_DIST_M,
                RED_TAG_ID,
                true);
        state.visionMeasurementFresh = true;
        robot.getLocalization().compute(DT_TEN_MS);
        assertEquals(ONE_INT, state.visionRejectedCount);

        double beforeFusionX = state.pose.x;
        assertTrue(robot.getVision().processAprilTagObservation(
                beforeFusionX - FieldConfig.FIELD_HALF_METERS + SMALL_VISION_OFFSET_M,
                state.pose.y - FieldConfig.FIELD_HALF_METERS,
                state.pose.heading,
                VALID_LATENCY_MS,
                VALID_STALENESS_MS,
                VALID_TAG_AREA,
                VALID_TAG_DIST_M,
                RED_TAG_ID));
        robot.tick(DT_TEN_MS);
        assertEquals(ONE_INT, state.visionAcceptedCount);
        assertTrue(state.pose.x > beforeFusionX);
        assertTrue((state.pose.x - beforeFusionX) <= SensorConfig.VISION_MAX_NUDGE_M + EPS);
    }

    @Test
    public void verifyTurretTwoStageWarmIdleVoltageLockAndStow() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        robot.getLocalization().resetPose(TEST_AIM_POSE_X_M, TEST_AIM_POSE_Y_M, ZERO_DOUBLE);

        robot.tick(DT_TEN_MS);
        assertEquals(ZERO_DOUBLE, state.commandedFlywheelPower, EPS);
        assertFalse(state.flywheelAtScoringSpeed);
        assertFalse(state.readyToFire);

        robot.getIntakeTransfer().requestState(IntakeState.INTAKE);
        for (int i = ZERO_INT; i < TWENTY_INT; i++) {
            robot.tick(DT_TEN_MS);
        }
        assertEquals(TurretConfig.FLYWHEEL_WARM_IDLE_POWER, state.commandedFlywheelPower, EPS);
        assertFalse(state.flywheelAtScoringSpeed);
        assertFalse(state.readyToFire);
        assertTrue(state.commandedHoodPitch >= TurretConfig.HOOD_MIN_CLAMP - EPS);
        assertTrue(state.commandedHoodPitch <= TurretConfig.HOOD_MAX_CLAMP + EPS);

        state.shootRequested = true;
        for (int i = ZERO_INT; i < TWENTY_INT; i++) {
            robot.tick(DT_TEN_MS);
        }
        assertTrue(state.commandedFlywheelPower > TurretConfig.FLYWHEEL_WARM_IDLE_POWER);
        assertTrue(state.flywheelAtScoringSpeed);

        robot.getHubManager().setSimulatedBatteryVoltage(DROOP_VOLTAGE);
        for (int i = ZERO_INT; i < TWENTY_INT; i++) {
            robot.tick(DT_TEN_MS);
        }
        double expectedVoltageScale = IntakeConfig.NOMINAL_BATTERY_VOLTAGE / DROOP_VOLTAGE;
        double expectedApplied = Math.min(
                ONE_DOUBLE,
                state.commandedFlywheelPower * expectedVoltageScale);
        assertEquals(
                expectedApplied,
                robot.getTurret().getLeftFlywheel().getLastAppliedPower(),
                EPS);

        robot.getIntakeTransfer().setPlowDeployed(true);
        state.shootRequested = false;
        robot.tick(DT_TEN_MS);
        assertTrue(state.shotSolution.stowed);
        assertEquals(ZERO_DOUBLE, state.shotSolution.turretYawRad, EPS);
        assertEquals(TurretConfig.TURRET_CENTER_PWM, state.shotSolution.turretServoNormalized, EPS);

        robot.getIntakeTransfer().setPlowDeployed(false);
        robot.getLocalization().resetPose(TEST_AIM_POSE_X_M, TEST_AIM_POSE_Y_M, TEST_REAR_HEADING_RAD);
        robot.tick(DT_TEN_MS);
        assertTrue(state.shotSolution.inRearBlindSpot);
        assertTrue(state.shotSolution.stowed);

        state.shootRequested = true;
        robot.tick(DT_TEN_MS);
        assertFalse(state.shotSolution.stowed);
        assertTrue(Math.abs(state.shotSolution.headingAssistOmegaRadPerSec) > EPS);
    }

    @Test
    public void verifyDrivetrainMecanumLateralMultiplierAndDesaturation() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        state.driveCentricity = ChassisConfig.DriveCentricity.ROBOT_CENTRIC;
        state.turretAssistEnabled = false;
        robot.getDrivetrain().setDriveCommand(ZERO_DOUBLE, ZERO_DOUBLE, ZERO_DOUBLE, true);
        robot.tick(DT_TEN_MS);
        assertEquals(ZERO_DOUBLE, state.wheelPowerFL, EPS);
        assertEquals(ZERO_DOUBLE, state.wheelPowerFR, EPS);
        assertEquals(ZERO_DOUBLE, state.wheelPowerBL, EPS);
        assertEquals(ZERO_DOUBLE, state.wheelPowerBR, EPS);

        robot.getDrivetrain().setDriveCommand(ZERO_DOUBLE, DRIVE_HALF, ZERO_DOUBLE, true);
        robot.tick(DT_TEN_MS);

        double expectedLateral = ChassisConfig.applyStaticFeedforward(
                DRIVE_HALF * ChassisConfig.LATERAL_MULTIPLIER);
        assertEquals(-expectedLateral, state.wheelPowerFL, EPS);
        assertEquals(expectedLateral, state.wheelPowerFR, EPS);
        assertEquals(expectedLateral, state.wheelPowerBL, EPS);
        assertEquals(-expectedLateral, state.wheelPowerBR, EPS);

        state.slowModeActive = true;
        robot.tick(DT_TEN_MS);
        double expectedSlowLateral = ChassisConfig.applyStaticFeedforward(
                DRIVE_HALF * ChassisConfig.LATERAL_MULTIPLIER * ChassisConfig.SLOW_MODE_SCALE);
        assertEquals(expectedSlowLateral, state.wheelPowerFR, EPS);

        state.slowModeActive = false;
        robot.getDrivetrain().setDriveCommand(DRIVE_FWD_FULL, DRIVE_STRAFE_FULL, DRIVE_OMEGA_FULL, true);
        robot.tick(DT_TEN_MS);
        double maxWheel = Math.max(
                Math.max(Math.abs(state.wheelPowerFL), Math.abs(state.wheelPowerFR)),
                Math.max(Math.abs(state.wheelPowerBL), Math.abs(state.wheelPowerBR)));
        assertEquals(ONE_DOUBLE, maxWheel, EPS);
    }

    @Test
    public void verifyIntakeStateGatedPollingFourBallCutoffAndOuttakeVolleyTip() {
        MockColorProbe probe = new MockColorProbe();
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                probe,
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        robot.getLocalization().resetPose(TEST_AIM_POSE_X_M, TEST_AIM_POSE_Y_M, ZERO_DOUBLE);

        for (int i = ZERO_INT; i < TEN_INT; i++) {
            robot.tick(DT_TWENTY_FIVE_MS);
        }
        assertEquals(ZERO_LONG, state.colorSensorPollCount);

        robot.getIntakeTransfer().requestState(IntakeState.INTAKE);
        probe.setReading(DIST_ENTER_MM, BLUE_R, BLUE_G, BLUE_B);
        robot.tick(DT_TWENTY_FIVE_MS);
        assertEquals(ONE_INT, (int) state.colorSensorPollCount);
        assertEquals(ZERO_INT, state.pollenCount);
        probe.setReading(DIST_CLEAR_MM, BLUE_R, BLUE_G, BLUE_B);
        for (int waitTick = ZERO_INT; waitTick < FOUR_INT; waitTick++) {
            robot.tick(DT_TWENTY_FIVE_MS);
        }
        assertEquals(ZERO_INT, state.pollenCount);

        probe.setReading(ZERO_DOUBLE, YELLOW_R, YELLOW_G, YELLOW_B);
        robot.tick(DT_TWENTY_FIVE_MS);
        assertEquals(ZERO_INT, state.pollenCount);

        for (int ball = ZERO_INT; ball < FOUR_INT; ball++) {
            probe.setReading(DIST_CLEAR_MM, YELLOW_R, YELLOW_G, YELLOW_B);
            for (int waitTick = ZERO_INT; waitTick < FOUR_INT; waitTick++) {
                robot.tick(DT_TWENTY_FIVE_MS);
            }
            probe.setReading(DIST_ENTER_MM, YELLOW_R, YELLOW_G, YELLOW_B);
            robot.tick(DT_TWENTY_FIVE_MS);
        }

        assertEquals(FOUR_INT, state.pollenCount);
        assertEquals(IntakeState.FULL, state.intakeState);
        assertEquals(ZERO_DOUBLE, robot.getIntakeTransfer().getTransferMotor().getTargetPower(), EPS);

        long pollsWhenFull = state.colorSensorPollCount;
        for (int i = ZERO_INT; i < TEN_INT; i++) {
            robot.tick(DT_TWENTY_FIVE_MS);
        }
        assertEquals(pollsWhenFull, state.colorSensorPollCount);

        FieldConfig.HiveCell initialCell = state.activeHiveCell;
        state.shootRequested = true;
        robot.getIntakeTransfer().startFeeding();
        for (int i = ZERO_INT; i < THIRTY_INT; i++) {
            robot.tick(DT_TWENTY_FIVE_MS);
            if (state.intakeState == IntakeState.IDLE) {
                break;
            }
        }
        assertEquals(IntakeState.IDLE, state.intakeState);
        assertEquals(ZERO_INT, state.pollenCount);
        assertEquals(FOUR_INT, state.scoredPollenCount);
        assertTrue(state.hiveTipped);
        assertEquals(ONE_INT, state.hiveTipCount);
        assertEquals(ZERO_INT, state.currentCellPollenCount);
        FieldConfig.HiveCell secondCell = FieldConfig.getOppositeHiveCell(initialCell);
        assertNotEquals(initialCell, state.activeHiveCell);
        assertEquals(secondCell, state.activeHiveCell);

        robot.tick(DT_TWENTY_FIVE_MS);
        assertFalse(state.hiveEntranceReachable);
        assertFalse(state.readyToFire);

        robot.getLocalization().resetPose(
                TEST_AIM_POSE_X_M,
                FieldConfig.HIVE_SCORING_CELL_Y_M,
                ZERO_DOUBLE);
        robot.getIntakeTransfer().setPollenCount(FOUR_INT);
        robot.getIntakeTransfer().startFeeding();
        for (int i = ZERO_INT; i < THIRTY_INT; i++) {
            robot.tick(DT_TWENTY_FIVE_MS);
            if (state.intakeState == IntakeState.IDLE) {
                break;
            }
        }
        assertEquals(EIGHT_INT, state.scoredPollenCount);
        assertTrue(state.hiveTipped);
        assertEquals(ONE_INT, state.hiveTipCount);
        assertEquals(FOUR_INT, state.currentCellPollenCount);
        assertEquals(secondCell, state.activeHiveCell);

        robot.getIntakeTransfer().setPollenCount(FOUR_INT);
        robot.getIntakeTransfer().startFeeding();
        for (int i = ZERO_INT; i < THIRTY_INT; i++) {
            robot.tick(DT_TWENTY_FIVE_MS);
            if (state.intakeState == IntakeState.IDLE) {
                break;
            }
        }
        assertEquals(TWELVE_INT, state.scoredPollenCount);
        assertTrue(state.hiveTipped);
        assertEquals(TWO_INT, state.hiveTipCount);
        assertEquals(ZERO_INT, state.currentCellPollenCount);
        assertEquals(initialCell, state.activeHiveCell);
    }

    @Test
    public void verifyZeroPollenShootAndFeedDoesNotDeadlock() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        robot.getLocalization().resetPose(TEST_AIM_POSE_X_M, TEST_AIM_POSE_Y_M, ZERO_DOUBLE);

        robot.tick(DT_TWENTY_FIVE_MS);
        assertEquals(ZERO_INT, state.pollenCount);
        assertEquals(IntakeState.IDLE, state.intakeState);
        assertEquals(ZERO_DOUBLE, state.commandedFlywheelPower, EPS);
        assertFalse(state.flywheelAtScoringSpeed);
        assertFalse(state.readyToFire);

        state.shootRequested = true;
        robot.getIntakeTransfer().startFeeding();
        boolean observedOuttakeDriving = false;
        boolean returnedToIdle = false;
        for (int i = ZERO_INT; i < THIRTY_INT; i++) {
            robot.tick(DT_TWENTY_FIVE_MS);
            if (robot.getIntakeTransfer().getOuttakeMotor().getLastAppliedPower() > EPS) {
                observedOuttakeDriving = true;
            }
            if (observedOuttakeDriving && state.intakeState == IntakeState.IDLE) {
                returnedToIdle = true;
                break;
            }
        }
        assertTrue(state.commandedFlywheelPower > TurretConfig.FLYWHEEL_WARM_IDLE_POWER);
        assertTrue(state.flywheelAtScoringSpeed);
        assertTrue(state.readyToFire);
        assertTrue(observedOuttakeDriving);
        assertTrue(returnedToIdle);
        assertEquals(IntakeState.IDLE, state.intakeState);
        assertEquals(ZERO_INT, state.scoredPollenCount);
    }

    @Test
    public void verifyEarlyMidVolleyInterruptionAccountsOnlyClearedBalls() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        robot.getLocalization().resetPose(TEST_AIM_POSE_X_M, TEST_AIM_POSE_Y_M, ZERO_DOUBLE);
        robot.getIntakeTransfer().setPollenCount(FOUR_INT);

        state.shootRequested = true;
        robot.getIntakeTransfer().startFeeding();
        for (int i = ZERO_INT; i < TWENTY_INT; i++) {
            robot.tick(DT_TWENTY_FIVE_MS);
            if (state.scoredPollenCount >= TWO_INT) {
                break;
            }
        }
        assertTrue(state.scoredPollenCount >= TWO_INT);
        assertTrue(state.scoredPollenCount < FOUR_INT);
        int scoredBeforeCancel = state.scoredPollenCount;
        int remainingBeforeCancel = state.pollenCount;
        assertEquals(FOUR_INT, scoredBeforeCancel + remainingBeforeCancel);

        state.shootRequested = false;
        robot.getIntakeTransfer().requestState(IntakeState.IDLE);
        robot.tick(DT_TWENTY_FIVE_MS);
        assertEquals(scoredBeforeCancel, state.scoredPollenCount);
        assertEquals(remainingBeforeCancel, state.pollenCount);
    }

    @Test
    public void verifyClosedLoopFlywheelVoltageCapSchmittHoldAndStallFault() {
        double[] leftRpmHolder = new double[] {MEASURED_SAGGED_RPM};
        double[] rightRpmHolder = new double[] {MEASURED_SAGGED_RPM};
        DcMotorEx leftMotor = createMockFlywheelMotor(leftRpmHolder);
        DcMotorEx rightMotor = createMockFlywheelMotor(rightRpmHolder);

        PowerBudgeter budgeter = new PowerBudgeter(ChassisConfig.HAS_EXTERNAL_SERVO_POWER_INJECTOR);
        budgeter.update(SAGGED_BATTERY_VOLTAGE);
        RobotState state = new RobotState();
        state.batteryVoltage = SAGGED_BATTERY_VOLTAGE;
        state.pose.set(FAR_SHOT_POSE_X_M, TEST_AIM_POSE_Y_M, ZERO_DOUBLE);
        state.activeHiveTarget.set(FAR_SHOT_TARGET_X_M, TEST_AIM_POSE_Y_M);
        state.pollenCount = FOUR_INT;
        state.shootRequested = true;

        TurretSubsystem turret = new TurretSubsystem(
                leftMotor,
                rightMotor,
                null,
                null,
                budgeter,
                state);

        for (int i = ZERO_INT; i < EIGHT_INT; i++) {
            turret.readSensors(DT_TWENTY_FIVE_MS);
            turret.compute(DT_TWENTY_FIVE_MS);
            turret.writeActuators();
        }

        assertEquals(FAR_SHOT_POWER, state.commandedFlywheelPower, EPS);
        assertTrue(state.flywheelAtScoringSpeed);
        assertTrue(state.readyToFire);
        assertFalse(state.flywheelFaultDetected);

        leftRpmHolder[ZERO_INT] = MEASURED_SAGGED_RPM * TEN_PERCENT_DROP_SCALE;
        rightRpmHolder[ZERO_INT] = MEASURED_SAGGED_RPM * TEN_PERCENT_DROP_SCALE;
        turret.readSensors(DT_TWENTY_FIVE_MS);
        turret.compute(DT_TWENTY_FIVE_MS);
        turret.writeActuators();

        assertTrue(state.flywheelAtScoringSpeed);
        assertTrue(state.readyToFire);
        assertFalse(state.flywheelFaultDetected);

        leftRpmHolder[ZERO_INT] = MEASURED_SAGGED_RPM;
        rightRpmHolder[ZERO_INT] = STALLED_MOTOR_RPM;
        for (int i = ZERO_INT; i < TEN_INT; i++) {
            turret.readSensors(DT_TWENTY_FIVE_MS);
            turret.compute(DT_TWENTY_FIVE_MS);
            turret.writeActuators();
        }

        assertTrue(state.flywheelFaultDetected);
        assertFalse(state.flywheelAtScoringSpeed);
        assertFalse(state.readyToFire);

        leftRpmHolder[ZERO_INT] = ZERO_DOUBLE;
        rightRpmHolder[ZERO_INT] = ZERO_DOUBLE;
        turret.readSensors(DT_TWENTY_FIVE_MS);
        turret.compute(DT_TWENTY_FIVE_MS);
        turret.writeActuators();
        assertTrue(state.flywheelFaultDetected);
        assertFalse(state.flywheelAtScoringSpeed);
        assertFalse(state.readyToFire);
    }

    @Test
    public void verifyDeferredPostVolleyHiveFlipAndOuttakeDrivetrainPriority() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();
        assertEquals(
                PowerBudgeter.PriorityTier.DRIVETRAIN,
                robot.getIntakeTransfer().getOuttakeMotor().getPriorityTier());

        robot.getLocalization().resetPose(TEST_AIM_POSE_X_M, TEST_AIM_POSE_Y_M, ZERO_DOUBLE);
        state.currentCellPollenCount = TWO_INT + ONE_INT;
        robot.getIntakeTransfer().setPollenCount(FOUR_INT);

        state.shootRequested = true;
        robot.getIntakeTransfer().startFeeding();

        boolean observedMidVolleyDeferred = false;
        for (int i = ZERO_INT; i < THIRTY_INT; i++) {
            robot.tick(DT_TWENTY_FIVE_MS);
            if (state.intakeState == IntakeState.FEEDINGTOTURRET
                    && state.scoredPollenCount >= ONE_INT
                    && state.pollenCount > ZERO_INT) {
                assertEquals(FieldConfig.HiveCell.AUDIENCE, state.activeHiveCell);
                assertEquals(ZERO_INT, state.hiveTipCount);
                assertTrue(state.pendingHiveFlipCount >= ONE_INT);
                observedMidVolleyDeferred = true;
            }
            if (state.intakeState == IntakeState.IDLE) {
                break;
            }
        }

        assertTrue(observedMidVolleyDeferred);
        assertEquals(IntakeState.IDLE, state.intakeState);
        assertEquals(FOUR_INT, state.scoredPollenCount);
        assertEquals(ONE_INT, state.hiveTipCount);
        assertEquals(ZERO_INT, state.pendingHiveFlipCount);
        assertEquals(FieldConfig.HiveCell.SCORING, state.activeHiveCell);
        assertEquals(TWO_INT + ONE_INT, state.currentCellPollenCount);
    }

    @Test
    public void verifyUnderHiveCanopyCompleteInhibitSuppressesSotmAndFlywheelBoost() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);
        RobotState state = robot.getRobotState();

        robot.getLocalization().resetPose(
                FieldConfig.HIVE_CENTER_X_M,
                FieldConfig.HIVE_CENTER_Y_M,
                TEST_REAR_HEADING_RAD);
        state.shootRequested = true;
        for (int i = ZERO_INT; i < TWENTY_INT; i++) {
            robot.tick(DT_TEN_MS);
        }

        assertTrue(state.underHiveCanopy);
        assertTrue(state.shotSolution.stowed);
        assertEquals(ZERO_DOUBLE, state.shotSolution.turretYawRad, EPS);
        assertEquals(TurretConfig.TURRET_CENTER_PWM, state.shotSolution.turretServoNormalized, EPS);
        assertEquals(ZERO_DOUBLE, state.shotSolution.headingAssistOmegaRadPerSec, EPS);
        assertFalse(state.readyToFire);
        assertFalse(state.flywheelAtScoringSpeed);
        assertEquals(ZERO_DOUBLE, state.commandedFlywheelPower, EPS);

        robot.getIntakeTransfer().setPollenCount(TWO_INT);
        for (int i = ZERO_INT; i < TWENTY_INT; i++) {
            robot.tick(DT_TEN_MS);
        }
        assertTrue(state.underHiveCanopy);
        assertTrue(state.shotSolution.stowed);
        assertFalse(state.readyToFire);
        assertFalse(state.flywheelAtScoringSpeed);
        assertEquals(TurretConfig.FLYWHEEL_WARM_IDLE_POWER, state.commandedFlywheelPower, EPS);

        robot.getLocalization().resetPose(TEST_AIM_POSE_X_M, TEST_AIM_POSE_Y_M, ZERO_DOUBLE);
        for (int i = ZERO_INT; i < THIRTY_INT; i++) {
            robot.tick(DT_TEN_MS);
        }
        assertFalse(state.underHiveCanopy);
        assertFalse(state.shotSolution.stowed);
        assertTrue(state.flywheelAtScoringSpeed);
    }

    @Test
    public void verifyCoupledTransferAndOuttakeReverseClearsAllPollenAfterOneSecond() {
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                new MockColorProbe(),
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                false);
        RobotState state = robot.getRobotState();
        robot.getIntakeTransfer().setPollenCount(THREE_INT);
        assertEquals(THREE_INT, state.pollenCount);

        robot.getIntakeTransfer().requestState(IntakeState.REVERSING);
        robot.tick(DT_TWENTY_FIVE_MS);
        assertEquals(
                -IntakeConfig.TRANSFER_REVERSE_POWER,
                robot.getIntakeTransfer().getTransferMotor().getTargetPower(),
                EPS);
        assertEquals(
                -IntakeConfig.OUTTAKE_REVERSE_POWER,
                robot.getIntakeTransfer().getOuttakeMotor().getTargetPower(),
                EPS);

        for (int i = ZERO_INT; i < FORTY_TWO_INT; i++) {
            robot.tick(DT_TWENTY_FIVE_MS);
        }
        assertEquals(ZERO_INT, state.pollenCount);
    }

    @Test
    public void verifyBioBuzzRobotHardwareMapResolvesFrontBackDriveSwapAndPolarities() {
        DcMotorSimple.Direction[] xmlFlDir = new DcMotorSimple.Direction[ONE_INT];
        DcMotorSimple.Direction[] xmlFrDir = new DcMotorSimple.Direction[ONE_INT];
        DcMotorSimple.Direction[] xmlBlDir = new DcMotorSimple.Direction[ONE_INT];
        DcMotorSimple.Direction[] xmlBrDir = new DcMotorSimple.Direction[ONE_INT];
        DcMotorSimple.Direction[] transferDir = new DcMotorSimple.Direction[ONE_INT];
        DcMotorSimple.Direction[] rightFlyDir = new DcMotorSimple.Direction[ONE_INT];
        double[] xmlFlPwr = new double[ONE_INT];
        double[] xmlFrPwr = new double[ONE_INT];
        double[] xmlBlPwr = new double[ONE_INT];
        double[] xmlBrPwr = new double[ONE_INT];

        DcMotorEx xmlFl = createRecordingMotor(xmlFlDir, xmlFlPwr);
        DcMotorEx xmlFr = createRecordingMotor(xmlFrDir, xmlFrPwr);
        DcMotorEx xmlBl = createRecordingMotor(xmlBlDir, xmlBlPwr);
        DcMotorEx xmlBr = createRecordingMotor(xmlBrDir, xmlBrPwr);
        DcMotorEx transferMotor = createRecordingMotor(transferDir, new double[ONE_INT]);
        DcMotorEx rightFlyMotor = createRecordingMotor(rightFlyDir, new double[ONE_INT]);

        Map<String, Object> namedDevices = new HashMap<>();
        namedDevices.put(HardwarePorts.FL_MOTOR, xmlFl);
        namedDevices.put(HardwarePorts.FR_MOTOR, xmlFr);
        namedDevices.put(HardwarePorts.BL_MOTOR, xmlBl);
        namedDevices.put(HardwarePorts.BR_MOTOR, xmlBr);
        namedDevices.put(HardwarePorts.TRANSFER_MOTOR, transferMotor);
        namedDevices.put(HardwarePorts.R_TURRET_MOTOR, rightFlyMotor);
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

        BioBuzzRobot robot = new BioBuzzRobot(
                map,
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                true);

        assertEquals(ChassisConfig.BL_DIRECTION, xmlFlDir[ZERO_INT]);
        assertEquals(ChassisConfig.BR_DIRECTION, xmlFrDir[ZERO_INT]);
        assertEquals(ChassisConfig.FL_DIRECTION, xmlBlDir[ZERO_INT]);
        assertEquals(ChassisConfig.FR_DIRECTION, xmlBrDir[ZERO_INT]);
        assertEquals(DcMotorSimple.Direction.REVERSE, transferDir[ZERO_INT]);
        assertEquals(DcMotorSimple.Direction.FORWARD, rightFlyDir[ZERO_INT]);
        assertEquals("FLMotor", HardwarePorts.FL_MOTOR);
        assertEquals("BLMotor", HardwarePorts.BL_MOTOR);
        assertEquals("FRMotor", HardwarePorts.FR_MOTOR);
        assertEquals("BRMotor", HardwarePorts.BR_MOTOR);

        robot.getDrivetrain().getFlMotor().setTargetPower(DRIVE_HALF);
        robot.getDrivetrain().getFlMotor().flush(DT_TEN_MS);
        assertTrue(xmlBlPwr[ZERO_INT] > EPS);
        assertEquals(ZERO_DOUBLE, xmlFlPwr[ZERO_INT], EPS);
        assertEquals(ZERO_DOUBLE, xmlFrPwr[ZERO_INT], EPS);
        assertEquals(ZERO_DOUBLE, xmlBrPwr[ZERO_INT], EPS);
    }

    private static DcMotorEx createRecordingMotor(
            DcMotorSimple.Direction[] dirHolder,
            double[] powerHolder) {
        return (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(),
                new Class<?>[] {DcMotorEx.class},
                (proxy, method, args) -> {
                    String name = method.getName();
                    if ("setDirection".equals(name) && args != null && args.length == ONE_INT) {
                        dirHolder[ZERO_INT] = (DcMotorSimple.Direction) args[ZERO_INT];
                        return null;
                    }
                    if ("setPower".equals(name) && args != null && args.length == ONE_INT) {
                        powerHolder[ZERO_INT] = ((Double) args[ZERO_INT]).doubleValue();
                        return null;
                    }
                    Class<?> returnType = method.getReturnType();
                    if (returnType == double.class) {
                        return ZERO_DOUBLE;
                    }
                    if (returnType == boolean.class) {
                        return false;
                    }
                    if (returnType == int.class) {
                        return ZERO_INT;
                    }
                    return null;
                });
    }

    private static DcMotorEx createMockFlywheelMotor(double[] rpmHolder) {
        return (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(),
                new Class<?>[] {DcMotorEx.class},
                (proxy, method, args) -> {
                    if (METHOD_GET_VELOCITY.equals(method.getName())) {
                        return (rpmHolder[ZERO_INT] * TurretConfig.FLYWHEEL_TICKS_PER_REV)
                                / TurretConfig.FLYWHEEL_SECONDS_PER_MINUTE;
                    }
                    Class<?> returnType = method.getReturnType();
                    if (returnType == double.class) {
                        return ZERO_DOUBLE;
                    }
                    if (returnType == boolean.class) {
                        return false;
                    }
                    if (returnType == int.class) {
                        return ZERO_INT;
                    }
                    return null;
                });
    }
}
