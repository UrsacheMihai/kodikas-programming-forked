package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.kodikas.ftclib.math.MathUtil;

public final class ChassisConfig {

    public enum DriveCentricity {
        ROBOT_CENTRIC,
        FIELD_CENTRIC
    }

    public static final DriveCentricity ACTIVE_DRIVE_CENTRICITY = DriveCentricity.FIELD_CENTRIC;

    public static final double MM_PER_METER = 1000.0;

    public static final double CHASSIS_WIDTH_MM = 292.00;
    public static final double CHASSIS_WIDTH_M = CHASSIS_WIDTH_MM / MM_PER_METER;
    public static final double LENGTH_C1_RETRACTED_MM = 375.59;
    public static final double LENGTH_C1_RETRACTED_M = LENGTH_C1_RETRACTED_MM / MM_PER_METER;
    public static final double LENGTH_C3_PLOW_DEPLOYED_TURRET_REST_MM = 460.59;
    public static final double LENGTH_C3_PLOW_DEPLOYED_TURRET_REST_M =
            LENGTH_C3_PLOW_DEPLOYED_TURRET_REST_MM / MM_PER_METER;
    public static final double LENGTH_C2_PLOW_DEPLOYED_TURRET_ROTATED_MM = 472.32;
    public static final double LENGTH_C2_PLOW_DEPLOYED_TURRET_ROTATED_M =
            LENGTH_C2_PLOW_DEPLOYED_TURRET_ROTATED_MM / MM_PER_METER;
    public static final double HOOD_REAR_OVERHANG_MM =
            LENGTH_C2_PLOW_DEPLOYED_TURRET_ROTATED_MM - LENGTH_C3_PLOW_DEPLOYED_TURRET_REST_MM;
    public static final double HOOD_REAR_OVERHANG_M = HOOD_REAR_OVERHANG_MM / MM_PER_METER;
    public static final double CHASSIS_HEIGHT_MM = 318.46;
    public static final double CHASSIS_HEIGHT_M = CHASSIS_HEIGHT_MM / MM_PER_METER;

    public static final double MAX_DRIVETRAIN_RPM = 435.0;
    public static final double DRIVETRAIN_ENCODER_TICKS_PER_REV = 384.5;
    public static final double WHEEL_DIAMETER_M = 0.096;
    public static final double TRACK_WIDTH_M = 0.250;
    public static final double WHEELBASE_M = 0.270;
    public static final double SECONDS_PER_MINUTE = 60.0;
    public static final double HALF = 0.5;
    public static final double ONE_NORMALIZED = 1.0;
    public static final double NEG_ONE_NORMALIZED = -1.0;
    public static final double ZERO_NORMALIZED = 0.0;
    public static final double DRIVETRAIN_KS_STATIC = 0.04;
    public static final double DRIVETRAIN_KC_COULOMB = 0.024;
    public static final double DRIVETRAIN_STRIBECK_VEL_M_PER_S = 0.06;
    public static final double DRIVETRAIN_STRIBECK_KNEE = 0.022;
    public static final double DRIVETRAIN_STATIC_DEADBAND = 1.0e-4;
    public static final double STRAFE_TO_OMEGA_TRIM = 0.0;
    public static final double HALF_WIDTH_M = CHASSIS_WIDTH_M * HALF;
    public static final double HALF_LENGTH_C1_M = LENGTH_C1_RETRACTED_M * HALF;
    public static final double HALF_DIAG_C1_M = Math.hypot(HALF_LENGTH_C1_M, HALF_WIDTH_M);
    public static final double C3_CENTER_FORWARD_SHIFT_M =
            (LENGTH_C3_PLOW_DEPLOYED_TURRET_REST_M - LENGTH_C1_RETRACTED_M) * HALF;
    public static final double C3_FRONT_REACH_M =
            LENGTH_C3_PLOW_DEPLOYED_TURRET_REST_M - HALF_LENGTH_C1_M;
    public static final double MAX_FREE_SPEED_M_PER_S =
            (MAX_DRIVETRAIN_RPM / SECONDS_PER_MINUTE) * Math.PI * WHEEL_DIAMETER_M;
    public static final double HALF_TRACK_PLUS_WHEELBASE_M = (TRACK_WIDTH_M + WHEELBASE_M) * HALF;
    public static final double MAX_OMEGA_RAD_PER_SEC =
            MAX_FREE_SPEED_M_PER_S / HALF_TRACK_PLUS_WHEELBASE_M;
    public static final double LATERAL_MULTIPLIER = 1.12;

    public static final DcMotorSimple.Direction FL_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction FR_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction BL_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction BR_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final boolean SWAP_FRONT_BACK_DRIVE_PORTS = true;
    public static final DcMotor.RunMode DRIVETRAIN_RUN_MODE = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
    public static final DcMotor.ZeroPowerBehavior DRIVETRAIN_ZERO_POWER = DcMotor.ZeroPowerBehavior.BRAKE;

    public static final double JOYSTICK_DEADBAND = ControlsConfig.JOYSTICK_DEADBAND;
    public static final double TRANSLATION_CUBIC_WEIGHT = ControlsConfig.TRANSLATION_CUBIC_WEIGHT;
    public static final double TRANSLATION_LINEAR_WEIGHT = ControlsConfig.TRANSLATION_LINEAR_WEIGHT;
    public static final double TURN_CUBIC_WEIGHT = ControlsConfig.TURN_CUBIC_WEIGHT;
    public static final double TURN_LINEAR_WEIGHT = ControlsConfig.TURN_LINEAR_WEIGHT;
    public static final double SLOW_MODE_SCALE = ControlsConfig.SLOW_MODE_SCALE;
    public static final double MAX_ACCELERATION_PER_SECOND = 10.0;
    public static final double TAP_HOLD_THRESHOLD_SEC = ControlsConfig.TAP_HOLD_THRESHOLD_SEC;
    public static final double SHOOT_TRIGGER_THRESHOLD = ControlsConfig.SHOOT_TRIGGER_THRESHOLD;
    public static final boolean HAS_EXTERNAL_SERVO_POWER_INJECTOR = true;

    private ChassisConfig() {
    }

    public static String resolveDriveMotorPort(String logicalPortName) {
        return resolveDriveMotorPort(logicalPortName, SWAP_FRONT_BACK_DRIVE_PORTS);
    }

    public static String resolveDriveMotorPort(String logicalPortName, boolean swapFrontBack) {
        if (!swapFrontBack || logicalPortName == null) {
            return logicalPortName;
        }
        if (HardwarePorts.matchesPortNameCaseInsensitive(logicalPortName, HardwarePorts.FL_MOTOR)) {
            return HardwarePorts.BL_MOTOR;
        }
        if (HardwarePorts.matchesPortNameCaseInsensitive(logicalPortName, HardwarePorts.BL_MOTOR)) {
            return HardwarePorts.FL_MOTOR;
        }
        if (HardwarePorts.matchesPortNameCaseInsensitive(logicalPortName, HardwarePorts.FR_MOTOR)) {
            return HardwarePorts.BR_MOTOR;
        }
        if (HardwarePorts.matchesPortNameCaseInsensitive(logicalPortName, HardwarePorts.BR_MOTOR)) {
            return HardwarePorts.FR_MOTOR;
        }
        return logicalPortName;
    }

    public static double applyStaticFeedforward(double normalizedWheelPower) {
        if (!Double.isFinite(normalizedWheelPower)) {
            return ZERO_NORMALIZED;
        }
        double mag = Math.abs(normalizedWheelPower);
        if (mag <= DRIVETRAIN_STATIC_DEADBAND) {
            return ZERO_NORMALIZED;
        }
        double clampedMag = Math.min(ONE_NORMALIZED, mag);
        double boostedMag = DRIVETRAIN_KS_STATIC + (ONE_NORMALIZED - DRIVETRAIN_KS_STATIC) * clampedMag;
        return Math.copySign(boostedMag, normalizedWheelPower);
    }

    public static double applyStribeckFeedforward(double normalizedPower, double wheelVelMPerS) {
        if (!Double.isFinite(normalizedPower)) {
            return ZERO_NORMALIZED;
        }
        double clampedPower = MathUtil.clamp(normalizedPower, NEG_ONE_NORMALIZED, ONE_NORMALIZED);
        if (Math.abs(clampedPower) <= DRIVETRAIN_STATIC_DEADBAND) {
            return ZERO_NORMALIZED;
        }
        double safeWheelVel = Double.isFinite(wheelVelMPerS) ? wheelVelMPerS : ZERO_NORMALIZED;
        double velRatio = safeWheelVel / DRIVETRAIN_STRIBECK_VEL_M_PER_S;
        double frictionMag = DRIVETRAIN_KC_COULOMB
                + (DRIVETRAIN_KS_STATIC - DRIVETRAIN_KC_COULOMB) * Math.exp(-(velRatio * velRatio));
        double boostedPower = clampedPower + frictionMag * Math.tanh(clampedPower / DRIVETRAIN_STRIBECK_KNEE);
        return MathUtil.clamp(boostedPower, NEG_ONE_NORMALIZED, ONE_NORMALIZED);
    }
}
