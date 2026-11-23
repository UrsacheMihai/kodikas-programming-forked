package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public final class IntakeConfig {

    public static final double TRANSFER_INTAKE_POWER = 0.90;
    public static final double TRANSFER_FEED_POWER = 0.85;
    public static final double TRANSFER_REVERSE_POWER = 0.85;
    public static final double OUTTAKE_FEED_POWER = 0.95;
    public static final double OUTTAKE_REVERSE_POWER = 0.85;
    public static final double AUXILIARY_ENCODER_TICKS_PER_REV = 28.0;

    public static final double TRANSFER_STARTUP_SLEW_PER_SEC = 4.5;
    public static final double OUTTAKE_SLEW_PER_SEC = 0.0;
    public static final DcMotorSimple.Direction TRANSFER_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotor.RunMode TRANSFER_RUN_MODE = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
    public static final DcMotor.ZeroPowerBehavior TRANSFER_ZERO_POWER = DcMotor.ZeroPowerBehavior.FLOAT;
    public static final DcMotorSimple.Direction OUTTAKE_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotor.RunMode OUTTAKE_RUN_MODE = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
    public static final DcMotor.ZeroPowerBehavior OUTTAKE_ZERO_POWER = DcMotor.ZeroPowerBehavior.BRAKE;

    public static final double OUTTAKE_NOMINAL_SURFACE_SPEED_M_PER_S = 1.45;
    public static final double L_TRANSFER_CLEAR_M = 0.52;
    public static final double REVERSE_FULL_SLOT_CLEAR_SEC = 0.20;
    public static final double REVERSE_EMPTY_ALL_CLEAR_SEC = 1.00;
    public static final double NOMINAL_BATTERY_VOLTAGE = 12.0;

    public static final double PLOW_PWM_MIN_US = 500.0;
    public static final double PLOW_PWM_MAX_US = 2500.0;
    public static final double PLOW_DEPLOYED_US = 1630.0;
    public static final double PLOW_PARALLEL_US = 1500.0;
    public static final double PLOW_STOWED_US = 1070.0;
    public static final double PLOW_LIFTED_POSITION = 0.285;
    public static final double PLOW_PARALLEL_POSITION = 0.500;
    public static final double PLOW_DEPLOYED_POSITION = 0.565;
    public static final double PLOW_DEPLOY_ANGLE_DEG = 135.0;
    public static final double PLOW_MIN_LIMIT = 0.020;
    public static final double PLOW_MAX_LIMIT = 0.980;
    public static final boolean PLOW_REVERSED = false;
    public static final double PLOW_TRANSIT_WAIT_SEC = 0.32;
    public static final double SWEEP_BELT_SETTLE_SEC = 0.55;

    private IntakeConfig() {
    }
}
