package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.kodikas.ftclib.ballistics.BallisticProfile;

public final class TurretConfig {

    public static final double TURRET_SERVO_MAX_DEG = 350.0;
    public static final double TURRET_GEAR_RATIO = 2.75;
    public static final double SYMMETRIC_HALF_DIVISOR = 2.0;
    public static final double TURRET_PHYSICAL_HARD_STOP_DEG =
            TURRET_SERVO_MAX_DEG / (SYMMETRIC_HALF_DIVISOR * TURRET_GEAR_RATIO);
    public static final double TURRET_SOFT_LIMIT_DEG = 60.0;
    public static final double TURRET_ASSIST_ONSET_DEG = 55.0;
    public static final double TURRET_BLIND_SPOT_STOW_DEG = 72.0;
    public static final double TURRET_BLIND_SPOT_ENTER_DEG = 72.0;
    public static final double TURRET_BLIND_SPOT_EXIT_DEG = 64.0;
    public static final double TURRET_VELOCITY_EMA_ALPHA = 0.22;
    public static final double TURRET_VELOCITY_FILTER_TAU_SEC = 0.016;
    public static final double TURRET_STATIONARY_VEL_DEADBAND_M_PER_S = 0.03;
    public static final double TURRET_STATIONARY_OMEGA_DEADBAND_RAD_PER_SEC = 0.04;
    public static final double TURRET_SERVO_WRITE_DEADBAND = 0.001;
    public static final double TURRET_PWM_MIN_US = 500.0;
    public static final double TURRET_PWM_MAX_US = 2500.0;
    public static final double TURRET_CENTER_PWM = 0.50;
    public static final double TURRET_SERVO_MIN_PWM = 0.0;
    public static final double TURRET_SERVO_MAX_PWM = 1.0;
    public static final boolean TURRET_SERVO_REVERSED = false;
    public static final double TURRET_SERVO_PHASE_LAG_SEC = 0.035;
    public static final double TURRET_SERVO_DEAD_TIME_SEC = 0.020;
    public static final double TURRET_SERVO_SETTLE_TAU_SEC = 0.025;
    public static final double TURRET_FEEDER_LATENCY_SEC = 0.0;
    public static final double TURRET_BACKLASH_HALF_RAD = 0.0;
    public static final double TURRET_PIVOT_OFFSET_X_M = -0.055;
    public static final double TURRET_PIVOT_OFFSET_Y_M = 0.0;
    public static final double TURRET_ASSIST_KP = 3.2;
    public static final double TURRET_MAX_ASSIST_OMEGA_RAD_PER_SEC = 3.5;
    public static final double TURRET_ESTIMATED_MAX_SLEW_DEG_PER_SEC = 220.0;
    public static final double TURRET_ESTIMATED_MAX_SLEW_RAD_PER_SEC =
            Math.toRadians(TURRET_ESTIMATED_MAX_SLEW_DEG_PER_SEC);

    public static final double HOOD_PWM_MIN_US = 500.0;
    public static final double HOOD_PWM_MAX_US = 2500.0;
    public static final double HOOD_SAFE_MIN_US = 540.0;
    public static final double HOOD_SAFE_MAX_US = 2460.0;
    public static final double HOOD_MIN_CLAMP = 0.02;
    public static final double HOOD_MAX_CLAMP = 0.98;
    public static final boolean HOOD_SERVO_REVERSED = true;

    public static final int LUT_KNOT_COUNT = 4;
    public static final double[] DEFAULT_LUT_DISTANCES_M = new double[] {0.75, 1.65, 2.45, 3.35};
    public static final double[] DEFAULT_LUT_HOOD_PITCHES = new double[] {0.14, 0.40, 0.66, 0.88};
    public static final double[] DEFAULT_LUT_TOF_SEC = new double[] {0.16, 0.33, 0.49, 0.66};
    public static final double[] DEFAULT_LUT_SCORING_POWERS = new double[] {0.76, 0.82, 0.88, 0.94};

    public static final double FLYWHEEL_WARM_IDLE_POWER = 0.55;
    public static final double FLYWHEEL_MAX_RPM = 6000.0;
    public static final double FLYWHEEL_SLEW_PER_SEC = 5.0;
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    public static final double FLYWHEEL_SECONDS_PER_MINUTE = 60.0;
    public static final double FLYWHEEL_NOMINAL_BATTERY_VOLTAGE = 12.0;
    public static final double FLYWHEEL_SATURATED_LOAD_FACTOR = 0.97;
    public static final double FLYWHEEL_MIN_VOLTAGE_POWER_CAP = 0.55;
    public static final double FLYWHEEL_RPM_ENTER_TOLERANCE_FRAC = 0.045;
    public static final double FLYWHEEL_RPM_TOLERANCE_FRAC = FLYWHEEL_RPM_ENTER_TOLERANCE_FRAC;
    public static final double FLYWHEEL_RPM_HOLD_TOLERANCE_FRAC = 0.12;
    public static final double FLYWHEEL_RECOVERY_KICK_RPM_ERR = 220.0;
    public static final double FLYWHEEL_RECOVERY_RELEASE_RPM_ERR = 80.0;
    public static final double FLYWHEEL_MAX_SPINUP_WAIT_SEC = 0.55;
    public static final double FLYWHEEL_MIN_VIABLE_SCORING_RPM = 2800.0;
    public static final double FLYWHEEL_ASYMMETRY_FAULT_FRAC = 0.35;
    public static final double DEFAULT_DRAG_INHERITANCE = 0.85;
    public static final double MIN_DRAG_INHERITANCE = 0.40;
    public static final double AUTO_SHOOT_TIMEOUT_SEC = 3.50;
    public static final double AUTO_FEED_TIMEOUT_SEC = 2.0;
    public static final DcMotor.RunMode FLYWHEEL_RUN_MODE = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
    public static final DcMotor.ZeroPowerBehavior FLYWHEEL_ZERO_POWER = DcMotor.ZeroPowerBehavior.FLOAT;
    public static final DcMotorSimple.Direction L_TURRET_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction R_TURRET_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final double FLYWHEEL_BOOST_SETTLE_SEC = 0.18;

    public static final double AIM_ENTER_TOLERANCE_DEG = 1.8;
    public static final double AIM_HOLD_TOLERANCE_DEG = 3.5;
    public static final double TURRET_STOW_TOLERANCE_DEG = 2.5;
    public static final double TURRET_STOW_TOLERANCE_RAD = Math.toRadians(TURRET_STOW_TOLERANCE_DEG);
    public static final double TURRET_STOW_WATCHDOG_SEC = 0.65;

    private TurretConfig() {
    }

    public static BallisticProfile createDefaultBallisticProfile() {
        BallisticProfile profile = new BallisticProfile(
                DEFAULT_LUT_DISTANCES_M,
                DEFAULT_LUT_HOOD_PITCHES,
                DEFAULT_LUT_TOF_SEC,
                DEFAULT_LUT_SCORING_POWERS,
                FLYWHEEL_WARM_IDLE_POWER,
                FLYWHEEL_MAX_RPM);
        profile.setHoodSafetyClamps(HOOD_MIN_CLAMP, HOOD_MAX_CLAMP);
        return profile;
    }
}
