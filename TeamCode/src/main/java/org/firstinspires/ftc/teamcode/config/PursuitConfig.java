package org.firstinspires.ftc.teamcode.config;

import org.kodikas.ftclib.kodipursuit.PathConstraints;

public final class PursuitConfig {

    public static final double DEFAULT_MAX_VEL_M_PER_S = 1.85;
    public static final double DEFAULT_MAX_ACCEL_M_PER_S2 = 2.65;
    public static final double DEFAULT_MAX_DECEL_M_PER_S2 = 2.85;
    public static final double DEFAULT_MAX_LATERAL_ACCEL_M_PER_S2 = 2.40;
    public static final double K_GVF = 2.50;
    public static final double K_CENTRIPETAL = 0.28;
    public static final double K_P_HEADING = 4.20;
    public static final double K_D_HEADING = 0.22;
    public static final double MAX_OMEGA_RAD_PER_SEC = 5.2;
    public static final double POSITION_TOLERANCE_M = 0.032;
    public static final double HEADING_TOLERANCE_DEG = 2.2;
    public static final double HEADING_TOLERANCE_RAD = Math.toRadians(HEADING_TOLERANCE_DEG);
    public static final double SETTLE_VELOCITY_M_PER_S = 0.08;
    public static final double FLY_BY_RADIUS_M = 0.085;
    public static final double FOLLOWER_MIN_TRANSLATIONAL_SPEED_M_PER_S = 0.0;
    public static final double FOLLOWER_MIN_TURN_STICTION_OMEGA_RAD_PER_SEC = 0.0;

    public static final double FLOWER_APPROACH_MAX_VEL_M_PER_S = 0.85;
    public static final double FLOWER_APPROACH_MAX_ACCEL_M_PER_S2 = 1.60;
    public static final double FLOWER_APPROACH_MAX_DECEL_M_PER_S2 = 1.80;

    public static final double PATH_STALL_TIMEOUT_SEC = 1.20;
    public static final double PATH_STALL_MIN_PROGRESS_M = 0.020;
    public static final double PATH_MAX_SEGMENT_DURATION_SEC = 8.0;

    public static final double TERMINAL_CAPTURE_RADIUS_M = 0.16;
    public static final double K_P_TERMINAL_POS_X = 4.45;
    public static final double K_P_TERMINAL_POS_Y = 4.00;
    public static final double K_I_TERMINAL_POS = 1.80;
    public static final double K_D_TERMINAL_POS_X = 0.77;
    public static final double K_D_TERMINAL_POS_Y = 0.70;
    public static final double K_P_TERMINAL_HEADING = 5.20;
    public static final double K_I_TERMINAL_HEADING = 2.50;
    public static final double K_D_TERMINAL_HEADING = 0.55;
    public static final double TERMINAL_INTEGRAL_WINDOW_M = 0.10;
    public static final double TERMINAL_INTEGRAL_WINDOW_DEG = 8.0;
    public static final double TERMINAL_INTEGRAL_WINDOW_RAD = Math.toRadians(TERMINAL_INTEGRAL_WINDOW_DEG);
    public static final double MAX_TERMINAL_INTEGRAL_VEL_M_PER_S = 0.22;
    public static final double MAX_TERMINAL_INTEGRAL_OMEGA_RAD_PER_SEC = 0.65;
    public static final double SETTLE_DWELL_SEC = 0.065;

    private PursuitConfig() {
    }

    public static PathConstraints createDefaultConstraints() {
        return applyTerminalPidfDefaults(new PathConstraints(
                DEFAULT_MAX_VEL_M_PER_S,
                DEFAULT_MAX_ACCEL_M_PER_S2,
                DEFAULT_MAX_DECEL_M_PER_S2,
                DEFAULT_MAX_LATERAL_ACCEL_M_PER_S2,
                K_GVF,
                K_CENTRIPETAL,
                K_P_HEADING,
                K_D_HEADING,
                MAX_OMEGA_RAD_PER_SEC,
                POSITION_TOLERANCE_M,
                HEADING_TOLERANCE_RAD,
                SETTLE_VELOCITY_M_PER_S));
    }

    public static PathConstraints createFlowerApproachConstraints() {
        return applyTerminalPidfDefaults(new PathConstraints(
                FLOWER_APPROACH_MAX_VEL_M_PER_S,
                FLOWER_APPROACH_MAX_ACCEL_M_PER_S2,
                FLOWER_APPROACH_MAX_DECEL_M_PER_S2,
                DEFAULT_MAX_LATERAL_ACCEL_M_PER_S2,
                K_GVF,
                K_CENTRIPETAL,
                K_P_HEADING,
                K_D_HEADING,
                MAX_OMEGA_RAD_PER_SEC,
                POSITION_TOLERANCE_M,
                HEADING_TOLERANCE_RAD,
                SETTLE_VELOCITY_M_PER_S));
    }

    public static PathConstraints applyTerminalPidfDefaults(PathConstraints constraints) {
        constraints.minTranslationalSpeedMPerS = FOLLOWER_MIN_TRANSLATIONAL_SPEED_M_PER_S;
        constraints.minTurnStictionOmegaRadPerSec = FOLLOWER_MIN_TURN_STICTION_OMEGA_RAD_PER_SEC;
        constraints.terminalCaptureRadiusM = TERMINAL_CAPTURE_RADIUS_M;
        constraints.kPTerminalPosX = K_P_TERMINAL_POS_X;
        constraints.kPTerminalPosY = K_P_TERMINAL_POS_Y;
        constraints.kITerminalPos = K_I_TERMINAL_POS;
        constraints.kDTerminalPosX = K_D_TERMINAL_POS_X;
        constraints.kDTerminalPosY = K_D_TERMINAL_POS_Y;
        constraints.kPTerminalHeading = K_P_TERMINAL_HEADING;
        constraints.kITerminalHeading = K_I_TERMINAL_HEADING;
        constraints.kDTerminalHeading = K_D_TERMINAL_HEADING;
        constraints.terminalIntegralWindowM = TERMINAL_INTEGRAL_WINDOW_M;
        constraints.terminalIntegralWindowRad = TERMINAL_INTEGRAL_WINDOW_RAD;
        constraints.maxTerminalIntegralVelMPerS = MAX_TERMINAL_INTEGRAL_VEL_M_PER_S;
        constraints.maxTerminalIntegralOmegaRadPerSec = MAX_TERMINAL_INTEGRAL_OMEGA_RAD_PER_SEC;
        constraints.settleDwellSec = SETTLE_DWELL_SEC;
        return constraints;
    }
}
