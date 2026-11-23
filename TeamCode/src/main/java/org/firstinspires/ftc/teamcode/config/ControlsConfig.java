package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.kodikas.ftclib.math.MathUtil;

public final class ControlsConfig {

    public enum StickAxis {
        LEFT_STICK_X,
        LEFT_STICK_Y,
        RIGHT_STICK_X,
        RIGHT_STICK_Y
    }

    public enum GamepadButton {
        CROSS,
        CIRCLE,
        SQUARE,
        TRIANGLE,
        LEFT_BUMPER,
        RIGHT_BUMPER,
        DPAD_UP,
        DPAD_DOWN,
        DPAD_LEFT,
        DPAD_RIGHT,
        OPTIONS,
        SHARE
    }

    public enum GamepadTrigger {
        LEFT_TRIGGER,
        RIGHT_TRIGGER
    }

    private static final double ZERO_DOUBLE = 0.0;
    private static final double ONE_DOUBLE = 1.0;
    private static final double NEG_ONE_DOUBLE = -1.0;

    public static final StickAxis FORWARD_AXIS = StickAxis.LEFT_STICK_Y;
    public static final StickAxis STRAFE_AXIS = StickAxis.LEFT_STICK_X;
    public static final StickAxis TURN_AXIS = StickAxis.RIGHT_STICK_X;

    public static final boolean INVERT_FORWARD_AXIS = true;
    public static final boolean INVERT_STRAFE_AXIS = false;
    public static final boolean INVERT_TURN_AXIS = false;

    public static final GamepadButton INTAKE_BUTTON = GamepadButton.CROSS;
    public static final GamepadButton PLOW_BUTTON = GamepadButton.CIRCLE;
    public static final GamepadButton HIVE_TOGGLE_BUTTON = GamepadButton.TRIANGLE;
    public static final GamepadButton SLOW_MODE_BUTTON = GamepadButton.RIGHT_BUMPER;
    public static final GamepadTrigger SHOOT_TRIGGER = GamepadTrigger.RIGHT_TRIGGER;

    public static final double JOYSTICK_DEADBAND = 0.05;
    public static final double TRANSLATION_CUBIC_WEIGHT = 0.6;
    public static final double TRANSLATION_LINEAR_WEIGHT = 0.4;
    public static final double TURN_CUBIC_WEIGHT = 0.2;
    public static final double TURN_LINEAR_WEIGHT = 0.8;

    public static final double NORMAL_TRANSLATION_SCALE = 1.0;
    public static final double NORMAL_TURN_SCALE = 1.0;
    public static final double SLOW_MODE_SCALE = 0.4;

    public static final double TAP_HOLD_THRESHOLD_SEC = 0.25;
    public static final double SHOOT_TRIGGER_THRESHOLD = 0.25;

    public static final boolean TURRET_ASSIST_ONLY_WHEN_SHOOTING = true;

    private ControlsConfig() {
    }

    public static double readForward(Gamepad pad) {
        return readForward(pad, ZERO_DOUBLE);
    }

    public static double readForward(Gamepad pad, double fallbackRawAxis) {
        double raw = (pad != null) ? readStickAxis(pad, FORWARD_AXIS) : fallbackRawAxis;
        double signed = INVERT_FORWARD_AXIS ? -raw : raw;
        double shaped = MathUtil.cubicCurve(signed, JOYSTICK_DEADBAND, TRANSLATION_CUBIC_WEIGHT);
        return MathUtil.clamp(shaped * NORMAL_TRANSLATION_SCALE, NEG_ONE_DOUBLE, ONE_DOUBLE);
    }

    public static double readStrafe(Gamepad pad) {
        return readStrafe(pad, ZERO_DOUBLE);
    }

    public static double readStrafe(Gamepad pad, double fallbackRawAxis) {
        double raw = (pad != null) ? readStickAxis(pad, STRAFE_AXIS) : fallbackRawAxis;
        double signed = INVERT_STRAFE_AXIS ? -raw : raw;
        double shaped = MathUtil.cubicCurve(signed, JOYSTICK_DEADBAND, TRANSLATION_CUBIC_WEIGHT);
        return MathUtil.clamp(shaped * NORMAL_TRANSLATION_SCALE, NEG_ONE_DOUBLE, ONE_DOUBLE);
    }

    public static double readTurn(Gamepad pad) {
        return readTurn(pad, ZERO_DOUBLE);
    }

    public static double readTurn(Gamepad pad, double fallbackRawAxis) {
        double raw = (pad != null) ? readStickAxis(pad, TURN_AXIS) : fallbackRawAxis;
        double signed = INVERT_TURN_AXIS ? -raw : raw;
        double shaped = MathUtil.cubicCurve(signed, JOYSTICK_DEADBAND, TURN_CUBIC_WEIGHT);
        return MathUtil.clamp(shaped * NORMAL_TURN_SCALE, NEG_ONE_DOUBLE, ONE_DOUBLE);
    }

    public static boolean isSlowModePressed(Gamepad pad) {
        return isSlowModePressed(pad, false);
    }

    public static boolean isSlowModePressed(Gamepad pad, boolean fallbackState) {
        return (pad != null) ? readButton(pad, SLOW_MODE_BUTTON) : fallbackState;
    }

    public static boolean isIntakePressed(Gamepad pad) {
        return isIntakePressed(pad, false);
    }

    public static boolean isIntakePressed(Gamepad pad, boolean fallbackState) {
        return (pad != null) ? readButton(pad, INTAKE_BUTTON) : fallbackState;
    }

    public static boolean isPlowPressed(Gamepad pad) {
        return isPlowPressed(pad, false);
    }

    public static boolean isPlowPressed(Gamepad pad, boolean fallbackState) {
        return (pad != null) ? readButton(pad, PLOW_BUTTON) : fallbackState;
    }

    public static boolean isHiveTogglePressed(Gamepad pad) {
        return isHiveTogglePressed(pad, false);
    }

    public static boolean isHiveTogglePressed(Gamepad pad, boolean fallbackState) {
        return (pad != null) ? readButton(pad, HIVE_TOGGLE_BUTTON) : fallbackState;
    }

    public static boolean isShootPressed(Gamepad pad) {
        return isShootPressed(pad, false);
    }

    public static boolean isShootPressed(Gamepad pad, boolean fallbackState) {
        if (pad == null) {
            return fallbackState;
        }
        double triggerVal = readTrigger(pad, SHOOT_TRIGGER);
        return triggerVal >= SHOOT_TRIGGER_THRESHOLD;
    }

    public static boolean isAllianceRedSelected(Gamepad pad) {
        return pad != null && pad.dpad_left;
    }

    public static boolean isAllianceBlueSelected(Gamepad pad) {
        return pad != null && pad.dpad_right;
    }

    public static double readStickAxis(Gamepad pad, StickAxis axis) {
        if (pad == null || axis == null) {
            return ZERO_DOUBLE;
        }
        if (axis == StickAxis.LEFT_STICK_X) {
            return pad.left_stick_x;
        }
        if (axis == StickAxis.LEFT_STICK_Y) {
            return pad.left_stick_y;
        }
        if (axis == StickAxis.RIGHT_STICK_X) {
            return pad.right_stick_x;
        }
        return pad.right_stick_y;
    }

    public static boolean readButton(Gamepad pad, GamepadButton button) {
        if (pad == null || button == null) {
            return false;
        }
        if (button == GamepadButton.CROSS) {
            return pad.cross;
        }
        if (button == GamepadButton.CIRCLE) {
            return pad.circle;
        }
        if (button == GamepadButton.SQUARE) {
            return pad.square;
        }
        if (button == GamepadButton.TRIANGLE) {
            return pad.triangle;
        }
        if (button == GamepadButton.LEFT_BUMPER) {
            return pad.left_bumper;
        }
        if (button == GamepadButton.RIGHT_BUMPER) {
            return pad.right_bumper;
        }
        if (button == GamepadButton.DPAD_UP) {
            return pad.dpad_up;
        }
        if (button == GamepadButton.DPAD_DOWN) {
            return pad.dpad_down;
        }
        if (button == GamepadButton.DPAD_LEFT) {
            return pad.dpad_left;
        }
        if (button == GamepadButton.DPAD_RIGHT) {
            return pad.dpad_right;
        }
        if (button == GamepadButton.OPTIONS) {
            return pad.options;
        }
        return pad.share;
    }

    public static double readTrigger(Gamepad pad, GamepadTrigger trigger) {
        if (pad == null || trigger == null) {
            return ZERO_DOUBLE;
        }
        return (trigger == GamepadTrigger.LEFT_TRIGGER) ? pad.left_trigger : pad.right_trigger;
    }
}
