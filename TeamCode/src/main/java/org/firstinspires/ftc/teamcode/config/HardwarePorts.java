package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.List;
import java.util.Set;

public final class HardwarePorts {

    public static final String FL_MOTOR = "FLMotor";
    public static final String FR_MOTOR = "FRMotor";
    public static final String BL_MOTOR = "BLMotor";
    public static final String BR_MOTOR = "BRMotor";
    public static final String TRANSFER_MOTOR = "TransferMotor";
    public static final String OUTTAKE_MOTOR = "OuttakeMotor";
    public static final String L_TURRET_MOTOR = "LTurretMotor";
    public static final String R_TURRET_MOTOR = "RTurretMotor";
    public static final String PLOW_SERVO = "PlowServo";
    public static final String TURRET_SERVO = "TurretServo";
    public static final String HOOD_SERVO = "HoodServo";
    public static final String LIMELIGHT_SERVO = "LimelightServo";
    public static final String PINPOINT = "pinpoint";
    public static final String LIMELIGHT = "limelight";
    public static final String COLOR_SENSOR = "colorSensor";
    public static final String NONE_MISSING = "NONE";

    public static final int CONTROL_HUB_BR_MOTOR_PORT = 0;
    public static final int CONTROL_HUB_BL_MOTOR_PORT = 1;
    public static final int CONTROL_HUB_FL_MOTOR_PORT = 2;
    public static final int CONTROL_HUB_FR_MOTOR_PORT = 3;

    public static final int EXPANSION_HUB_R_TURRET_MOTOR_PORT = 0;
    public static final int EXPANSION_HUB_L_TURRET_MOTOR_PORT = 1;
    public static final int EXPANSION_HUB_OUTTAKE_MOTOR_PORT = 2;
    public static final int EXPANSION_HUB_TRANSFER_MOTOR_PORT = 3;

    public static final int CONTROL_HUB_HOOD_SERVO_PORT = 0;
    public static final int CONTROL_HUB_TURRET_SERVO_PORT = 1;
    public static final int CONTROL_HUB_LIMELIGHT_SERVO_PORT = 2;
    public static final int CONTROL_HUB_PLOW_SERVO_PORT = 3;

    public static final int PORT_COUNT = 15;
    private static final int ZERO_INDEX = 0;

    public static final String[] ALL_PORTS = new String[] {
            FL_MOTOR,
            FR_MOTOR,
            BL_MOTOR,
            BR_MOTOR,
            TRANSFER_MOTOR,
            OUTTAKE_MOTOR,
            L_TURRET_MOTOR,
            R_TURRET_MOTOR,
            PLOW_SERVO,
            TURRET_SERVO,
            HOOD_SERVO,
            LIMELIGHT_SERVO,
            PINPOINT,
            LIMELIGHT,
            COLOR_SENSOR
    };

    private HardwarePorts() {
    }

    public static <T> T resolveDevice(
            HardwareMap hardwareMap,
            Class<? extends T> type,
            String portName) {
        if (hardwareMap == null || type == null || portName == null) {
            return null;
        }
        T exact = hardwareMap.tryGet(type, portName);
        if (exact != null) {
            return exact;
        }
        try {
            List<? extends T> allOfType = hardwareMap.getAll(type);
            if (allOfType == null) {
                return null;
            }
            for (int i = ZERO_INDEX; i < allOfType.size(); i++) {
                T candidate = allOfType.get(i);
                if (!(candidate instanceof HardwareDevice)) {
                    continue;
                }
                Set<String> names = hardwareMap.getNamesOf((HardwareDevice) candidate);
                if (names == null) {
                    continue;
                }
                for (String configuredName : names) {
                    if (matchesPortNameCaseInsensitive(configuredName, portName)) {
                        return candidate;
                    }
                }
            }
        } catch (RuntimeException ignored) {
        }
        return null;
    }

    public static boolean matchesPortNameCaseInsensitive(
            String configuredName,
            String expectedPortName) {
        if (configuredName == null || expectedPortName == null) {
            return false;
        }
        return configuredName.trim().equalsIgnoreCase(expectedPortName.trim());
    }

    public static <T> T resolveFromNamedMap(
            java.util.Map<String, T> namedDevices,
            String portName) {
        if (namedDevices == null || portName == null) {
            return null;
        }
        T exact = namedDevices.get(portName);
        if (exact != null) {
            return exact;
        }
        for (java.util.Map.Entry<String, T> entry : namedDevices.entrySet()) {
            if (matchesPortNameCaseInsensitive(entry.getKey(), portName)) {
                return entry.getValue();
            }
        }
        return null;
    }
}
