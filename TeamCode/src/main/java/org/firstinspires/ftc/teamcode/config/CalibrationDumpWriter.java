package org.firstinspires.ftc.teamcode.config;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.util.Locale;
import org.kodikas.ftclib.ballistics.BallisticProfile;
import org.kodikas.ftclib.math.MathUtil;

public final class CalibrationDumpWriter {

    public static final String DEFAULT_DUMP_PATH = "/sdcard/config/calibration_dump.txt";
    private static final String TEMP_FILE_SUFFIX = ".tmp";
    private static final String BACKUP_FILE_SUFFIX = ".bak";

    private static final double ZERO = 0.0;
    private static final double ONE = 1.0;
    private static final double MIN_CENTER_PWM = 0.10;
    private static final double MAX_CENTER_PWM = 0.90;
    private static final double MIN_POSITIVE = 1.0e-3;
    private static final double MIN_KNOT_STEP_M = 0.05;
    private static final double HSV_HUE_MAX = 180.0;
    private static final double HSV_SV_MAX = 255.0;
    private static final int ZERO_INDEX = 0;
    private static final int ONE_STEP = 1;

    public static final class Snapshot {

        public double pinpointForwardOffsetMm = SensorConfig.PINPOINT_FORWARD_POD_SIDEWAYS_OFFSET_MM;
        public double pinpointStrafeOffsetMm = SensorConfig.PINPOINT_STRAFE_POD_FORWARD_OFFSET_MM;
        public boolean pinpointForwardReversed = false;
        public boolean pinpointStrafeReversed = false;
        public double pinpointYawScalar = SensorConfig.PINPOINT_DEFAULT_YAW_SCALAR;
        public double pinpointCustomTicksPerMm = SensorConfig.PINPOINT_CUSTOM_TICKS_PER_MM;
        public boolean pinpointUseCustomTicksPerMm = SensorConfig.PINPOINT_USE_CUSTOM_TICKS_PER_MM;
        public double pinpointPodSkewFwdRad = SensorConfig.PINPOINT_POD_SKEW_FWD_RAD;
        public double pinpointPodSkewStrRad = SensorConfig.PINPOINT_POD_SKEW_STR_RAD;
        public double spinR2Forward = ZERO;
        public double spinR2Strafe = ZERO;
        public double imuDriftDeg = ZERO;
        public boolean imuAuditPassed = false;

        public double camOffsetXM = SensorConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_M;
        public double camOffsetYM = SensorConfig.LIMELIGHT_CAMERA_SIDEWAYS_OFFSET_M;
        public double camHeightM = SensorConfig.LIMELIGHT_CAMERA_HEIGHT_M;
        public double floorCamOffsetXM = SensorConfig.LIMELIGHT_FLOOR_CAMERA_FORWARD_OFFSET_M;
        public double floorCamHeightM = SensorConfig.LIMELIGHT_FLOOR_CAMERA_HEIGHT_M;
        public double limelightHingeXM = SensorConfig.LIMELIGHT_HINGE_X_M;
        public double limelightHingeZM = SensorConfig.LIMELIGHT_HINGE_Z_M;
        public double limelightLeverXM = SensorConfig.LIMELIGHT_LEVER_X_M;
        public double limelightLeverZM = SensorConfig.LIMELIGHT_LEVER_Z_M;
        public double limelightDatumOffsetDeg = SensorConfig.LIMELIGHT_SERVO_DATUM_OFFSET_DEG;
        public double limelightServoSpanDeg = SensorConfig.LIMELIGHT_SERVO_SPAN_DEG;
        public double limelightServoDirSign = SensorConfig.LIMELIGHT_SERVO_DIRECTION_SIGN;
        public double aprilTagUpPitchDeg = SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG;
        public double pollenDownPitchDeg = SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG;
        public double limelightAprilTagServoPos = SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM;
        public double limelightPollenServoPos = SensorConfig.LIMELIGHT_POLLEN_SERVO_NORM;

        public double pollenHMin = SensorConfig.POLLEN_DEFAULT_H_MIN;
        public double pollenHMax = SensorConfig.POLLEN_DEFAULT_H_MAX;
        public double pollenSMin = SensorConfig.POLLEN_DEFAULT_S_MIN;
        public double pollenVMin = SensorConfig.POLLEN_DEFAULT_V_MIN;

        public double turretCenterPwm = TurretConfig.TURRET_CENTER_PWM;
        public double turretGearRatio = TurretConfig.TURRET_GEAR_RATIO;
        public double turretPivotOffsetXM = TurretConfig.TURRET_PIVOT_OFFSET_X_M;
        public double turretPivotOffsetYM = TurretConfig.TURRET_PIVOT_OFFSET_Y_M;
        public double turretBacklashHalfRad = TurretConfig.TURRET_BACKLASH_HALF_RAD;
        public double turretFeederLatencySec = TurretConfig.TURRET_FEEDER_LATENCY_SEC;
        public double turretServoPhaseLagSec = TurretConfig.TURRET_SERVO_PHASE_LAG_SEC;
        public double hoodMinClamp = TurretConfig.HOOD_MIN_CLAMP;
        public double hoodMaxClamp = TurretConfig.HOOD_MAX_CLAMP;
        public double plowLiftedPos = IntakeConfig.PLOW_LIFTED_POSITION;
        public double plowDeployedPos = IntakeConfig.PLOW_DEPLOYED_POSITION;

        public double liveTurretPwm = TurretConfig.TURRET_CENTER_PWM;
        public double liveHoodPwm = TurretConfig.DEFAULT_LUT_HOOD_PITCHES[ZERO_INDEX];
        public double livePlowPwm = IntakeConfig.PLOW_LIFTED_POSITION;
        public double liveLimelightPwm = SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM;

        public double[] lutDistancesM = copyArray(TurretConfig.DEFAULT_LUT_DISTANCES_M);
        public double[] lutHoodPitches = copyArray(TurretConfig.DEFAULT_LUT_HOOD_PITCHES);
        public double[] lutTofSec = copyArray(TurretConfig.DEFAULT_LUT_TOF_SEC);
        public double[] lutScoringPowers = copyArray(TurretConfig.DEFAULT_LUT_SCORING_POWERS);

        public double flAmps = ZERO;
        public double frAmps = ZERO;
        public double blAmps = ZERO;
        public double brAmps = ZERO;
        public double flRpm = ZERO;
        public double frRpm = ZERO;
        public double blRpm = ZERO;
        public double brRpm = ZERO;
        public double leftFlywheelRpm = ZERO;
        public double rightFlywheelRpm = ZERO;
        public double batteryVoltage = IntakeConfig.NOMINAL_BATTERY_VOLTAGE;

        public void sanitize() {
            pinpointForwardOffsetMm = finiteOrDefault(
                    pinpointForwardOffsetMm,
                    SensorConfig.PINPOINT_FORWARD_POD_SIDEWAYS_OFFSET_MM);
            pinpointStrafeOffsetMm = finiteOrDefault(
                    pinpointStrafeOffsetMm,
                    SensorConfig.PINPOINT_STRAFE_POD_FORWARD_OFFSET_MM);
            pinpointYawScalar = positiveOrDefault(
                    pinpointYawScalar,
                    SensorConfig.PINPOINT_DEFAULT_YAW_SCALAR);
            pinpointCustomTicksPerMm = positiveOrDefault(
                    pinpointCustomTicksPerMm,
                    SensorConfig.PINPOINT_CUSTOM_TICKS_PER_MM);
            pinpointPodSkewFwdRad = finiteOrDefault(
                    pinpointPodSkewFwdRad,
                    SensorConfig.PINPOINT_POD_SKEW_FWD_RAD);
            pinpointPodSkewStrRad = finiteOrDefault(
                    pinpointPodSkewStrRad,
                    SensorConfig.PINPOINT_POD_SKEW_STR_RAD);

            camOffsetXM = finiteOrDefault(camOffsetXM, SensorConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_M);
            camOffsetYM = finiteOrDefault(camOffsetYM, SensorConfig.LIMELIGHT_CAMERA_SIDEWAYS_OFFSET_M);
            camHeightM = positiveOrDefault(camHeightM, SensorConfig.LIMELIGHT_CAMERA_HEIGHT_M);
            floorCamOffsetXM = finiteOrDefault(
                    floorCamOffsetXM,
                    SensorConfig.LIMELIGHT_FLOOR_CAMERA_FORWARD_OFFSET_M);
            floorCamHeightM = positiveOrDefault(
                    floorCamHeightM,
                    SensorConfig.LIMELIGHT_FLOOR_CAMERA_HEIGHT_M);
            limelightHingeXM = finiteOrDefault(limelightHingeXM, SensorConfig.LIMELIGHT_HINGE_X_M);
            limelightHingeZM = positiveOrDefault(limelightHingeZM, SensorConfig.LIMELIGHT_HINGE_Z_M);
            limelightLeverXM = finiteOrDefault(limelightLeverXM, SensorConfig.LIMELIGHT_LEVER_X_M);
            limelightLeverZM = finiteOrDefault(limelightLeverZM, SensorConfig.LIMELIGHT_LEVER_Z_M);
            limelightDatumOffsetDeg = finiteOrDefault(
                    limelightDatumOffsetDeg,
                    SensorConfig.LIMELIGHT_SERVO_DATUM_OFFSET_DEG);
            limelightServoSpanDeg = positiveOrDefault(
                    limelightServoSpanDeg,
                    SensorConfig.LIMELIGHT_SERVO_SPAN_DEG);
            aprilTagUpPitchDeg = finiteOrDefault(
                    aprilTagUpPitchDeg,
                    SensorConfig.LIMELIGHT_APRILTAG_UP_PITCH_DEG);
            pollenDownPitchDeg = finiteOrDefault(
                    pollenDownPitchDeg,
                    SensorConfig.LIMELIGHT_POLLEN_DOWN_PITCH_DEG);
            limelightAprilTagServoPos = MathUtil.clamp(
                    finiteOrDefault(limelightAprilTagServoPos, SensorConfig.LIMELIGHT_APRILTAG_SERVO_NORM),
                    SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                    SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);
            limelightPollenServoPos = MathUtil.clamp(
                    finiteOrDefault(limelightPollenServoPos, SensorConfig.LIMELIGHT_POLLEN_SERVO_NORM),
                    SensorConfig.LIMELIGHT_SERVO_MIN_LIMIT,
                    SensorConfig.LIMELIGHT_SERVO_MAX_LIMIT);

            pollenHMin = MathUtil.clamp(
                    finiteOrDefault(pollenHMin, SensorConfig.POLLEN_DEFAULT_H_MIN),
                    ZERO,
                    HSV_HUE_MAX);
            pollenHMax = MathUtil.clamp(
                    finiteOrDefault(pollenHMax, SensorConfig.POLLEN_DEFAULT_H_MAX),
                    pollenHMin,
                    HSV_HUE_MAX);
            pollenSMin = MathUtil.clamp(
                    finiteOrDefault(pollenSMin, SensorConfig.POLLEN_DEFAULT_S_MIN),
                    ZERO,
                    HSV_SV_MAX);
            pollenVMin = MathUtil.clamp(
                    finiteOrDefault(pollenVMin, SensorConfig.POLLEN_DEFAULT_V_MIN),
                    ZERO,
                    HSV_SV_MAX);

            turretCenterPwm = MathUtil.clamp(
                    finiteOrDefault(turretCenterPwm, TurretConfig.TURRET_CENTER_PWM),
                    MIN_CENTER_PWM,
                    MAX_CENTER_PWM);
            turretGearRatio = positiveOrDefault(turretGearRatio, TurretConfig.TURRET_GEAR_RATIO);
            turretPivotOffsetXM = finiteOrDefault(
                    turretPivotOffsetXM,
                    TurretConfig.TURRET_PIVOT_OFFSET_X_M);
            turretPivotOffsetYM = finiteOrDefault(
                    turretPivotOffsetYM,
                    TurretConfig.TURRET_PIVOT_OFFSET_Y_M);
            turretBacklashHalfRad = Math.max(
                    ZERO,
                    finiteOrDefault(turretBacklashHalfRad, TurretConfig.TURRET_BACKLASH_HALF_RAD));
            turretFeederLatencySec = Math.max(
                    ZERO,
                    finiteOrDefault(turretFeederLatencySec, TurretConfig.TURRET_FEEDER_LATENCY_SEC));
            turretServoPhaseLagSec = Math.max(
                    ZERO,
                    finiteOrDefault(turretServoPhaseLagSec, TurretConfig.TURRET_SERVO_PHASE_LAG_SEC));
            hoodMinClamp = MathUtil.clamp(
                    finiteOrDefault(hoodMinClamp, TurretConfig.HOOD_MIN_CLAMP),
                    TurretConfig.HOOD_MIN_CLAMP,
                    TurretConfig.HOOD_MAX_CLAMP);
            hoodMaxClamp = MathUtil.clamp(
                    finiteOrDefault(hoodMaxClamp, TurretConfig.HOOD_MAX_CLAMP),
                    hoodMinClamp,
                    TurretConfig.HOOD_MAX_CLAMP);
            plowLiftedPos = MathUtil.clamp(
                    finiteOrDefault(plowLiftedPos, IntakeConfig.PLOW_LIFTED_POSITION),
                    IntakeConfig.PLOW_MIN_LIMIT,
                    IntakeConfig.PLOW_MAX_LIMIT);
            plowDeployedPos = MathUtil.clamp(
                    finiteOrDefault(plowDeployedPos, IntakeConfig.PLOW_DEPLOYED_POSITION),
                    IntakeConfig.PLOW_MIN_LIMIT,
                    IntakeConfig.PLOW_MAX_LIMIT);

            if (lutDistancesM == null || lutDistancesM.length != TurretConfig.LUT_KNOT_COUNT) {
                lutDistancesM = copyArray(TurretConfig.DEFAULT_LUT_DISTANCES_M);
            }
            if (lutHoodPitches == null || lutHoodPitches.length != TurretConfig.LUT_KNOT_COUNT) {
                lutHoodPitches = copyArray(TurretConfig.DEFAULT_LUT_HOOD_PITCHES);
            }
            if (lutTofSec == null || lutTofSec.length != TurretConfig.LUT_KNOT_COUNT) {
                lutTofSec = copyArray(TurretConfig.DEFAULT_LUT_TOF_SEC);
            }
            if (lutScoringPowers == null || lutScoringPowers.length != TurretConfig.LUT_KNOT_COUNT) {
                lutScoringPowers = copyArray(TurretConfig.DEFAULT_LUT_SCORING_POWERS);
            }

            for (int i = ZERO_INDEX; i < TurretConfig.LUT_KNOT_COUNT; i++) {
                double d = finiteOrDefault(lutDistancesM[i], TurretConfig.DEFAULT_LUT_DISTANCES_M[i]);
                if (i == ZERO_INDEX) {
                    d = Math.max(MIN_POSITIVE, d);
                } else if (d <= lutDistancesM[i - ONE_STEP]) {
                    d = lutDistancesM[i - ONE_STEP] + MIN_KNOT_STEP_M;
                }
                lutDistancesM[i] = d;
                lutHoodPitches[i] = MathUtil.clamp(
                        finiteOrDefault(lutHoodPitches[i], TurretConfig.DEFAULT_LUT_HOOD_PITCHES[i]),
                        hoodMinClamp,
                        hoodMaxClamp);
                lutTofSec[i] = Math.max(
                        BallisticProfile.MIN_TOF_SECONDS,
                        finiteOrDefault(lutTofSec[i], TurretConfig.DEFAULT_LUT_TOF_SEC[i]));
                lutScoringPowers[i] = MathUtil.clamp(
                        finiteOrDefault(lutScoringPowers[i], TurretConfig.DEFAULT_LUT_SCORING_POWERS[i]),
                        ZERO,
                        ONE);
            }
        }

        public BallisticProfile buildBallisticProfile() {
            sanitize();
            BallisticProfile profile = new BallisticProfile(
                    lutDistancesM,
                    lutHoodPitches,
                    lutTofSec,
                    lutScoringPowers,
                    TurretConfig.FLYWHEEL_WARM_IDLE_POWER,
                    TurretConfig.FLYWHEEL_MAX_RPM);
            profile.setHoodSafetyClamps(hoodMinClamp, hoodMaxClamp);
            return profile;
        }
    }

    private CalibrationDumpWriter() {
    }

    public static boolean writeDefault(Snapshot snapshot) {
        return writeToFile(new File(DEFAULT_DUMP_PATH), snapshot);
    }

    public static boolean writeToFile(File file, Snapshot snapshot) {
        if (file == null || snapshot == null) {
            return false;
        }
        snapshot.sanitize();
        File parent = file.getParentFile();
        if (parent != null && !parent.exists() && !parent.mkdirs()) {
            return false;
        }
        String formatted = formatJavaConstantsDump(snapshot);
        File tempFile = new File(parent, file.getName() + TEMP_FILE_SUFFIX);
        try (BufferedWriter writer = new BufferedWriter(
                new OutputStreamWriter(new FileOutputStream(tempFile), StandardCharsets.UTF_8))) {
            writer.write(formatted);
            writer.flush();
        } catch (IOException ignored) {
            if (tempFile.exists()) {
                tempFile.delete();
            }
            return false;
        }
        return replaceFileAtomically(tempFile, file);
    }

    public static String formatJavaConstantsDump(Snapshot snapshot) {
        snapshot.sanitize();
        String fwdDirName = snapshot.pinpointForwardReversed ? "REVERSED" : "FORWARD";
        String strDirName = snapshot.pinpointStrafeReversed ? "REVERSED" : "FORWARD";

        StringBuilder sb = new StringBuilder();
        sb.append("=== KODI CALIBRATION & INSPECTOR DUMP (PURE JAVA CONSTANTS) ===\n");
        sb.append(String.format(Locale.US, "ExportTimestampMs: %d%n", System.currentTimeMillis()));
        sb.append(String.format(Locale.US, "BatteryVoltageV: %.2f%n%n", snapshot.batteryVoltage));

        sb.append("=== SensorConfig.java ===\n");
        sb.append(String.format(
                Locale.US,
                "public static final double PINPOINT_FORWARD_POD_SIDEWAYS_OFFSET_MM = %.3f;%n",
                snapshot.pinpointForwardOffsetMm));
        sb.append(String.format(
                Locale.US,
                "public static final double PINPOINT_STRAFE_POD_FORWARD_OFFSET_MM = %.3f;%n",
                snapshot.pinpointStrafeOffsetMm));
        sb.append(String.format(
                Locale.US,
                "public static final GoBildaPinpointDriver.EncoderDirection PINPOINT_FORWARD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.%s;%n",
                fwdDirName));
        sb.append(String.format(
                Locale.US,
                "public static final GoBildaPinpointDriver.EncoderDirection PINPOINT_STRAFE_DIRECTION = GoBildaPinpointDriver.EncoderDirection.%s;%n",
                strDirName));
        sb.append(String.format(
                Locale.US,
                "public static final double PINPOINT_DEFAULT_YAW_SCALAR = %.5f;%n",
                snapshot.pinpointYawScalar));
        sb.append(String.format(
                Locale.US,
                "public static final double PINPOINT_CUSTOM_TICKS_PER_MM = %.6f;%n",
                snapshot.pinpointCustomTicksPerMm));
        sb.append(String.format(
                Locale.US,
                "public static final boolean PINPOINT_USE_CUSTOM_TICKS_PER_MM = %b;%n",
                snapshot.pinpointUseCustomTicksPerMm));
        sb.append(String.format(
                Locale.US,
                "public static final double PINPOINT_POD_SKEW_FWD_RAD = %.6f;%n",
                snapshot.pinpointPodSkewFwdRad));
        sb.append(String.format(
                Locale.US,
                "public static final double PINPOINT_POD_SKEW_STR_RAD = %.6f;%n",
                snapshot.pinpointPodSkewStrRad));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_CAMERA_FORWARD_OFFSET_M = %.4f;%n",
                snapshot.camOffsetXM));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_CAMERA_SIDEWAYS_OFFSET_M = %.4f;%n",
                snapshot.camOffsetYM));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_CAMERA_HEIGHT_M = %.4f;%n",
                snapshot.camHeightM));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_FLOOR_CAMERA_FORWARD_OFFSET_M = %.4f;%n",
                snapshot.floorCamOffsetXM));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_FLOOR_CAMERA_HEIGHT_M = %.4f;%n",
                snapshot.floorCamHeightM));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_HINGE_X_M = %.4f;%n",
                snapshot.limelightHingeXM));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_HINGE_Z_M = %.4f;%n",
                snapshot.limelightHingeZM));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_LEVER_X_M = %.4f;%n",
                snapshot.limelightLeverXM));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_LEVER_Z_M = %.4f;%n",
                snapshot.limelightLeverZM));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_APRILTAG_SERVO_NORM = %.4f;%n",
                snapshot.limelightAprilTagServoPos));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_POLLEN_SERVO_NORM = %.4f;%n",
                snapshot.limelightPollenServoPos));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_SERVO_DATUM_OFFSET_DEG = %.3f;%n",
                snapshot.limelightDatumOffsetDeg));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_SERVO_SPAN_DEG = %.3f;%n",
                snapshot.limelightServoSpanDeg));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_APRILTAG_UP_PITCH_DEG = %.2f;%n",
                snapshot.aprilTagUpPitchDeg));
        sb.append(String.format(
                Locale.US,
                "public static final double LIMELIGHT_POLLEN_DOWN_PITCH_DEG = %.2f;%n",
                snapshot.pollenDownPitchDeg));
        sb.append(String.format(
                Locale.US,
                "public static final double POLLEN_DEFAULT_H_MIN = %.1f;%n",
                snapshot.pollenHMin));
        sb.append(String.format(
                Locale.US,
                "public static final double POLLEN_DEFAULT_H_MAX = %.1f;%n",
                snapshot.pollenHMax));
        sb.append(String.format(
                Locale.US,
                "public static final double POLLEN_DEFAULT_S_MIN = %.1f;%n",
                snapshot.pollenSMin));
        sb.append(String.format(
                Locale.US,
                "public static final double POLLEN_DEFAULT_V_MIN = %.1f;%n%n",
                snapshot.pollenVMin));

        sb.append("=== TurretConfig.java ===\n");
        sb.append(String.format(
                Locale.US,
                "public static final double TURRET_CENTER_PWM = %.4f;%n",
                snapshot.turretCenterPwm));
        sb.append(String.format(
                Locale.US,
                "public static final double TURRET_GEAR_RATIO = %.4f;%n",
                snapshot.turretGearRatio));
        sb.append(String.format(
                Locale.US,
                "public static final double TURRET_PIVOT_OFFSET_X_M = %.4f;%n",
                snapshot.turretPivotOffsetXM));
        sb.append(String.format(
                Locale.US,
                "public static final double TURRET_PIVOT_OFFSET_Y_M = %.4f;%n",
                snapshot.turretPivotOffsetYM));
        sb.append(String.format(
                Locale.US,
                "public static final double TURRET_BACKLASH_HALF_RAD = %.5f;%n",
                snapshot.turretBacklashHalfRad));
        sb.append(String.format(
                Locale.US,
                "public static final double TURRET_FEEDER_LATENCY_SEC = %.4f;%n",
                snapshot.turretFeederLatencySec));
        sb.append(String.format(
                Locale.US,
                "public static final double TURRET_SERVO_PHASE_LAG_SEC = %.4f;%n",
                snapshot.turretServoPhaseLagSec));
        sb.append(String.format(
                Locale.US,
                "public static final double HOOD_MIN_CLAMP = %.3f;%n",
                snapshot.hoodMinClamp));
        sb.append(String.format(
                Locale.US,
                "public static final double HOOD_MAX_CLAMP = %.3f;%n",
                snapshot.hoodMaxClamp));
        sb.append(formatDoubleArrayDecl("DEFAULT_LUT_DISTANCES_M", snapshot.lutDistancesM, "%.3f"));
        sb.append(formatDoubleArrayDecl("DEFAULT_LUT_HOOD_PITCHES", snapshot.lutHoodPitches, "%.3f"));
        sb.append(formatDoubleArrayDecl("DEFAULT_LUT_TOF_SEC", snapshot.lutTofSec, "%.3f"));
        sb.append(formatDoubleArrayDecl("DEFAULT_LUT_SCORING_POWERS", snapshot.lutScoringPowers, "%.3f"));
        sb.append("\n");

        sb.append("=== IntakeConfig.java ===\n");
        sb.append(String.format(
                Locale.US,
                "public static final double PLOW_LIFTED_POSITION = %.4f;%n",
                snapshot.plowLiftedPos));
        sb.append(String.format(
                Locale.US,
                "public static final double PLOW_DEPLOYED_POSITION = %.4f;%n%n",
                snapshot.plowDeployedPos));

        sb.append("=== Diagnostic Audit Summary ===\n");
        sb.append(String.format(
                Locale.US,
                "LiveServosNorm: Turret=%.4f Hood=%.4f Limelight=%.4f Plow=%.4f%n",
                snapshot.liveTurretPwm,
                snapshot.liveHoodPwm,
                snapshot.liveLimelightPwm,
                snapshot.livePlowPwm));
        sb.append(String.format(
                Locale.US,
                "PinpointQuality: ImuPassed=%b ImuDriftDeg=%.3f R2Fwd=%.5f R2Str=%.5f%n",
                snapshot.imuAuditPassed,
                snapshot.imuDriftDeg,
                snapshot.spinR2Forward,
                snapshot.spinR2Strafe));
        sb.append(String.format(
                Locale.US,
                "DrivetrainAudit: FL=(%.2fA, %.1fRPM) FR=(%.2fA, %.1fRPM) BL=(%.2fA, %.1fRPM) BR=(%.2fA, %.1fRPM)%n",
                snapshot.flAmps,
                snapshot.flRpm,
                snapshot.frAmps,
                snapshot.frRpm,
                snapshot.blAmps,
                snapshot.blRpm,
                snapshot.brAmps,
                snapshot.brRpm));
        sb.append(String.format(
                Locale.US,
                "FlywheelAudit: L_RPM=%.1f R_RPM=%.1f%n",
                snapshot.leftFlywheelRpm,
                snapshot.rightFlywheelRpm));
        return sb.toString();
    }

    private static String formatDoubleArrayDecl(String name, double[] values, String elemFmt) {
        StringBuilder sb = new StringBuilder();
        sb.append("public static final double[] ").append(name).append(" = new double[] {");
        for (int i = ZERO_INDEX; i < values.length; i++) {
            if (i > ZERO_INDEX) {
                sb.append(", ");
            }
            sb.append(String.format(Locale.US, elemFmt, values[i]));
        }
        sb.append("};\n");
        return sb.toString();
    }

    private static boolean replaceFileAtomically(File tempFile, File targetFile) {
        if (tempFile == null || targetFile == null || !tempFile.exists()) {
            return false;
        }
        if (tempFile.renameTo(targetFile)) {
            return true;
        }
        File backupFile = new File(targetFile.getParentFile(), targetFile.getName() + BACKUP_FILE_SUFFIX);
        if (backupFile.exists()) {
            backupFile.delete();
        }
        boolean backedUp = false;
        if (targetFile.exists()) {
            backedUp = targetFile.renameTo(backupFile);
            if (!backedUp) {
                targetFile.delete();
            }
        }
        boolean renamed = tempFile.renameTo(targetFile);
        if (renamed) {
            if (backupFile.exists()) {
                backupFile.delete();
            }
            return true;
        }
        if (backedUp && backupFile.exists()) {
            backupFile.renameTo(targetFile);
        }
        if (tempFile.exists()) {
            tempFile.delete();
        }
        return false;
    }

    private static double[] copyArray(double[] src) {
        double[] dst = new double[src.length];
        System.arraycopy(src, ZERO_INDEX, dst, ZERO_INDEX, src.length);
        return dst;
    }

    private static double finiteOrDefault(double value, double fallback) {
        return Double.isFinite(value) ? value : fallback;
    }

    private static double positiveOrDefault(double value, double fallback) {
        return (Double.isFinite(value) && value > MIN_POSITIVE) ? value : fallback;
    }
}
