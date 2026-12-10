package org.kodikas.ftclib.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.List;
import org.junit.Test;
import org.kodikas.ftclib.ballistics.BallisticProfile;
import org.kodikas.ftclib.ballistics.ShotSolution;
import org.kodikas.ftclib.ballistics.SotmSolver;
import org.kodikas.ftclib.hardware.CachedMotor;
import org.kodikas.ftclib.hardware.LynxHubManager;
import org.kodikas.ftclib.hardware.PowerBudgeter;
import org.kodikas.ftclib.kodipursuit.KodiPathChain;
import org.kodikas.ftclib.kodipursuit.KodiPursuitFollower;
import org.kodikas.ftclib.kodipursuit.PathConstraints;
import org.kodikas.ftclib.localization.PoseEstimator;
import org.kodikas.ftclib.localization.VisionMeasurement;
import org.kodikas.ftclib.math.ChassisSpeeds;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

/**
 * Pure-JVM Sim-to-Real Verification Testbench executing DOC 2 Section 4c acceptance gates
 * against the 2000 Hz {@link DirtyHardwareChassisPlant}:
 * <ol>
 *   <li>Gate 1: Terminal settling precision ({@code <= 8 mm}, {@code <= 0.5 deg}, {@code <= 250 ms}
 *       after entering {@code 16 cm} capture radius, {@code <= 1} sign reversal).</li>
 *   <li>Gate 2: Voltage invariance across fresh ({@code 13.8 V}), nominal ({@code 12.0 V}), and
 *       aged ({@code ~10.9 V} loaded) batteries ({@code < 4 mm} stopping spread).</li>
 *   <li>Gate 3: Sub-threshold {@code +5.5 deg} impact shock recovery ({@code < 0.8 deg} in
 *       {@code <= 12} multi-tag MT1 frames), 100% single-tag {@code 25 deg} PnP flip rejection,
 *       {@code 18 m/s^2} pod seam-bounce clamp, and 2x2 non-orthogonal pod de-skew.</li>
 *   <li>Gate 4: Rapid-volley 3-ball moving SOTM accuracy at {@code 1.2 m/s} lateral strafe
 *       with {@code 14%} flywheel droop, {@code 1.0 deg} backlash, {@code 100 +- 20 ms} feeder
 *       latency, and {@code 6 ms + 25 ms} jitter ({@code <= 8 cm} miss radius).</li>
 * </ol>
 */
public class SimToRealControlVerificationTest {

    private static final double MAX_DRIVE_FREE_SPEED_M_PER_S = 2.1866;
    private static final double LATERAL_POWER_COMP = 1.0 / 0.89;

    // Smooth single-layer drivetrain Stribeck compensator (DOC 2 Section 1c / Section 5 Phase 2: ~0.9x breakaway)
    private static final double MIXER_KS = 0.095;
    private static final double MIXER_KC = 0.055;
    private static final double MIXER_V_STRIBECK = 0.060;
    private static final double MIXER_U_KNEE = 0.022;

    private static final Object THREAD_MX_BEAN;
    private static final Method GET_THREAD_ALLOCATED_BYTES_METHOD;

    static {
        Object bean = null;
        Method allocMethod = null;
        try {
            Class<?> mfClass = Class.forName("java.lang.management.ManagementFactory");
            bean = mfClass.getMethod("getThreadMXBean").invoke(null);
            if (bean != null) {
                Class<?> sunBeanInterface = Class.forName("com.sun.management.ThreadMXBean");
                allocMethod = sunBeanInterface.getMethod("getThreadAllocatedBytes", long.class);
            }
        } catch (Exception ignored) {
        }
        THREAD_MX_BEAN = bean;
        GET_THREAD_ALLOCATED_BYTES_METHOD = allocMethod;
    }

    private static final class BatteryTrialResult {
        double finalPosErrM;
        double finalHeadingErrDeg;
        double maxDwellPosErrM;
        double maxDwellHeadingErrDeg;
        double dwellEntryFromCaptureMs;
        double trueGateEntryFromCaptureMs;
        double dwellHoldMs;
        double settleDurationFromCaptureMs;
        int terminalSignReversals;
        double minBatteryVoltage;
        double pathArcLengthM;
        double totalSimTimeSec;
        boolean finished;
    }

    // -------------------------------------------------------------------------
    // Gate 1 & Gate 2: Terminal Settling Precision & Battery Voltage Invariance
    // -------------------------------------------------------------------------

    @Test
    public void testGate1AndGate2TerminalSettlingAndVoltageInvarianceAcrossBatteryMatrix() {
        double[] openCircuitVolts = new double[] {13.8, 12.0, 11.75};
        double[] internalOhms = new double[] {0.055, 0.075, 0.085};
        String[] labels = new String[] {"Fresh (13.8 V)", "Nominal (12.0 V)", "Aged (~10.9 V loaded)"};

        BatteryTrialResult[] results = new BatteryTrialResult[3];
        double minStopErr = Double.POSITIVE_INFINITY;
        double maxStopErr = Double.NEGATIVE_INFINITY;

        for (int b = 0; b < 3; b++) {
            BatteryTrialResult res = runSplineStoppingTrial(
                    openCircuitVolts[b],
                    internalOhms[b],
                    202600L + b * 17L);
            results[b] = res;
            if (res.finalPosErrM < minStopErr) {
                minStopErr = res.finalPosErrM;
            }
            if (res.finalPosErrM > maxStopErr) {
                maxStopErr = res.finalPosErrM;
            }
        }

        for (int b = 0; b < 3; b++) {
            BatteryTrialResult res = results[b];
            assertTrue(labels[b] + " path must finish cleanly (posErr=" + (res.finalPosErrM * 1000.0) + " mm)",
                    res.finished);
            assertTrue(labels[b] + " arc length must be ~1.8 m, got " + res.pathArcLengthM,
                    res.pathArcLengthM >= 1.75);
            assertTrue(labels[b] + " Gate 1 pos error at finish must be <= 8.0 mm, got "
                    + String.format("%.3f mm", res.finalPosErrM * 1000.0),
                    res.finalPosErrM <= 0.008);
            assertTrue(labels[b] + " Gate 1 heading error at finish must be <= 0.50 deg, got "
                    + String.format("%.3f deg", res.finalHeadingErrDeg),
                    res.finalHeadingErrDeg <= 0.50);
            assertTrue(labels[b] + " Gate 1 max pos error across 65 ms dwell must be <= 8.0 mm, got "
                    + String.format("%.3f mm", res.maxDwellPosErrM * 1000.0),
                    res.maxDwellPosErrM <= 0.008);
            assertTrue(labels[b] + " Gate 1 max heading error across 65 ms dwell must be <= 0.50 deg, got "
                    + String.format("%.3f deg", res.maxDwellHeadingErrDeg),
                    res.maxDwellHeadingErrDeg <= 0.50);
            assertTrue(labels[b] + " Gate 1 full 65 ms dwell confirmation required, got "
                    + String.format("%.1f ms", res.dwellHoldMs),
                    res.dwellHoldMs >= 65.0 - 1.0e-6);
            assertTrue(labels[b] + " Gate 1 true physical settle-gate entry from 16 cm capture must be <= 250 ms, got "
                    + String.format("%.1f ms (follower dwellEntry=%.1f ms, finish=%.1f ms)",
                            res.trueGateEntryFromCaptureMs, res.dwellEntryFromCaptureMs, res.settleDurationFromCaptureMs),
                    res.trueGateEntryFromCaptureMs <= 250.0);
            // Follower-observed dwell completion includes 15 ms Pinpoint sensor delay + 65 ms continuous dwell hold
            assertTrue(labels[b] + " Gate 1 capture-to-finish (including 15 ms sensor delay + 65 ms dwell) must be <= 340 ms, got "
                    + String.format("%.1f ms", res.settleDurationFromCaptureMs),
                    res.settleDurationFromCaptureMs <= 340.0);
            assertTrue(labels[b] + " Gate 1 sign reversals in terminal capture must be <= 1, got "
                    + res.terminalSignReversals,
                    res.terminalSignReversals <= 1);
        }

        // Aged low battery must actually experience loaded sag down to <= 10.95 V
        assertTrue("Aged battery trial must observe loaded voltage <= 10.95 V, got "
                + results[2].minBatteryVoltage,
                results[2].minBatteryVoltage <= 10.95);

        // Gate 2: Stopping error variance/spread across 13.8 V -> 12.0 V -> 10.9 V must be < 4 mm
        double spreadM = maxStopErr - minStopErr;
        System.out.printf("  [Gate 2] stoppingSpread=%.3fmm (< 4.0 mm)%n", spreadM * 1000.0);
        assertTrue("Gate 2 voltage invariance stopping spread must be < 4.0 mm, got "
                + String.format("%.3f mm", spreadM * 1000.0),
                spreadM < 0.004);
    }

    private static BatteryTrialResult runSplineStoppingTrial(
            double vOpenCircuit,
            double rInternalOhm,
            long seed) {
        return runSplineStoppingTrialWithDelays(vOpenCircuit, rInternalOhm, seed, 0.040, 0.015);
    }

    private static BatteryTrialResult runSplineStoppingTrialWithDelays(
            double vOpenCircuit,
            double rInternalOhm,
            long seed,
            double actDelay,
            double sensDelay) {
        Pose2d startPose = Pose2d.of(0.40, 0.40, 0.0);
        Vec2d endPoint = Vec2d.of(2.14, 0.85);

        PathConstraints constraints = new PathConstraints();
        constraints.maxVelMPerS = 1.75;
        constraints.maxAccelMPerS2 = 3.10;
        // Traction-safe deceleration below foam-tile mu_long * g = 0.58 * 9.81 = 5.69 m/s^2
        constraints.maxDecelMPerS2 = 5.55;
        constraints.maxLateralAccelMPerS2 = 1.50;
        constraints.kGvf = 4.50;
        constraints.positionToleranceM = 0.0075;
        constraints.headingToleranceRad = Math.toRadians(0.45);
        constraints.settleVelocityMPerS = 0.04;
        constraints.settleDwellSec = 0.065;
        constraints.terminalCaptureRadiusM = 0.16;
        // Clean DOC 1 phase-margin-safe SE(2) terminal PIDF gains (omega_c ~ 5.5 rad/s < 7.5 rad/s ceiling, PM > 63 deg)
        constraints.kPTerminalPosX = 5.60;
        constraints.kPTerminalPosY = 4.80;
        constraints.kITerminalPos = 2.80;
        constraints.kDTerminalPosX = 0.85;
        constraints.kDTerminalPosY = 0.78;
        constraints.maxTerminalIntegralVelMPerS = 0.22;
        constraints.kPTerminalHeading = 5.60;
        constraints.kITerminalHeading = 2.50;
        constraints.kDTerminalHeading = 0.55;
        constraints.minTranslationalSpeedMPerS = 0.0;
        constraints.minTurnStictionOmegaRadPerSec = 0.0;

        KodiPathChain chain = KodiPathChain.builder(startPose)
                .hermiteQuinticTo(endPoint, Vec2d.of(1.60, 0.0), Vec2d.of(2.20, 0.0))
                .withConstantHeading(0.0)
                .withConstraints(constraints)
                .withEndVelocity(0.0)
                .build();

        DirtyHardwareChassisPlant plant = new DirtyHardwareChassisPlant(seed);
        plant.setBatteryModel(vOpenCircuit, rInternalOhm);
        plant.reset(startPose.x, startPose.y, startPose.heading, seed);
        plant.setTransportDelays(actDelay, sensDelay);
        plant.setLoopJitterModel(0.006, 0.03, 0.018, 0.035, 35, 0.025);
        plant.gyroBiasRadPerSec = Math.toRadians(0.03);
        plant.yawScaleFactor = 1.012;
        plant.tileSeamBounceEnabled = true;

        PoseEstimator poseEstimator = new PoseEstimator(startPose);
        poseEstimator.setGyroBiasRadPerSec(plant.gyroBiasRadPerSec);

        KodiPursuitFollower follower = new KodiPursuitFollower();
        follower.setMinTranslationalSpeedMPerS(0.0);
        follower.start(chain);

        LynxHubManager hubManager = new LynxHubManager(true);
        hubManager.setSimulatedBatteryVoltage(vOpenCircuit);
        PowerBudgeter budgeter = new PowerBudgeter(true);
        budgeter.setDrivetrainVoltageNormalizationEnabled(true);
        budgeter.update(hubManager);

        DirtyHardwareChassisPlant.PinpointReading pp = new DirtyHardwareChassisPlant.PinpointReading();
        ChassisSpeeds cmdSpeeds = new ChassisSpeeds();

        double[] prevU = new double[] {0.0, 0.0, 0.0, 0.0};
        double[] reqU = new double[4];

        boolean enteredCapture = false;
        double captureEntryTimeSec = 0.0;
        boolean inUnbrokenDwell = false;
        double dwellEntryTimeSec = 0.0;
        boolean inTrueGate = false;
        double trueGateEntryTimeSec = 0.0;
        double dwellHoldSec = 0.0;
        double maxDwellPosErrM = 0.0;
        double maxDwellHeadingErrDeg = 0.0;
        double settleTimeSec = 0.0;
        int signReversals = 0;
        double lastLongErrorSign = 0.0;
        double adcTimerSec = 0.0;
        int spikeObserved = 0;

        double maxSimSec = 4.50;
        while (plant.simTimeSec < maxSimSec && !follower.isFinished()) {
            double dt = plant.nextLoopDtSec();
            if (dt > 0.012) {
                spikeObserved++;
            }

            plant.readPinpointDelayedInto(pp);
            adcTimerSec += dt;
            if (adcTimerSec >= 0.020) {
                hubManager.stepSimulatedBatteryVoltage(pp.batteryVoltage, adcTimerSec);
                budgeter.update(hubManager);
                adcTimerSec = 0.0;
            }

            poseEstimator.updateOdometry(
                    pp.rawX, pp.rawY, pp.rawHeadingRad,
                    pp.rawVxRobot, pp.rawVyRobot, pp.rawOmegaRadPerSec, dt);

            Pose2d estPose = poseEstimator.getEstimatedPose();
            ChassisSpeeds measBodyVel = poseEstimator.getLastValidRobotVelocity();

            follower.update(estPose, measBodyVel, dt, cmdSpeeds);

            double trueDistToEnd = Math.hypot(endPoint.x - plant.x, endPoint.y - plant.y);
            double trueHeadingErrDeg = Math.toDegrees(Math.abs(MathUtil.angleDiffRad(0.0, plant.heading)));
            double trueLinearSpeed = Math.hypot(plant.vxBody, plant.vyBody);
            boolean trueInGate = (trueDistToEnd <= constraints.positionToleranceM)
                    && (Math.abs(MathUtil.angleDiffRad(0.0, plant.heading)) <= constraints.headingToleranceRad)
                    && (trueLinearSpeed <= constraints.settleVelocityMPerS)
                    && (Math.abs(plant.omega) <= 0.08);
            if (trueInGate) {
                if (!inTrueGate) {
                    inTrueGate = true;
                    trueGateEntryTimeSec = plant.simTimeSec;
                }
            } else if (!follower.isFinished()) {
                inTrueGate = false;
            }
            if (!enteredCapture && trueDistToEnd <= constraints.terminalCaptureRadiusM) {
                enteredCapture = true;
                captureEntryTimeSec = plant.simTimeSec;
            }
            if (enteredCapture && !follower.isFinished()) {
                double dxEnd = endPoint.x - plant.x;
                double dyEnd = endPoint.y - plant.y;
                double exBody = dxEnd * Math.cos(plant.heading) + dyEnd * Math.sin(plant.heading);
                if (Math.abs(exBody) > 0.0025) {
                    double sign = Math.signum(exBody);
                    if (lastLongErrorSign != 0.0 && sign != lastLongErrorSign) {
                        signReversals++;
                    }
                    lastLongErrorSign = sign;
                }
            }

            if (follower.isFinished()) {
                settleTimeSec = plant.simTimeSec;
                dwellHoldSec += dt;
                maxDwellPosErrM = Math.max(maxDwellPosErrM, trueDistToEnd);
                maxDwellHeadingErrDeg = Math.max(maxDwellHeadingErrDeg, trueHeadingErrDeg);
                for (int i = 0; i < 4; i++) {
                    prevU[i] = 0.0;
                }
                break;
            }

            if (follower.getSettleDwellElapsedSec() > 0.0) {
                if (!inUnbrokenDwell) {
                    inUnbrokenDwell = true;
                    dwellEntryTimeSec = plant.simTimeSec;
                    dwellHoldSec = dt;
                    maxDwellPosErrM = trueDistToEnd;
                    maxDwellHeadingErrDeg = trueHeadingErrDeg;
                } else {
                    dwellHoldSec += dt;
                    maxDwellPosErrM = Math.max(maxDwellPosErrM, trueDistToEnd);
                    maxDwellHeadingErrDeg = Math.max(maxDwellHeadingErrDeg, trueHeadingErrDeg);
                }
            } else {
                inUnbrokenDwell = false;
                dwellHoldSec = 0.0;
                maxDwellPosErrM = 0.0;
                maxDwellHeadingErrDeg = 0.0;
            }

            mixDrivetrainWheelPowers(cmdSpeeds, measBodyVel, dt, budgeter, prevU, reqU);
            plant.stepControlLoopTick(reqU[0], reqU[1], reqU[2], reqU[3], 0.0, dt);
        }

        assertTrue("Expected at least 1 loop dt spike during trial", spikeObserved >= 1);

        BatteryTrialResult out = new BatteryTrialResult();
        out.finished = follower.isFinished();
        out.pathArcLengthM = chain.totalLength();
        out.finalPosErrM = Math.hypot(endPoint.x - plant.x, endPoint.y - plant.y);
        out.finalHeadingErrDeg = Math.toDegrees(Math.abs(MathUtil.angleDiffRad(0.0, plant.heading)));
        out.maxDwellPosErrM = maxDwellPosErrM;
        out.maxDwellHeadingErrDeg = maxDwellHeadingErrDeg;
        out.dwellEntryFromCaptureMs = (enteredCapture && inUnbrokenDwell)
                ? (dwellEntryTimeSec - captureEntryTimeSec) * 1000.0
                : 9999.0;
        out.trueGateEntryFromCaptureMs = (enteredCapture && inTrueGate)
                ? (trueGateEntryTimeSec - captureEntryTimeSec) * 1000.0
                : 9999.0;
        out.dwellHoldMs = inUnbrokenDwell ? dwellHoldSec * 1000.0 : 0.0;
        out.settleDurationFromCaptureMs = enteredCapture ? (settleTimeSec - captureEntryTimeSec) * 1000.0 : 9999.0;
        System.out.printf("  [Gate 1 V_oc=%.2fV] len=%.3fm posErr=%.2fmm (maxDwell=%.2fmm) headErr=%.2fdeg (maxDwell=%.2fdeg) trueGate=%.1fms dwellEntry=%.1fms dwellHold=%.1fms finish=%.1fms rev=%d minV=%.2fV%n",
                vOpenCircuit, out.pathArcLengthM, out.finalPosErrM * 1000.0, out.maxDwellPosErrM * 1000.0,
                out.finalHeadingErrDeg, out.maxDwellHeadingErrDeg, out.trueGateEntryFromCaptureMs,
                out.dwellEntryFromCaptureMs, out.dwellHoldMs, out.settleDurationFromCaptureMs,
                signReversals, plant.minObservedBatteryVoltage);
        out.terminalSignReversals = signReversals;
        out.minBatteryVoltage = plant.minObservedBatteryVoltage;
        out.totalSimTimeSec = plant.simTimeSec;
        return out;
    }

    private static void mixDrivetrainWheelPowers(
            ChassisSpeeds cmdBodySpeeds,
            ChassisSpeeds measBodyVel,
            double dt,
            PowerBudgeter budgeter,
            double[] prevU,
            double[] outU) {
        double vx = cmdBodySpeeds.vx;
        double vy = cmdBodySpeeds.vy * LATERAL_POWER_COMP;
        // Light CoM strafe-yaw feedforward trim (DOC 2 Section 3a.2)
        double omega = cmdBodySpeeds.omega - 0.045 * cmdBodySpeeds.vy;

        double wFL = (vx - vy - omega * DirtyHardwareChassisPlant.L_EFF_M) / MAX_DRIVE_FREE_SPEED_M_PER_S;
        double wFR = (vx + vy + omega * DirtyHardwareChassisPlant.L_EFF_M) / MAX_DRIVE_FREE_SPEED_M_PER_S;
        double wBL = (vx + vy - omega * DirtyHardwareChassisPlant.L_EFF_M) / MAX_DRIVE_FREE_SPEED_M_PER_S;
        double wBR = (vx - vy + omega * DirtyHardwareChassisPlant.L_EFF_M) / MAX_DRIVE_FREE_SPEED_M_PER_S;

        double maxMag = Math.max(Math.max(Math.abs(wFL), Math.abs(wFR)), Math.max(Math.abs(wBL), Math.abs(wBR)));
        if (maxMag > 1.0) {
            wFL /= maxMag;
            wFR /= maxMag;
            wBL /= maxMag;
            wBR /= maxMag;
        }

        double mvx = measBodyVel.vx;
        double mvy = measBodyVel.vy;
        double mw = measBodyVel.omega;
        double vWheelFL = mvx - mvy - mw * DirtyHardwareChassisPlant.L_EFF_M;
        double vWheelFR = mvx + mvy + mw * DirtyHardwareChassisPlant.L_EFF_M;
        double vWheelBL = mvx + mvy - mw * DirtyHardwareChassisPlant.L_EFF_M;
        double vWheelBR = mvx - mvy + mw * DirtyHardwareChassisPlant.L_EFF_M;

        double reqFL = applySmoothStribeck(wFL, vWheelFL);
        double reqFR = applySmoothStribeck(wFR, vWheelFR);
        double reqBL = applySmoothStribeck(wBL, vWheelBL);
        double reqBR = applySmoothStribeck(wBR, vWheelBR);

        outU[0] = budgeter.computeDrivetrainPower(reqFL, prevU[0], vWheelFL, dt, 10.0);
        outU[1] = budgeter.computeDrivetrainPower(reqFR, prevU[1], vWheelFR, dt, 10.0);
        outU[2] = budgeter.computeDrivetrainPower(reqBL, prevU[2], vWheelBL, dt, 10.0);
        outU[3] = budgeter.computeDrivetrainPower(reqBR, prevU[3], vWheelBR, dt, 10.0);

        prevU[0] = outU[0];
        prevU[1] = outU[1];
        prevU[2] = outU[2];
        prevU[3] = outU[3];
    }

    private static double applySmoothStribeck(double uCmd, double wheelVelMPerS) {
        if (Math.abs(uCmd) < 1.0e-6) {
            return 0.0;
        }
        double stribeck = MIXER_KC
                + (MIXER_KS - MIXER_KC) * Math.exp(-(wheelVelMPerS * wheelVelMPerS) / (MIXER_V_STRIBECK * MIXER_V_STRIBECK));
        double ff = stribeck * Math.tanh(uCmd / MIXER_U_KNEE);
        return MathUtil.clamp(uCmd + ff, -1.0, 1.0);
    }

    // -------------------------------------------------------------------------
    // Gate 3: Impact Shock Recovery, PnP Flip Rejection, Pod Bounce & 2x2 De-Skew
    // -------------------------------------------------------------------------

    @Test
    public void testGate3ImpactShockRecoveryPnpFlipRejectionPodBounceAndDeskew() {
        // Part A: Sub-threshold +5.5 deg impact shock + MT1 healing + 25 deg single-tag PnP flips + pod bounce
        Pose2d startPose = Pose2d.of(0.20, 0.50, 0.0);
        DirtyHardwareChassisPlant plant = new DirtyHardwareChassisPlant(77001L);
        plant.setBatteryModel(12.4, 0.070);
        plant.reset(startPose.x, startPose.y, startPose.heading, 77001L);
        plant.setTransportDelays(0.030, 0.025);
        plant.setLoopJitterModel(0.006, 0.03, 0.018, 0.030, 0, 0.0);
        plant.yawScaleFactor = 1.0;
        plant.gyroBiasRadPerSec = 0.0;
        plant.gyroRateNoiseStdRadPerSec = Math.toRadians(0.08);
        plant.tileSeamBounceEnabled = true;

        PoseEstimator est = new PoseEstimator(startPose);
        DirtyHardwareChassisPlant.PinpointReading pp = new DirtyHardwareChassisPlant.PinpointReading();
        VisionMeasurement vis = new VisionMeasurement();

        double[] prevU = new double[4];
        double[] reqU = new double[4];
        PowerBudgeter budgeter = new PowerBudgeter(true);
        budgeter.setDrivetrainVoltageNormalizationEnabled(true);
        ChassisSpeeds cruiseCmd = new ChassisSpeeds(1.45, 0.0, 0.0);

        boolean shockInjected = false;
        int singleTagFlipsTested = 0;
        double maxVelJumpObserved = 0.0;
        double prevEstVx = 0.0;
        double prevEstVy = 0.0;
        boolean velSeeded = false;

        // 1. Accelerate & cruise across multiple 0.6096 m tile seams while injecting +5.5 deg shock
        //    and repeated 25 deg single-tag PnP flips
        for (int tick = 0; tick < 220; tick++) {
            double dt = plant.nextLoopDtSec();
            plant.readPinpointDelayedInto(pp);
            budgeter.update(pp.batteryVoltage);
            est.updateOdometry(pp.rawX, pp.rawY, pp.rawHeadingRad, pp.rawVxRobot, pp.rawVyRobot, pp.rawOmegaRadPerSec, dt);

            ChassisSpeeds estVel = est.getLastValidRobotVelocity();
            if (velSeeded && dt > 1.0e-5) {
                double dv = Math.hypot(estVel.vx - prevEstVx, estVel.vy - prevEstVy);
                double allowedDv = PoseEstimator.DEFAULT_MAX_POD_ACCEL_M_PER_S2 * dt + 1.0e-6;
                assertTrue("Clamped velocity jump must not exceed 18 * dt (" + allowedDv + "), got " + dv,
                        dv <= allowedDv);
                if (dv > maxVelJumpObserved) {
                    maxVelJumpObserved = dv;
                }
            }
            prevEstVx = estVel.vx;
            prevEstVy = estVel.vy;
            velSeeded = true;

            if (tick == 120 && !shockInjected) {
                plant.injectGyroShockRad(Math.toRadians(5.5));
                shockInjected = true;
            }

            // Repeatedly inject 25 deg single-tag PnP flips after shock (and verify 0 heading corruption!)
            if (tick > 130 && tick % 6 == 0) {
                double headingBefore = est.getEstimatedPose().heading;
                plant.sampleLimelightObservationInto(2.25, 1, headingBefore, true, vis);
                singleTagFlipsTested++;
                est.fuseVision(vis, est.getLastValidRobotVelocity().omega, 0.50);
                double headingAfter = est.getEstimatedPose().heading;
                assertEquals(
                        "Single-tag 25 deg PnP flip must be 100% rejected from corrupting heading",
                        headingBefore,
                        headingAfter,
                        1.0e-12);
            }

            if (tick < 170) {
                // Keep heading aligned to 0 during cruise
                cruiseCmd.set(1.45, 0.0, -3.5 * MathUtil.angleDiffRad(0.0, est.getEstimatedPose().heading));
                mixDrivetrainWheelPowers(cruiseCmd, est.getLastValidRobotVelocity(), dt, budgeter, prevU, reqU);
            } else {
                // Slow to stop for low-speed MT1 heading observation window
                cruiseCmd.set(0.0, 0.0, 0.0);
                mixDrivetrainWheelPowers(cruiseCmd, est.getLastValidRobotVelocity(), dt, budgeter, prevU, reqU);
            }
            plant.stepControlLoopTick(reqU[0], reqU[1], reqU[2], reqU[3], 0.0, dt);
        }

        // Let chassis finish coasting below 0.70 m/s & 25 deg/s
        for (int tick = 0; tick < 40; tick++) {
            double dt = 0.006;
            plant.readPinpointDelayedInto(pp);
            est.updateOdometry(pp.rawX, pp.rawY, pp.rawHeadingRad, pp.rawVxRobot, pp.rawVyRobot, pp.rawOmegaRadPerSec, dt);
            plant.stepControlLoopTick(0.0, 0.0, 0.0, 0.0, 0.0, dt);
        }

        assertTrue("Expected pod seam-bounce clamp to fire at least once across 0.6096 m tile seams",
                est.getPodBounceClampCount() > 0);
        assertEquals("Sub-threshold +5.5 deg shock must NOT trip 31.5 deg ESD gate",
                0, est.getEsdGlitchCount());
        assertFalse(est.isHeadingReanchorNeeded());
        assertTrue("PoseEstimator kinematic detector must flag impact shock",
                est.isImpactShockDetected());
        assertTrue("Expected at least 10 single-tag 25 deg flips injected",
                singleTagFlipsTested >= 10 && plant.getSingleTagFlipInjectedCount() >= 10);

        // Verify residual heading error prior to MT1 healing reflects the injected +5.5 deg shock
        double headingPreOutlier = est.getEstimatedPose().heading;
        double errBeforeMt1Deg = Math.toDegrees(Math.abs(MathUtil.angleDiffRad(plant.heading, headingPreOutlier)));
        assertTrue("Residual heading shock before MT1 healing should be > 3.0 deg, got " + errBeforeMt1Deg,
                errBeforeMt1Deg > 3.0);

        // 2. Feed multi-tag MT1 observations (<= 12 frames) and verify convergence < 0.8 deg
        int framesToHeal = -1;
        for (int frame = 1; frame <= 12; frame++) {
            for (int sub = 0; sub < 5; sub++) {
                double dt = 0.006;
                plant.readPinpointDelayedInto(pp);
                est.updateOdometry(pp.rawX, pp.rawY, pp.rawHeadingRad, pp.rawVxRobot, pp.rawVyRobot, pp.rawOmegaRadPerSec, dt);
                plant.stepControlLoopTick(0.0, 0.0, 0.0, 0.0, 0.0, dt);
            }
            plant.sampleLimelightObservationInto(1.65, 2, est.getEstimatedPose().heading, false, vis);
            assertTrue(est.fuseVision(vis, est.getLastValidRobotVelocity().omega, 0.50));

            double residDeg = Math.toDegrees(Math.abs(MathUtil.angleDiffRad(plant.heading, est.getEstimatedPose().heading)));
            if (residDeg < 0.8 && framesToHeal < 0) {
                framesToHeal = frame;
            }
        }
        double finalResidDeg = Math.toDegrees(Math.abs(MathUtil.angleDiffRad(plant.heading, est.getEstimatedPose().heading)));
        assertTrue("Gate 3 MT1 observer must heal +5.5 deg shock to < 0.8 deg within <= 12 frames, got "
                + String.format("%.3f deg (healedFrame=%d)", finalResidDeg, framesToHeal),
                framesToHeal > 0 && framesToHeal <= 12 && finalResidDeg < 0.8);

        // Part B: 2x2 non-orthogonal pod de-skew cancels cross-axis drift to sub-millimeter precision
        double fwdSkew = Math.toRadians(3.8);
        double strSkew = Math.toRadians(-3.1);
        DirtyHardwareChassisPlant skewPlant = new DirtyHardwareChassisPlant(99123L);
        skewPlant.setBatteryModel(12.4, 0.065);
        skewPlant.reset(0.0, 0.0, 0.0, 99123L);
        skewPlant.setTransportDelays(0.0, 0.0);
        skewPlant.yawScaleFactor = 1.0;
        skewPlant.gyroBiasRadPerSec = 0.0;
        skewPlant.gyroRateNoiseStdRadPerSec = 0.0;
        skewPlant.tileSeamBounceEnabled = false;
        skewPlant.setPodSkewAnglesRad(fwdSkew, strSkew);

        PoseEstimator deskewedEst = new PoseEstimator(Pose2d.of(0.0, 0.0, 0.0));
        deskewedEst.setPodSkewAnglesRad(fwdSkew, strSkew);
        PoseEstimator uncalibratedEst = new PoseEstimator(Pose2d.of(0.0, 0.0, 0.0));

        DirtyHardwareChassisPlant.PinpointReading skewReading = new DirtyHardwareChassisPlant.PinpointReading();
        for (int k = 0; k < 220; k++) {
            double dt = 0.008;
            // Drive a curved diagonal trajectory with both forward, lateral, and rotational motion
            double phase = k / 220.0;
            double uFL = 0.45 - 0.18 * Math.sin(2.0 * Math.PI * phase) - 0.12;
            double uFR = 0.45 + 0.18 * Math.sin(2.0 * Math.PI * phase) + 0.12;
            double uBL = 0.45 + 0.18 * Math.sin(2.0 * Math.PI * phase) - 0.12;
            double uBR = 0.45 - 0.18 * Math.sin(2.0 * Math.PI * phase) + 0.12;
            skewPlant.stepPhysics(uFL, uFR, uBL, uBR, 0.0, dt);
            skewPlant.readPinpointDelayedInto(skewReading);

            deskewedEst.updateOdometry(
                    skewReading.rawX, skewReading.rawY, skewReading.rawHeadingRad,
                    skewReading.rawVxRobot, skewReading.rawVyRobot, skewReading.rawOmegaRadPerSec, dt);
            uncalibratedEst.updateOdometry(
                    skewReading.rawX, skewReading.rawY, skewReading.rawHeadingRad,
                    skewReading.rawVxRobot, skewReading.rawVyRobot, skewReading.rawOmegaRadPerSec, dt);
        }

        double deskewedPosErrM = Math.hypot(
                deskewedEst.getEstimatedPose().x - skewPlant.x,
                deskewedEst.getEstimatedPose().y - skewPlant.y);
        double uncalibratedPosErrM = Math.hypot(
                uncalibratedEst.getEstimatedPose().x - skewPlant.x,
                uncalibratedEst.getEstimatedPose().y - skewPlant.y);

        assertTrue("Uncalibrated skewed pods should drift significantly (> 20 mm), got "
                + (uncalibratedPosErrM * 1000.0) + " mm",
                uncalibratedPosErrM > 0.020);
        assertTrue("2x2 non-orthogonal pod de-skew must cancel cross-axis drift to < 1.0 mm, got "
                + String.format("%.4f mm", deskewedPosErrM * 1000.0),
                deskewedPosErrM < 0.001);
        System.out.printf("  [Gate 3] shockPre=%.2fdeg healedFrame=%d resid=%.3fdeg flipsRejected=%d bounceClamps=%d deskewErr=%.4fmm uncalErr=%.2fmm%n",
                errBeforeMt1Deg, framesToHeal, finalResidDeg, singleTagFlipsTested,
                est.getPodBounceClampCount(), deskewedPosErrM * 1000.0, uncalibratedPosErrM * 1000.0);
    }

    // -------------------------------------------------------------------------
    // Gate 4: Rapid-Volley Moving SOTM Accuracy at 1.2 m/s Lateral Strafe
    // -------------------------------------------------------------------------

    @Test
    public void testGate4RapidVolleyMovingSotmAccuracyAtOnePointTwoMPerSStrafe() {
        Pose2d startPose = Pose2d.of(0.80, -0.75, 0.0);
        Vec2d targetPos = Vec2d.of(2.85, 0.70);

        DirtyHardwareChassisPlant plant = new DirtyHardwareChassisPlant(445566L);
        plant.setBatteryModel(12.4, 0.070);
        plant.reset(startPose.x, startPose.y, startPose.heading, 445566L);
        plant.setTransportDelays(0.030, 0.025); // 55 ms transport lag
        plant.setLoopJitterModel(0.006, 0.04, 0.018, 0.035, 30, 0.025);
        plant.yawScaleFactor = 1.0;
        plant.gyroBiasRadPerSec = Math.toRadians(0.03);
        plant.tileSeamBounceEnabled = true;
        plant.feederMinLatencySec = 0.080;
        plant.feederMaxLatencySec = 0.120; // 100 ms +- 20 ms
        plant.flywheelEnergyDroopFrac = 0.14; // 14% KE droop per ball
        plant.flywheelBiteDurationSec = 0.018;
        plant.turretDeadTimeSec = 0.020;
        plant.turretBacklashHalfRad = Math.toRadians(0.5); // 1.0 deg total backlash

        BallisticProfile profile = BallisticProfile.createDefault();
        double turretOffsetX = -0.055;
        double turretOffsetY = 0.0;
        double dragInherit = 0.85;

        SotmSolver solver = new SotmSolver(profile, turretOffsetX, turretOffsetY);
        solver.setVelocityFilterTimeConstantSec(0.016);
        solver.setFeederLatencySec(0.100);
        solver.setBacklashHalfAngleRad(Math.toRadians(0.5));
        solver.setDragVelocityInheritance(dragInherit);
        solver.setServoPhaseLagSec(plant.turretDeadTimeSec + plant.turretLagTauSec);

        // Pre-aim turret and spin flywheel to initial nominal distance speed
        double initDist = Math.hypot(targetPos.x - startPose.x, targetPos.y - startPose.y);
        double initPower = profile.evaluateScoringPower(initDist);
        plant.preSpinFlywheel(initPower);
        double initTurretYaw = Math.atan2(targetPos.y - startPose.y, targetPos.x - startPose.x);
        plant.resetTurretYawRad(initTurretYaw);

        PoseEstimator est = new PoseEstimator(startPose);
        est.setGyroBiasRadPerSec(plant.gyroBiasRadPerSec);
        PowerBudgeter budgeter = new PowerBudgeter(true);
        budgeter.setDrivetrainVoltageNormalizationEnabled(true);

        DirtyHardwareChassisPlant.PinpointReading pp = new DirtyHardwareChassisPlant.PinpointReading();
        ShotSolution shotSolution = new ShotSolution();
        ChassisSpeeds cmdVel = new ChassisSpeeds();
        double[] prevU = new double[4];
        double[] reqU = new double[4];

        // Open-loop turret servo observer state (dead-time delay ring + slew + 1st order lag)
        double[] obsCmdHist = new double[64];
        double[] obsTimeHist = new double[64];
        int obsHead = 0;
        int obsCount = 0;
        double obsSlewYaw = initTurretYaw;
        double obsLagYaw = initTurretYaw;

        int shotsTriggered = 0;
        double activeShotTargetTimeSec = -1.0;
        double maxSimSec = 3.20;
        double steadyStrafeVy = 1.20;
        double filtFlywheelRpm = plant.getFlywheelRpm();

        while (plant.simTimeSec < maxSimSec && plant.getImpactCount() < 3) {
            double dt = plant.nextLoopDtSec();
            plant.readPinpointDelayedInto(pp);
            budgeter.update(pp.batteryVoltage);
            est.updateOdometry(pp.rawX, pp.rawY, pp.rawHeadingRad, pp.rawVxRobot, pp.rawVyRobot, pp.rawOmegaRadPerSec, dt);

            double rpmAlpha = 1.0 - Math.exp(-dt / 0.015);
            filtFlywheelRpm += rpmAlpha * (plant.getFlywheelRpm() - filtFlywheelRpm);

            Pose2d estPose = est.getEstimatedPose();
            ChassisSpeeds measBody = est.getLastValidRobotVelocity();
            ChassisSpeeds measField = est.getLastValidFieldVelocity();

            // Closed-loop lateral strafe velocity & heading hold controller at 1.2 m/s
            double vxFieldCmd = 2.5 * (startPose.x - estPose.x) - 0.5 * measField.vx;
            double vyFieldCmd = steadyStrafeVy + 1.4 * (steadyStrafeVy - measField.vy);
            double headingErr = MathUtil.angleDiffRad(0.0, estPose.heading);
            double omegaCmd = 5.0 * headingErr - 0.45 * measBody.omega;
            ChassisSpeeds fieldCmd = new ChassisSpeeds(vxFieldCmd, vyFieldCmd, omegaCmd);
            fieldCmd.fieldToRobotInto(estPose.heading, cmdVel);

            // While a ball is in feeder transit, keep predicting to its committed exit instant (including sensor delay)
            if (plant.getPendingShotCount() > 0 && activeShotTargetTimeSec > plant.simTimeSec) {
                solver.setFeederLatencySec((activeShotTargetTimeSec - plant.simTimeSec) + plant.sensorDelaySec);
            } else {
                solver.setFeederLatencySec(0.100 + plant.sensorDelaySec);
            }

            // Solve moving SOTM
            solver.solve(
                    estPose,
                    measField,
                    targetPos,
                    dt,
                    Math.max(1, 3 - shotsTriggered),
                    false,
                    false,
                    true,
                    shotSolution);

            double cmdTurretYaw = solver.servoNormalizedToYawRad(shotSolution.turretServoNormalized);
            double targetRpm = shotSolution.flywheelPower * profile.getMaxFlywheelRpm();
            double fwPower = plant.computeClosedLoopFlywheelPower(targetRpm, budgeter, filtFlywheelRpm);
            plant.setShooterCommands(cmdTurretYaw, fwPower);

            // Advance simple open-loop turret observer
            obsTimeHist[obsHead] = plant.simTimeSec;
            obsCmdHist[obsHead] = shotSolution.turretYawRad;
            obsHead = (obsHead + 1) & 63;
            if (obsCount < 64) {
                obsCount++;
            }
            double delayedTargetYaw = shotSolution.turretYawRad;
            double queryT = plant.simTimeSec - plant.turretDeadTimeSec;
            for (int k = 0; k < obsCount - 1; k++) {
                int i1 = (obsHead - 1 - k + 64) & 63;
                int i0 = (i1 - 1 + 64) & 63;
                if (queryT >= obsTimeHist[i0] && queryT <= obsTimeHist[i1]) {
                    delayedTargetYaw = obsCmdHist[i0];
                    break;
                }
            }
            double maxObsStep = plant.turretMaxSlewRadPerSec * dt;
            double obsDiff = delayedTargetYaw - obsSlewYaw;
            obsSlewYaw += Math.abs(obsDiff) > maxObsStep ? Math.copySign(maxObsStep, obsDiff) : obsDiff;
            obsLagYaw += (1.0 - Math.exp(-dt / plant.turretLagTauSec)) * (obsSlewYaw - obsLagYaw);

            // Trigger next shot only once in steady 1.2 m/s strafe, previous shot cleared feeder,
            // flywheel RPM recovered within 1.8% tolerance, and SotmSolver reports ready!
            boolean steadyStrafe = Math.abs(measField.vy - steadyStrafeVy) < 0.08
                    && Math.hypot(plant.axBody, plant.ayBody) < 1.8;
            double rpmFracErr = Math.abs(filtFlywheelRpm - targetRpm) / Math.max(1.0, targetRpm);
            if (shotsTriggered < 3
                    && steadyStrafe
                    && plant.getPendingShotCount() == 0
                    && shotSolution.isReadyToFire
                    && Math.abs(obsLagYaw - shotSolution.turretYawRad) < Math.toRadians(1.2)
                    && rpmFracErr <= 0.018) {
                assertTrue(plant.triggerFeederShot(
                        targetRpm,
                        shotSolution.hoodPitchNormalized,
                        turretOffsetX,
                        turretOffsetY,
                        dragInherit,
                        profile));
                activeShotTargetTimeSec = plant.simTimeSec + 0.100;
                shotsTriggered++;
            }

            mixDrivetrainWheelPowers(cmdVel, measBody, dt, budgeter, prevU, reqU);
            plant.stepControlLoopTick(reqU[0], reqU[1], reqU[2], reqU[3], 0.0, dt);
        }

        assertEquals("All 3 volley projectiles must exit within simulation horizon",
                3, plant.getImpactCount());

        double maxMissM = 0.0;
        for (int i = 0; i < 3; i++) {
            DirtyHardwareChassisPlant.ProjectileImpact impact = plant.getImpact(i);
            assertTrue(impact.valid);
            double missM = Math.hypot(impact.landX - targetPos.x, impact.landY - targetPos.y);
            maxMissM = Math.max(maxMissM, missM);
            System.out.printf("  [Ball %d] t=%.3f launch=(%.3f,%.3f) land=(%.3f,%.3f) target=(%.3f,%.3f) miss=%.2fcm tur=%.2fdeg rpm=%.0f/%.0f range=%.3f tof=%.3f%n",
                    i + 1, impact.exitTimeSec, impact.launchX, impact.launchY,
                    impact.landX, impact.landY, targetPos.x, targetPos.y, missM * 100.0,
                    Math.toDegrees(impact.actualTurretYawRad), impact.actualFlywheelRpm, impact.nominalExitRpm,
                    impact.actualRangeM, impact.actualTofSec);
        }
        assertTrue("Gate 4 max ball miss radius must be <= 0.080 m (8 cm), got "
                + String.format("%.2f cm", maxMissM * 100.0), maxMissM <= 0.080);
    }

    // -------------------------------------------------------------------------
    // Direct Unit Tests: LynxHubManager EMA, PowerBudgeter Drivetrain, CachedMotor Wheel Speed
    // -------------------------------------------------------------------------

    @Test
    public void testBatteryVoltageEmaDrivetrainPowerBudgeterAndCachedMotorWheelSpeed() {
        // 1. LynxHubManager 50 Hz / tau = 0.04 s simulated battery voltage EMA
        assertEquals(20_000_000L, LynxHubManager.DEFAULT_VOLTAGE_POLL_INTERVAL_NS);
        assertEquals(0.04, LynxHubManager.DEFAULT_VOLTAGE_EMA_TAU_SEC, 1.0e-9);

        LynxHubManager hub = new LynxHubManager(true);
        hub.stepSimulatedBatteryVoltage(12.8, 0.020); // First valid sample seeds immediately
        assertEquals(12.8, hub.getLatestRawBatteryVoltage(), 1.0e-9);
        assertEquals(12.8, hub.getLatestBatteryVoltage(), 1.0e-9);

        double dtStep = 0.020;
        double expectedAlpha = 1.0 - Math.exp(-dtStep / LynxHubManager.DEFAULT_VOLTAGE_EMA_TAU_SEC);
        double expectedAfterDrop = 12.8 + expectedAlpha * (10.8 - 12.8);
        hub.stepSimulatedBatteryVoltage(10.8, dtStep);
        assertEquals(10.8, hub.getLatestRawBatteryVoltage(), 1.0e-9);
        assertEquals(expectedAfterDrop, hub.getLatestBatteryVoltage(), 1.0e-9);

        // Non-finite or non-positive samples must be safely ignored
        hub.stepSimulatedBatteryVoltage(Double.NaN, dtStep);
        hub.stepSimulatedBatteryVoltage(-5.0, dtStep);
        assertEquals(expectedAfterDrop, hub.getLatestBatteryVoltage(), 1.0e-9);

        // Disabling EMA passes raw readings directly
        hub.setVoltageEmaTauSec(0.0);
        hub.stepSimulatedBatteryVoltage(11.3, dtStep);
        assertEquals(11.3, hub.getLatestBatteryVoltage(), 1.0e-9);

        // 2. PowerBudgeter.computeDrivetrainPower: bounded normalization + asymmetric current-safe slew
        PowerBudgeter budgeter = new PowerBudgeter(true);

        // Fresh pack (13.8 V): scale = clamp(12.0 / 13.8, 0.85, 1.15)
        budgeter.update(13.8);
        assertEquals(12.0 / 13.8, budgeter.getDrivetrainNormalizedScale(), 1.0e-9);
        assertEquals(0.60 * (12.0 / 13.8),
                budgeter.computeDrivetrainPower(0.60, 0.60, 1.0, 0.010, 10.0), 1.0e-9);

        // Extreme high voltage (14.5 V): clamped at 0.85 minimum scale
        budgeter.update(14.5);
        assertEquals(PowerBudgeter.DRIVETRAIN_VOLTAGE_NORM_MIN, budgeter.getDrivetrainNormalizedScale(), 1.0e-9);

        // Aged above clamp threshold (11.0 V): scale = 12.0 / 11.0 <= 1.15
        budgeter.update(11.0);
        assertEquals(12.0 / 11.0, budgeter.getDrivetrainNormalizedScale(), 1.0e-9);

        // Below 10.6 V clamp threshold (10.0 V): hands off to anti-brownout drivetrainScale (< 1.0)
        budgeter.update(10.0);
        assertEquals(budgeter.getDrivetrainScale(), budgeter.getDrivetrainNormalizedScale(), 1.0e-9);
        assertTrue(budgeter.getDrivetrainNormalizedScale() < 1.0);

        // Nominal 12.0 V asymmetric slew checks
        budgeter.update(12.0);
        // 2a. Braking ramp-down toward zero: unlimited (zero slew delay)
        assertEquals(0.20, budgeter.computeDrivetrainPower(0.20, 0.85, 1.4, 0.010, 10.0), 1.0e-9);
        // 2b. Acceleration upward: bounded by accelSlewPerSec * dt
        assertEquals(0.30, budgeter.computeDrivetrainPower(0.90, 0.20, 0.5, 0.010, 10.0), 1.0e-9);
        // 2c. Sign reversal / reverse plugging: instant zero-drop, fast 18.0/s rev slew, capped by 6.5 A current limit
        assertEquals(-0.18, budgeter.computeDrivetrainPower(-0.80, 0.50, 0.0, 0.010, 10.0), 1.0e-9);
        // At vWheel = +1.5 m/s, maxPlugU = max(0.15, (6.5*1.30 - 0.263*(1.5/0.048))/12.0) = 0.15
        assertEquals(-0.15, budgeter.computeDrivetrainPower(-0.80, 0.50, 1.5, 0.100, 10.0), 1.0e-9);
        // Under droop (10.0 V < 10.6 V): accel slew caps to 2.2/s and rev slew caps to 8.0/s
        budgeter.update(10.0);
        assertEquals(0.222, budgeter.computeDrivetrainPower(0.90, 0.20, 0.4, 0.010, 10.0), 1.0e-9);
        assertEquals(-0.08, budgeter.computeDrivetrainPower(-0.80, 0.50, 0.0, 0.010, 10.0), 1.0e-9);

        // 3. CachedMotor.setMeasuredWheelSpeedMPerS wiring + deadband/stop behavior
        PowerBudgeter driveBudgeter = new PowerBudgeter(true);
        driveBudgeter.setDrivetrainVoltageNormalizationEnabled(true);
        driveBudgeter.update(12.0);
        CachedMotor motor = new CachedMotor(null, PowerBudgeter.PriorityTier.DRIVETRAIN, driveBudgeter, 10.0);

        motor.setMeasuredWheelSpeedMPerS(Double.NaN);
        assertEquals(0.0, motor.getMeasuredWheelSpeedMPerS(), 1.0e-9);

        motor.setTargetPower(0.60);
        assertTrue(motor.flush(0.10));
        assertEquals(0.60, motor.getLastWrittenPower(), 1.0e-9);

        // Micro change < 0.002 WRITE_DEADBAND deduplicates
        motor.setTargetPower(0.6015);
        assertFalse(motor.flush(0.010));
        assertEquals(0.60, motor.getLastWrittenPower(), 1.0e-9);

        // At 1.5 m/s measured wheel speed, active reverse plugging is capped to 0.15 for <= 6.5 A armature protection
        motor.setMeasuredWheelSpeedMPerS(1.50);
        assertEquals(1.50, motor.getMeasuredWheelSpeedMPerS(), 1.0e-9);
        motor.setTargetPower(-1.0);
        assertTrue(motor.flush(0.10));
        assertEquals(-0.15, motor.getLastWrittenPower(), 1.0e-9);

        // At 0.0 m/s measured wheel speed, higher reverse-plugging power is safe ((6.5 * 1.30) / 12.0 = 0.704167)
        motor.setMeasuredWheelSpeedMPerS(0.0);
        motor.setTargetPower(0.60);
        assertTrue(motor.flush(0.10));
        motor.setTargetPower(-1.0);
        assertTrue(motor.flush(0.10));
        double expectedZeroVelMaxPlug = (6.5 * 1.30) / 12.0;
        assertEquals(-expectedZeroVelMaxPlug, motor.getLastWrittenPower(), 1.0e-6);

        // Exact 0.0 stop flushes immediately regardless of deadband
        motor.setTargetPower(0.0);
        assertTrue(motor.flush(0.010));
        assertEquals(0.0, motor.getLastWrittenPower(), 1.0e-9);
    }

    // -------------------------------------------------------------------------
    // Zero-Allocation Audit of DirtyHardwareChassisPlant Hot-Loop Methods
    // -------------------------------------------------------------------------

    @Test
    public void testDirtyHardwareChassisPlantIsZeroAllocationInHotLoop() throws IllegalAccessException {
        DirtyHardwareChassisPlant plant = new DirtyHardwareChassisPlant(12345L);
        plant.setTransportDelays(0.030, 0.025);
        DirtyHardwareChassisPlant.PinpointReading reading = new DirtyHardwareChassisPlant.PinpointReading();
        VisionMeasurement vis = new VisionMeasurement();
        PowerBudgeter budgeter = new PowerBudgeter(true);

        // Warmup 3000 ticks
        for (int i = 0; i < 3000; i++) {
            double dt = plant.nextLoopDtSec();
            plant.setShooterCommands(0.15 * Math.sin(0.02 * i), plant.computeClosedLoopFlywheelPower(4800.0, budgeter, plant.getFlywheelRpm()));
            plant.stepControlLoopTick(0.4, 0.4, 0.4, 0.4, 0.5, dt);
            plant.readPinpointDelayedInto(reading);
            if ((i & 7) == 0) {
                plant.sampleLimelightObservationInto(1.8, 2, plant.heading, false, vis);
            }
        }

        List<Object> beforeRefs = captureObjectFieldReferences(plant);
        Object[] threadIdArg = new Object[] {Long.valueOf(Thread.currentThread().getId())};
        for (int w = 0; w < 128; w++) {
            getCurrentThreadAllocatedBytes(threadIdArg);
        }
        long p0 = getCurrentThreadAllocatedBytes(threadIdArg);
        long p1 = getCurrentThreadAllocatedBytes(threadIdArg);
        long probeOverhead = Math.max(0L, p1 - p0);

        long bytesBefore = getCurrentThreadAllocatedBytes(threadIdArg);
        for (int i = 0; i < 5000; i++) {
            double dt = plant.nextLoopDtSec();
            plant.setShooterCommands(0.15 * Math.sin(0.02 * i), plant.computeClosedLoopFlywheelPower(4800.0, budgeter, plant.getFlywheelRpm()));
            plant.stepControlLoopTick(0.4, 0.4, 0.4, 0.4, 0.5, dt);
            plant.readPinpointDelayedInto(reading);
            if ((i & 7) == 0) {
                plant.sampleLimelightObservationInto(1.8, 2, plant.heading, false, vis);
            }
        }
        long bytesAfter = getCurrentThreadAllocatedBytes(threadIdArg);

        assertFieldReferencesIdentical(plant, beforeRefs);
        if (bytesBefore >= 0L && bytesAfter >= 0L) {
            long netBytes = Math.max(0L, (bytesAfter - bytesBefore) - probeOverhead);
            assertEquals("Expected 0 bytes/tick in DirtyHardwareChassisPlant hot loop, got " + netBytes + " bytes",
                    0L, netBytes / 5000L);
            assertTrue("Expected total allocation <= 128 bytes across 5000 ticks, got " + netBytes,
                    netBytes <= 128L);
        }
    }

    private static long getCurrentThreadAllocatedBytes(Object[] preboxedThreadIdArg) {
        if (THREAD_MX_BEAN == null || GET_THREAD_ALLOCATED_BYTES_METHOD == null) {
            return -1L;
        }
        try {
            Object res = GET_THREAD_ALLOCATED_BYTES_METHOD.invoke(THREAD_MX_BEAN, preboxedThreadIdArg);
            if (res instanceof Long) {
                return ((Long) res).longValue();
            }
        } catch (Exception ignored) {
        }
        return -1L;
    }

    private static List<Object> captureObjectFieldReferences(Object target) throws IllegalAccessException {
        Field[] fields = target.getClass().getDeclaredFields();
        List<Object> refs = new ArrayList<Object>(fields.length);
        for (int i = 0; i < fields.length; i++) {
            Field f = fields[i];
            if (!f.getType().isPrimitive()) {
                f.setAccessible(true);
                refs.add(f.get(target));
            }
        }
        return refs;
    }

    private static void assertFieldReferencesIdentical(Object target, List<Object> beforeRefs)
            throws IllegalAccessException {
        List<Object> afterRefs = captureObjectFieldReferences(target);
        assertEquals(beforeRefs.size(), afterRefs.size());
        for (int i = 0; i < beforeRefs.size(); i++) {
            assertSame(
                    "Internal reference field #" + i + " must not re-allocate during hot loop",
                    beforeRefs.get(i),
                    afterRefs.get(i));
        }
    }
}
