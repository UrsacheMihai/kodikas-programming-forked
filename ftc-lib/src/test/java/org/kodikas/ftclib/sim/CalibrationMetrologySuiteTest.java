package org.kodikas.ftclib.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;
import org.kodikas.ftclib.calibration.DeadWheelSpinCalibrator;
import org.kodikas.ftclib.calibration.DriftCompensatedSpinSolver;
import org.kodikas.ftclib.calibration.DynamicSotmCalibrator;
import org.kodikas.ftclib.calibration.ImuYawScalarCalibrator;
import org.kodikas.ftclib.calibration.KinematicArcCameraSolver;
import org.kodikas.ftclib.calibration.OdometryScaleAndSkewSolver;
import org.kodikas.ftclib.calibration.OriginReconciliationSolver;
import org.kodikas.ftclib.calibration.TurretAimCalibrator;
import org.kodikas.ftclib.math.MathUtil;

/**
 * Pure-JVM verification suite for all 7 championship calibration and metrology solvers:
 * <ol>
 *   <li>{@link ImuYawScalarCalibrator}</li>
 *   <li>{@link OdometryScaleAndSkewSolver}</li>
 *   <li>{@link DriftCompensatedSpinSolver}</li>
 *   <li>{@link OriginReconciliationSolver}</li>
 *   <li>{@link TurretAimCalibrator}</li>
 *   <li>{@link DynamicSotmCalibrator}</li>
 *   <li>{@link KinematicArcCameraSolver}</li>
 * </ol>
 * plus a {@code ThreadMXBean} zero-allocation hot-loop audit across all 7 solvers.
 */
public class CalibrationMetrologySuiteTest {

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
                    "Internal field reference #" + i + " on " + target.getClass().getSimpleName()
                            + " must remain identical across hot-loop calls",
                    beforeRefs.get(i),
                    afterRefs.get(i));
        }
    }

    // =========================================================================
    // 1. ImuYawScalarCalibrator
    // =========================================================================

    @Test
    public void testImuStaticAuditPassAndFail() {
        ImuYawScalarCalibrator cal = new ImuYawScalarCalibrator();
        Random rng = new Random(10101L);

        // Pass case: 12.0 s stationary at 100 Hz with +0.018 deg/s bias and 0.022 deg RMS noise
        double trueBiasRadPerSec = Math.toRadians(0.018);
        double trueNoiseRad = Math.toRadians(0.022);
        double initialHeadingRad = 0.25;
        int nSamples = 1200;
        double durationSec = 12.0;

        for (int i = 0; i <= nSamples; i++) {
            double t = durationSec * ((double) i / nSamples);
            double heading = initialHeadingRad + trueBiasRadPerSec * t + rng.nextGaussian() * trueNoiseRad;
            assertTrue(cal.recordStaticSample(t, heading));
        }

        ImuYawScalarCalibrator.YawScalarResult passRes = cal.evaluateStaticAudit();
        assertTrue("Static audit <= 0.03 deg/s drift and <= 0.05 deg RMS must pass", passRes.staticAuditPassed);
        assertTrue(Math.abs(passRes.staticBiasRadPerSec) <= ImuYawScalarCalibrator.MAX_STATIC_DRIFT_RATE_RAD_PER_SEC);
        assertEquals(trueBiasRadPerSec, passRes.staticBiasRadPerSec, Math.toRadians(0.003));
        assertEquals(trueBiasRadPerSec * durationSec, passRes.staticTotalDriftRad, Math.toRadians(0.035));
        assertTrue(passRes.staticRmsNoiseRad <= ImuYawScalarCalibrator.MAX_STATIC_RMS_NOISE_RAD);
        assertEquals(trueNoiseRad, passRes.staticRmsNoiseRad, Math.toRadians(0.005));

        // Fail case A: Drift rate > 0.03 deg/s (0.055 deg/s)
        cal.resetStaticAudit();
        double badBiasRadPerSec = Math.toRadians(0.055);
        for (int i = 0; i <= nSamples; i++) {
            double t = durationSec * ((double) i / nSamples);
            assertTrue(cal.recordStaticSample(t, badBiasRadPerSec * t + rng.nextGaussian() * Math.toRadians(0.010)));
        }
        ImuYawScalarCalibrator.YawScalarResult failDriftRes = cal.evaluateStaticAudit();
        assertFalse("Drift rate > 0.03 deg/s must fail static audit", failDriftRes.staticAuditPassed);

        // Fail case B: Detrended RMS noise > 0.05 deg (0.085 deg)
        cal.resetStaticAudit();
        double badNoiseRad = Math.toRadians(0.085);
        for (int i = 0; i <= nSamples; i++) {
            double t = durationSec * ((double) i / nSamples);
            assertTrue(cal.recordStaticSample(t, Math.toRadians(0.005) * t + rng.nextGaussian() * badNoiseRad));
        }
        ImuYawScalarCalibrator.YawScalarResult failNoiseRes = cal.evaluateStaticAudit();
        assertFalse("RMS noise > 0.05 deg must fail static audit", failNoiseRes.staticAuditPassed);

        // Fail case C: Duration < 10.0 s (8.0 s)
        cal.resetStaticAudit();
        for (int i = 0; i <= 800; i++) {
            double t = 8.0 * ((double) i / 800);
            assertTrue(cal.recordStaticSample(t, Math.toRadians(0.005) * t));
        }
        assertFalse("Duration < 10.0 s must fail static audit", cal.evaluateStaticAudit().staticAuditPassed);
    }

    @Test
    public void testImuBidirectionalEightRevolutionSpinAndAsymmetryGate() {
        ImuYawScalarCalibrator cal = new ImuYawScalarCalibrator();
        Random rng = new Random(20202L);

        double currentScalar = 1.0000;
        double trueScalar = 1.0135;
        double staticBiasRadPerSec = Math.toRadians(0.024);
        int revs = 8;
        double durationCcwSec = 24.5;
        double durationCwSec = 27.0; // unequal durations test bias cancellation

        double trueAngle = 2.0 * Math.PI * revs;
        double noiseCcw = rng.nextGaussian() * Math.toRadians(0.20);
        double noiseCw = rng.nextGaussian() * Math.toRadians(0.20);
        double measCcw = (currentScalar / trueScalar) * trueAngle + staticBiasRadPerSec * durationCcwSec + noiseCcw;
        double measCw = -(currentScalar / trueScalar) * trueAngle + staticBiasRadPerSec * durationCwSec + noiseCw;

        ImuYawScalarCalibrator.YawScalarResult passRes = cal.solveBidirectional(
                currentScalar, revs, measCcw, durationCcwSec, measCw, durationCwSec, staticBiasRadPerSec);

        assertTrue("8-rev bidirectional solve with small noise must pass", passRes.scalarPassed);
        assertTrue(Math.abs(passRes.asymmetryFraction) <= ImuYawScalarCalibrator.MAX_ASYMMETRY_FRAC);
        assertEquals(trueScalar, passRes.combinedScalar, 0.0010);
        assertEquals(trueScalar, passRes.ccwScalar, 0.0015);
        assertEquals(trueScalar, passRes.cwScalar, 0.0015);

        // Asymmetry fail (> 0.0020): 1.016 CCW vs 1.008 CW -> ~0.79% asymmetry
        double measAsymCcw = (currentScalar / 1.0160) * trueAngle + staticBiasRadPerSec * durationCcwSec;
        double measAsymCw = -(currentScalar / 1.0080) * trueAngle + staticBiasRadPerSec * durationCwSec;
        ImuYawScalarCalibrator.YawScalarResult failAsymRes = cal.solveBidirectional(
                currentScalar, revs, measAsymCcw, durationCcwSec, measAsymCw, durationCwSec, staticBiasRadPerSec);

        assertFalse("CW/CCW asymmetry > 0.0020 must fail scalarPassed", failAsymRes.scalarPassed);
        assertTrue(Math.abs(failAsymRes.asymmetryFraction) > ImuYawScalarCalibrator.MAX_ASYMMETRY_FRAC);
    }

    @Test
    public void testImuOpticalZeroCrossingLatencyAndOutOfFovGapRejection() {
        ImuYawScalarCalibrator cal = new ImuYawScalarCalibrator();
        Random rng = new Random(30303L);

        double currentScalar = 1.0000;
        double trueScalar = 0.9912;
        double staticBiasRadPerSec = Math.toRadians(0.019);
        double latencySec = 0.036; // 36 ms vision pipeline latency
        double fovHalfDeg = 25.0;  // visible inside |tx| <= 25 deg; back-of-turn (310 deg gap) invisible
        double loopDt = 0.005;     // 200 Hz IMU loop; camera frames every 4 ticks (50 Hz)

        // Phase 1: CCW 4 revolutions
        double omegaCcw = Math.toRadians(135.0);
        double theta0Ccw = Math.toRadians(-18.0);
        int ticksCcw = (int) Math.ceil((4.0 * 2.0 * Math.PI + Math.toRadians(36.0)) / (omegaCcw * loopDt));
        double t = 0.0;
        for (int k = 0; k <= ticksCcw; k++) {
            t = k * loopDt;
            double trueHeading = theta0Ccw + omegaCcw * t;
            double reportedHeading = (currentScalar / trueScalar) * trueHeading + staticBiasRadPerSec * t;
            cal.recordHeadingSample(t, reportedHeading);

            if (k % 4 == 0 && t >= latencySec) {
                double tCapture = t - latencySec;
                double trueHeadingCap = theta0Ccw + omegaCcw * tCapture;
                double wrappedDeg = Math.toDegrees(MathUtil.wrapAngleRad(trueHeadingCap));
                if (Math.abs(wrappedDeg) <= fovHalfDeg) {
                    // Add realistic small sub-pixel optical jitter (0.04 deg)
                    double txDeg = -wrappedDeg + rng.nextGaussian() * 0.04;
                    cal.recordOpticalTxSample(t, txDeg, latencySec, reportedHeading);
                }
            }
        }
        assertEquals("Exactly 5 zero-crossings (4 revolutions) must be latched without back-of-turn false crossings",
                5, cal.getOpticalCrossingCount());
        assertTrue(cal.latchOpticalAsCcw());

        // Phase 2: CW 4 revolutions
        cal.resetOpticalCrossings();
        double omegaCw = -Math.toRadians(130.0);
        double theta0Cw = Math.toRadians(18.0);
        int ticksCw = (int) Math.ceil((4.0 * 2.0 * Math.PI + Math.toRadians(36.0)) / (Math.abs(omegaCw) * loopDt));
        double tBase = 50.0;
        for (int k = 0; k <= ticksCw; k++) {
            t = tBase + k * loopDt;
            double dtFromStart = k * loopDt;
            double trueHeading = theta0Cw + omegaCw * dtFromStart;
            double reportedHeading = (currentScalar / trueScalar) * trueHeading + staticBiasRadPerSec * t;
            cal.recordHeadingSample(t, reportedHeading);

            if (k % 4 == 0 && dtFromStart >= latencySec) {
                double tCapRel = dtFromStart - latencySec;
                double trueHeadingCap = theta0Cw + omegaCw * tCapRel;
                double wrappedDeg = Math.toDegrees(MathUtil.wrapAngleRad(trueHeadingCap));
                if (Math.abs(wrappedDeg) <= fovHalfDeg) {
                    double txDeg = -wrappedDeg + rng.nextGaussian() * 0.04;
                    cal.recordOpticalTxSample(t, txDeg, latencySec, reportedHeading);
                }
            }
        }
        assertEquals(5, cal.getOpticalCrossingCount());
        assertTrue(cal.latchOpticalAsCw());

        ImuYawScalarCalibrator.YawScalarResult res = cal.solveFromLatchedOptical(currentScalar, staticBiasRadPerSec);
        assertTrue("Latched optical zero-crossing solve must pass", res.scalarPassed);
        assertEquals(trueScalar, res.combinedScalar, 0.0010);
        assertTrue(Math.abs(res.asymmetryFraction) <= ImuYawScalarCalibrator.MAX_ASYMMETRY_FRAC);
    }

    @Test
    public void testImuPcbTiltRockTestPassAndFail() {
        ImuYawScalarCalibrator cal = new ImuYawScalarCalibrator();
        double appliedRockPpRad = ImuYawScalarCalibrator.DEFAULT_APPLIED_ROCK_PEAK_TO_PEAK_RAD; // 10 deg pp

        // Pass case: 0.45 deg PCB tilt -> sin(0.45 deg) * 10 deg = 0.0785 deg pp <= 0.15 deg
        double smallTiltRad = Math.toRadians(0.45);
        for (int i = 0; i <= 200; i++) {
            double rockAngle = Math.toRadians(5.0) * Math.sin(2.0 * Math.PI * 3.0 * (i / 200.0));
            assertTrue(cal.recordRockSample(Math.sin(smallTiltRad) * rockAngle));
        }
        ImuYawScalarCalibrator.YawScalarResult passRes = cal.evaluateRockTest(appliedRockPpRad);
        assertTrue("Small PCB tilt (0.0785 deg pp <= 0.15 deg) must pass rock test", passRes.rockTestPassed);
        assertTrue(passRes.rockPeakToPeakYawRad <= ImuYawScalarCalibrator.MAX_ROCK_EXCURSION_RAD);
        double expectedSmallTiltDeg = Math.toDegrees(Math.asin(passRes.rockPeakToPeakYawRad / appliedRockPpRad));
        assertEquals(expectedSmallTiltDeg, passRes.estimatedTiltDeg, 1.0e-6);
        assertEquals(0.45, passRes.estimatedTiltDeg, 0.02);

        // Fail case: 3.20 deg PCB tilt -> sin(3.20 deg) * 10 deg = 0.558 deg pp > 0.15 deg
        cal.resetRockTest();
        double largeTiltRad = Math.toRadians(3.20);
        for (int i = 0; i <= 200; i++) {
            double rockAngle = Math.toRadians(5.0) * Math.sin(2.0 * Math.PI * 3.0 * (i / 200.0));
            assertTrue(cal.recordRockSample(Math.sin(largeTiltRad) * rockAngle));
        }
        ImuYawScalarCalibrator.YawScalarResult failRes = cal.evaluateRockTest(appliedRockPpRad);
        assertFalse("Large PCB tilt (> 0.15 deg pp) must fail rock test", failRes.rockTestPassed);
        assertTrue(failRes.rockPeakToPeakYawRad > ImuYawScalarCalibrator.MAX_ROCK_EXCURSION_RAD);
        double expectedLargeTiltDeg = Math.toDegrees(Math.asin(failRes.rockPeakToPeakYawRad / appliedRockPpRad));
        assertEquals(expectedLargeTiltDeg, failRes.estimatedTiltDeg, 1.0e-6);
        assertEquals(3.20, failRes.estimatedTiltDeg, 0.02);
    }

    // =========================================================================
    // 2. OdometryScaleAndSkewSolver
    // =========================================================================

    @Test
    public void testOdometryPolarityAndSwappedCableFaultRejection() {
        OdometryScaleAndSkewSolver solver = new OdometryScaleAndSkewSolver();

        // Mixed polarities: Forward = FORWARD (+), Strafe = REVERSED (-)
        assertTrue(solver.recordForwardAxisPush(+4200.0, +180.0));
        assertTrue(solver.recordStrafeAxisPush(-150.0, -4300.0));
        OdometryScaleAndSkewSolver.ScaleAndSkewResult res = solver.getResult();
        assertTrue(res.forwardPolarityValid);
        assertTrue(res.strafePolarityValid);
        assertTrue(res.polarityValid);
        assertEquals(DeadWheelSpinCalibrator.EncoderDirection.FORWARD, res.forwardPodDirection);
        assertEquals(DeadWheelSpinCalibrator.EncoderDirection.REVERSED, res.strafePodDirection);
        assertEquals(+1.0, res.forwardPolaritySign, 1.0e-9);
        assertEquals(-1.0, res.strafePolaritySign, 1.0e-9);
        assertEquals(OdometryScaleAndSkewSolver.FaultCode.NONE, res.faultCode);

        // Reverse mix: Forward = REVERSED (-), Strafe = FORWARD (+)
        solver.resetPolarityOnly();
        assertTrue(solver.recordForwardAxisPush(-4500.0, 95.0));
        assertTrue(solver.recordStrafeAxisPush(110.0, +4100.0));
        assertEquals(DeadWheelSpinCalibrator.EncoderDirection.REVERSED, res.forwardPodDirection);
        assertEquals(DeadWheelSpinCalibrator.EncoderDirection.FORWARD, res.strafePodDirection);
        assertEquals(-1.0, res.forwardPolaritySign, 1.0e-9);
        assertEquals(+1.0, res.strafePolaritySign, 1.0e-9);

        // Swapped-cable rejection on axis pushes
        assertFalse(solver.recordForwardAxisPush(350.0, 5200.0));
        assertEquals(OdometryScaleAndSkewSolver.FaultCode.SWAPPED_POD_CABLES, res.faultCode);

        assertFalse(solver.recordStrafeAxisPush(-5100.0, 280.0));
        assertEquals(OdometryScaleAndSkewSolver.FaultCode.SWAPPED_POD_CABLES, res.faultCode);

        // Swapped-cable rejection on wall-rail runs (2438.4 mm = 4 tiles)
        solver.setPodPolarities(1.0, -1.0);
        assertFalse(solver.recordForwardWallRun(2438.4, 200.0, 48500.0, 0.0, 0.001));
        assertEquals(OdometryScaleAndSkewSolver.FaultCode.SWAPPED_POD_CABLES, res.faultCode);

        assertFalse(solver.recordStrafeWallRun(2438.4, 48500.0, 250.0, 0.0, 0.001));
        assertEquals(OdometryScaleAndSkewSolver.FaultCode.SWAPPED_POD_CABLES, res.faultCode);

        // Heading excursion > 0.35 deg rejected on wall-rail run
        assertFalse(solver.recordForwardWallRun(2438.4, 48500.0, 400.0, Math.toRadians(0.42), Math.toRadians(0.45)));
        assertEquals(OdometryScaleAndSkewSolver.FaultCode.HEADING_EXCURSION_EXCEEDED, res.faultCode);
    }

    @Test
    public void testOdometryWallRunsAndExactTwoByTwoDeskewMatrix() {
        OdometryScaleAndSkewSolver solver = new OdometryScaleAndSkewSolver();
        Random rng = new Random(40404L);

        double fwdSign = +1.0;
        double strSign = -1.0;
        assertTrue(solver.recordForwardAxisPush(fwdSign * 4400.0, 120.0));
        assertTrue(solver.recordStrafeAxisPush(-110.0, strSign * 4400.0));

        double trueKx = 19.742; // foam-compressed forward pod ticks/mm
        double trueKy = 20.068; // foam-compressed strafe pod ticks/mm
        double trueAlphaFwd = Math.toRadians(0.72);
        double trueAlphaStr = Math.toRadians(-0.58);
        double approxYFwdMm = -84.0;
        double approxXStrafeMm = -168.0;
        solver.setApproximatePodOffsetsMm(approxYFwdMm, approxXStrafeMm);

        double fourTileSpanMm = 2438.4; // 4 x 609.6 mm
        double[] dirSigns = new double[] {+1.0, -1.0, +1.0, -1.0};
        double[] fwdWallHeadingDrifts = new double[] {
            Math.toRadians(0.22), Math.toRadians(-0.18), Math.toRadians(0.14), Math.toRadians(-0.26)
        };
        double[] strWallHeadingDrifts = new double[] {
            Math.toRadians(-0.21), Math.toRadians(0.25), Math.toRadians(-0.16), Math.toRadians(0.19)
        };

        for (int i = 0; i < dirSigns.length; i++) {
            double dx = dirSigns[i] * fourTileSpanMm;
            double dTh = fwdWallHeadingDrifts[i];
            double dsxMm = Math.cos(trueAlphaFwd) * dx - approxYFwdMm * dTh;
            double dsyMm = -Math.sin(trueAlphaStr) * dx + approxXStrafeMm * dTh;
            double rawFwd = fwdSign * trueKx * dsxMm + rng.nextGaussian() * 1.5;
            double rawStr = strSign * trueKy * dsyMm + rng.nextGaussian() * 1.5;
            assertTrue(solver.recordForwardWallRun(
                    fourTileSpanMm, rawFwd, rawStr, dTh, Math.max(Math.abs(dTh), Math.toRadians(0.29))));
        }

        for (int i = 0; i < dirSigns.length; i++) {
            double dy = dirSigns[i] * fourTileSpanMm;
            double dTh = strWallHeadingDrifts[i];
            double dsxMm = Math.sin(trueAlphaFwd) * dy - approxYFwdMm * dTh;
            double dsyMm = Math.cos(trueAlphaStr) * dy + approxXStrafeMm * dTh;
            double rawFwd = fwdSign * trueKx * dsxMm + rng.nextGaussian() * 1.5;
            double rawStr = strSign * trueKy * dsyMm + rng.nextGaussian() * 1.5;
            assertTrue(solver.recordStrafeWallRun(
                    fourTileSpanMm, rawFwd, rawStr, dTh, Math.max(Math.abs(dTh), Math.toRadians(0.29))));
        }

        OdometryScaleAndSkewSolver.ScaleAndSkewResult res = solver.solve();
        assertTrue("Wall-rail calibration must pass", res.passed);
        assertEquals(OdometryScaleAndSkewSolver.FaultCode.NONE, res.faultCode);
        assertTrue("Scale diff > 0.30% and skew > 0.30 deg must require software deskew", res.requiresSoftwareDeskew);

        assertEquals(trueKx, res.ticksPerMmX, 0.005);
        assertEquals(trueKy, res.ticksPerMmY, 0.005);
        assertEquals(0.5 * (res.ticksPerMmX + res.ticksPerMmY), res.ticksPerMmMean, 1.0e-9);
        assertEquals(trueAlphaFwd, res.fwdSkewRad, 5.0e-5);
        assertEquals(trueAlphaStr, res.strSkewRad, 5.0e-5);

        // Exact 2x2 matrix inverse verification: S_skew^{-1} * S_skew == I_2
        double s00 = Math.cos(res.fwdSkewRad);
        double s01 = Math.sin(res.fwdSkewRad);
        double s10 = -Math.sin(res.strSkewRad);
        double s11 = Math.cos(res.strSkewRad);

        double prod00 = res.deskewM00 * s00 + res.deskewM01 * s10;
        double prod01 = res.deskewM00 * s01 + res.deskewM01 * s11;
        double prod10 = res.deskewM10 * s00 + res.deskewM11 * s10;
        double prod11 = res.deskewM10 * s01 + res.deskewM11 * s11;

        assertEquals(1.0, prod00, 1.0e-12);
        assertEquals(0.0, prod01, 1.0e-12);
        assertEquals(0.0, prod10, 1.0e-12);
        assertEquals(1.0, prod11, 1.0e-12);

        // Arbitrary body displacement round-trip via deskewInto(...)
        double[] outDxDy = new double[2];
        double[] testDx = new double[] {145.25, -312.80, 0.0, 2438.4};
        double[] testDy = new double[] {-89.60, 441.15, 609.6, -1219.2};
        for (int i = 0; i < testDx.length; i++) {
            double corrDsx = s00 * testDx[i] + s01 * testDy[i];
            double corrDsy = s10 * testDx[i] + s11 * testDy[i];
            res.deskewInto(corrDsx, corrDsy, outDxDy);
            assertEquals(testDx[i], outDxDy[0], 1.0e-11);
            assertEquals(testDy[i], outDxDy[1], 1.0e-11);
        }
    }

    // =========================================================================
    // 3. DriftCompensatedSpinSolver
    // =========================================================================

    private static void simulateCreepWanderSpinWithSpikes(
            DriftCompensatedSpinSolver solver,
            double totalTurnsSigned,
            double durationSec,
            int numSteps,
            double trueXStrafeMm,
            double trueYFwdMm,
            double driftVxMmPerSec,
            double driftVyMmPerSec,
            double creepCxMmPerRad,
            double creepCyMmPerRad,
            double tickNoiseMm,
            int[] spikeIndices,
            double spikeFieldXMm,
            double spikeFieldYMm,
            Random rng) {
        double dt = durationSec / numSteps;
        double totalRad = totalTurnsSigned * 2.0 * Math.PI;
        double dTh = totalRad / numSteps;
        double signOmega = totalTurnsSigned >= 0.0 ? 1.0 : -1.0;

        // Effective biased single-direction offsets from even-symmetry body creep (c_x |omega|, c_y |omega|):
        //   CCW (+): x_eff = x_str + c_y,  y_eff = y_fwd - c_x
        //   CW  (-): x_eff = x_str - c_y,  y_eff = y_fwd + c_x
        double xEffMm = trueXStrafeMm + signOmega * creepCyMmPerRad;
        double yEffMm = trueYFwdMm - signOmega * creepCxMmPerRad;

        double prevTheta = 0.0;
        solver.recordTick(0.0, prevTheta, 0.0, 0.0);

        for (int k = 1; k <= numSteps; k++) {
            double t = k * dt;
            double nextTheta = k * dTh;

            // Exact SE(2) V(dTh)
            double s;
            double c;
            if (Math.abs(dTh) < 1.0e-5) {
                double d2 = dTh * dTh;
                s = 1.0 - (d2 / 6.0);
                c = 0.5 * dTh - ((dTh * d2) / 24.0);
            } else {
                s = Math.sin(dTh) / dTh;
                c = (1.0 - Math.cos(dTh)) / dTh;
            }

            // Desired field-frame displacement of O_raw over tick k:
            // dp_raw = v_d * dt + (R(nextTheta) - R(prevTheta)) * [xEff; yEff] + transientSpike
            double dpFieldX = driftVxMmPerSec * dt
                    + (Math.cos(nextTheta) - Math.cos(prevTheta)) * xEffMm
                    - (Math.sin(nextTheta) - Math.sin(prevTheta)) * yEffMm;
            double dpFieldY = driftVyMmPerSec * dt
                    + (Math.sin(nextTheta) - Math.sin(prevTheta)) * xEffMm
                    + (Math.cos(nextTheta) - Math.cos(prevTheta)) * yEffMm;

            for (int si = 0; si < spikeIndices.length; si++) {
                if (k == spikeIndices[si]) {
                    dpFieldX += spikeFieldXMm;
                    dpFieldY += spikeFieldYMm;
                } else if (k == spikeIndices[si] + 1) {
                    // Bounce back from localized tile seam so remaining trajectory stays on circle
                    dpFieldX -= spikeFieldXMm;
                    dpFieldY -= spikeFieldYMm;
                }
            }

            // Invert R(prevTheta) * V(dTh) * [dsx; dsy] = dpField
            double ch = Math.cos(prevTheta);
            double sh = Math.sin(prevTheta);
            double ldx = ch * dpFieldX + sh * dpFieldY;
            double ldy = -sh * dpFieldX + ch * dpFieldY;
            double invDetV = 1.0 / (s * s + c * c);
            double dsxMm = invDetV * (s * ldx + c * ldy) + rng.nextGaussian() * tickNoiseMm;
            double dsyMm = invDetV * (-c * ldx + s * ldy) + rng.nextGaussian() * tickNoiseMm;

            solver.recordTick(t, nextTheta, dsxMm, dsyMm);
            prevTheta = nextTheta;
        }
    }

    @Test
    public void testDriftCompensatedSpinHuberOutliersAndBidirectionalCreepCancellation() {
        DriftCompensatedSpinSolver solver = new DriftCompensatedSpinSolver();
        Random rng = new Random(50505L);

        double trueXStrafeMm = -168.0;
        double trueYFwdMm = -84.0;
        double trueCreepCx = +0.85;  // mm/rad
        double trueCreepCy = -0.55;  // mm/rad

        // 3-turn CCW spin with 120 mm CoR linear wander (20 mm/s * 6.0 s) and 3 tile-seam spikes (~26.8 mm)
        double ccwDriftVx = +16.0;
        double ccwDriftVy = -12.0; // hypot(16, -12) * 6.0 = 120.0 mm
        simulateCreepWanderSpinWithSpikes(
                solver,
                +3.0,
                6.0,
                300,
                trueXStrafeMm,
                trueYFwdMm,
                ccwDriftVx,
                ccwDriftVy,
                trueCreepCx,
                trueCreepCy,
                0.015,
                new int[] {55, 145, 235},
                +24.0,
                -12.0,
                rng);

        assertTrue("CCW 3-turn spin with outliers must latch cleanly", solver.latchCurrentAsCcw());
        DriftCompensatedSpinSolver.SpinFitResult ccwRes = solver.getLatchedCcwResult();
        assertTrue(ccwRes.passed);
        assertTrue("Huber IRLS must detect injected tile-seam spikes", ccwRes.outlierCount >= 3);
        assertTrue("Robust RMS residual must remain <= 1.5 mm", ccwRes.rmsResidualMm <= 1.5);
        assertTrue("Raw RMS with spikes must exceed robust inlier RMS",
                ccwRes.rawRmsResidualMm > ccwRes.rmsResidualMm);
        assertEquals(ccwDriftVx, ccwRes.driftVxMmPerSec, 0.25);
        assertEquals(ccwDriftVy, ccwRes.driftVyMmPerSec, 0.25);

        // 3-turn CW spin with distinct 120 mm CoR linear wander (-12 mm/s, +16 mm/s) and 2 seam spikes
        solver.reset();
        double cwDriftVx = -12.0;
        double cwDriftVy = +16.0;
        simulateCreepWanderSpinWithSpikes(
                solver,
                -3.0,
                6.0,
                300,
                trueXStrafeMm,
                trueYFwdMm,
                cwDriftVx,
                cwDriftVy,
                trueCreepCx,
                trueCreepCy,
                0.015,
                new int[] {75, 210},
                -22.0,
                +15.0,
                rng);

        assertTrue("CW 3-turn spin with outliers must latch cleanly", solver.latchCurrentAsCw());
        DriftCompensatedSpinSolver.SpinFitResult cwRes = solver.getLatchedCwResult();
        assertTrue(cwRes.passed);
        assertTrue(cwRes.outlierCount >= 2);
        assertTrue(cwRes.rmsResidualMm <= 1.5);
        assertTrue(cwRes.rawRmsResidualMm > cwRes.rmsResidualMm);

        // Bidirectional combination cancels even-symmetry body creep and exposes creep diagnostics
        DriftCompensatedSpinSolver.BidirectionalSpinResult biRes = solver.solveBidirectional();
        assertTrue("Bidirectional spin solve must pass", biRes.passed);
        assertEquals(trueXStrafeMm, biRes.xStrafeRotMm, 0.25);
        assertEquals(trueYFwdMm, biRes.yFwdRotMm, 0.25);
        assertEquals(trueCreepCx, biRes.creepCxMmPerRad, 0.15);
        assertEquals(trueCreepCy, biRes.creepCyMmPerRad, 0.15);
    }

    // =========================================================================
    // 4. OriginReconciliationSolver
    // =========================================================================

    @Test
    public void testOriginReconciliationMethodsAAndBAndEliminationOf180DegError() {
        OriginReconciliationSolver solver = new OriginReconciliationSolver();

        double lengthMm = 375.59;
        double widthMm = 292.00;
        double halfL = 0.5 * lengthMm;
        double halfW = 0.5 * widthMm;

        double yFwdRotMm = -84.0;
        double xStrRotMm = -168.0;
        double trueDxCorMm = +22.5;
        double trueDyCorMm = -13.5; // ||r|| = 26.24 mm <= 60.0 mm
        double expectedYFwdGeomMm = yFwdRotMm + trueDyCorMm;
        double expectedXStrGeomMm = xStrRotMm + trueDxCorMm;

        // Method A: 4-heading cardinal corner datum {0, 90, 180, 270 deg} + return-to-theta0 closure
        solver.reset(0.0);
        double[] cardinalDeg = new double[] {0.0, 90.0, 180.0, 270.0};
        for (int i = 0; i < cardinalDeg.length; i++) {
            double th = Math.toRadians(cardinalDeg[i]);
            double geomX = (i % 2 == 0) ? halfL : halfW;
            double geomY = (i % 2 == 0) ? halfW : halfL;
            double odomX = geomX + (Math.cos(th) - 1.0) * trueDxCorMm - Math.sin(th) * trueDyCorMm;
            double odomY = geomY + Math.sin(th) * trueDxCorMm + (Math.cos(th) - 1.0) * trueDyCorMm;
            assertTrue(solver.recordCornerStop(th, odomX, odomY, geomX, geomY, false));
        }
        // Return-to-theta0 closure stop with 1.2 mm realistic dead-wheel return drift (<= 4.0 mm)
        assertTrue(solver.recordCornerStop(0.0, halfL + 0.9, halfW - 0.8, halfL, halfW, true));

        OriginReconciliationSolver.Result resA = solver.solve(yFwdRotMm, xStrRotMm);
        assertTrue("Method A 4-heading corner reconciliation must pass", resA.passed);
        assertEquals(1.0, resA.conditionNumber, 1.0e-12);
        assertEquals(8.0, resA.observabilityScore, 1.0e-9);
        assertEquals(trueDxCorMm, resA.dxCorMm, 1.0e-9);
        assertEquals(trueDyCorMm, resA.dyCorMm, 1.0e-9);
        assertEquals(expectedYFwdGeomMm, resA.yFwdGeomMm, 1.0e-9);
        assertEquals(expectedXStrGeomMm, resA.xStrGeomMm, 1.0e-9);
        assertEquals(Math.hypot(0.9, -0.8), resA.closureErrorMm, 1.0e-9);

        // Save Method A reconciled O_geom offsets before Method B reuses the pre-allocated Result
        double methodAYFwdGeomMm = resA.yFwdGeomMm;
        double methodAXStrGeomMm = resA.xStrGeomMm;

        // Excessive return-to-theta0 closure error (> 4.0 mm) must fail Method A
        assertTrue(solver.recordCornerStop(0.0, halfL + 4.5, halfW, halfL, halfW, true));
        assertFalse("Closure error > 4.0 mm must fail Method A",
                solver.solve(yFwdRotMm, xStrRotMm).passed);

        // Method B: Stationary fiducial circle-fit across >= 60 deg spread (90 deg span)
        solver.resetFiducialCircleFit();
        double trueC0xMm = -18.5;
        double trueC0yMm = +27.0;
        Random rng = new Random(60606L);
        for (int k = 0; k <= 18; k++) {
            double th = Math.toRadians(-45.0 + 5.0 * k);
            double visX = 1200.0;
            double visY = 900.0;
            double odomX = visX + trueC0xMm + Math.cos(th) * trueDxCorMm - Math.sin(th) * trueDyCorMm
                    + rng.nextGaussian() * 0.25;
            double odomY = visY + trueC0yMm + Math.sin(th) * trueDxCorMm + Math.cos(th) * trueDyCorMm
                    + rng.nextGaussian() * 0.25;
            assertTrue(solver.recordFiducialSpinSample(th, odomX, odomY, visX, visY));
        }

        OriginReconciliationSolver.Result resB = solver.solveFiducialCircleFit(yFwdRotMm, xStrRotMm);
        assertSame("Method A and B share zero-allocation Result instance", resA, resB);
        assertTrue("Method B fiducial circle-fit across 90 deg must pass", resB.passed);
        assertTrue(resB.headingSpreadRad >= OriginReconciliationSolver.MIN_FIDUCIAL_HEADING_SPREAD_RAD);
        assertEquals(trueDxCorMm, resB.dxCorMm, 0.5);
        assertEquals(trueDyCorMm, resB.dyCorMm, 0.5);
        assertEquals(trueC0xMm, resB.c0xMm, 0.5);
        assertEquals(trueC0yMm, resB.c0yMm, 0.5);
        assertEquals(expectedYFwdGeomMm, resB.yFwdGeomMm, 0.5);
        assertEquals(expectedXStrGeomMm, resB.xStrGeomMm, 0.5);
        double methodBYFwdGeomMm = resB.yFwdGeomMm;
        double methodBXStrGeomMm = resB.xStrGeomMm;

        // Insufficient heading spread (< 60 deg) must fail Method B
        solver.resetFiducialCircleFit();
        for (int k = 0; k < 10; k++) {
            double th = Math.toRadians(4.0 * k); // 36 deg spread < 60 deg
            solver.recordFiducialSpinSample(th, Math.cos(th) * trueDxCorMm, Math.sin(th) * trueDxCorMm, 0.0, 0.0);
        }
        assertFalse("Heading spread < 60 deg must fail Method B",
                solver.solveFiducialCircleFit(yFwdRotMm, xStrRotMm).passed);

        // Explicit 180-deg turn SE(2) proof: O_rot induces 2 * ||r|| error; reconciled O_geom collapses it to ~0
        int turnSteps = 200;
        double dTh = Math.PI / turnSteps;
        double xRotOdom = 0.0;
        double yRotOdom = 0.0;
        double xGeomAOdom = 0.0;
        double yGeomAOdom = 0.0;
        double xGeomBOdom = 0.0;
        double yGeomBOdom = 0.0;

        for (int k = 0; k < turnSteps; k++) {
            double prevTh = k * dTh;
            // True physical pod displacements for an in-place rotation around O_geom
            double dsxPhysical = -expectedYFwdGeomMm * dTh;
            double dsyPhysical = +expectedXStrGeomMm * dTh;

            double s = Math.sin(dTh) / dTh;
            double c = (1.0 - Math.cos(dTh)) / dTh;
            double ch = Math.cos(prevTh);
            double sh = Math.sin(prevTh);

            // Integrator 1: O_rot pod offsets
            double bodyDxRot = dsxPhysical + yFwdRotMm * dTh;
            double bodyDyRot = dsyPhysical - xStrRotMm * dTh;
            double localXRot = s * bodyDxRot - c * bodyDyRot;
            double localYRot = c * bodyDxRot + s * bodyDyRot;
            xRotOdom += localXRot * ch - localYRot * sh;
            yRotOdom += localXRot * sh + localYRot * ch;

            // Integrator 2: Reconciled O_geom pod offsets from Method A
            double bodyDxGeomA = dsxPhysical + methodAYFwdGeomMm * dTh;
            double bodyDyGeomA = dsyPhysical - methodAXStrGeomMm * dTh;
            double localXGeomA = s * bodyDxGeomA - c * bodyDyGeomA;
            double localYGeomA = c * bodyDxGeomA + s * bodyDyGeomA;
            xGeomAOdom += localXGeomA * ch - localYGeomA * sh;
            yGeomAOdom += localXGeomA * sh + localYGeomA * ch;

            // Integrator 3: Reconciled O_geom pod offsets from noisy Method B
            double bodyDxGeomB = dsxPhysical + methodBYFwdGeomMm * dTh;
            double bodyDyGeomB = dsyPhysical - methodBXStrGeomMm * dTh;
            double localXGeomB = s * bodyDxGeomB - c * bodyDyGeomB;
            double localYGeomB = c * bodyDxGeomB + s * bodyDyGeomB;
            xGeomBOdom += localXGeomB * ch - localYGeomB * sh;
            yGeomBOdom += localXGeomB * sh + localYGeomB * ch;
        }

        double expected180ErrorMm = 2.0 * Math.hypot(trueDxCorMm, trueDyCorMm);
        double rotError180Mm = Math.hypot(xRotOdom, yRotOdom);
        double geomAError180Mm = Math.hypot(xGeomAOdom, yGeomAOdom);
        double geomBError180Mm = Math.hypot(xGeomBOdom, yGeomBOdom);

        assertEquals("O_rot-referenced odometry must exhibit exact 2 * ||r|| error at 180 deg",
                expected180ErrorMm, rotError180Mm, 1.0e-6);
        assertEquals("Reconciled O_geom pod offsets (Method A) must collapse 180 deg error to ~0",
                0.0, geomAError180Mm, 1.0e-9);
        assertTrue("Reconciled O_geom pod offsets (noisy Method B) must collapse 180 deg error below 1 mm",
                geomBError180Mm < 1.0);
    }

    // =========================================================================
    // 5. TurretAimCalibrator
    // =========================================================================

    @Test
    public void testTurretFiveParameterVarProMultiDistanceDualApproach() {
        TurretAimCalibrator cal = new TurretAimCalibrator();
        cal.setNominalHardwareSpecs(350.0, 2.75);

        double trueCenterPwm = 0.509;
        double trueGearRatio = 2.71;
        double trueRadPerPwm = Math.toRadians(350.0 / trueGearRatio);
        double trueXt = -0.064;
        double trueYt = +0.023;
        double trueBacklashHalfRad = Math.toRadians(0.42); // 0.84 deg full backlash <= 1.50 deg

        double[] distancesM = new double[] {0.85, 2.50};
        double[] headingsRad = new double[] {
            Math.toRadians(-40.0), Math.toRadians(-14.0), Math.toRadians(14.0), Math.toRadians(40.0)
        };
        int[] approachSigns = new int[] {-1, +1};

        for (int di = 0; di < distancesM.length; di++) {
            double d = distancesM[di];
            for (int hi = 0; hi < headingsRad.length; hi++) {
                double th = headingsRad[hi];
                double psiTrue = Math.atan2(-d * Math.sin(th) - trueYt, d * Math.cos(th) - trueXt);
                for (int si = 0; si < approachSigns.length; si++) {
                    int s = approachSigns[si];
                    double pwm = trueCenterPwm + (psiTrue + s * trueBacklashHalfRad) / trueRadPerPwm;
                    assertTrue(cal.recordObservation(th, pwm, d, s));
                }
            }
        }

        TurretAimCalibrator.TurretCalibrationResult res = cal.solve();
        assertTrue("5-parameter multi-distance dual-approach VarPro solve must be valid", res.valid);
        assertTrue("R^2 must exceed 0.999", res.r2Fit > 0.999);
        assertTrue("Full backlash must be <= 1.50 deg", 2.0 * res.backlashHalfAngleRad <= Math.toRadians(1.50));

        assertEquals(trueCenterPwm, res.centerPwm, 5.0e-4);
        assertEquals(trueRadPerPwm, res.effectiveRadPerPwm, 2.0e-3);
        assertEquals(trueXt, res.turretOffsetXMeters, 1.0e-3);
        assertEquals(trueYt, res.turretOffsetYMeters, 1.0e-3);
        assertEquals(trueBacklashHalfRad, res.backlashHalfAngleRad, Math.toRadians(0.05));

        // Excessive full backlash (> 1.50 deg) must be flagged invalid
        cal.reset();
        double badBacklashHalfRad = Math.toRadians(0.95); // 1.90 deg full backlash > 1.50 deg
        for (int di = 0; di < distancesM.length; di++) {
            double d = distancesM[di];
            for (int hi = 0; hi < headingsRad.length; hi++) {
                double th = headingsRad[hi];
                double psiTrue = Math.atan2(-d * Math.sin(th) - trueYt, d * Math.cos(th) - trueXt);
                for (int si = 0; si < approachSigns.length; si++) {
                    int s = approachSigns[si];
                    double pwm = trueCenterPwm + (psiTrue + s * badBacklashHalfRad) / trueRadPerPwm;
                    assertTrue(cal.recordObservation(th, pwm, d, s));
                }
            }
        }
        TurretAimCalibrator.TurretCalibrationResult badRes = cal.solve();
        assertFalse("Full backlash > 1.50 deg must fail valid gate", badRes.valid);
        assertEquals(1.90, badRes.fullBacklashDeg, 0.05);
    }

    // =========================================================================
    // 6. DynamicSotmCalibrator
    // =========================================================================

    @Test
    public void testDynamicSotmStrafeRadialAndMultiSpeedSpinSolvers() {
        DynamicSotmCalibrator cal = new DynamicSotmCalibrator();

        // --- Test 1: Lateral Strafe T_eff under aerodynamic drag (T_eff != T_vacuum) + static bias ---
        double vacuumTofSec = 0.440;
        double dragFactor = 0.77;
        double trueTeffSec = vacuumTofSec * dragFactor; // 0.3388 s
        double currentTeffSec = vacuumTofSec;           // active table initially uses vacuum TOF
        double trueStaticBiasM = +0.038;

        // Verify steady-state gates reject low strafe speed, high yaw rate, and high lateral acceleration
        assertFalse(cal.recordStrafeShot(0.35, 0.0, 0.0));
        assertFalse(cal.recordStrafeShot(0.90, 0.30, 0.0));
        assertFalse(cal.recordStrafeShot(0.90, 0.05, 0.75, 0.0));

        double[] strafeVy = new double[] {-1.15, -0.80, +0.80, +1.15, -1.00, +1.00};
        for (int i = 0; i < strafeVy.length; i++) {
            double vy = strafeVy[i];
            double miss = trueStaticBiasM + vy * (trueTeffSec - currentTeffSec);
            assertTrue(cal.recordStrafeShot(vy, 0.03, 0.12, miss));
        }

        DynamicSotmCalibrator.StrafeTofResult strafeRes = cal.solveStrafeTeff(currentTeffSec);
        assertTrue("Test 1 lateral strafe solve must pass", strafeRes.passed);
        assertEquals(trueTeffSec, strafeRes.solvedTeffSec, 1.0e-6);
        assertEquals(trueTeffSec - currentTeffSec, strafeRes.deltaTeffSec, 1.0e-6);
        assertEquals(trueStaticBiasM, strafeRes.staticBiasMeters, 1.0e-6);

        // --- Test 2: Radial approach/retreat Banach contraction & root-cause classification ---
        double[] radialSpeeds = new double[] {-1.05, -0.65, +0.65, +1.05};

        // 2a. WELL_CALIBRATED (|deltaTrad| <= 20 ms)
        cal.resetRadial();
        for (int i = 0; i < radialSpeeds.length; i++) {
            double vx = radialSpeeds[i];
            assertTrue(cal.recordRadialShot(vx, -0.012 + 0.008 * vx));
        }
        DynamicSotmCalibrator.RadialDiagnosticResult radWell = cal.solveRadialDiagnostic(1.80, 0.19);
        assertTrue(radWell.contractionVerified);
        assertEquals(0.342, radWell.lipschitzConstant, 1.0e-6);
        assertTrue(radWell.passed);
        assertEquals(DynamicSotmCalibrator.RadialClassification.WELL_CALIBRATED, radWell.classification);
        assertEquals(0.0, radWell.recommendedHoodLeadTauSec, 1.0e-9);

        // 2b. HOOD_SERVO_LAG_ADD_DISTANCE_LEAD (deltaTrad > +20 ms)
        cal.resetRadial();
        for (int i = 0; i < radialSpeeds.length; i++) {
            double vx = radialSpeeds[i];
            assertTrue(cal.recordRadialShot(vx, +0.005 + 0.062 * vx));
        }
        DynamicSotmCalibrator.RadialDiagnosticResult radHoodLag = cal.solveRadialDiagnostic(1.80, 0.19);
        assertTrue(radHoodLag.contractionVerified);
        assertTrue(radHoodLag.passed);
        assertEquals(DynamicSotmCalibrator.RadialClassification.HOOD_SERVO_LAG_ADD_DISTANCE_LEAD,
                radHoodLag.classification);
        assertTrue(radHoodLag.recommendedHoodLeadTauSec > 0.0);
        assertEquals(0.062, radHoodLag.recommendedHoodLeadTauSec, 1.0e-6);

        // 2c. RADIAL_DRAG_REDUCE_INHERITANCE (deltaTrad < -20 ms)
        cal.resetRadial();
        for (int i = 0; i < radialSpeeds.length; i++) {
            double vx = radialSpeeds[i];
            assertTrue(cal.recordRadialShot(vx, +0.004 - 0.054 * vx));
        }
        DynamicSotmCalibrator.RadialDiagnosticResult radDrag = cal.solveRadialDiagnostic(1.80, 0.19);
        assertTrue(radDrag.contractionVerified);
        assertTrue(radDrag.passed);
        assertEquals(DynamicSotmCalibrator.RadialClassification.RADIAL_DRAG_REDUCE_INHERITANCE,
                radDrag.classification);
        assertEquals(0.0, radDrag.recommendedHoodLeadTauSec, 1.0e-9);

        // 2d. Banach contraction failure (L >= 1.0)
        DynamicSotmCalibrator.RadialDiagnosticResult radUnstable = cal.solveRadialDiagnostic(2.60, 0.45);
        assertFalse("L = 1.17 >= 1.0 must fail contraction check", radUnstable.contractionVerified);
        assertTrue(radUnstable.lipschitzConstant >= 1.0);
        assertFalse(radUnstable.passed);

        // --- Test 3: Multi-speed (+-0.8, +-2.2 rad/s) in-place spin latency vs backlash separation ---
        cal.resetSpin();
        double targetDistM = 1.80;
        double turretXtM = -0.055;
        double currentTauSec = 0.032;
        double trueTauSec = 0.067; // dTau = +0.035 s
        double trueResidualBacklashRad = Math.toRadians(0.45);
        double trueSpinBiasM = -0.022;

        double[] omegas = new double[] {-2.2, -0.8, +0.8, +2.2, -2.2, -0.8, +0.8, +2.2};
        for (int i = 0; i < omegas.length; i++) {
            double w = omegas[i];
            double losRate = -(w * turretXtM) / (targetDistM - turretXtM);
            double r = -targetDistM * (losRate - w);
            double s = targetDistM * Math.copySign(1.0, w);
            double miss = trueSpinBiasM + (trueTauSec - currentTauSec) * r + trueResidualBacklashRad * s;
            assertTrue(cal.recordSpinShot(w, losRate, targetDistM, Math.toRadians(15.0), 0.10, miss));
        }

        DynamicSotmCalibrator.SpinLatencyResult spinRes = cal.solveSpinLatency(currentTauSec);
        assertTrue("Multi-speed spin latency solve must pass", spinRes.passed);
        assertEquals(trueTauSec, spinRes.solvedTauSec, 1.0e-6);
        assertEquals(trueResidualBacklashRad, spinRes.residualBacklashRad, 1.0e-6);
        assertEquals(trueSpinBiasM, spinRes.staticBiasMeters, 1.0e-6);

        // Collinear single-speed spin (+-1.5 rad/s only) must be rejected
        cal.resetSpin();
        for (int i = 0; i < 8; i++) {
            double w = (i % 2 == 0) ? 1.5 : -1.5;
            double losRate = -(w * turretXtM) / (targetDistM - turretXtM);
            assertTrue(cal.recordSpinShot(w, losRate, targetDistM, 0.02 * Math.signum(w)));
        }
        assertFalse("Single-speed collinear spin dataset must be rejected",
                cal.solveSpinLatency(currentTauSec).passed);
    }

    // =========================================================================
    // 7. KinematicArcCameraSolver
    // =========================================================================

    private static void recordSyntheticCameraSpaceObservation(
            KinematicArcCameraSolver solver,
            double servoPwm,
            double anchorPwm,
            double datumPitchRad,
            double pitchSlopeRadPerPwm,
            double xHingeM,
            double yCamM,
            double zHingeM,
            double leverXM,
            double leverZM,
            double tagRobotXM,
            double tagRobotYM,
            double tagHeightZM,
            double tagNormalPitchRad,
            double nominalXCamM,
            double pnpScaleMultiplier) {
        double pitch = datumPitchRad + pitchSlopeRadPerPwm * (servoPwm - anchorPwm);
        double cp = Math.cos(pitch);
        double sp = Math.sin(pitch);

        double xCam = xHingeM + leverXM * cp - leverZM * sp;
        double zCam = zHingeM + leverXM * sp + leverZM * cp;

        double dx = tagRobotXM - xCam;
        double dy = tagRobotYM - yCamM;
        double dz = tagHeightZM - zCam;

        double camForward = (dx * cp + dz * sp) * pnpScaleMultiplier;
        double camDown = (dx * sp - dz * cp) * pnpScaleMultiplier;
        double camRight = (-dy) * pnpScaleMultiplier;
        double pnpRelPitch = pitch - tagNormalPitchRad;

        assertTrue(solver.recordCameraSpaceObs(
                servoPwm,
                tagRobotXM,
                tagRobotYM,
                tagHeightZM,
                camRight,
                camDown,
                camForward,
                pnpRelPitch,
                tagNormalPitchRad,
                nominalXCamM));
    }

    @Test
    public void testKinematicArcCameraCadLeverWideArcAndTagScaleRejection() {
        KinematicArcCameraSolver solver = new KinematicArcCameraSolver();

        double anchorPwm = 0.140;
        double cadLeverX = 0.022;
        double cadLeverZ = 0.028;
        double trueXHinge = 0.155;
        double trueYCam = -0.038;
        double trueZHinge = 0.275;
        double trueDatumPitchRad = Math.toRadians(22.0);
        double trueSlopeRadPerPwm = Math.toRadians(-350.0);

        double targetTagPitchRad = Math.toRadians(27.5);
        double targetFloorPitchRad = Math.toRadians(-25.0);
        double minSafePwm = 0.050;
        double maxSafePwm = 0.450;

        // 1. CAD-lever-arm mode (solveLeverArm = false) on a +60 deg inclined fiducial
        solver.configure(anchorPwm, cadLeverX, cadLeverZ, false);
        double inclinedNormalRad = Math.toRadians(60.0);
        double[] cadPwms = new double[] {0.105, 0.120, 0.135, 0.150};
        for (int i = 0; i < cadPwms.length; i++) {
            recordSyntheticCameraSpaceObservation(
                    solver, cadPwms[i], anchorPwm, trueDatumPitchRad, trueSlopeRadPerPwm,
                    trueXHinge, trueYCam, trueZHinge, cadLeverX, cadLeverZ,
                    1.45, 0.04, 1.18, inclinedNormalRad, 0.170, 1.0);
        }

        KinematicArcCameraSolver.ArcCameraResult cadRes = solver.solve(
                targetTagPitchRad, targetFloorPitchRad, minSafePwm, maxSafePwm);
        assertTrue("CAD-lever-arm solve on +60 deg inclined tag must pass", cadRes.passed);
        assertFalse(cadRes.leverArmSolved);
        assertEquals(trueXHinge, cadRes.xHingeM, 1.0e-6);
        assertEquals(trueYCam, cadRes.yCamM, 1.0e-6);
        assertEquals(trueZHinge, cadRes.zHingeM, 1.0e-6);
        assertEquals(trueDatumPitchRad, cadRes.datumPitchRad, 1.0e-6);
        assertEquals(trueSlopeRadPerPwm, cadRes.pitchSlopeRadPerPwm, 1.0e-6);

        double expectedTagXCam = trueXHinge + cadLeverX * Math.cos(targetTagPitchRad)
                - cadLeverZ * Math.sin(targetTagPitchRad);
        double expectedTagZCam = trueZHinge + cadLeverX * Math.sin(targetTagPitchRad)
                + cadLeverZ * Math.cos(targetTagPitchRad);
        double expectedTagPwm = anchorPwm + (targetTagPitchRad - trueDatumPitchRad) / trueSlopeRadPerPwm;

        double expectedFloorXCam = trueXHinge + cadLeverX * Math.cos(targetFloorPitchRad)
                - cadLeverZ * Math.sin(targetFloorPitchRad);
        double expectedFloorZCam = trueZHinge + cadLeverX * Math.sin(targetFloorPitchRad)
                + cadLeverZ * Math.cos(targetFloorPitchRad);
        double expectedFloorPwm = anchorPwm + (targetFloorPitchRad - trueDatumPitchRad) / trueSlopeRadPerPwm;

        assertEquals(expectedTagXCam, cadRes.aprilTagXCamM, 1.0e-6);
        assertEquals(expectedTagZCam, cadRes.aprilTagZCamM, 1.0e-6);
        assertEquals(expectedTagPwm, cadRes.aprilTagServoPwm, 1.0e-6);
        assertEquals(expectedFloorXCam, cadRes.floorXCamM, 1.0e-6);
        assertEquals(expectedFloorZCam, cadRes.floorZCamM, 1.0e-6);
        assertEquals(expectedFloorPwm, cadRes.floorServoPwm, 1.0e-6);

        // 2. Wide-arc 4-parameter solve (solveLeverArm = true, sweep >= 35 deg)
        double trueWideLeverX = 0.032;
        double trueWideLeverZ = 0.041;
        solver.reset();
        // Deliberately configure perturbed CAD guesses to prove 4x4 joint solve recovers true lever arm
        solver.configure(anchorPwm, 0.015, 0.018, true);

        double[] elevatedPwms = new double[] {0.105, 0.125, 0.145}; // +34.25, +27.25, +20.25 deg
        for (int i = 0; i < elevatedPwms.length; i++) {
            recordSyntheticCameraSpaceObservation(
                    solver, elevatedPwms[i], anchorPwm, trueDatumPitchRad, trueSlopeRadPerPwm,
                    trueXHinge, trueYCam, trueZHinge, trueWideLeverX, trueWideLeverZ,
                    1.50, 0.05, 1.25, inclinedNormalRad, 0.175, 1.0);
        }
        double[] lowWallPwms = new double[] {0.225, 0.255, 0.285}; // -7.75, -18.25, -28.75 deg (total sweep = 63 deg)
        for (int i = 0; i < lowWallPwms.length; i++) {
            recordSyntheticCameraSpaceObservation(
                    solver, lowWallPwms[i], anchorPwm, trueDatumPitchRad, trueSlopeRadPerPwm,
                    trueXHinge, trueYCam, trueZHinge, trueWideLeverX, trueWideLeverZ,
                    1.50, -0.05, 0.12, 0.0, 0.175, 1.0);
        }

        KinematicArcCameraSolver.ArcCameraResult wideRes = solver.solve(
                targetTagPitchRad, targetFloorPitchRad, minSafePwm, maxSafePwm);
        assertTrue("Wide-arc 4-parameter solve must pass", wideRes.passed);
        assertTrue("pitchSweep >= 35 deg must activate 4x4 lever-arm solve", wideRes.leverArmSolved);
        assertTrue(wideRes.pitchSweepRad >= KinematicArcCameraSolver.MIN_LEVER_SOLVE_SWEEP_RAD);
        assertEquals(trueXHinge, wideRes.xHingeM, 1.0e-6);
        assertEquals(trueZHinge, wideRes.zHingeM, 1.0e-6);
        assertEquals(trueWideLeverX, wideRes.leverXM, 1.0e-6);
        assertEquals(trueWideLeverZ, wideRes.leverZM, 1.0e-6);

        // 3a. Fiducial-size ratio fault rejection: 101.6 mm physical tag misconfigured as 82.55 mm
        solver.reset();
        solver.configure(anchorPwm, cadLeverX, cadLeverZ, false);
        double scaleRatioInv = 82.55 / 101.6; // ~0.8125
        for (int i = 0; i < cadPwms.length; i++) {
            recordSyntheticCameraSpaceObservation(
                    solver, cadPwms[i], anchorPwm, trueDatumPitchRad, trueSlopeRadPerPwm,
                    trueXHinge, trueYCam, trueZHinge, cadLeverX, cadLeverZ,
                    1.45, 0.04, 1.18, inclinedNormalRad, 0.170, scaleRatioInv);
        }
        KinematicArcCameraSolver.ArcCameraResult badScaleA = solver.solve(
                targetTagPitchRad, targetFloorPitchRad, minSafePwm, maxSafePwm);
        assertFalse("101.6 mm tag configured as 82.55 mm must fail scale gate", badScaleA.passed);
        assertEquals(scaleRatioInv, badScaleA.tagSizeScaleRatio, 0.015);

        // 3b. Opposite misconfiguration: 82.55 mm physical tag misconfigured as 101.6 mm (ratio ~1.2308)
        solver.reset();
        double scaleRatioFwd = 101.6 / 82.55; // ~1.2308
        for (int i = 0; i < cadPwms.length; i++) {
            recordSyntheticCameraSpaceObservation(
                    solver, cadPwms[i], anchorPwm, trueDatumPitchRad, trueSlopeRadPerPwm,
                    trueXHinge, trueYCam, trueZHinge, cadLeverX, cadLeverZ,
                    1.45, 0.04, 1.18, inclinedNormalRad, 0.170, scaleRatioFwd);
        }
        KinematicArcCameraSolver.ArcCameraResult badScaleB = solver.solve(
                targetTagPitchRad, targetFloorPitchRad, minSafePwm, maxSafePwm);
        assertFalse("82.55 mm tag configured as 101.6 mm must fail scale gate", badScaleB.passed);
        assertEquals(scaleRatioFwd, badScaleB.tagSizeScaleRatio, 0.015);
    }

    // =========================================================================
    // 8. Zero-Allocation Audit across all 7 Solvers
    // =========================================================================

    private static void executeZeroAllocationCycleAllSevenSolvers(
            ImuYawScalarCalibrator imuCal,
            ImuYawScalarCalibrator.YawScalarResult imuResRef,
            OdometryScaleAndSkewSolver odomSolver,
            OdometryScaleAndSkewSolver.ScaleAndSkewResult odomResRef,
            double[] deskewOut2,
            DriftCompensatedSpinSolver spinSolver,
            DriftCompensatedSpinSolver.SpinFitResult spinSingleRef,
            DriftCompensatedSpinSolver.BidirectionalSpinResult spinBiRef,
            OriginReconciliationSolver originSolver,
            OriginReconciliationSolver.Result originResRef,
            TurretAimCalibrator turretCal,
            TurretAimCalibrator.TurretCalibrationResult turretResRef,
            DynamicSotmCalibrator sotmCal,
            DynamicSotmCalibrator.StrafeTofResult strafeResRef,
            DynamicSotmCalibrator.RadialDiagnosticResult radialResRef,
            DynamicSotmCalibrator.SpinLatencyResult spinLatResRef,
            KinematicArcCameraSolver camSolver,
            KinematicArcCameraSolver.ArcCameraResult camResRef) {

        // 1. ImuYawScalarCalibrator
        imuCal.reset();
        for (int i = 0; i <= 30; i++) {
            double t = 0.4 * i;
            imuCal.recordStaticSample(t, 0.0001 * t);
        }
        assertSame(imuResRef, imuCal.evaluateStaticAudit());
        assertTrue(imuResRef.staticAuditPassed);

        for (int i = 0; i <= 10; i++) {
            imuCal.recordRockSample(0.001 * Math.sin(i));
        }
        assertSame(imuResRef, imuCal.evaluateRockTest(ImuYawScalarCalibrator.DEFAULT_APPLIED_ROCK_PEAK_TO_PEAK_RAD));
        assertTrue(imuResRef.rockTestPassed);

        double dtOpt = 0.025;
        double omegaCcw = Math.toRadians(120.0);
        for (int k = 0; k <= 500; k++) {
            double t = k * dtOpt;
            double th = -0.25 + omegaCcw * t;
            imuCal.recordHeadingSample(t, th);
            double wDeg = Math.toDegrees(MathUtil.wrapAngleRad(th));
            if (Math.abs(wDeg) <= 22.0) {
                imuCal.recordOpticalTxSample(t, -wDeg, 0.020, th);
            }
        }
        assertTrue(imuCal.latchOpticalAsCcw());
        imuCal.resetOpticalCrossings();
        double omegaCw = -Math.toRadians(120.0);
        for (int k = 0; k <= 500; k++) {
            double t = 20.0 + k * dtOpt;
            double th = 0.25 + omegaCw * (k * dtOpt);
            imuCal.recordHeadingSample(t, th);
            double wDeg = Math.toDegrees(MathUtil.wrapAngleRad(th));
            if (Math.abs(wDeg) <= 22.0) {
                imuCal.recordOpticalTxSample(t, -wDeg, 0.020, th);
            }
        }
        assertTrue(imuCal.latchOpticalAsCw());
        assertSame(imuResRef, imuCal.solveFromLatchedOptical(1.0, 0.0));
        assertTrue(imuResRef.scalarPassed);

        // 2. OdometryScaleAndSkewSolver
        odomSolver.reset();
        odomSolver.setApproximatePodOffsetsMm(-84.0, -168.0);
        assertTrue(odomSolver.recordForwardAxisPush(4200.0, 50.0));
        assertTrue(odomSolver.recordStrafeAxisPush(50.0, -4200.0));
        assertTrue(odomSolver.recordForwardWallRun(2438.4, +48500.0, -420.0, 0.001, 0.002));
        assertTrue(odomSolver.recordForwardWallRun(2438.4, -48500.0, +420.0, -0.001, 0.002));
        assertTrue(odomSolver.recordStrafeWallRun(2438.4, +420.0, -48500.0, 0.001, 0.002));
        assertTrue(odomSolver.recordStrafeWallRun(2438.4, -420.0, +48500.0, -0.001, 0.002));
        assertSame(odomResRef, odomSolver.solve());
        assertTrue(odomResRef.passed);
        odomResRef.deskewInto(100.0, -50.0, deskewOut2);

        // 3. DriftCompensatedSpinSolver
        spinSolver.resetAll();
        double spinDthCcw = (6.0 * Math.PI) / 48.0;
        for (int k = 0; k <= 48; k++) {
            double th = k * spinDthCcw;
            double dsx = k == 0 ? 0.0 : (84.0 * spinDthCcw);
            double dsy = k == 0 ? 0.0 : (-168.0 * spinDthCcw);
            assertTrue(spinSolver.recordTick(0.05 * k, th, dsx, dsy));
        }
        assertSame(spinSingleRef, spinSolver.solve());
        assertTrue(spinSolver.latchCurrentAsCcw());
        spinSolver.reset();
        double spinDthCw = -(6.0 * Math.PI) / 48.0;
        for (int k = 0; k <= 48; k++) {
            double th = k * spinDthCw;
            double dsx = k == 0 ? 0.0 : (84.0 * spinDthCw);
            double dsy = k == 0 ? 0.0 : (-168.0 * spinDthCw);
            assertTrue(spinSolver.recordTick(0.05 * k, th, dsx, dsy));
        }
        assertTrue(spinSolver.latchCurrentAsCw());
        assertSame(spinBiRef, spinSolver.solveBidirectional());
        assertTrue(spinBiRef.passed);

        // 4. OriginReconciliationSolver
        originSolver.reset(0.0);
        assertTrue(originSolver.recordCornerStop(0.0, 187.8, 146.0, 187.8, 146.0, false));
        assertTrue(originSolver.recordCornerStop(0.5 * Math.PI, 146.0 - 9.0, 187.8 + 36.0, 146.0, 187.8, false));
        assertTrue(originSolver.recordCornerStop(Math.PI, 187.8 - 45.0, 146.0 + 27.0, 187.8, 146.0, false));
        assertTrue(originSolver.recordCornerStop(1.5 * Math.PI, 146.0 - 36.0, 187.8 - 9.0, 146.0, 187.8, false));
        assertTrue(originSolver.recordCornerStop(0.0, 187.8, 146.0, 187.8, 146.0, true));
        assertSame(originResRef, originSolver.solve(-84.0, -168.0));
        assertTrue(originResRef.passed);

        originSolver.resetFiducialCircleFit();
        for (int k = 0; k < 10; k++) {
            double th = Math.toRadians(-40.0 + 9.0 * k);
            double ox = 1000.0 + Math.cos(th) * 22.5 - Math.sin(th) * (-13.5);
            double oy = 800.0 + Math.sin(th) * 22.5 + Math.cos(th) * (-13.5);
            assertTrue(originSolver.recordFiducialSpinSample(th, ox, oy, 1000.0, 800.0));
        }
        assertSame(originResRef, originSolver.solveFiducialCircleFit(-84.0, -168.0));
        assertTrue(originResRef.passed);

        // 5. TurretAimCalibrator
        turretCal.reset();
        double tSpan = Math.toRadians(350.0 / 2.75);
        for (int i = 0; i < 4; i++) {
            double d = i < 2 ? 0.90 : 2.40;
            double th = (i % 2 == 0) ? -0.50 : 0.50;
            int s = (i % 2 == 0) ? -1 : +1;
            double psi = Math.atan2(-d * Math.sin(th) - 0.02, d * Math.cos(th) + 0.06);
            assertTrue(turretCal.recordObservation(th, 0.50 + (psi + s * 0.005) / tSpan, d, s));
        }
        assertTrue(turretCal.recordObservation(0.0, 0.50 + (Math.atan2(-0.02, 0.96) + 0.005) / tSpan, 0.90, +1));
        assertTrue(turretCal.recordObservation(0.0, 0.50 + (Math.atan2(-0.02, 2.46) - 0.005) / tSpan, 2.40, -1));
        assertSame(turretResRef, turretCal.solve());
        assertTrue(turretResRef.valid);

        // 6. DynamicSotmCalibrator
        sotmCal.reset();
        assertTrue(sotmCal.recordStrafeShot(+1.0, 0.0, -0.08));
        assertTrue(sotmCal.recordStrafeShot(-1.0, 0.0, +0.08));
        assertTrue(sotmCal.recordStrafeShot(+0.8, 0.0, -0.064));
        assertTrue(sotmCal.recordStrafeShot(-0.8, 0.0, +0.064));
        assertSame(strafeResRef, sotmCal.solveStrafeTeff(0.42));
        assertTrue(strafeResRef.passed);

        assertTrue(sotmCal.recordRadialShot(+0.9, +0.03));
        assertTrue(sotmCal.recordRadialShot(-0.9, -0.03));
        assertSame(radialResRef, sotmCal.solveRadialDiagnostic(1.8, 0.19));
        assertTrue(radialResRef.passed);

        assertTrue(sotmCal.recordSpinShot(+0.8, 0.0, 1.8, +0.035));
        assertTrue(sotmCal.recordSpinShot(-0.8, 0.0, 1.8, -0.035));
        assertTrue(sotmCal.recordSpinShot(+2.0, 0.0, 1.8, +0.075));
        assertTrue(sotmCal.recordSpinShot(-2.0, 0.0, 1.8, -0.075));
        assertTrue(sotmCal.recordSpinShot(+1.4, 0.0, 1.8, +0.055));
        assertTrue(sotmCal.recordSpinShot(-1.4, 0.0, 1.8, -0.055));
        assertSame(spinLatResRef, sotmCal.solveSpinLatency(0.035));
        assertTrue(spinLatResRef.passed);

        // 7. KinematicArcCameraSolver
        camSolver.reset();
        camSolver.configure(0.140, 0.022, 0.028, true);
        for (int i = 0; i < 4; i++) {
            double u = 0.10 + 0.06 * i;
            double pitch = Math.toRadians(22.0) + Math.toRadians(-350.0) * (u - 0.14);
            double cp = Math.cos(pitch);
            double sp = Math.sin(pitch);
            double xCam = 0.155 + 0.022 * cp - 0.028 * sp;
            double zCam = 0.275 + 0.022 * sp + 0.028 * cp;
            double dx = 1.50 - xCam;
            double dy = 0.04;
            double dz = 0.80 - zCam;
            double cF = dx * cp + dz * sp;
            double cD = dx * sp - dz * cp;
            assertTrue(camSolver.recordCameraSpaceObs(u, 1.50, 0.0, 0.80, -dy, cD, cF, pitch, 0.0, 0.170));
        }
        assertSame(camResRef, camSolver.solve(Math.toRadians(27.5), Math.toRadians(-25.0), 0.05, 0.45));
        assertTrue(camResRef.passed);
    }

    @Test
    public void testZeroAllocationAuditAcrossAllSevenCalibrationSolvers() throws IllegalAccessException {
        ImuYawScalarCalibrator imuCal = new ImuYawScalarCalibrator();
        OdometryScaleAndSkewSolver odomSolver = new OdometryScaleAndSkewSolver();
        DriftCompensatedSpinSolver spinSolver = new DriftCompensatedSpinSolver();
        OriginReconciliationSolver originSolver = new OriginReconciliationSolver();
        TurretAimCalibrator turretCal = new TurretAimCalibrator();
        DynamicSotmCalibrator sotmCal = new DynamicSotmCalibrator();
        KinematicArcCameraSolver camSolver = new KinematicArcCameraSolver();

        ImuYawScalarCalibrator.YawScalarResult imuResRef = imuCal.getResult();
        OdometryScaleAndSkewSolver.ScaleAndSkewResult odomResRef = odomSolver.getResult();
        DriftCompensatedSpinSolver.SpinFitResult spinSingleRef = spinSolver.getSingleDirectionResult();
        DriftCompensatedSpinSolver.BidirectionalSpinResult spinBiRef = spinSolver.getBidirectionalResult();
        OriginReconciliationSolver.Result originResRef = originSolver.getResult();
        TurretAimCalibrator.TurretCalibrationResult turretResRef = turretCal.getResult();
        DynamicSotmCalibrator.StrafeTofResult strafeResRef = sotmCal.getStrafeResult();
        DynamicSotmCalibrator.RadialDiagnosticResult radialResRef = sotmCal.getRadialResult();
        DynamicSotmCalibrator.SpinLatencyResult spinLatResRef = sotmCal.getSpinResult();
        KinematicArcCameraSolver.ArcCameraResult camResRef = camSolver.getResult();
        double[] deskewOut2 = new double[2];

        // JIT warmup
        for (int w = 0; w < 600; w++) {
            executeZeroAllocationCycleAllSevenSolvers(
                    imuCal, imuResRef,
                    odomSolver, odomResRef, deskewOut2,
                    spinSolver, spinSingleRef, spinBiRef,
                    originSolver, originResRef,
                    turretCal, turretResRef,
                    sotmCal, strafeResRef, radialResRef, spinLatResRef,
                    camSolver, camResRef);
        }

        List<Object> imuRefs = captureObjectFieldReferences(imuCal);
        List<Object> odomRefs = captureObjectFieldReferences(odomSolver);
        List<Object> spinRefs = captureObjectFieldReferences(spinSolver);
        List<Object> originRefs = captureObjectFieldReferences(originSolver);
        List<Object> turretRefs = captureObjectFieldReferences(turretCal);
        List<Object> sotmRefs = captureObjectFieldReferences(sotmCal);
        List<Object> camRefs = captureObjectFieldReferences(camSolver);

        Object[] preboxedThreadIdArg = new Object[] {Long.valueOf(Thread.currentThread().getId())};
        for (int w = 0; w < 256; w++) {
            getCurrentThreadAllocatedBytes(preboxedThreadIdArg);
        }
        long probe0 = getCurrentThreadAllocatedBytes(preboxedThreadIdArg);
        long probe1 = getCurrentThreadAllocatedBytes(preboxedThreadIdArg);
        long singleProbeOverhead = Math.max(0L, probe1 - probe0);

        int measuredCycles = 250;
        long bestNetAllocatedBytes = Long.MAX_VALUE;
        for (int trial = 0; trial < 3; trial++) {
            long bytesBefore = getCurrentThreadAllocatedBytes(preboxedThreadIdArg);
            for (int i = 0; i < measuredCycles; i++) {
                executeZeroAllocationCycleAllSevenSolvers(
                        imuCal, imuResRef,
                        odomSolver, odomResRef, deskewOut2,
                        spinSolver, spinSingleRef, spinBiRef,
                        originSolver, originResRef,
                        turretCal, turretResRef,
                        sotmCal, strafeResRef, radialResRef, spinLatResRef,
                        camSolver, camResRef);
            }
            long bytesAfter = getCurrentThreadAllocatedBytes(preboxedThreadIdArg);
            if (bytesBefore >= 0L && bytesAfter >= 0L) {
                long trialNet = Math.max(0L, (bytesAfter - bytesBefore) - singleProbeOverhead);
                if (trialNet < bestNetAllocatedBytes) {
                    bestNetAllocatedBytes = trialNet;
                }
                if (bestNetAllocatedBytes <= 128L) {
                    break;
                }
            } else {
                bestNetAllocatedBytes = -1L;
                break;
            }
        }

        assertTrue(
                "Expected com.sun.management.ThreadMXBean.getThreadAllocatedBytes to return >= 0",
                bestNetAllocatedBytes >= 0L);
        long bytesPerCycle = bestNetAllocatedBytes / measuredCycles;
        assertEquals(
                "Expected 0 bytes/cycle allocated across all 7 solvers, got "
                        + bestNetAllocatedBytes + " bytes over " + measuredCycles + " cycles",
                0L,
                bytesPerCycle);
        assertTrue(
                "Expected total thread allocation <= 128 bytes across " + measuredCycles
                        + " cycles, got " + bestNetAllocatedBytes,
                bestNetAllocatedBytes <= 128L);

        assertFieldReferencesIdentical(imuCal, imuRefs);
        assertFieldReferencesIdentical(odomSolver, odomRefs);
        assertFieldReferencesIdentical(spinSolver, spinRefs);
        assertFieldReferencesIdentical(originSolver, originRefs);
        assertFieldReferencesIdentical(turretCal, turretRefs);
        assertFieldReferencesIdentical(sotmCal, sotmRefs);
        assertFieldReferencesIdentical(camSolver, camRefs);
    }
}
