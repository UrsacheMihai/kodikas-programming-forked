package org.kodikas.ftclib.calibration;

import org.kodikas.ftclib.math.MathUtil;

/**
 * Pure-JVM gyroscope yaw scale, directional asymmetry, stationary drift/noise, and PCB mounting
 * tilt calibrator (Stages 0 and 1 of the metrology order-of-operations pipeline).
 *
 * <p>Provides four zero-allocation routines:</p>
 * <ol>
 *   <li><b>10-15 s Stationary OLS Bias &amp; Detrended RMS Noise Audit</b>:
 *       Verifies linear drift rate {@code <= 0.03 deg/s} and detrended RMS noise {@code <= 0.05 deg},
 *       capturing {@code staticBiasRadPerSec} for downstream bias cancellation.</li>
 *   <li><b>15 s Stationary Pitch/Roll PCB Tilt Rock Diagnostic</b>:
 *       Measures cross-axis yaw excursion while rocking the chocked chassis in pitch/roll
 *       ({@code <= 0.15 deg} peak-to-peak gate) and estimates PCB mounting inclination
 *       \(\hat{\phi}_{\text{tilt}} = \arcsin(\Delta\theta_{\text{pp}} / \Delta\beta_{\text{rock}})\).</li>
 *   <li><b>Sub-Frame Optical Fiducial {@code tx == 0} Zero-Crossing Accumulator</b>:
 *       Latency-compensated linear interpolation across adjacent optical frames for hands-free
 *       multi-revolution \(\Delta\theta\) measurement, immune to out-of-FOV back-of-turn gaps.</li>
 *   <li><b>Bidirectional Multi-Revolution Bias-Canceled {@code yawScalar} Solver</b>:
 *       Subtracts integrated stationary bias from both CCW and CW spin blocks, computes directional
 *       scale factors, combines via the harmonic mean
 *       \(s_{\text{combined}} = \frac{2 s_{\text{ccw}} s_{\text{cw}}}{s_{\text{ccw}} + s_{\text{cw}}}\),
 *       and verifies CW/CCW asymmetry \(\le 0.0020\) ({@code 0.20%}).</li>
 * </ol>
 */
public final class ImuYawScalarCalibrator {

    /** Pre-allocated calibration and diagnostic result structure. */
    public static final class YawScalarResult {
        /** Solved yaw scale factor for counter-clockwise (+Z) rotation. */
        public double ccwScalar = 1.0;

        /** Solved yaw scale factor for clockwise (-Z) rotation. */
        public double cwScalar = 1.0;

        /** Bias-canceled harmonic mean yaw scale factor across CCW and CW rotations. */
        public double combinedScalar = 1.0;

        /** Signed directional asymmetry fraction (ccwScalar - cwScalar) / combinedScalar. */
        public double asymmetryFraction = 0.0;

        /** Stationary OLS linear heading drift slope in radians per second. */
        public double staticBiasRadPerSec = 0.0;

        /** Total integrated stationary drift over the static audit window in radians. */
        public double staticTotalDriftRad = 0.0;

        /** Detrended stationary heading RMS noise floor in radians. */
        public double staticRmsNoiseRad = 0.0;

        /** True if stationary drift rate <= 0.03 deg/s and RMS noise <= 0.05 deg over >= 10 s. */
        public boolean staticAuditPassed = false;

        /** Measured peak-to-peak yaw excursion during the chocked pitch/roll rock test (radians). */
        public double rockPeakToPeakYawRad = 0.0;

        /** Estimated PCB mounting tilt inclination in degrees from cross-axis rock leakage. */
        public double estimatedTiltDeg = 0.0;

        /** True if bidirectional yawScalar converged within [0.90, 1.10] and |asymmetry| <= 0.0020. */
        public boolean scalarPassed = false;

        /** True if stationary pitch/roll rock peak-to-peak yaw excursion <= 0.15 deg. */
        public boolean rockTestPassed = false;

        /** Number of optical tx == 0 zero-crossings recorded in the active spin buffer. */
        public int opticalCrossingCount = 0;

        /** Completed integer revolutions in the active optical zero-crossing spin buffer. */
        public int opticalFullRevolutions = 0;

        /** Unwrapped heading delta between first and last optical zero-crossings (radians). */
        public double opticalDeltaThetaRad = 0.0;

        /** Elapsed duration between first and last optical zero-crossings (seconds). */
        public double opticalDurationSec = 0.0;
    }

    /** Maximum pre-allocated stationary audit samples (auto-decimates 2x above 2048). */
    public static final int MAX_STATIC_SAMPLES = 2048;

    /** Maximum pre-allocated optical tx == 0 zero-crossing events per spin block. */
    public static final int MAX_OPTICAL_CROSSINGS = 64;

    /** Ring-buffer capacity for recent (timestamp, unwrappedHeading) latency interpolation. */
    public static final int HEADING_HISTORY_CAPACITY = 256;

    /** Minimum integer revolutions per direction required for yawScalar validity. */
    public static final int MIN_REVOLUTIONS = 3;

    /** Minimum required stationary audit duration in seconds. */
    public static final double MIN_STATIC_AUDIT_DURATION_SEC = 10.0;

    /** Maximum allowed stationary linear drift rate (0.03 deg/s in radians/s). */
    public static final double MAX_STATIC_DRIFT_RATE_RAD_PER_SEC = Math.toRadians(0.03);

    /** Maximum allowed stationary detrended RMS heading noise (0.05 deg in radians). */
    public static final double MAX_STATIC_RMS_NOISE_RAD = Math.toRadians(0.05);

    /** Maximum allowed CW/CCW scale asymmetry fraction (0.20%). */
    public static final double MAX_ASYMMETRY_FRAC = 0.0020;

    /** Minimum physically valid solved yawScalar. */
    public static final double MIN_VALID_SCALAR = 0.90;

    /** Maximum physically valid solved yawScalar. */
    public static final double MAX_VALID_SCALAR = 1.10;

    /** Maximum allowed peak-to-peak yaw excursion during +/-5 deg pitch/roll rock test (0.15 deg). */
    public static final double MAX_ROCK_EXCURSION_RAD = Math.toRadians(0.15);

    /** Default applied chassis pitch/roll peak-to-peak rock angle (+/-5 deg = 10 deg total). */
    public static final double DEFAULT_APPLIED_ROCK_PEAK_TO_PEAK_RAD = Math.toRadians(10.0);

    /** Maximum |tx| window (degrees) around optical center accepted as an adjacent crossing pair. */
    private static final double MAX_CROSSING_TX_WINDOW_DEG = 25.0;

    /** Maximum heading step (radians) between adjacent visible frames to reject out-of-FOV gaps. */
    private static final double MAX_ADJACENT_FRAME_HEADING_STEP_RAD = Math.toRadians(60.0);

    /** Minimum heading separation (radians) between consecutive optical zero-crossings. */
    private static final double MIN_INTER_CROSSING_HEADING_RAD = Math.PI;

    private final double[] staticTimeSec = new double[MAX_STATIC_SAMPLES];
    private final double[] staticHeadingRad = new double[MAX_STATIC_SAMPLES];
    private final double[] scratchOls3 = new double[3];
    private int staticCount = 0;

    private double rockMinYawRad = 0.0;
    private double rockMaxYawRad = 0.0;
    private int rockSampleCount = 0;

    private final double[] histTimeSec = new double[HEADING_HISTORY_CAPACITY];
    private final double[] histHeadingRad = new double[HEADING_HISTORY_CAPACITY];
    private int histHead = 0;
    private int histCount = 0;

    private final double[] crossingTimeSec = new double[MAX_OPTICAL_CROSSINGS];
    private final double[] crossingHeadingRad = new double[MAX_OPTICAL_CROSSINGS];
    private int crossingCount = 0;
    private boolean pendingFirstCrossingBackfill = false;
    private boolean hasPrevOptical = false;
    private double prevCaptureTimeSec = 0.0;
    private double prevTxDeg = 0.0;
    private double prevOpticalHeadingRad = 0.0;

    private boolean hasLatchedOpticalCcw = false;
    private int latchedCcwRevs = 0;
    private double latchedCcwDeltaThetaRad = 0.0;
    private double latchedCcwDurationSec = 0.0;

    private boolean hasLatchedOpticalCw = false;
    private int latchedCwRevs = 0;
    private double latchedCwDeltaThetaRad = 0.0;
    private double latchedCwDurationSec = 0.0;

    private final YawScalarResult res = new YawScalarResult();

    /** Constructs a pre-allocated zero-allocation IMU yaw scalar and diagnostic calibrator. */
    public ImuYawScalarCalibrator() {
    }

    /** Resets all static audit, rock test, optical crossing, and result state. */
    public void reset() {
        resetStaticAudit();
        resetRockTest();
        resetOpticalCrossings();
        hasLatchedOpticalCcw = false;
        hasLatchedOpticalCw = false;
        res.ccwScalar = 1.0;
        res.cwScalar = 1.0;
        res.combinedScalar = 1.0;
        res.asymmetryFraction = 0.0;
        res.scalarPassed = false;
    }

    /** Resets only the 10-15 s stationary drift and RMS noise audit buffer. */
    public void resetStaticAudit() {
        staticCount = 0;
        res.staticBiasRadPerSec = 0.0;
        res.staticTotalDriftRad = 0.0;
        res.staticRmsNoiseRad = 0.0;
        res.staticAuditPassed = false;
    }

    /**
     * Records a stationary unwrapped heading sample during the 10-15 s motionless IMU audit.
     *
     * @param timestampSec        elapsed timestamp in seconds
     * @param unwrappedHeadingRad measured unwrapped IMU heading in radians
     * @return {@code true} if the sample was recorded
     */
    public boolean recordStaticSample(double timestampSec, double unwrappedHeadingRad) {
        if (!Double.isFinite(timestampSec) || !Double.isFinite(unwrappedHeadingRad)) {
            return false;
        }
        if (staticCount > 0 && timestampSec < staticTimeSec[staticCount - 1]) {
            return false;
        }
        if (staticCount >= MAX_STATIC_SAMPLES) {
            int compacted = 0;
            for (int i = 0; i < staticCount; i += 2) {
                staticTimeSec[compacted] = staticTimeSec[i];
                staticHeadingRad[compacted] = staticHeadingRad[i];
                compacted++;
            }
            staticCount = compacted;
        }
        staticTimeSec[staticCount] = timestampSec;
        staticHeadingRad[staticCount] = unwrappedHeadingRad;
        staticCount++;
        return true;
    }

    /**
     * Evaluates the 10-15 s stationary OLS linear drift slope and detrended RMS noise floor.
     *
     * @return pre-allocated {@link YawScalarResult} updated with static audit fields
     */
    public YawScalarResult evaluateStaticAudit() {
        if (staticCount < 16) {
            res.staticAuditPassed = false;
            return res;
        }
        double durationSec = staticTimeSec[staticCount - 1] - staticTimeSec[0];
        if (durationSec < MIN_STATIC_AUDIT_DURATION_SEC - 1.0e-3) {
            res.staticAuditPassed = false;
            return res;
        }

        MathUtil.olsLinearInto(staticTimeSec, staticHeadingRad, staticCount, scratchOls3);
        double slopeRadPerSec = scratchOls3[0];
        double interceptRad = scratchOls3[1];

        double sse = 0.0;
        for (int i = 0; i < staticCount; i++) {
            double pred = slopeRadPerSec * staticTimeSec[i] + interceptRad;
            double err = staticHeadingRad[i] - pred;
            sse += err * err;
        }
        double rmsNoiseRad = Math.sqrt(sse / staticCount);

        res.staticBiasRadPerSec = slopeRadPerSec;
        res.staticTotalDriftRad = slopeRadPerSec * durationSec;
        res.staticRmsNoiseRad = rmsNoiseRad;
        res.staticAuditPassed = (Math.abs(slopeRadPerSec) <= MAX_STATIC_DRIFT_RATE_RAD_PER_SEC)
                && (rmsNoiseRad <= MAX_STATIC_RMS_NOISE_RAD);
        return res;
    }

    /** Resets only the 15 s stationary pitch/roll PCB tilt rock diagnostic state. */
    public void resetRockTest() {
        rockMinYawRad = 0.0;
        rockMaxYawRad = 0.0;
        rockSampleCount = 0;
        res.rockPeakToPeakYawRad = 0.0;
        res.estimatedTiltDeg = 0.0;
        res.rockTestPassed = false;
    }

    /**
     * Records an unwrapped yaw heading sample while manually rocking the chocked chassis in
     * pitch and roll to audit non-orthogonal PCB mounting tilt.
     *
     * @param unwrappedHeadingRad measured unwrapped IMU heading in radians
     * @return {@code true} if the sample was recorded
     */
    public boolean recordRockSample(double unwrappedHeadingRad) {
        if (!Double.isFinite(unwrappedHeadingRad)) {
            return false;
        }
        if (rockSampleCount == 0) {
            rockMinYawRad = unwrappedHeadingRad;
            rockMaxYawRad = unwrappedHeadingRad;
        } else {
            if (unwrappedHeadingRad < rockMinYawRad) {
                rockMinYawRad = unwrappedHeadingRad;
            }
            if (unwrappedHeadingRad > rockMaxYawRad) {
                rockMaxYawRad = unwrappedHeadingRad;
            }
        }
        rockSampleCount++;
        return true;
    }

    /**
     * Evaluates the recorded pitch/roll rock samples against an applied peak-to-peak chassis
     * rock angle (e.g., {@code Math.toRadians(10.0)} for {@code +/-5 deg} rocking).
     *
     * @param appliedRockPeakToPeakRad applied peak-to-peak pitch/roll rock angle in radians
     * @return pre-allocated {@link YawScalarResult} updated with rock test metrics
     */
    public YawScalarResult evaluateRockTest(double appliedRockPeakToPeakRad) {
        if (rockSampleCount < 2) {
            res.rockTestPassed = false;
            return res;
        }
        return evaluateRockTest(rockMaxYawRad - rockMinYawRad, appliedRockPeakToPeakRad);
    }

    /**
     * Evaluates PCB mounting tilt directly from measured peak-to-peak yaw excursion and applied
     * peak-to-peak pitch/roll rock angle.
     *
     * @param peakToPeakYawRad         measured peak-to-peak yaw excursion in radians
     * @param appliedRockPeakToPeakRad applied peak-to-peak pitch/roll rock angle in radians
     * @return pre-allocated {@link YawScalarResult} updated with rock test metrics
     */
    public YawScalarResult evaluateRockTest(double peakToPeakYawRad, double appliedRockPeakToPeakRad) {
        if (!Double.isFinite(peakToPeakYawRad)
                || !Double.isFinite(appliedRockPeakToPeakRad)
                || appliedRockPeakToPeakRad <= 1.0e-4) {
            res.rockTestPassed = false;
            return res;
        }
        double absYawPp = Math.abs(peakToPeakYawRad);
        double ratio = Math.min(1.0, absYawPp / Math.max(1.0e-3, Math.abs(appliedRockPeakToPeakRad)));
        res.rockPeakToPeakYawRad = absYawPp;
        res.estimatedTiltDeg = Math.toDegrees(Math.asin(ratio));
        res.rockTestPassed = absYawPp <= MAX_ROCK_EXCURSION_RAD;
        return res;
    }

    /** Resets the active optical fiducial {@code tx == 0} zero-crossing spin accumulator. */
    public void resetOpticalCrossings() {
        histHead = 0;
        histCount = 0;
        crossingCount = 0;
        pendingFirstCrossingBackfill = false;
        hasPrevOptical = false;
        prevCaptureTimeSec = 0.0;
        prevTxDeg = 0.0;
        prevOpticalHeadingRad = 0.0;
        syncOpticalSummary();
    }

    /**
     * Records a high-rate unwrapped IMU heading sample into the latency-interpolation ring buffer
     * between optical camera frames.
     *
     * @param timestampSec        current loop timestamp in seconds
     * @param unwrappedHeadingRad current unwrapped IMU heading in radians
     */
    public void recordHeadingSample(double timestampSec, double unwrappedHeadingRad) {
        if (!Double.isFinite(timestampSec) || !Double.isFinite(unwrappedHeadingRad)) {
            return;
        }
        pushHeadingHistory(timestampSec, unwrappedHeadingRad);
        if (pendingFirstCrossingBackfill && histCount >= 2 && crossingCount >= 1) {
            crossingHeadingRad[0] = interpolateHeadingAt(
                    crossingTimeSec[0], timestampSec, unwrappedHeadingRad);
            pendingFirstCrossingBackfill = false;
            syncOpticalSummary();
        }
    }

    /**
     * Records a visible optical fiducial sample {@code txDeg} together with frame latency and
     * live unwrapped IMU heading, detecting sub-frame {@code tx == 0} zero-crossings via
     * latency-compensated linear interpolation.
     *
     * <p>Out-of-FOV re-entry gaps across the back of a 360-degree turn are automatically rejected
     * via heading-step and optical-window guards.</p>
     *
     * @param timestampSec        current loop timestamp in seconds
     * @param txDeg               horizontal optical offset to fiducial center in degrees
     * @param latencySec          vision pipeline capture-to-loop latency in seconds ({@code >= 0})
     * @param unwrappedHeadingRad current unwrapped IMU heading at {@code timestampSec} in radians
     * @return {@code true} if a new {@code tx == 0} zero-crossing was detected on this sample
     */
    public boolean recordOpticalTxSample(
            double timestampSec,
            double txDeg,
            double latencySec,
            double unwrappedHeadingRad) {
        if (!Double.isFinite(timestampSec)
                || !Double.isFinite(txDeg)
                || !Double.isFinite(latencySec)
                || !Double.isFinite(unwrappedHeadingRad)) {
            return false;
        }

        pushHeadingHistory(timestampSec, unwrappedHeadingRad);
        if (pendingFirstCrossingBackfill && histCount >= 2 && crossingCount >= 1) {
            crossingHeadingRad[0] = interpolateHeadingAt(
                    crossingTimeSec[0], timestampSec, unwrappedHeadingRad);
            pendingFirstCrossingBackfill = false;
            syncOpticalSummary();
        }

        double clampedLatency = Math.max(0.0, latencySec);
        double captureTimeSec = timestampSec - clampedLatency;
        double captureHeadingRad = interpolateHeadingAt(captureTimeSec, timestampSec, unwrappedHeadingRad);

        boolean crossed = false;
        if (!hasPrevOptical) {
            hasPrevOptical = true;
            prevCaptureTimeSec = captureTimeSec;
            prevTxDeg = txDeg;
            prevOpticalHeadingRad = captureHeadingRad;
            if (Math.abs(txDeg) <= 1.0e-9) {
                crossed = appendCrossing(captureTimeSec, captureHeadingRad);
                if (crossed && clampedLatency > 0.0 && histCount < 2) {
                    pendingFirstCrossingBackfill = true;
                }
            }
            return crossed;
        }

        double dtCapture = captureTimeSec - prevCaptureTimeSec;
        if (dtCapture <= 1.0e-6) {
            return false;
        }

        double dHeading = Math.abs(captureHeadingRad - prevOpticalHeadingRad);
        boolean withinOpticalWindow = Math.abs(prevTxDeg) <= MAX_CROSSING_TX_WINDOW_DEG
                && Math.abs(txDeg) <= MAX_CROSSING_TX_WINDOW_DEG;
        boolean continuousPass = dHeading <= MAX_ADJACENT_FRAME_HEADING_STEP_RAD;

        if (withinOpticalWindow && continuousPass) {
            boolean signChange = (prevTxDeg < 0.0 && txDeg >= 0.0)
                    || (prevTxDeg > 0.0 && txDeg <= 0.0);
            if (signChange) {
                double denom = txDeg - prevTxDeg;
                double alpha = Math.abs(denom) > 1.0e-12 ? (-prevTxDeg / denom) : 0.5;
                alpha = MathUtil.clamp(alpha, 0.0, 1.0);
                double crossTime = prevCaptureTimeSec + alpha * dtCapture;
                double crossHeading = interpolateHeadingAt(
                        crossTime,
                        captureTimeSec,
                        prevOpticalHeadingRad + alpha * (captureHeadingRad - prevOpticalHeadingRad));
                crossed = appendCrossing(crossTime, crossHeading);
            }
        }

        prevCaptureTimeSec = captureTimeSec;
        prevTxDeg = txDeg;
        prevOpticalHeadingRad = captureHeadingRad;
        return crossed;
    }

    /**
     * Latches the currently accumulated optical zero-crossing block as the CCW (+Z) spin run.
     *
     * @return {@code true} if at least {@link #MIN_REVOLUTIONS} positive CCW revolutions were latched
     */
    public boolean latchOpticalAsCcw() {
        int revs = crossingCount - 1;
        if (revs < MIN_REVOLUTIONS) {
            return false;
        }
        double dTheta = crossingHeadingRad[crossingCount - 1] - crossingHeadingRad[0];
        double dur = crossingTimeSec[crossingCount - 1] - crossingTimeSec[0];
        if (dTheta <= 0.0 || dur <= 0.0) {
            return false;
        }
        latchedCcwRevs = revs;
        latchedCcwDeltaThetaRad = dTheta;
        latchedCcwDurationSec = dur;
        hasLatchedOpticalCcw = true;
        return true;
    }

    /**
     * Latches the currently accumulated optical zero-crossing block as the CW (-Z) spin run.
     *
     * @return {@code true} if at least {@link #MIN_REVOLUTIONS} negative CW revolutions were latched
     */
    public boolean latchOpticalAsCw() {
        int revs = crossingCount - 1;
        if (revs < MIN_REVOLUTIONS) {
            return false;
        }
        double dTheta = crossingHeadingRad[crossingCount - 1] - crossingHeadingRad[0];
        double dur = crossingTimeSec[crossingCount - 1] - crossingTimeSec[0];
        if (dTheta >= 0.0 || dur <= 0.0) {
            return false;
        }
        latchedCwRevs = revs;
        latchedCwDeltaThetaRad = dTheta;
        latchedCwDurationSec = dur;
        hasLatchedOpticalCw = true;
        return true;
    }

    /**
     * Solves bidirectional {@code yawScalar} from previously latched CCW and CW optical
     * zero-crossing runs using the provided stationary gyro bias rate.
     *
     * @param currentScalar       active IMU yawScalar during the spins
     * @param staticBiasRadPerSec stationary bias slope in rad/s
     * @return pre-allocated {@link YawScalarResult}
     */
    public YawScalarResult solveFromLatchedOptical(double currentScalar, double staticBiasRadPerSec) {
        if (!hasLatchedOpticalCcw || !hasLatchedOpticalCw) {
            res.scalarPassed = false;
            return res;
        }
        return solveBidirectional(
                currentScalar,
                latchedCcwRevs,
                latchedCcwDeltaThetaRad,
                latchedCcwDurationSec,
                latchedCwRevs,
                latchedCwDeltaThetaRad,
                latchedCwDurationSec,
                staticBiasRadPerSec);
    }

    /**
     * Solves bias-corrected {@code yawScalar} and CW/CCW asymmetry from equal-revolution
     * bidirectional multi-revolution spins.
     *
     * @param currentScalar       active IMU yawScalar during test
     * @param fullRevolutions     exact integer revolutions per direction ({@code >= 3}, recommended 5..10)
     * @param deltaThetaCcwRad    unwrapped heading change during CCW spin ({@code > 0}, radians)
     * @param durationCcwSec      elapsed duration of CCW spin (seconds)
     * @param deltaThetaCwRad     unwrapped heading change during CW spin ({@code < 0}, radians)
     * @param durationCwSec       elapsed duration of CW spin (seconds)
     * @param staticBiasRadPerSec stationary gyro bias slope measured in Stage 0 static audit (rad/s)
     * @return pre-allocated {@link YawScalarResult}
     */
    public YawScalarResult solveBidirectional(
            double currentScalar,
            int fullRevolutions,
            double deltaThetaCcwRad,
            double durationCcwSec,
            double deltaThetaCwRad,
            double durationCwSec,
            double staticBiasRadPerSec) {
        return solveBidirectional(
                currentScalar,
                fullRevolutions,
                deltaThetaCcwRad,
                durationCcwSec,
                fullRevolutions,
                deltaThetaCwRad,
                durationCwSec,
                staticBiasRadPerSec);
    }

    /**
     * Solves bias-corrected {@code yawScalar} and CW/CCW asymmetry from bidirectional
     * multi-revolution spins with independent CCW and CW revolution counts.
     *
     * @param currentScalar       active IMU yawScalar during test
     * @param fullRevolutionsCcw  exact integer revolutions in CCW block ({@code >= 3})
     * @param deltaThetaCcwRad    unwrapped heading change during CCW spin ({@code > 0}, radians)
     * @param durationCcwSec      elapsed duration of CCW spin (seconds)
     * @param fullRevolutionsCw   exact integer revolutions in CW block ({@code >= 3})
     * @param deltaThetaCwRad     unwrapped heading change during CW spin ({@code < 0}, radians)
     * @param durationCwSec       elapsed duration of CW spin (seconds)
     * @param staticBiasRadPerSec stationary gyro bias slope measured in Stage 0 static audit (rad/s)
     * @return pre-allocated {@link YawScalarResult}
     */
    public YawScalarResult solveBidirectional(
            double currentScalar,
            int fullRevolutionsCcw,
            double deltaThetaCcwRad,
            double durationCcwSec,
            int fullRevolutionsCw,
            double deltaThetaCwRad,
            double durationCwSec,
            double staticBiasRadPerSec) {
        if (fullRevolutionsCcw < MIN_REVOLUTIONS
                || fullRevolutionsCw < MIN_REVOLUTIONS
                || !Double.isFinite(currentScalar)
                || currentScalar <= 0.0
                || !Double.isFinite(deltaThetaCcwRad)
                || !Double.isFinite(durationCcwSec)
                || durationCcwSec < 0.0
                || !Double.isFinite(deltaThetaCwRad)
                || !Double.isFinite(durationCwSec)
                || durationCwSec < 0.0
                || !Double.isFinite(staticBiasRadPerSec)) {
            res.scalarPassed = false;
            return res;
        }

        double trueRadCcw = 2.0 * Math.PI * fullRevolutionsCcw;
        double trueRadCw = 2.0 * Math.PI * fullRevolutionsCw;
        double corrCcw = deltaThetaCcwRad - staticBiasRadPerSec * durationCcwSec;
        double corrCw = deltaThetaCwRad - staticBiasRadPerSec * durationCwSec;

        if (corrCcw <= 0.5 * trueRadCcw || corrCw >= -0.5 * trueRadCw) {
            res.scalarPassed = false;
            return res;
        }

        double sCcw = currentScalar * (trueRadCcw / corrCcw);
        double sCw = currentScalar * (-trueRadCw / corrCw);
        double denom = sCcw + sCw;
        if (denom <= MathUtil.EPSILON) {
            res.scalarPassed = false;
            return res;
        }

        double combined = (2.0 * sCcw * sCw) / denom;
        double asym = (sCcw - sCw) / combined;

        res.ccwScalar = sCcw;
        res.cwScalar = sCw;
        res.combinedScalar = combined;
        res.asymmetryFraction = asym;
        res.scalarPassed = (Math.abs(asym) <= MAX_ASYMMETRY_FRAC)
                && (combined >= MIN_VALID_SCALAR && combined <= MAX_VALID_SCALAR);
        return res;
    }

    private void pushHeadingHistory(double timestampSec, double unwrappedHeadingRad) {
        if (histCount > 0) {
            int lastIdx = (histHead + histCount - 1) & (HEADING_HISTORY_CAPACITY - 1);
            if (timestampSec < histTimeSec[lastIdx]) {
                return;
            }
        }
        if (histCount < HEADING_HISTORY_CAPACITY) {
            int writeIdx = (histHead + histCount) & (HEADING_HISTORY_CAPACITY - 1);
            histTimeSec[writeIdx] = timestampSec;
            histHeadingRad[writeIdx] = unwrappedHeadingRad;
            histCount++;
        } else {
            histTimeSec[histHead] = timestampSec;
            histHeadingRad[histHead] = unwrappedHeadingRad;
            histHead = (histHead + 1) & (HEADING_HISTORY_CAPACITY - 1);
        }
    }

    private double interpolateHeadingAt(double queryTimeSec, double fallbackTimeSec, double fallbackHeadingRad) {
        if (histCount == 0) {
            return fallbackHeadingRad;
        }
        if (histCount == 1) {
            return histHeadingRad[histHead];
        }

        int oldestIdx = histHead;
        int newestIdx = (histHead + histCount - 1) & (HEADING_HISTORY_CAPACITY - 1);

        if (queryTimeSec <= histTimeSec[oldestIdx]) {
            int secondIdx = (histHead + 1) & (HEADING_HISTORY_CAPACITY - 1);
            double dt = histTimeSec[secondIdx] - histTimeSec[oldestIdx];
            if (dt > 1.0e-9) {
                double rate = (histHeadingRad[secondIdx] - histHeadingRad[oldestIdx]) / dt;
                return histHeadingRad[oldestIdx] + rate * (queryTimeSec - histTimeSec[oldestIdx]);
            }
            return histHeadingRad[oldestIdx];
        }

        if (queryTimeSec >= histTimeSec[newestIdx]) {
            double dt = fallbackTimeSec - histTimeSec[newestIdx];
            if (dt > 1.0e-9) {
                double rate = (fallbackHeadingRad - histHeadingRad[newestIdx]) / dt;
                return histHeadingRad[newestIdx] + rate * (queryTimeSec - histTimeSec[newestIdx]);
            }
            return histHeadingRad[newestIdx];
        }

        for (int k = histCount - 2; k >= 0; k--) {
            int i0 = (histHead + k) & (HEADING_HISTORY_CAPACITY - 1);
            int i1 = (histHead + k + 1) & (HEADING_HISTORY_CAPACITY - 1);
            double t0 = histTimeSec[i0];
            double t1 = histTimeSec[i1];
            if (queryTimeSec >= t0 && queryTimeSec <= t1) {
                double dt = t1 - t0;
                if (dt <= 1.0e-9) {
                    return histHeadingRad[i1];
                }
                double frac = (queryTimeSec - t0) / dt;
                return histHeadingRad[i0] + frac * (histHeadingRad[i1] - histHeadingRad[i0]);
            }
        }
        return fallbackHeadingRad;
    }

    private boolean appendCrossing(double crossTimeSec, double crossHeadingRad) {
        if (crossingCount >= MAX_OPTICAL_CROSSINGS) {
            return false;
        }
        if (crossingCount > 0) {
            double lastHeading = crossingHeadingRad[crossingCount - 1];
            if (Math.abs(crossHeadingRad - lastHeading) < MIN_INTER_CROSSING_HEADING_RAD) {
                return false;
            }
        }
        crossingTimeSec[crossingCount] = crossTimeSec;
        crossingHeadingRad[crossingCount] = crossHeadingRad;
        crossingCount++;
        syncOpticalSummary();
        return true;
    }

    private void syncOpticalSummary() {
        res.opticalCrossingCount = crossingCount;
        if (crossingCount >= 2) {
            res.opticalFullRevolutions = crossingCount - 1;
            res.opticalDeltaThetaRad = crossingHeadingRad[crossingCount - 1] - crossingHeadingRad[0];
            res.opticalDurationSec = crossingTimeSec[crossingCount - 1] - crossingTimeSec[0];
        } else {
            res.opticalFullRevolutions = 0;
            res.opticalDeltaThetaRad = 0.0;
            res.opticalDurationSec = 0.0;
        }
    }

    public YawScalarResult getResult() {
        return res;
    }

    public int getStaticSampleCount() {
        return staticCount;
    }

    public int getRockSampleCount() {
        return rockSampleCount;
    }

    public int getOpticalCrossingCount() {
        return crossingCount;
    }
}
