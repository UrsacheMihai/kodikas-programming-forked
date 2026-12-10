package org.kodikas.ftclib.calibration;

import org.kodikas.ftclib.math.MathUtil;

/**
 * Pure-JVM dynamic Shoot-on-the-Move (SOTM) system-identification solver (Stage 8 of the
 * metrology order-of-operations pipeline).
 *
 * <p>Because stationary shots have zero sensitivity Jacobian with respect to time-of-flight
 * (\(\partial \mathbf{p}_{\text{virt}} / \partial T_{\text{eff}} = -\mathbf{v}_{\text{launch}} = \mathbf{0}\)),
 * moving-shot identification is mathematically required to calibrate lead time and angular phase lag.
 * Provides three decoupled zero-allocation field calibration solvers:</p>
 * <ol>
 *   <li><b>Test 1 — Constant-Speed Lateral Strafe-and-Fire</b>:
 *       Bidirectional Ordinary Least Squares regression of lateral goal-plane impact miss
 *       \(\Delta y_{\text{miss}}(v_y) = b_y + v_y (T_{\text{eff,true}} - T_{\text{eff,cur}})\)
 *       recovering empirical drag-integrated lead time \(T_{\text{eff}}(d)\) while canceling
 *       static aim and side-spin bias \(b_y\).</li>
 *   <li><b>Test 2 — Radial Approach/Retreat Contraction &amp; Hood-Lag Diagnostic</b>:
 *       Verifies the Banach fixed-point contraction Lipschitz bound
 *       \(L = \|\mathbf{v}_{\max}\| \cdot \sup |d T_{\text{eff}} / dd| &lt; 1.0\), computes radial
 *       distance-equivalent timing residual \(\Delta T_{\text{rad}}\), and classifies hood-servo
 *       slew lag vs. radial aerodynamic drag over-compensation.</li>
 *   <li><b>Test 3 — Multi-Speed In-Place Spin-and-Fire</b>:
 *       Solves a \(3 \times 3\) linear least-squares model across \(\ge 2\) angular speeds per
 *       direction to separate static aim bias \(b_y\), total angular pipeline latency
 *       \(\tau_{\text{total}}\), and residual mechanical gear-train half-backlash
 *       \(\delta\psi_{\text{bl}}\).</li>
 * </ol>
 */
public final class DynamicSotmCalibrator {

    /** Physical root-cause classification from Test 2 radial approach/retreat shots. */
    public enum RadialClassification {
        /** Radial timing residual |Delta T_rad| <= 20 ms; no additional radial correction required. */
        WELL_CALIBRATED,
        /** Approach hits high/long (Delta T_rad > +20 ms); hood servo lags virtual distance slew. */
        HOOD_SERVO_LAG_ADD_DISTANCE_LEAD,
        /** Approach hits low/short (Delta T_rad < -20 ms); radial drag decays faster than lateral carry. */
        RADIAL_DRAG_REDUCE_INHERITANCE
    }

    /** Pre-allocated result structure for Test 1 lateral strafe effective time-of-flight. */
    public static final class StrafeTofResult {
        /** Updated empirical effective lead time T_eff(d) in seconds. */
        public double solvedTeffSec = 0.0;

        /** Solved incremental correction (T_eff_new - T_eff_cur) in seconds. */
        public double deltaTeffSec = 0.0;

        /** Solved static lateral aim / Magnus side-spin bias on target plane (+left, meters). */
        public double staticBiasMeters = 0.0;

        /** Root-mean-square lateral impact residual across recorded strafe shots (meters). */
        public double rmsMissMeters = 0.0;

        /** Number of accepted steady-state strafe shots used in the solve. */
        public int shotCount = 0;

        /** True if bidirectional spread, physical T_eff bounds [0.08, 1.20] s, and RMS <= 65 mm passed. */
        public boolean passed = false;
    }

    /** Pre-allocated result structure for Test 2 radial contraction and hood-lag diagnostic. */
    public static final class RadialDiagnosticResult {
        /** Banach fixed-point Lipschitz constant L = |v_max| * |dT_eff/dd|_max. */
        public double lipschitzConstant = 0.0;

        /** True if L < 1.0, guaranteeing contraction convergence of virtual-target iteration. */
        public boolean contractionVerified = false;

        /** Empirical radial timing slope d(distanceMiss) / d(radialVx) in seconds. */
        public double deltaTradSec = 0.0;

        /** Static distance-equivalent LUT bias at v_x = 0 (meters). */
        public double staticDistanceBiasMeters = 0.0;

        /** Root-mean-square radial distance-miss residual across approach/retreat shots (meters). */
        public double rmsDistanceMissMeters = 0.0;

        /** Recommended predictive hood-distance lead time tau_hood (seconds, > 0 when hood lags). */
        public double recommendedHoodLeadTauSec = 0.0;

        /** Diagnosed physical mechanism governing radial moving-shot misses. */
        public RadialClassification classification = RadialClassification.WELL_CALIBRATED;

        /** Number of accepted radial approach/retreat shots used in the diagnostic. */
        public int shotCount = 0;

        /** True if Banach contraction L < 1.0 and bidirectional radial regression converged cleanly. */
        public boolean passed = false;
    }

    /** Pre-allocated result structure for Test 3 multi-speed spin latency and backlash separation. */
    public static final class SpinLatencyResult {
        /** Updated total angular pipeline phase-lead latency tau_total in seconds. */
        public double solvedTauSec = 0.0;

        /** Solved incremental latency correction (tau_new - tau_cur) in seconds. */
        public double deltaTauSec = 0.0;

        /** Solved residual uncompensated mechanical half-backlash in turret radians. */
        public double residualBacklashRad = 0.0;

        /** Residual full peak-to-peak mechanical backlash 2 * |residualBacklashRad| in degrees. */
        public double residualFullBacklashDeg = 0.0;

        /** Solved static lateral aim bias on target plane (+left, meters). */
        public double staticBiasMeters = 0.0;

        /** Root-mean-square lateral impact residual across multi-speed spin shots (meters). */
        public double rmsMissMeters = 0.0;

        /** Number of accepted steady-spin shots used in the 3x3 solve. */
        public int shotCount = 0;

        /** True if multi-speed observability, tau in [0.010, 0.160] s, and RMS <= 55 mm passed. */
        public boolean passed = false;
    }

    /** Maximum pre-allocated moving shots per test buffer. */
    public static final int MAX_SHOTS = 32;

    /** Minimum steady lateral strafe speed required for Test 1 observability (0.50 m/s). */
    public static final double MIN_STRAFE_SPEED_MPS = 0.50;

    /** Maximum parasitic chassis yaw rate allowed during Test 1 pure strafe shots (0.20 rad/s). */
    public static final double MAX_STRAFE_OMEGA_RAD_PER_SEC = 0.20;

    /** Maximum lateral acceleration allowed during Test 1 steady-state strafe shots (0.50 m/s^2). */
    public static final double MAX_STRAFE_ACCEL_MPS2 = 0.50;

    /** Minimum radial approach/retreat speed required for Test 2 shots (0.40 m/s). */
    public static final double MIN_RADIAL_SPEED_MPS = 0.40;

    /** Radial timing residual deadband (+/-20 ms) classified as WELL_CALIBRATED. */
    public static final double RADIAL_WELL_CALIBRATED_DEADBAND_SEC = 0.020;

    /** Maximum allowed radial distance-miss RMS residual in Test 2 (0.080 m). */
    public static final double MAX_RADIAL_RMS_MISS_M = 0.080;

    /** Minimum chassis spin rate required for Test 3 spin-and-fire shots (0.45 rad/s). */
    public static final double MIN_SPIN_OMEGA_RAD_PER_SEC = 0.45;

    /** Minimum target range required for Test 3 spin-and-fire shots (0.60 m). */
    public static final double MIN_SPIN_TARGET_DIST_M = 0.60;

    /** Maximum turret azimuth angle allowed for Test 3 shots to avoid soft-stop saturation (50 deg). */
    public static final double MAX_SPIN_TURRET_ANGLE_RAD = Math.toRadians(50.0);

    /** Maximum angular acceleration allowed for Test 3 constant-rate spin shots (1.0 rad/s^2). */
    public static final double MAX_SPIN_ANGULAR_ACCEL_RAD_PER_S2 = 1.0;

    private final double[] sVy = new double[MAX_SHOTS];
    private final double[] sMiss = new double[MAX_SHOTS];
    private int strafeN = 0;

    private final double[] rVx = new double[MAX_SHOTS];
    private final double[] rDistMiss = new double[MAX_SHOTS];
    private int radialN = 0;

    private final double[] wRate = new double[MAX_SHOTS];
    private final double[] wSign = new double[MAX_SHOTS];
    private final double[] wMiss = new double[MAX_SHOTS];
    private final double[] wOmega = new double[MAX_SHOTS];
    private int spinN = 0;

    private final StrafeTofResult strafeRes = new StrafeTofResult();
    private final RadialDiagnosticResult radialRes = new RadialDiagnosticResult();
    private final SpinLatencyResult spinRes = new SpinLatencyResult();

    /** Constructs a pre-allocated zero-allocation dynamic SOTM calibrator. */
    public DynamicSotmCalibrator() {
    }

    /** Resets all Test 1 (strafe), Test 2 (radial), and Test 3 (spin) shot buffers. */
    public void reset() {
        resetStrafe();
        resetRadial();
        resetSpin();
    }

    /** Resets Test 1 lateral strafe-and-fire shot buffer. */
    public void resetStrafe() {
        strafeN = 0;
        strafeRes.shotCount = 0;
        strafeRes.passed = false;
    }

    /** Resets Test 2 radial approach/retreat shot buffer. */
    public void resetRadial() {
        radialN = 0;
        radialRes.shotCount = 0;
        radialRes.passed = false;
        radialRes.contractionVerified = false;
    }

    /** Resets Test 3 multi-speed spin-and-fire shot buffer. */
    public void resetSpin() {
        spinN = 0;
        spinRes.shotCount = 0;
        spinRes.passed = false;
    }

    /**
     * Records a Test 1 constant-speed lateral strafe shot, automatically gating out shots
     * with insufficient strafe velocity or excessive yaw rotation.
     *
     * @param lateralVyMps         field/target-orthogonal lateral launch speed (+left, m/s)
     * @param omegaRadPerSec       chassis yaw rate at launch (rad/s)
     * @param signedMissLeftMeters signed lateral impact miss on goal plane (+left, -right, meters)
     * @return {@code true} if the shot passed steady-state gates and was recorded
     */
    public boolean recordStrafeShot(
            double lateralVyMps,
            double omegaRadPerSec,
            double signedMissLeftMeters) {
        return recordStrafeShot(lateralVyMps, omegaRadPerSec, 0.0, signedMissLeftMeters);
    }

    /**
     * Records a Test 1 constant-speed lateral strafe shot with explicit lateral acceleration gating.
     *
     * @param lateralVyMps         field/target-orthogonal lateral launch speed (+left, m/s)
     * @param omegaRadPerSec       chassis yaw rate at launch (rad/s)
     * @param lateralAccelMps2     lateral chassis acceleration at launch (m/s^2)
     * @param signedMissLeftMeters signed lateral impact miss on goal plane (+left, -right, meters)
     * @return {@code true} if the shot passed steady-state gates and was recorded
     */
    public boolean recordStrafeShot(
            double lateralVyMps,
            double omegaRadPerSec,
            double lateralAccelMps2,
            double signedMissLeftMeters) {
        if (strafeN >= MAX_SHOTS
                || !Double.isFinite(lateralVyMps)
                || !Double.isFinite(omegaRadPerSec)
                || !Double.isFinite(lateralAccelMps2)
                || !Double.isFinite(signedMissLeftMeters)) {
            return false;
        }
        if (Math.abs(lateralVyMps) < MIN_STRAFE_SPEED_MPS
                || Math.abs(omegaRadPerSec) > MAX_STRAFE_OMEGA_RAD_PER_SEC
                || Math.abs(lateralAccelMps2) > MAX_STRAFE_ACCEL_MPS2) {
            return false;
        }
        sVy[strafeN] = lateralVyMps;
        sMiss[strafeN] = signedMissLeftMeters;
        strafeN++;
        return true;
    }

    /**
     * Solves Test 1 bidirectional OLS regression for empirical drag-integrated effective time
     * of flight \(T_{\text{eff}}(d)\).
     *
     * @param currentTeffSec active \(T_{\text{eff}}(d)\) table value used during the test (seconds)
     * @return pre-allocated {@link StrafeTofResult}
     */
    public StrafeTofResult solveStrafeTeff(double currentTeffSec) {
        strafeRes.shotCount = strafeN;
        if (strafeN < 4 || !Double.isFinite(currentTeffSec)) {
            strafeRes.passed = false;
            return strafeRes;
        }

        boolean hasPos = false;
        boolean hasNeg = false;
        double meanV = 0.0;
        double meanY = 0.0;
        for (int i = 0; i < strafeN; i++) {
            double v = sVy[i];
            if (v > 0.0) {
                hasPos = true;
            } else if (v < 0.0) {
                hasNeg = true;
            }
            meanV += v;
            meanY += sMiss[i];
        }
        if (!hasPos || !hasNeg) {
            strafeRes.passed = false;
            return strafeRes;
        }
        meanV /= strafeN;
        meanY /= strafeN;

        double num = 0.0;
        double den = 0.0;
        for (int i = 0; i < strafeN; i++) {
            double dv = sVy[i] - meanV;
            num += dv * (sMiss[i] - meanY);
            den += dv * dv;
        }
        if (den < 0.5) {
            strafeRes.passed = false;
            return strafeRes;
        }

        double dTeff = num / den;
        double bias = meanY - dTeff * meanV;
        double sse = 0.0;
        for (int i = 0; i < strafeN; i++) {
            double e = sMiss[i] - (bias + dTeff * sVy[i]);
            sse += e * e;
        }

        strafeRes.deltaTeffSec = dTeff;
        strafeRes.solvedTeffSec = currentTeffSec + dTeff;
        strafeRes.staticBiasMeters = bias;
        strafeRes.rmsMissMeters = Math.sqrt(sse / strafeN);
        strafeRes.passed = (strafeRes.solvedTeffSec >= 0.08 && strafeRes.solvedTeffSec <= 1.20)
                && (strafeRes.rmsMissMeters <= 0.065);
        return strafeRes;
    }

    /**
     * Records a Test 2 radial approach (\(+v_x\)) or retreat (\(-v_x\)) shot along the target
     * centerline together with its signed equivalent virtual-distance miss.
     *
     * @param radialVxMps              radial speed toward target (+approaching, -retreating, m/s)
     * @param signedDistanceMissMeters equivalent distance miss (+high/long/over, -low/short, meters)
     * @return {@code true} if the radial shot was recorded
     */
    public boolean recordRadialShot(double radialVxMps, double signedDistanceMissMeters) {
        if (radialN >= MAX_SHOTS
                || !Double.isFinite(radialVxMps)
                || !Double.isFinite(signedDistanceMissMeters)
                || Math.abs(radialVxMps) < MIN_RADIAL_SPEED_MPS) {
            return false;
        }
        rVx[radialN] = radialVxMps;
        rDistMiss[radialN] = signedDistanceMissMeters;
        radialN++;
        return true;
    }

    /**
     * Evaluates Test 2 Banach contraction stability (\(L = |v_{\max}| \cdot |dT_{\text{eff}}/dd|_{\max} &lt; 1.0\)),
     * solves \(\Delta T_{\text{rad}}\) from bidirectional approach/retreat shots, and classifies
     * hood-servo slew lag vs. radial aerodynamic drag over-compensation.
     *
     * @param maxLaunchSpeedMps   maximum robot launch speed envelope \(\|\mathbf{v}_{\max}\|\) (m/s)
     * @param maxTeffSlopeSecPerM supremum slope \(\sup_d |dT_{\text{eff}} / dd|\) across LUT (s/m)
     * @return pre-allocated {@link RadialDiagnosticResult}
     */
    public RadialDiagnosticResult solveRadialDiagnostic(
            double maxLaunchSpeedMps,
            double maxTeffSlopeSecPerM) {
        radialRes.shotCount = radialN;
        if (!Double.isFinite(maxLaunchSpeedMps)
                || !Double.isFinite(maxTeffSlopeSecPerM)
                || maxLaunchSpeedMps <= 0.0
                || maxTeffSlopeSecPerM < 0.0) {
            radialRes.lipschitzConstant = Double.POSITIVE_INFINITY;
            radialRes.contractionVerified = false;
            radialRes.passed = false;
            return radialRes;
        }

        double lipschitz = maxLaunchSpeedMps * maxTeffSlopeSecPerM;
        boolean contractionOk = lipschitz < 1.0;
        radialRes.lipschitzConstant = lipschitz;
        radialRes.contractionVerified = contractionOk;

        if (radialN < 2) {
            radialRes.passed = false;
            return radialRes;
        }

        boolean hasApproach = false;
        boolean hasRetreat = false;
        double meanVx = 0.0;
        double meanMiss = 0.0;
        for (int i = 0; i < radialN; i++) {
            double vx = rVx[i];
            if (vx > 0.0) {
                hasApproach = true;
            } else if (vx < 0.0) {
                hasRetreat = true;
            }
            meanVx += vx;
            meanMiss += rDistMiss[i];
        }
        if (!hasApproach || !hasRetreat) {
            radialRes.passed = false;
            return radialRes;
        }
        meanVx /= radialN;
        meanMiss /= radialN;

        double num = 0.0;
        double den = 0.0;
        for (int i = 0; i < radialN; i++) {
            double dv = rVx[i] - meanVx;
            num += dv * (rDistMiss[i] - meanMiss);
            den += dv * dv;
        }
        if (den < 0.25) {
            radialRes.passed = false;
            return radialRes;
        }

        double deltaTrad = num / den;
        double staticBias = meanMiss - deltaTrad * meanVx;
        double sse = 0.0;
        for (int i = 0; i < radialN; i++) {
            double err = rDistMiss[i] - (staticBias + deltaTrad * rVx[i]);
            sse += err * err;
        }
        double rms = Math.sqrt(sse / radialN);

        radialRes.deltaTradSec = deltaTrad;
        radialRes.staticDistanceBiasMeters = staticBias;
        radialRes.rmsDistanceMissMeters = rms;

        if (deltaTrad > RADIAL_WELL_CALIBRATED_DEADBAND_SEC) {
            radialRes.classification = RadialClassification.HOOD_SERVO_LAG_ADD_DISTANCE_LEAD;
            radialRes.recommendedHoodLeadTauSec = deltaTrad;
        } else if (deltaTrad < -RADIAL_WELL_CALIBRATED_DEADBAND_SEC) {
            radialRes.classification = RadialClassification.RADIAL_DRAG_REDUCE_INHERITANCE;
            radialRes.recommendedHoodLeadTauSec = 0.0;
        } else {
            radialRes.classification = RadialClassification.WELL_CALIBRATED;
            radialRes.recommendedHoodLeadTauSec = 0.0;
        }

        radialRes.passed = contractionOk && (rms <= MAX_RADIAL_RMS_MISS_M);
        return radialRes;
    }

    /**
     * Records a Test 3 in-place spin-and-fire shot at target distance {@code targetDistMeters}.
     *
     * @param omegaRadPerSec       chassis yaw angular velocity at launch (+CCW, rad/s)
     * @param losRateRadPerSec     field-frame line-of-sight angular rate at launch (rad/s)
     * @param targetDistMeters     distance from turret pivot to target plane (meters)
     * @param signedMissLeftMeters signed lateral impact miss on goal plane (+left, -right, meters)
     * @return {@code true} if the shot passed speed and range gates and was recorded
     */
    public boolean recordSpinShot(
            double omegaRadPerSec,
            double losRateRadPerSec,
            double targetDistMeters,
            double signedMissLeftMeters) {
        return recordSpinShot(
                omegaRadPerSec,
                losRateRadPerSec,
                targetDistMeters,
                0.0,
                0.0,
                signedMissLeftMeters);
    }

    /**
     * Records a Test 3 in-place spin-and-fire shot with explicit turret soft-limit and angular
     * acceleration steady-state gating.
     *
     * @param omegaRadPerSec         chassis yaw angular velocity at launch (+CCW, rad/s)
     * @param losRateRadPerSec       field-frame line-of-sight angular rate at launch (rad/s)
     * @param targetDistMeters       distance from turret pivot to target plane (meters)
     * @param turretAngleRad         commanded relative turret azimuth at launch (radians)
     * @param angularAccelRadPerSec2 chassis yaw angular acceleration at launch (rad/s^2)
     * @param signedMissLeftMeters   signed lateral impact miss on goal plane (+left, -right, meters)
     * @return {@code true} if the shot passed all steady-state gates and was recorded
     */
    public boolean recordSpinShot(
            double omegaRadPerSec,
            double losRateRadPerSec,
            double targetDistMeters,
            double turretAngleRad,
            double angularAccelRadPerSec2,
            double signedMissLeftMeters) {
        if (spinN >= MAX_SHOTS
                || !Double.isFinite(omegaRadPerSec)
                || !Double.isFinite(losRateRadPerSec)
                || !Double.isFinite(targetDistMeters)
                || !Double.isFinite(turretAngleRad)
                || !Double.isFinite(angularAccelRadPerSec2)
                || !Double.isFinite(signedMissLeftMeters)) {
            return false;
        }
        if (Math.abs(omegaRadPerSec) < MIN_SPIN_OMEGA_RAD_PER_SEC
                || targetDistMeters < MIN_SPIN_TARGET_DIST_M
                || Math.abs(turretAngleRad) > MAX_SPIN_TURRET_ANGLE_RAD
                || Math.abs(angularAccelRadPerSec2) > MAX_SPIN_ANGULAR_ACCEL_RAD_PER_S2) {
            return false;
        }
        wRate[spinN] = -targetDistMeters * (losRateRadPerSec - omegaRadPerSec);
        wSign[spinN] = targetDistMeters * Math.copySign(1.0, omegaRadPerSec);
        wMiss[spinN] = signedMissLeftMeters;
        wOmega[spinN] = omegaRadPerSec;
        spinN++;
        return true;
    }

    /**
     * Solves Test 3 \(3 \times 3\) normal equations for {@code [staticBias, deltaTau, backlashRad]},
     * isolating speed-proportional angular pipeline latency \(\tau_{\text{total}}\) from speed-invariant
     * mechanical gear lash \(\delta\psi_{\text{bl}}\).
     *
     * <p>Rejects collinear single-speed spin datasets via a dimensionless determinant conditioning check.</p>
     *
     * @param currentTauSec active {@code servoPhaseLagSec} used during the spin shots (seconds)
     * @return pre-allocated {@link SpinLatencyResult}
     */
    public SpinLatencyResult solveSpinLatency(double currentTauSec) {
        spinRes.shotCount = spinN;
        if (spinN < 6 || !Double.isFinite(currentTauSec)) {
            spinRes.passed = false;
            return spinRes;
        }

        boolean hasCcw = false;
        boolean hasCw = false;
        double a00 = spinN;
        double a01 = 0.0;
        double a02 = 0.0;
        double a11 = 0.0;
        double a12 = 0.0;
        double a22 = 0.0;
        double b0 = 0.0;
        double b1 = 0.0;
        double b2 = 0.0;

        for (int i = 0; i < spinN; i++) {
            if (wOmega[i] > 0.0) {
                hasCcw = true;
            } else if (wOmega[i] < 0.0) {
                hasCw = true;
            }
            double r = wRate[i];
            double s = wSign[i];
            double y = wMiss[i];
            a01 += r;
            a02 += s;
            a11 += r * r;
            a12 += r * s;
            a22 += s * s;
            b0 += y;
            b1 += r * y;
            b2 += s * y;
        }
        if (!hasCcw || !hasCw) {
            spinRes.passed = false;
            return spinRes;
        }

        double c00 = a11 * a22 - a12 * a12;
        double c01 = -(a01 * a22 - a12 * a02);
        double c02 = a01 * a12 - a11 * a02;
        double det = a00 * c00 + a01 * c01 + a02 * c02;
        double scaleBound = a00 * a11 * a22;
        if (scaleBound <= 1.0e-9 || Math.abs(det) < 0.01 * scaleBound) {
            spinRes.passed = false;
            return spinRes;
        }

        double c11 = a00 * a22 - a02 * a02;
        double c12 = -(a00 * a12 - a01 * a02);
        double c22 = a00 * a11 - a01 * a01;

        double bias = (c00 * b0 + c01 * b1 + c02 * b2) / det;
        double dTau = (c01 * b0 + c11 * b1 + c12 * b2) / det;
        double bl = (c02 * b0 + c12 * b1 + c22 * b2) / det;

        double sse = 0.0;
        for (int i = 0; i < spinN; i++) {
            double e = wMiss[i] - (bias + dTau * wRate[i] + bl * wSign[i]);
            sse += e * e;
        }

        spinRes.deltaTauSec = dTau;
        spinRes.solvedTauSec = currentTauSec + dTau;
        spinRes.residualBacklashRad = bl;
        spinRes.residualFullBacklashDeg = Math.toDegrees(2.0 * Math.abs(bl));
        spinRes.staticBiasMeters = bias;
        spinRes.rmsMissMeters = Math.sqrt(sse / spinN);
        spinRes.passed = (spinRes.solvedTauSec >= 0.010 && spinRes.solvedTauSec <= 0.160)
                && (spinRes.rmsMissMeters <= 0.055);
        return spinRes;
    }

    public StrafeTofResult getStrafeResult() {
        return strafeRes;
    }

    public RadialDiagnosticResult getRadialResult() {
        return radialRes;
    }

    public SpinLatencyResult getSpinResult() {
        return spinRes;
    }

    public int getStrafeShotCount() {
        return strafeN;
    }

    public int getRadialShotCount() {
        return radialN;
    }

    public int getSpinShotCount() {
        return spinN;
    }
}
