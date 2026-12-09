package org.kodikas.ftclib.calibration;

/**
 * Pure-JVM drift-compensated \(SE(2)\) circle-fit and bidirectional creep-canceling dead-wheel
 * spin offset solver (Stage 3 of the metrology order-of-operations pipeline).
 *
 * <p>Overcomes two physical disturbances that bias naive through-origin spin regression on EVA
 * foam tiles:</p>
 * <ol>
 *   <li><b>Field-Frame Center-of-Rotation (CoR) Wander</b>:
 *       Integrates raw zero-offset pod increments \((\delta s_{x,k}, \delta s_{y,k})\) through the
 *       exact \(SE(2)\) exponential map and solves the telescoping 6-parameter model
 *       \(\boldsymbol{\beta} = (c_{0x}, c_{0y}, v_{dx}, v_{dy}, x_{\text{str}}, y_{\text{fwd}})^T\)
 *       via Huber-IRLS outlier-resistant least squares:
 *       \[
 *         \mathbf{p}_{\text{raw},m} = \mathbf{c}_0 + \mathbf{v}_d (t_m - t_0)
 *         + R(\theta_m)\begin{pmatrix} x_{\text{str}} \\ y_{\text{fwd}} \end{pmatrix}.
 *       \]</li>
 *   <li><b>Even-Symmetry Body-Frame Drivetrain Creep</b>:
 *       Combines a multi-turn CCW spin and a multi-turn CW spin to cancel body-frame friction
 *       creep \((c_x |\omega|, c_y |\omega|)\), recovering unbiased \(O_{\text{rot}}\)-referenced
 *       pod offsets \((x_{\text{str}}^{(\text{rot})}, y_{\text{fwd}}^{(\text{rot})})\) and
 *       explicit drivetrain creep diagnostics \((c_x, c_y)\) in mm/rad.</li>
 * </ol>
 */
public final class DriftCompensatedSpinSolver {

    /** Pre-allocated single-direction 6-parameter Huber-IRLS circle-fit result. */
    public static final class SpinFitResult {
        /** Solved longitudinal (+X forward) offset of strafe pod relative to O_rot (mm). */
        public double xStrafeMm = 0.0;

        /** Solved lateral (+Y left) offset of forward pod relative to O_rot (mm). */
        public double yFwdMm = 0.0;

        /** Solved initial circle center X coordinate (mm). */
        public double c0xMm = 0.0;

        /** Solved initial circle center Y coordinate (mm). */
        public double c0yMm = 0.0;

        /** Solved field-frame CoR linear drift velocity along X (mm/s). */
        public double driftVxMmPerSec = 0.0;

        /** Solved field-frame CoR linear drift velocity along Y (mm/s). */
        public double driftVyMmPerSec = 0.0;

        /** Robust inlier root-mean-square 2D circle-fit residual (mm). */
        public double rmsResidualMm = 0.0;

        /** Unweighted raw root-mean-square 2D residual including any rejected spike outliers (mm). */
        public double rawRmsResidualMm = 0.0;

        /** Total absolute rotation accumulated during the spin (radians). */
        public double totalTurnRad = 0.0;

        /** Signed unwrapped rotation accumulated during the spin (+CCW, -CW, radians). */
        public double signedTurnRad = 0.0;

        /** Number of decimated trajectory samples used in the regression. */
        public int sampleCount = 0;

        /** Number of outlier samples downweighted by Huber IRLS. */
        public int outlierCount = 0;

        /** True if total rotation >= 2.5 revolutions and robust RMS residual <= 1.5 mm. */
        public boolean passed = false;

        /** Copies all fields from {@code other} into this instance with zero allocations. */
        public void copyFrom(SpinFitResult other) {
            this.xStrafeMm = other.xStrafeMm;
            this.yFwdMm = other.yFwdMm;
            this.c0xMm = other.c0xMm;
            this.c0yMm = other.c0yMm;
            this.driftVxMmPerSec = other.driftVxMmPerSec;
            this.driftVyMmPerSec = other.driftVyMmPerSec;
            this.rmsResidualMm = other.rmsResidualMm;
            this.rawRmsResidualMm = other.rawRmsResidualMm;
            this.totalTurnRad = other.totalTurnRad;
            this.signedTurnRad = other.signedTurnRad;
            this.sampleCount = other.sampleCount;
            this.outlierCount = other.outlierCount;
            this.passed = other.passed;
        }
    }

    /** Pre-allocated bidirectional CCW + CW creep-canceled spin calibration result. */
    public static final class BidirectionalSpinResult {
        /** Creep-canceled longitudinal (+X forward) offset of strafe pod relative to O_rot (mm). */
        public double xStrafeRotMm = 0.0;

        /** Creep-canceled lateral (+Y left) offset of forward pod relative to O_rot (mm). */
        public double yFwdRotMm = 0.0;

        /** Diagnosed body-frame forward creep per radian of spin 0.5 * (yFwd_CW - yFwd_CCW) (mm/rad). */
        public double creepCxMmPerRad = 0.0;

        /** Diagnosed body-frame lateral creep per radian of spin 0.5 * (xStr_CCW - xStr_CW) (mm/rad). */
        public double creepCyMmPerRad = 0.0;

        /** Absolute spread |xStr_CCW - xStr_CW| between CCW and CW strafe pod estimates (mm). */
        public double xStrafeSpreadMm = 0.0;

        /** Absolute spread |yFwd_CCW - yFwd_CW| between CCW and CW forward pod estimates (mm). */
        public double yFwdSpreadMm = 0.0;

        /** Maximum directional offset spread max(xStrafeSpreadMm, yFwdSpreadMm) (mm). */
        public double maxDirectionSpreadMm = 0.0;

        /** Mean circle-fit RMS residual across CCW and CW runs (mm). */
        public double meanRmsResidualMm = 0.0;

        /** True if both CCW and CW fits passed and directional offset spread <= 3.0 mm. */
        public boolean passed = false;
    }

    /** Maximum pre-allocated trajectory samples per spin direction (auto-decimates 2x at 2048). */
    public static final int MAX_SAMPLES = 2048;

    /** Minimum required samples for 6-parameter circle-fit validity. */
    public static final int MIN_SAMPLES = 32;

    /** Minimum required rotation per spin direction (2.5 full revolutions in radians). */
    public static final double MIN_TURNS_RAD = 2.5 * 2.0 * Math.PI;

    /** Maximum allowed robust 2D circle-fit RMS residual in millimeters. */
    public static final double MAX_RMS_MM = 1.5;

    /** Default maximum allowed CCW vs. CW directional offset spread in millimeters. */
    public static final double MAX_BIDIRECTIONAL_SPREAD_MM = 3.0;

    /** Rayleigh median-to-2D-RMS conversion factor sqrt(2) / sqrt(2 * ln(2)) = 1 / sqrt(ln 2). */
    private static final double RAYLEIGH_MEDIAN_TO_2D_RMS = 1.2011224087864498;

    private final double[] tBuf = new double[MAX_SAMPLES];
    private final double[] thBuf = new double[MAX_SAMPLES];
    private final double[] pxBuf = new double[MAX_SAMPLES];
    private final double[] pyBuf = new double[MAX_SAMPLES];
    private final double[] residBuf = new double[MAX_SAMPLES];
    private final double[] quickSelectBuf = new double[MAX_SAMPLES];

    private final double[][] ata = new double[6][6];
    private final double[][] workA = new double[6][6];
    private final double[] atb = new double[6];
    private final double[] workB = new double[6];
    private final double[] sol = new double[6];
    private final double[] scratchRow = new double[6];

    private int n = 0;
    private double curX = 0.0;
    private double curY = 0.0;
    private double prevTh = 0.0;
    private double startTh = 0.0;
    private boolean seeded = false;

    private double maxBidirectionalSpreadMm = MAX_BIDIRECTIONAL_SPREAD_MM;

    private final SpinFitResult out = new SpinFitResult();
    private final SpinFitResult latchedCcw = new SpinFitResult();
    private final SpinFitResult latchedCw = new SpinFitResult();
    private boolean hasLatchedCcw = false;
    private boolean hasLatchedCw = false;
    private final BidirectionalSpinResult biOut = new BidirectionalSpinResult();

    /** Constructs a pre-allocated zero-allocation drift-compensated spin solver. */
    public DriftCompensatedSpinSolver() {
    }

    /**
     * Resets the active single-direction spin integration buffer while preserving any
     * previously latched CCW or CW result for subsequent bidirectional combination.
     */
    public void reset() {
        n = 0;
        curX = 0.0;
        curY = 0.0;
        prevTh = 0.0;
        startTh = 0.0;
        seeded = false;
        out.passed = false;
        out.sampleCount = 0;
        out.outlierCount = 0;
        out.totalTurnRad = 0.0;
        out.signedTurnRad = 0.0;
    }

    /** Resets the active spin buffer as well as any latched CCW and CW bidirectional runs. */
    public void resetAll() {
        reset();
        hasLatchedCcw = false;
        hasLatchedCw = false;
        latchedCcw.passed = false;
        latchedCw.passed = false;
        biOut.passed = false;
    }

    /**
     * Integrates raw zero-offset pod increments {@code (dsxMm, dsyMm)} via the exact \(SE(2)\)
     * exponential map (using a 4th-order Taylor expansion when {@code |dth| < 1e-5}) and appends
     * the sample, automatically decimating in-place by 2x if {@code MAX_SAMPLES} is reached.
     *
     * @param timeSec             monotonically increasing timestamp in seconds
     * @param unwrappedHeadingRad unwrapped robot heading in radians (+CCW)
     * @param dsxMm               incremental polarity-corrected forward pod travel (mm)
     * @param dsyMm               incremental polarity-corrected strafe pod travel (mm)
     * @return {@code true} if the tick was recorded
     */
    public boolean recordTick(double timeSec, double unwrappedHeadingRad, double dsxMm, double dsyMm) {
        if (!Double.isFinite(timeSec)
                || !Double.isFinite(unwrappedHeadingRad)
                || !Double.isFinite(dsxMm)
                || !Double.isFinite(dsyMm)) {
            return false;
        }
        if (!seeded) {
            startTh = unwrappedHeadingRad;
            prevTh = unwrappedHeadingRad;
            seeded = true;
        }
        double dth = unwrappedHeadingRad - prevTh;
        double s;
        double c;
        if (Math.abs(dth) < 1.0e-5) {
            double d2 = dth * dth;
            s = 1.0 - (d2 / 6.0);
            c = 0.5 * dth - ((dth * d2) / 24.0);
        } else {
            s = Math.sin(dth) / dth;
            c = (1.0 - Math.cos(dth)) / dth;
        }
        double ldx = s * dsxMm - c * dsyMm;
        double ldy = c * dsxMm + s * dsyMm;
        double ch = Math.cos(prevTh);
        double sh = Math.sin(prevTh);
        curX += ldx * ch - ldy * sh;
        curY += ldx * sh + ldy * ch;
        prevTh = unwrappedHeadingRad;

        if (n >= MAX_SAMPLES) {
            int j = 0;
            for (int i = 0; i < n; i += 2) {
                tBuf[j] = tBuf[i];
                thBuf[j] = thBuf[i];
                pxBuf[j] = pxBuf[i];
                pyBuf[j] = pyBuf[i];
                j++;
            }
            n = j;
        }
        tBuf[n] = timeSec;
        thBuf[n] = unwrappedHeadingRad;
        pxBuf[n] = curX;
        pyBuf[n] = curY;
        n++;
        return true;
    }

    /**
     * Solves the 6-parameter {@code [c0x, c0y, vdx, vdy, xStrafe, yFwd]} circle-fit regression
     * using Ordinary Least Squares initialization followed by Huber IRLS outlier rejection.
     *
     * @return pre-allocated {@link SpinFitResult}
     */
    public SpinFitResult solve() {
        out.sampleCount = n;
        out.signedTurnRad = seeded ? (prevTh - startTh) : 0.0;
        out.totalTurnRad = Math.abs(out.signedTurnRad);
        if (n < MIN_SAMPLES || out.totalTurnRad < MIN_TURNS_RAD) {
            out.passed = false;
            return out;
        }

        double t0 = tBuf[0];
        double huberDelta = Double.POSITIVE_INFINITY;
        double robustRms = 0.0;

        for (int pass = 0; pass < 4; pass++) {
            zeroNormalEqs();
            for (int i = 0; i < n; i++) {
                double dt = tBuf[i] - t0;
                double ct = Math.cos(thBuf[i]);
                double st = Math.sin(thBuf[i]);
                double w = 1.0;
                if (pass > 0) {
                    double r = residBuf[i];
                    if (r > 4.0 * huberDelta) {
                        double ratio = huberDelta / r;
                        w = ratio * ratio;
                    } else if (r > huberDelta) {
                        w = huberDelta / r;
                    }
                }
                accumulateRow(1.0, 0.0, dt, 0.0, ct, -st, pxBuf[i], w);
                accumulateRow(0.0, 1.0, 0.0, dt, st, ct, pyBuf[i], w);
            }

            if (!solveLinear6x6()) {
                out.passed = false;
                return out;
            }

            for (int i = 0; i < n; i++) {
                double dt = tBuf[i] - t0;
                double ct = Math.cos(thBuf[i]);
                double st = Math.sin(thBuf[i]);
                double ex = pxBuf[i] - (sol[0] + sol[2] * dt + sol[4] * ct - sol[5] * st);
                double ey = pyBuf[i] - (sol[1] + sol[3] * dt + sol[4] * st + sol[5] * ct);
                double r = Math.hypot(ex, ey);
                residBuf[i] = r;
                quickSelectBuf[i] = r;
            }
            double medianR = selectMedian(quickSelectBuf, n);
            robustRms = RAYLEIGH_MEDIAN_TO_2D_RMS * medianR;
            huberDelta = Math.max(0.75, 2.2 * robustRms);
        }

        double rawSse = 0.0;
        double inlierSse = 0.0;
        int inlierCount = 0;
        int outliers = 0;
        double inlierGate = Math.max(1.5, 3.5 * robustRms);
        for (int i = 0; i < n; i++) {
            double r = residBuf[i];
            double r2 = r * r;
            rawSse += r2;
            if (r <= inlierGate) {
                inlierSse += r2;
                inlierCount++;
            } else {
                outliers++;
            }
        }

        double rawRms = Math.sqrt(rawSse / n);
        double effectiveRms = (inlierCount >= (int) (0.80 * n) && inlierCount > 0)
                ? Math.sqrt(inlierSse / inlierCount)
                : rawRms;

        out.c0xMm = sol[0];
        out.c0yMm = sol[1];
        out.driftVxMmPerSec = sol[2];
        out.driftVyMmPerSec = sol[3];
        out.xStrafeMm = sol[4];
        out.yFwdMm = sol[5];
        out.rawRmsResidualMm = rawRms;
        out.rmsResidualMm = effectiveRms;
        out.outlierCount = outliers;
        out.passed = (effectiveRms <= MAX_RMS_MM);
        return out;
    }

    /**
     * Solves the active spin buffer and latches it as the CCW (+Z) spin result.
     *
     * @return {@code true} if the fit passed and had positive CCW rotation
     */
    public boolean latchCurrentAsCcw() {
        SpinFitResult res = solve();
        if (!res.passed || res.signedTurnRad <= 0.0) {
            return false;
        }
        latchedCcw.copyFrom(res);
        hasLatchedCcw = true;
        return true;
    }

    /**
     * Solves the active spin buffer and latches it as the CW (-Z) spin result.
     *
     * @return {@code true} if the fit passed and had negative CW rotation
     */
    public boolean latchCurrentAsCw() {
        SpinFitResult res = solve();
        if (!res.passed || res.signedTurnRad >= 0.0) {
            return false;
        }
        latchedCw.copyFrom(res);
        hasLatchedCw = true;
        return true;
    }

    /**
     * Combines the previously latched CCW and CW spin fits to cancel even-symmetry body creep.
     *
     * @return pre-allocated {@link BidirectionalSpinResult}
     */
    public BidirectionalSpinResult solveBidirectional() {
        if (!hasLatchedCcw || !hasLatchedCw) {
            biOut.passed = false;
            return biOut;
        }
        return combineBidirectional(latchedCcw, latchedCw);
    }

    /**
     * Combines a solved CCW spin fit and a solved CW spin fit to recover creep-canceled
     * \(O_{\text{rot}}\) pod offsets {@code (xStrafeRotMm, yFwdRotMm)} and drivetrain creep
     * rates {@code (creepCxMmPerRad, creepCyMmPerRad)}.
     *
     * @param ccw solved counter-clockwise (+Z) {@link SpinFitResult}
     * @param cw  solved clockwise (-Z) {@link SpinFitResult}
     * @return pre-allocated {@link BidirectionalSpinResult}
     */
    public BidirectionalSpinResult combineBidirectional(SpinFitResult ccw, SpinFitResult cw) {
        if (ccw == null || cw == null || !ccw.passed || !cw.passed) {
            biOut.passed = false;
            return biOut;
        }
        if ((ccw.signedTurnRad != 0.0 || cw.signedTurnRad != 0.0)
                && (ccw.signedTurnRad <= 0.0 || cw.signedTurnRad >= 0.0)) {
            biOut.passed = false;
            return biOut;
        }

        biOut.xStrafeRotMm = 0.5 * (ccw.xStrafeMm + cw.xStrafeMm);
        biOut.yFwdRotMm = 0.5 * (ccw.yFwdMm + cw.yFwdMm);
        biOut.creepCxMmPerRad = 0.5 * (cw.yFwdMm - ccw.yFwdMm);
        biOut.creepCyMmPerRad = 0.5 * (ccw.xStrafeMm - cw.xStrafeMm);
        biOut.xStrafeSpreadMm = Math.abs(ccw.xStrafeMm - cw.xStrafeMm);
        biOut.yFwdSpreadMm = Math.abs(ccw.yFwdMm - cw.yFwdMm);
        biOut.maxDirectionSpreadMm = Math.max(biOut.xStrafeSpreadMm, biOut.yFwdSpreadMm);
        biOut.meanRmsResidualMm = 0.5 * (ccw.rmsResidualMm + cw.rmsResidualMm);
        biOut.passed = biOut.maxDirectionSpreadMm <= maxBidirectionalSpreadMm;
        return biOut;
    }

    private void zeroNormalEqs() {
        for (int r = 0; r < 6; r++) {
            atb[r] = 0.0;
            for (int c = 0; c < 6; c++) {
                ata[r][c] = 0.0;
            }
        }
    }

    private void accumulateRow(
            double a0,
            double a1,
            double a2,
            double a3,
            double a4,
            double a5,
            double y,
            double w) {
        scratchRow[0] = a0;
        scratchRow[1] = a1;
        scratchRow[2] = a2;
        scratchRow[3] = a3;
        scratchRow[4] = a4;
        scratchRow[5] = a5;
        for (int r = 0; r < 6; r++) {
            double wr = w * scratchRow[r];
            atb[r] += wr * y;
            for (int c = r; c < 6; c++) {
                ata[r][c] += wr * scratchRow[c];
            }
        }
    }

    private boolean solveLinear6x6() {
        for (int r = 0; r < 6; r++) {
            workB[r] = atb[r];
            for (int c = 0; c < 6; c++) {
                workA[r][c] = (c < r) ? ata[c][r] : ata[r][c];
            }
        }

        for (int k = 0; k < 6; k++) {
            int piv = k;
            double maxV = Math.abs(workA[k][k]);
            for (int r = k + 1; r < 6; r++) {
                double v = Math.abs(workA[r][k]);
                if (v > maxV) {
                    maxV = v;
                    piv = r;
                }
            }
            if (maxV < 1.0e-12) {
                return false;
            }
            if (piv != k) {
                for (int c = k; c < 6; c++) {
                    double tmp = workA[k][c];
                    workA[k][c] = workA[piv][c];
                    workA[piv][c] = tmp;
                }
                double tb = workB[k];
                workB[k] = workB[piv];
                workB[piv] = tb;
            }
            double invDiag = 1.0 / workA[k][k];
            for (int r = k + 1; r < 6; r++) {
                double f = workA[r][k] * invDiag;
                for (int c = k + 1; c < 6; c++) {
                    workA[r][c] -= f * workA[k][c];
                }
                workA[r][k] = 0.0;
                workB[r] -= f * workB[k];
            }
        }

        for (int r = 5; r >= 0; r--) {
            double s = workB[r];
            for (int c = r + 1; c < 6; c++) {
                s -= workA[r][c] * sol[c];
            }
            sol[r] = s / workA[r][r];
        }
        return true;
    }

    private static double selectMedian(double[] arr, int len) {
        if (len <= 0) {
            return 0.0;
        }
        int k = len >> 1;
        int left = 0;
        int right = len - 1;
        while (left < right) {
            int mid = (left + right) >>> 1;
            double pivot = arr[mid];
            arr[mid] = arr[right];
            arr[right] = pivot;
            int store = left;
            for (int i = left; i < right; i++) {
                if (arr[i] < pivot) {
                    double tmp = arr[store];
                    arr[store] = arr[i];
                    arr[i] = tmp;
                    store++;
                }
            }
            arr[right] = arr[store];
            arr[store] = pivot;
            if (store == k) {
                break;
            } else if (store < k) {
                left = store + 1;
            } else {
                right = store - 1;
            }
        }
        return arr[k];
    }

    public void setMaxBidirectionalSpreadMm(double maxSpreadMm) {
        if (Double.isFinite(maxSpreadMm) && maxSpreadMm > 0.0) {
            this.maxBidirectionalSpreadMm = maxSpreadMm;
        }
    }

    public double getMaxBidirectionalSpreadMm() {
        return maxBidirectionalSpreadMm;
    }

    public SpinFitResult getSingleDirectionResult() {
        return out;
    }

    public SpinFitResult getLatchedCcwResult() {
        return latchedCcw;
    }

    public SpinFitResult getLatchedCwResult() {
        return latchedCw;
    }

    public BidirectionalSpinResult getBidirectionalResult() {
        return biOut;
    }

    public int getSampleCount() {
        return n;
    }
}
