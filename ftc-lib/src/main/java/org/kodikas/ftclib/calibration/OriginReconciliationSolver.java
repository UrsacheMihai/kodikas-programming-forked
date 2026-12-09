package org.kodikas.ftclib.calibration;

import org.kodikas.ftclib.math.MathUtil;

/**
 * Pure-JVM movement-center origin reconciliation solver shifting dead-wheel pod offsets from the
 * dynamic mecanum spin center \(O_{\text{rot}}\) into the geometric chassis bumper center
 * \(O_{\text{geom}}\) (Stage 4 of the metrology order-of-operations pipeline).
 *
 * <p>When dead-wheel spin calibration solves pod offsets about \(O_{\text{rot}}\) while autonomous
 * start poses, collision envelopes, and vision measurements are referenced to \(O_{\text{geom}}\),
 * an unmeasured body-fixed shift \(\mathbf{r}_{\text{geom}\to\text{rot}} = (\Delta x_{\text{cor}},
 * \Delta y_{\text{cor}})^T\) induces a heading-dependent field position error
 * \(\mathbf{e}_{\text{geom}}(\theta) = (R(\theta) - R(\theta_0))\mathbf{r}_{\text{geom}\to\text{rot}}\)
 * (doubling to \(2\|\mathbf{r}_{\text{geom}\to\text{rot}}\|\) at a \(180^\circ\) turn).</p>
 *
 * <p>Provides two zero-allocation reconciliation methods:</p>
 * <ol>
 *   <li><b>Method A (4-Heading Corner-Wall Datum Solver)</b>:
 *       Exploits the isotropic normal matrix \(\sum 2(1 - \cos(\theta_k - \theta_0)) I_2\)
 *       (\(\kappa = 1.000\) at four cardinal headings) with a return-to-\(\theta_0\) closure
 *       gate (\(\le 4.0\text{ mm}\)).</li>
 *   <li><b>Method B (Stationary Fiducial Circle-Fit Alternative)</b>:
 *       Solves the exact 4-parameter linear least-squares circle model
 *       \(\mathbf{p}_{\text{odom},k} - \mathbf{p}_{\text{vis},k} = \mathbf{c}_0 +
 *       R(\theta_k)\mathbf{r}_{\text{geom}\to\text{rot}}\) across a \(\ge 60^\circ\) heading
 *       spread when no rigid field corner is available.</li>
 * </ol>
 */
public final class OriginReconciliationSolver {

    /** Pre-allocated origin reconciliation result structure. */
    public static final class Result {
        /** Solved longitudinal (+X forward) shift from O_geom to O_rot in body NWU (mm). */
        public double dxCorMm = 0.0;

        /** Solved lateral (+Y left) shift from O_geom to O_rot in body NWU (mm). */
        public double dyCorMm = 0.0;

        /** Reconciled forward pod lateral (+Y left) offset referenced directly to O_geom (mm). */
        public double yFwdGeomMm = 0.0;

        /** Reconciled strafe pod longitudinal (+X forward) offset referenced directly to O_geom (mm). */
        public double xStrGeomMm = 0.0;

        /** Solved nuisance translation offset X for Method B fiducial circle-fit (mm). */
        public double c0xMm = 0.0;

        /** Solved nuisance translation offset Y for Method B fiducial circle-fit (mm). */
        public double c0yMm = 0.0;

        /** Root-mean-square 2D fit residual across recorded poses (mm). */
        public double rmsResidualMm = 0.0;

        /** Return-to-initial-heading closure discrepancy norm for Method A (mm). */
        public double closureErrorMm = 0.0;

        /** Isotropic normal-matrix scalar weight (sum of 2*(1 - cos(dtheta)) for Method A). */
        public double observabilityScore = 0.0;

        /** Spectral 2-norm condition number of the normal equations (1.000 for Method A). */
        public double conditionNumber = 1.0;

        /** Circular heading span covered by Method B fiducial spin samples (radians). */
        public double headingSpreadRad = 0.0;

        /** True if observability, RMS residual, closure, and physical CoR bounds all passed. */
        public boolean passed = false;
    }

    /** Maximum pre-allocated corner-wall datum stops for Method A. */
    public static final int MAX_POSES = 16;

    /** Maximum pre-allocated vision-anchored spin samples for Method B (auto-decimates 2x). */
    public static final int MAX_FIDUCIAL_SAMPLES = 512;

    /** Minimum required samples for Method B stationary fiducial circle-fit. */
    public static final int MIN_FIDUCIAL_SAMPLES = 8;

    /** Minimum observability score sum 2*(1 - cos(theta_k - theta_0)) for Method A. */
    public static final double MIN_OBSERVABILITY_SCORE = 3.5;

    /** Maximum allowed return-to-datum closure drift for Method A (4.0 mm). */
    public static final double MAX_CLOSURE_ERROR_MM = 4.0;

    /** Maximum allowed 2D fit RMS residual for Method A corner stops (3.0 mm). */
    public static final double MAX_RMS_RESIDUAL_MM = 3.0;

    /** Default maximum allowed 2D fit RMS residual for Method B vision circle-fit (12.0 mm). */
    public static final double MAX_FIDUCIAL_RMS_RESIDUAL_MM = 12.0;

    /** Maximum physically plausible ||r_{geom->rot}|| CoR shift magnitude (60.0 mm). */
    public static final double MAX_PHYSICAL_COR_SHIFT_MM = 60.0;

    /** Minimum circular heading spread required for Method B fiducial circle-fit (60.0 deg). */
    public static final double MIN_FIDUCIAL_HEADING_SPREAD_RAD = Math.toRadians(60.0);

    private final double[] dX = new double[MAX_POSES];
    private final double[] dY = new double[MAX_POSES];
    private final double[] theta = new double[MAX_POSES];
    private int count = 0;
    private double theta0 = 0.0;
    private double closureErrMm = 0.0;
    private boolean hasClosure = false;

    private final double[] fidTheta = new double[MAX_FIDUCIAL_SAMPLES];
    private final double[] fidDiffX = new double[MAX_FIDUCIAL_SAMPLES];
    private final double[] fidDiffY = new double[MAX_FIDUCIAL_SAMPLES];
    private final double[] scratchAngles = new double[MAX_FIDUCIAL_SAMPLES];
    private int fidCount = 0;
    private double maxFiducialRmsMm = MAX_FIDUCIAL_RMS_RESIDUAL_MM;

    private final Result result = new Result();

    /** Constructs a pre-allocated zero-allocation origin reconciliation solver. */
    public OriginReconciliationSolver() {
    }

    /** Resets both Method A corner datum state (at {@code theta0 = 0}) and Method B buffers. */
    public void reset() {
        reset(0.0);
        resetFiducialCircleFit();
    }

    /**
     * Resets Method A corner-wall datum buffers and latches the initial reference heading
     * \(\theta_0\) at which odometry was seeded to \(\mathbf{p}_{\text{geom,true}}(\theta_0)\).
     *
     * @param initialThetaRad initial reference heading \(\theta_0\) in radians
     */
    public void reset(double initialThetaRad) {
        count = 0;
        theta0 = Double.isFinite(initialThetaRad) ? initialThetaRad : 0.0;
        closureErrMm = 0.0;
        hasClosure = false;
        result.passed = false;
    }

    /**
     * Records a Method A corner-wall datum stop at {@code headingRad}, storing the discrepancy
     * \(\mathbf{d}_k = \mathbf{p}_{\text{odom}} - \mathbf{p}_{\text{geom,true}}\) in millimeters.
     *
     * @param headingRad      measured robot heading at the corner stop (radians)
     * @param odomXmm         odometry-reported X position using O_rot offsets (mm)
     * @param odomYmm         odometry-reported Y position using O_rot offsets (mm)
     * @param trueGeomXmm     known ground-truth O_geom X coordinate in the corner (mm)
     * @param trueGeomYmm     known ground-truth O_geom Y coordinate in the corner (mm)
     * @param isClosureReturn {@code true} if this stop is the final return-to-\(\theta_0\) closure check
     * @return {@code true} if the stop was recorded
     */
    public boolean recordCornerStop(
            double headingRad,
            double odomXmm,
            double odomYmm,
            double trueGeomXmm,
            double trueGeomYmm,
            boolean isClosureReturn) {
        if (!Double.isFinite(headingRad)
                || !Double.isFinite(odomXmm)
                || !Double.isFinite(odomYmm)
                || !Double.isFinite(trueGeomXmm)
                || !Double.isFinite(trueGeomYmm)) {
            return false;
        }
        double ex = odomXmm - trueGeomXmm;
        double ey = odomYmm - trueGeomYmm;
        if (isClosureReturn) {
            closureErrMm = Math.hypot(ex, ey);
            hasClosure = true;
            return true;
        }
        if (count >= MAX_POSES) {
            return false;
        }
        theta[count] = headingRad;
        dX[count] = ex;
        dY[count] = ey;
        count++;
        return true;
    }

    /**
     * Solves Method A for \(\mathbf{r}_{\text{geom}\to\text{rot}} = (\Delta x_{\text{cor}},
     * \Delta y_{\text{cor}})^T\) and shifts the \(O_{\text{rot}}\) pod offsets directly into
     * \(O_{\text{geom}}\).
     *
     * @param yFwdRotMm lateral (+Y left) offset of forward pod relative to O_rot (mm)
     * @param xStrRotMm longitudinal (+X forward) offset of strafe pod relative to O_rot (mm)
     * @return pre-allocated {@link Result}
     */
    public Result solve(double yFwdRotMm, double xStrRotMm) {
        if (!Double.isFinite(yFwdRotMm) || !Double.isFinite(xStrRotMm)) {
            result.passed = false;
            return result;
        }
        double c0 = Math.cos(theta0);
        double s0 = Math.sin(theta0);
        double denom = 0.0;
        double rhsX = 0.0;
        double rhsY = 0.0;
        for (int i = 0; i < count; i++) {
            double a00 = Math.cos(theta[i]) - c0;
            double a01 = -(Math.sin(theta[i]) - s0);
            double a10 = Math.sin(theta[i]) - s0;
            double a11 = a00;
            denom += a00 * a00 + a10 * a10;
            rhsX += a00 * dX[i] + a10 * dY[i];
            rhsY += a01 * dX[i] + a11 * dY[i];
        }

        result.observabilityScore = denom;
        result.conditionNumber = 1.0;
        result.c0xMm = 0.0;
        result.c0yMm = 0.0;
        if (count < 1 || denom < MIN_OBSERVABILITY_SCORE) {
            result.passed = false;
            return result;
        }

        double dx = rhsX / denom;
        double dy = rhsY / denom;
        double sse = 0.0;
        for (int i = 0; i < count; i++) {
            double a00 = Math.cos(theta[i]) - c0;
            double a01 = -(Math.sin(theta[i]) - s0);
            double predX = a00 * dx + a01 * dy;
            double predY = -a01 * dx + a00 * dy;
            double rx = dX[i] - predX;
            double ry = dY[i] - predY;
            sse += rx * rx + ry * ry;
        }

        result.dxCorMm = dx;
        result.dyCorMm = dy;
        result.yFwdGeomMm = yFwdRotMm + dy;
        result.xStrGeomMm = xStrRotMm + dx;
        result.rmsResidualMm = Math.sqrt(sse / count);
        result.closureErrorMm = closureErrMm;
        result.passed = (result.rmsResidualMm <= MAX_RMS_RESIDUAL_MM)
                && (!hasClosure || closureErrMm <= MAX_CLOSURE_ERROR_MM)
                && (Math.hypot(dx, dy) <= MAX_PHYSICAL_COR_SHIFT_MM);
        return result;
    }

    /** Resets Method B stationary fiducial circle-fit sample buffers. */
    public void resetFiducialCircleFit() {
        fidCount = 0;
        result.passed = false;
    }

    /**
     * Records a Method B vision-anchored spin sample pairing \(O_{\text{rot}}\) odometry pose
     * {@code (odomXmm, odomYmm)} against vision-derived \(O_{\text{geom}}\) pose
     * {@code (visionGeomXmm, visionGeomYmm)} at {@code headingRad}.
     *
     * @param headingRad    measured robot heading in radians
     * @param odomXmm       odometry-reported X position using O_rot offsets (mm)
     * @param odomYmm       odometry-reported Y position using O_rot offsets (mm)
     * @param visionGeomXmm vision-derived O_geom field X position (mm)
     * @param visionGeomYmm vision-derived O_geom field Y position (mm)
     * @return {@code true} if the sample was recorded
     */
    public boolean recordFiducialSpinSample(
            double headingRad,
            double odomXmm,
            double odomYmm,
            double visionGeomXmm,
            double visionGeomYmm) {
        if (!Double.isFinite(headingRad)
                || !Double.isFinite(odomXmm)
                || !Double.isFinite(odomYmm)
                || !Double.isFinite(visionGeomXmm)
                || !Double.isFinite(visionGeomYmm)) {
            return false;
        }
        if (fidCount >= MAX_FIDUCIAL_SAMPLES) {
            int j = 0;
            for (int i = 0; i < fidCount; i += 2) {
                fidTheta[j] = fidTheta[i];
                fidDiffX[j] = fidDiffX[i];
                fidDiffY[j] = fidDiffY[i];
                j++;
            }
            fidCount = j;
        }
        fidTheta[fidCount] = headingRad;
        fidDiffX[fidCount] = odomXmm - visionGeomXmm;
        fidDiffY[fidCount] = odomYmm - visionGeomYmm;
        fidCount++;
        return true;
    }

    /**
     * Solves Method B exact 4-parameter linear least squares
     * \(\mathbf{p}_{\text{odom},k} - \mathbf{p}_{\text{vis},k} = \mathbf{c}_0 +
     * R(\theta_k)\mathbf{r}_{\text{geom}\to\text{rot}}\) via exact centered Schur-complement
     * reduction across a \(\ge 60^\circ\) heading spread.
     *
     * @param yFwdRotMm lateral (+Y left) offset of forward pod relative to O_rot (mm)
     * @param xStrRotMm longitudinal (+X forward) offset of strafe pod relative to O_rot (mm)
     * @return pre-allocated {@link Result}
     */
    public Result solveFiducialCircleFit(double yFwdRotMm, double xStrRotMm) {
        if (!Double.isFinite(yFwdRotMm) || !Double.isFinite(xStrRotMm)
                || fidCount < MIN_FIDUCIAL_SAMPLES) {
            result.passed = false;
            return result;
        }

        double spreadRad = computeCircularArcSpanRad();
        result.headingSpreadRad = spreadRad;

        double sumC = 0.0;
        double sumS = 0.0;
        double sumQx = 0.0;
        double sumQy = 0.0;
        for (int i = 0; i < fidCount; i++) {
            sumC += Math.cos(fidTheta[i]);
            sumS += Math.sin(fidTheta[i]);
            sumQx += fidDiffX[i];
            sumQy += fidDiffY[i];
        }
        double meanC = sumC / fidCount;
        double meanS = sumS / fidCount;
        double meanQx = sumQx / fidCount;
        double meanQy = sumQy / fidCount;

        double denom = 0.0;
        double rhsX = 0.0;
        double rhsY = 0.0;
        for (int i = 0; i < fidCount; i++) {
            double u = Math.cos(fidTheta[i]) - meanC;
            double v = Math.sin(fidTheta[i]) - meanS;
            double qx = fidDiffX[i] - meanQx;
            double qy = fidDiffY[i] - meanQy;
            denom += u * u + v * v;
            rhsX += u * qx + v * qy;
            rhsY += -v * qx + u * qy;
        }

        double rMean = Math.hypot(meanC, meanS);
        result.observabilityScore = denom;
        result.conditionNumber = (1.0 + rMean) / Math.max(1.0e-9, 1.0 - rMean);
        if (spreadRad < MIN_FIDUCIAL_HEADING_SPREAD_RAD || denom < 1.0e-3) {
            result.passed = false;
            return result;
        }

        double dx = rhsX / denom;
        double dy = rhsY / denom;
        double c0x = meanQx - (meanC * dx - meanS * dy);
        double c0y = meanQy - (meanS * dx + meanC * dy);

        double sse = 0.0;
        for (int i = 0; i < fidCount; i++) {
            double ct = Math.cos(fidTheta[i]);
            double st = Math.sin(fidTheta[i]);
            double predX = c0x + ct * dx - st * dy;
            double predY = c0y + st * dx + ct * dy;
            double rx = fidDiffX[i] - predX;
            double ry = fidDiffY[i] - predY;
            sse += rx * rx + ry * ry;
        }

        result.dxCorMm = dx;
        result.dyCorMm = dy;
        result.c0xMm = c0x;
        result.c0yMm = c0y;
        result.yFwdGeomMm = yFwdRotMm + dy;
        result.xStrGeomMm = xStrRotMm + dx;
        result.rmsResidualMm = Math.sqrt(sse / fidCount);
        result.closureErrorMm = 0.0;
        result.passed = (result.rmsResidualMm <= maxFiducialRmsMm)
                && (Math.hypot(dx, dy) <= MAX_PHYSICAL_COR_SHIFT_MM);
        return result;
    }

    private double computeCircularArcSpanRad() {
        if (fidCount <= 1) {
            return 0.0;
        }
        for (int i = 0; i < fidCount; i++) {
            scratchAngles[i] = MathUtil.wrapAngleRad(fidTheta[i]);
        }
        for (int i = 1; i < fidCount; i++) {
            double key = scratchAngles[i];
            int j = i - 1;
            while (j >= 0 && scratchAngles[j] > key) {
                scratchAngles[j + 1] = scratchAngles[j];
                j--;
            }
            scratchAngles[j + 1] = key;
        }
        double maxGap = (scratchAngles[0] + 2.0 * Math.PI) - scratchAngles[fidCount - 1];
        for (int i = 1; i < fidCount; i++) {
            double gap = scratchAngles[i] - scratchAngles[i - 1];
            if (gap > maxGap) {
                maxGap = gap;
            }
        }
        return MathUtil.clamp(2.0 * Math.PI - maxGap, 0.0, 2.0 * Math.PI);
    }

    public void setMaxFiducialRmsResidualMm(double maxRmsMm) {
        if (Double.isFinite(maxRmsMm) && maxRmsMm > 0.1) {
            this.maxFiducialRmsMm = maxRmsMm;
        }
    }

    public double getMaxFiducialRmsResidualMm() {
        return maxFiducialRmsMm;
    }

    public Result getResult() {
        return result;
    }

    public int getCornerStopCount() {
        return count;
    }

    public int getFiducialSampleCount() {
        return fidCount;
    }
}
