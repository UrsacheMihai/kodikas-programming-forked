package org.kodikas.ftclib.calibration;

/**
 * Pure-JVM multi-pitch kinematic-arc camera extrinsic and tilt-servo curve solver.
 *
 * <p>Models the tilting camera optical nodal point \(O_{\text{cam}}(\theta_p)\) rotating on a
 * rigid bracket lever arm \(\mathbf{l} = (l_x, l_y, l_z)^T\) about a pitch hinge axis at
 * \((x_h, y_h, z_h)^T\) parallel to the robot {@code +Y} axis in the right-handed NWU frame,
 * where \(+\theta_p\) pitches the optical axis upward above horizontal:</p>
 * \[
 *   x_{\text{cam}}(\theta_p) = x_h + l_x \cos\theta_p - l_z \sin\theta_p,
 *   \qquad
 *   y_{\text{cam}} = y_h + l_y,
 *   \qquad
 *   z_{\text{cam}}(\theta_p) = z_h + l_x \sin\theta_p + l_z \cos\theta_p.
 * \]
 *
 * <p>From multi-pitch 3D fiducial observations captured in camera optical space
 * {@code (+Right, +Down, +Forward)} against known robot-frame tags (vertical perimeter wall tags
 * or inclined elevated tags with known inward-normal pitch \(\theta_{\text{tag}}\)), performs:</p>
 * <ol>
 *   <li>Automated fiducial-size scale ratio sanity check against the nominal camera forward
 *       offset,</li>
 *   <li>Ordinary Least Squares (OLS) linear fit of optical pitch
 *       \(\theta_p(u) = \theta_0 + k_p (u - u_0)\) relative to the configured safe anchor PWM
 *       \(u_0\),</li>
 *   <li>Joint \(4 \times 4\) linear least-squares recovery of \((x_h, z_h, l_x, l_z)\) when
 *       enabled and well-conditioned (at least 3 observations spanning
 *       \(\Delta\theta_p \ge 35^\circ\)), with automatic fallback to CAD-constrained lever-arm
 *       averaging when narrow-sweep or singular,</li>
 *   <li>Evaluation of exact mode-specific nodal-point extrinsics and safe-clamped servo PWM
 *       setpoints for both elevated fiducial tracking and downward floor target detection.</li>
 * </ol>
 */
public final class KinematicArcCameraSolver {

    /** Maximum number of pre-allocated multi-pitch fiducial observations. */
    public static final int MAX_OBS = 32;

    /** Minimum required multi-pitch fiducial observations for calibration. */
    public static final int MIN_OBS = 3;

    /** Minimum required coefficient of determination R^2 for pitch-vs-PWM linear regression. */
    public static final double MIN_PITCH_R2 = 0.990;

    /** Maximum allowed fractional deviation of fiducial scale ratio from 1.0 (4%). */
    public static final double MAX_SCALE_RATIO_ERR = 0.04;

    /** Minimum total pitch sweep (35 deg) required to jointly solve the 4-parameter lever arm. */
    public static final double MIN_LEVER_SOLVE_SWEEP_RAD = Math.toRadians(35.0);

    /** Default safe working anchor servo PWM command u_0. */
    public static final double DEFAULT_ANCHOR_PWM = 0.140;

    /** Default CAD longitudinal lever arm l_x from pitch hinge to optical nodal point (meters). */
    public static final double DEFAULT_LEVER_X_M = 0.022;

    /** Default CAD vertical lever arm l_z from pitch hinge to optical nodal point (meters). */
    public static final double DEFAULT_LEVER_Z_M = 0.028;

    private static final double MIN_EXPECTED_DX_M = 0.20;
    private static final double MIN_VARIANCE_EPS = 1.0e-8;
    private static final double MIN_PIVOT_EPS = 1.0e-10;
    private static final double MIN_VALID_ZHINGE_M = 0.05;
    private static final double MAX_VALID_ZHINGE_M = 0.80;

    /** Pre-allocated result structure for kinematic-arc camera calibration. */
    public static final class ArcCameraResult {
        /** Solved pitch hinge forward offset from robot geometric center (+X forward, meters). */
        public double xHingeM = 0.0;

        /** Solved camera optical center lateral offset from robot geometric center (+Y left, meters). */
        public double yCamM = 0.0;

        /** Solved pitch hinge height above carpet (+Z up, meters). */
        public double zHingeM = 0.0;

        /** Solved or CAD-constrained longitudinal lever arm l_x at horizontal datum (meters). */
        public double leverXM = 0.0;

        /** Solved or CAD-constrained vertical lever arm l_z at horizontal datum (meters). */
        public double leverZM = 0.0;

        /** Solved optical pitch angle (radians, +up) at the configured anchor PWM u_0. */
        public double datumPitchRad = 0.0;

        /** Solved optical pitch slope (radians per unit normalized PWM) around anchor PWM u_0. */
        public double pitchSlopeRadPerPwm = 0.0;

        /** Coefficient of determination R^2 of the pitch-vs-PWM linear regression. */
        public double pitchR2 = 0.0;

        /** Evaluated camera optical nodal-point X coordinate at targetTagPitchRad (meters). */
        public double aprilTagXCamM = 0.0;

        /** Evaluated camera optical nodal-point Z coordinate at targetTagPitchRad (meters). */
        public double aprilTagZCamM = 0.0;

        /** Safe-clamped normalized servo PWM setpoint for targetTagPitchRad. */
        public double aprilTagServoPwm = 0.0;

        /** Evaluated camera optical nodal-point X coordinate at targetFloorPitchRad (meters). */
        public double floorXCamM = 0.0;

        /** Evaluated camera optical nodal-point Z coordinate at targetFloorPitchRad (meters). */
        public double floorZCamM = 0.0;

        /** Safe-clamped normalized servo PWM setpoint for targetFloorPitchRad. */
        public double floorServoPwm = 0.0;

        /** Mean fiducial-size scale ratio (measured dx / expected dx); nominal 1.00. */
        public double tagSizeScaleRatio = 0.0;

        /** Observed optical pitch sweep (maxPitch - minPitch) across recorded samples (radians). */
        public double pitchSweepRad = 0.0;

        /** Number of observations used in the solve. */
        public int observationCount = 0;

        /** True if the 4-parameter joint lever-arm solve was active and well-conditioned. */
        public boolean leverArmSolved = false;

        /** True if scale ratio, pitch R^2, and hinge height bounds all passed. */
        public boolean passed = false;

        /**
         * Evaluates the camera optical nodal-point longitudinal offset (+X forward, meters)
         * at a given optical pitch angle.
         *
         * @param pitchRad camera optical pitch angle above horizontal (+up, radians)
         * @return optical nodal-point X coordinate in robot NWU frame (meters)
         */
        public double evaluateXCamM(double pitchRad) {
            return xHingeM + leverXM * Math.cos(pitchRad) - leverZM * Math.sin(pitchRad);
        }

        /**
         * Evaluates the camera optical nodal-point vertical height (+Z up, meters)
         * at a given optical pitch angle.
         *
         * @param pitchRad camera optical pitch angle above horizontal (+up, radians)
         * @return optical nodal-point Z coordinate in robot NWU frame (meters)
         */
        public double evaluateZCamM(double pitchRad) {
            return zHingeM + leverXM * Math.sin(pitchRad) + leverZM * Math.cos(pitchRad);
        }

        /**
         * Evaluates the calibrated camera optical pitch angle (+up, radians) for a normalized
         * servo PWM command relative to {@code anchorPwm}.
         *
         * @param servoPwm  normalized servo PWM command
         * @param anchorPwm reference anchor servo PWM command u_0
         * @return optical pitch angle in radians (+up, -down)
         */
        public double evaluatePitchRad(double servoPwm, double anchorPwm) {
            return datumPitchRad + pitchSlopeRadPerPwm * (servoPwm - anchorPwm);
        }
    }

    private final double[] uDelta = new double[MAX_OBS];
    private final double[] pitchRad = new double[MAX_OBS];
    private final double[] obsCamX = new double[MAX_OBS];
    private final double[] obsCamY = new double[MAX_OBS];
    private final double[] obsCamZ = new double[MAX_OBS];
    private final double[] scaleRatios = new double[MAX_OBS];

    private final double[][] ataScratch = new double[4][4];
    private final double[] atbScratch = new double[4];
    private final double[] solScratch = new double[4];

    private int count = 0;
    private double anchorPwm = DEFAULT_ANCHOR_PWM;
    private double fixedLeverXM = DEFAULT_LEVER_X_M;
    private double fixedLeverZM = DEFAULT_LEVER_Z_M;
    private boolean solveLeverArm = false;
    private final ArcCameraResult res = new ArcCameraResult();

    /** Constructs a pre-allocated zero-allocation kinematic-arc camera solver. */
    public KinematicArcCameraSolver() {
    }

    /**
     * Configures the safe working servo PWM anchor, CAD lever-arm offsets, and whether to attempt
     * the joint 4-parameter lever-arm solve when pitch sweep observability permits.
     *
     * @param anchorPwm     safe working anchor servo PWM command u_0
     * @param cadLeverXM    CAD longitudinal lever arm l_x from hinge to nodal point (meters)
     * @param cadLeverZM    CAD vertical lever arm l_z from hinge to nodal point (meters)
     * @param solveLeverArm {@code true} to solve (l_x, l_z) jointly on wide-sweep datasets
     */
    public void configure(
            double anchorPwm,
            double cadLeverXM,
            double cadLeverZM,
            boolean solveLeverArm) {
        if (!Double.isFinite(anchorPwm)
                || !Double.isFinite(cadLeverXM)
                || !Double.isFinite(cadLeverZM)) {
            return;
        }
        this.anchorPwm = anchorPwm;
        this.fixedLeverXM = cadLeverXM;
        this.fixedLeverZM = cadLeverZM;
        this.solveLeverArm = solveLeverArm;
    }

    /** Resets all recorded observations and clears solve pass/diagnostic state. */
    public void reset() {
        count = 0;
        res.passed = false;
        res.observationCount = 0;
        res.leverArmSolved = false;
        res.pitchR2 = 0.0;
        res.pitchSweepRad = 0.0;
        res.tagSizeScaleRatio = 0.0;
    }

    /** Returns the number of currently recorded observations. */
    public int getObservationCount() {
        return count;
    }

    /** Returns the pre-allocated {@link ArcCameraResult} instance. */
    public ArcCameraResult getResult() {
        return res;
    }

    /** Returns the currently configured anchor servo PWM u_0. */
    public double getAnchorPwm() {
        return anchorPwm;
    }

    /**
     * Records a raw camera-optical-space 3D fiducial observation {@code (camRightM, camDownM, camForwardM)}
     * and PnP relative pitch {@code pnpRelPitchRad} against an AprilTag at known robot-frame
     * coordinates {@code (tagRobotXM, tagRobotYM, tagHeightZM)} whose inward normal is pitched by
     * {@code tagNormalPitchRad} above horizontal.
     *
     * @param servoPwm          commanded camera tilt servo PWM
     * @param tagRobotXM        known longitudinal distance from robot geometric center to tag (+X forward, meters)
     * @param tagRobotYM        known lateral offset from robot geometric center to tag (+Y left, meters)
     * @param tagHeightZM       known vertical height of tag center above floor (+Z up, meters)
     * @param camRightM         tag X coordinate in camera optical space (+right, meters)
     * @param camDownM          tag Y coordinate in camera optical space (+down, meters)
     * @param camForwardM       tag Z coordinate in camera optical space (+forward along optical axis, meters)
     * @param pnpRelPitchRad    measured PnP camera pitch above tag inward normal (+up, radians)
     * @param tagNormalPitchRad reference tag inward-normal pitch above horizontal (radians; 0 for vertical wall)
     * @param nominalXCamM      nominal camera forward offset for fiducial-size scale ratio verification (meters)
     * @return {@code true} if the observation was finite and recorded within {@link #MAX_OBS}
     */
    public boolean recordCameraSpaceObs(
            double servoPwm,
            double tagRobotXM,
            double tagRobotYM,
            double tagHeightZM,
            double camRightM,
            double camDownM,
            double camForwardM,
            double pnpRelPitchRad,
            double tagNormalPitchRad,
            double nominalXCamM) {
        if (count >= MAX_OBS) {
            return false;
        }
        if (!Double.isFinite(servoPwm)
                || !Double.isFinite(tagRobotXM)
                || !Double.isFinite(tagRobotYM)
                || !Double.isFinite(tagHeightZM)
                || !Double.isFinite(camRightM)
                || !Double.isFinite(camDownM)
                || !Double.isFinite(camForwardM)
                || !Double.isFinite(pnpRelPitchRad)
                || !Double.isFinite(tagNormalPitchRad)
                || !Double.isFinite(nominalXCamM)) {
            return false;
        }

        double th = pnpRelPitchRad + tagNormalPitchRad;
        double cp = Math.cos(th);
        double sp = Math.sin(th);
        double dx = camForwardM * cp + camDownM * sp;
        double dy = -camRightM;
        double dz = camForwardM * sp - camDownM * cp;

        double expectedDx = Math.max(MIN_EXPECTED_DX_M, tagRobotXM - nominalXCamM);
        scaleRatios[count] = dx / expectedDx;
        uDelta[count] = servoPwm - anchorPwm;
        pitchRad[count] = th;
        obsCamX[count] = tagRobotXM - dx;
        obsCamY[count] = tagRobotYM - dy;
        obsCamZ[count] = tagHeightZM - dz;
        count++;
        return true;
    }

    /**
     * Solves the pitch-vs-PWM curve, hinge/nodal-point extrinsics (using the joint 4x4 linear
     * least-squares solver when enabled and wide-sweep observable, or CAD-constrained lever-arm
     * averaging otherwise), and mode-specific target camera extrinsics and servo PWMs.
     *
     * @param targetTagPitchRad   desired camera optical pitch for elevated AprilTag mode (+up, radians)
     * @param targetFloorPitchRad desired camera optical pitch for downward floor target mode (+up, radians)
     * @param minSafePwm          minimum safe mechanical servo PWM limit
     * @param maxSafePwm          maximum safe mechanical servo PWM limit
     * @return pre-allocated {@link ArcCameraResult}
     */
    public ArcCameraResult solve(
            double targetTagPitchRad,
            double targetFloorPitchRad,
            double minSafePwm,
            double maxSafePwm) {
        res.observationCount = count;
        res.leverArmSolved = false;

        if (count < MIN_OBS
                || !Double.isFinite(targetTagPitchRad)
                || !Double.isFinite(targetFloorPitchRad)
                || !Double.isFinite(minSafePwm)
                || !Double.isFinite(maxSafePwm)) {
            res.passed = false;
            return res;
        }

        double meanScale = 0.0;
        double sumY = 0.0;
        double minPitch = pitchRad[0];
        double maxPitch = pitchRad[0];
        for (int i = 0; i < count; i++) {
            meanScale += scaleRatios[i];
            sumY += obsCamY[i];
            double th = pitchRad[i];
            if (th < minPitch) {
                minPitch = th;
            }
            if (th > maxPitch) {
                maxPitch = th;
            }
        }
        meanScale /= count;
        double pitchSweepRad = maxPitch - minPitch;
        res.tagSizeScaleRatio = meanScale;
        res.pitchSweepRad = pitchSweepRad;

        if (!Double.isFinite(meanScale) || Math.abs(meanScale - 1.0) > MAX_SCALE_RATIO_ERR) {
            res.passed = false;
            return res;
        }

        // Step 1: Pitch-vs-PWM linear OLS fit on (uDelta, pitchRad)
        double mU = 0.0;
        double mP = 0.0;
        for (int i = 0; i < count; i++) {
            mU += uDelta[i];
            mP += pitchRad[i];
        }
        mU /= count;
        mP /= count;

        double sUU = 0.0;
        double sUP = 0.0;
        double sPP = 0.0;
        for (int i = 0; i < count; i++) {
            double du = uDelta[i] - mU;
            double dp = pitchRad[i] - mP;
            sUU += du * du;
            sUP += du * dp;
            sPP += dp * dp;
        }
        if (sUU < MIN_VARIANCE_EPS || sPP < MIN_VARIANCE_EPS) {
            res.passed = false;
            return res;
        }

        double slope = sUP / sUU;
        double intercept = mP - slope * mU;
        double r2 = Math.min(1.0, (sUP * sUP) / (sUU * sPP));
        if (!Double.isFinite(slope)
                || !Double.isFinite(intercept)
                || !Double.isFinite(r2)
                || Math.abs(slope) < MIN_VARIANCE_EPS) {
            res.passed = false;
            return res;
        }
        res.pitchSlopeRadPerPwm = slope;
        res.datumPitchRad = intercept;
        res.pitchR2 = r2;

        // Step 2: Kinematic-arc nodal-point solve
        double xHinge;
        double zHinge;
        double lx;
        double lz;

        boolean jointSolved = false;
        if (solveLeverArm && pitchSweepRad >= MIN_LEVER_SOLVE_SWEEP_RAD) {
            jointSolved = solveJointArc4x4();
        }

        if (jointSolved) {
            xHinge = solScratch[0];
            zHinge = solScratch[1];
            lx = solScratch[2];
            lz = solScratch[3];
            res.leverArmSolved = true;
        } else {
            lx = fixedLeverXM;
            lz = fixedLeverZM;
            double sumXh = 0.0;
            double sumZh = 0.0;
            for (int i = 0; i < count; i++) {
                double cp = Math.cos(pitchRad[i]);
                double sp = Math.sin(pitchRad[i]);
                sumXh += obsCamX[i] - (lx * cp - lz * sp);
                sumZh += obsCamZ[i] - (lx * sp + lz * cp);
            }
            xHinge = sumXh / count;
            zHinge = sumZh / count;
            res.leverArmSolved = false;
        }

        res.xHingeM = xHinge;
        res.yCamM = sumY / count;
        res.zHingeM = zHinge;
        res.leverXM = lx;
        res.leverZM = lz;

        // Step 3: Export exact mode-specific nodal-point extrinsics and safe-clamped servo PWMs
        res.aprilTagXCamM = res.evaluateXCamM(targetTagPitchRad);
        res.aprilTagZCamM = res.evaluateZCamM(targetTagPitchRad);
        res.floorXCamM = res.evaluateXCamM(targetFloorPitchRad);
        res.floorZCamM = res.evaluateZCamM(targetFloorPitchRad);

        double lo = Math.min(minSafePwm, maxSafePwm);
        double hi = Math.max(minSafePwm, maxSafePwm);
        double uTag = anchorPwm + (targetTagPitchRad - intercept) / slope;
        double uFloor = anchorPwm + (targetFloorPitchRad - intercept) / slope;
        res.aprilTagServoPwm = Math.max(lo, Math.min(hi, uTag));
        res.floorServoPwm = Math.max(lo, Math.min(hi, uFloor));

        // Step 4: Pass criteria
        res.passed = Double.isFinite(res.xHingeM)
                && Double.isFinite(res.yCamM)
                && Double.isFinite(res.zHingeM)
                && Double.isFinite(res.leverXM)
                && Double.isFinite(res.leverZM)
                && Double.isFinite(res.aprilTagServoPwm)
                && Double.isFinite(res.floorServoPwm)
                && (res.pitchR2 >= MIN_PITCH_R2)
                && (res.zHingeM > MIN_VALID_ZHINGE_M && res.zHingeM < MAX_VALID_ZHINGE_M);
        return res;
    }

    private boolean solveJointArc4x4() {
        for (int r = 0; r < 4; r++) {
            atbScratch[r] = 0.0;
            for (int c = 0; c < 4; c++) {
                ataScratch[r][c] = 0.0;
            }
        }

        for (int i = 0; i < count; i++) {
            double cp = Math.cos(pitchRad[i]);
            double sp = Math.sin(pitchRad[i]);
            double ox = obsCamX[i];
            double oz = obsCamZ[i];

            ataScratch[0][0] += 1.0;
            ataScratch[0][2] += cp;
            ataScratch[0][3] -= sp;

            ataScratch[1][1] += 1.0;
            ataScratch[1][2] += sp;
            ataScratch[1][3] += cp;

            ataScratch[2][2] += cp * cp + sp * sp;
            ataScratch[3][3] += sp * sp + cp * cp;

            atbScratch[0] += ox;
            atbScratch[1] += oz;
            atbScratch[2] += cp * ox + sp * oz;
            atbScratch[3] += -sp * ox + cp * oz;
        }

        ataScratch[2][0] = ataScratch[0][2];
        ataScratch[3][0] = ataScratch[0][3];
        ataScratch[2][1] = ataScratch[1][2];
        ataScratch[3][1] = ataScratch[1][3];

        return solve4x4InPlace(ataScratch, atbScratch, solScratch);
    }

    private static boolean solve4x4InPlace(double[][] a, double[] b, double[] outX) {
        for (int k = 0; k < 4; k++) {
            int pivotRow = k;
            double maxAbs = Math.abs(a[k][k]);
            for (int i = k + 1; i < 4; i++) {
                double cand = Math.abs(a[i][k]);
                if (cand > maxAbs) {
                    maxAbs = cand;
                    pivotRow = i;
                }
            }
            if (!Double.isFinite(maxAbs) || maxAbs <= MIN_PIVOT_EPS) {
                return false;
            }
            if (pivotRow != k) {
                for (int j = k; j < 4; j++) {
                    double tmp = a[k][j];
                    a[k][j] = a[pivotRow][j];
                    a[pivotRow][j] = tmp;
                }
                double tmpB = b[k];
                b[k] = b[pivotRow];
                b[pivotRow] = tmpB;
            }
            double pivot = a[k][k];
            for (int i = k + 1; i < 4; i++) {
                double factor = a[i][k] / pivot;
                a[i][k] = 0.0;
                for (int j = k + 1; j < 4; j++) {
                    a[i][j] -= factor * a[k][j];
                }
                b[i] -= factor * b[k];
            }
        }

        for (int i = 3; i >= 0; i--) {
            double sum = b[i];
            for (int j = i + 1; j < 4; j++) {
                sum -= a[i][j] * outX[j];
            }
            double diag = a[i][i];
            if (!Double.isFinite(diag) || Math.abs(diag) <= MIN_PIVOT_EPS) {
                return false;
            }
            double val = sum / diag;
            if (!Double.isFinite(val)) {
                return false;
            }
            outX[i] = val;
        }
        return true;
    }
}
