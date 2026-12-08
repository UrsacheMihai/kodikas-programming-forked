package org.kodikas.ftclib.calibration;

import org.kodikas.ftclib.math.MathUtil;

/**
 * Pure-JVM dead-wheel odometry axis-polarity, EVA foam effective {@code ticksPerMm}, and pod
 * bracket angular skew solver (Stage 2 of the metrology order-of-operations pipeline).
 *
 * <p>Implements:</p>
 * <ol>
 *   <li><b>Guided Axis-Push Polarity &amp; Cable-Swap Fault Detector</b>:
 *       Verifies minimum primary travel ({@code >= 120 mm}), auto-detects encoder polarity signs,
 *       and rejects cross-wired X/Y pod cables ({@code |cross| > 0.50 * |primary|}) or excessive
 *       cross-axis leakage ({@code |cross| >= 0.15 * |primary|}).</li>
 *   <li><b>Bidirectional Multi-Tile Wall-Rail Scale &amp; Skew Identification</b>:
 *       Recovers effective {@code ticksPerMmX}, {@code ticksPerMmY}, and {@code ticksPerMmMean}
 *       (corrected for \(\cos\alpha\) and optional pod lever-arm heading delta), audits push/pull
 *       directional linkage asymmetry ({@code <= 0.30%}) and wall-contact heading excursion
 *       ({@code <= 0.35 deg}), and solves pod angular skew angles \((\alpha_{\text{fwd}}, \alpha_{\text{str}})\).</li>
 *   <li><b>Precomputed \(2 \times 2\) De-Skew Matrix</b>:
 *       Exports \(S_{\text{skew}}^{-1}\) entries {@code (deskewM00, deskewM01, deskewM10, deskewM11)}
 *       and {@code requiresSoftwareDeskew} when scale mismatch exceeds {@code 0.30%} or skew exceeds
 *       {@code 0.30 deg}.</li>
 * </ol>
 */
public final class OdometryScaleAndSkewSolver {

    /** Diagnostic fault classification for axis-push and wall-rail calibration gates. */
    public enum FaultCode {
        /** All calibration gates passed with no faults. */
        NONE,
        /** Axis push or wall run distance did not reach minimum travel threshold. */
        INSUFFICIENT_TRAVEL,
        /** Cross-axis encoder delta exceeded 50% of primary axis, indicating swapped X/Y cables. */
        SWAPPED_POD_CABLES,
        /** Cross-axis encoder delta exceeded 15% of primary axis during guided axis push. */
        EXCESSIVE_CROSS_AXIS_LEAKAGE,
        /** IMU heading excursion exceeded 0.35 deg during wall-rail push (bumper left wall). */
        HEADING_EXCURSION_EXCEEDED,
        /** Missing required bidirectional (+ and -) wall-rail runs on forward or strafe axis. */
        INSUFFICIENT_WALL_RUNS,
        /** Push vs. pull directional scale asymmetry exceeded 0.30% (4-bar stiction or binding). */
        BIDIRECTIONAL_ASYMMETRY_EXCEEDED,
        /** Solved pod bracket angular skew exceeded 1.50 deg (mechanically re-square bracket). */
        EXCESSIVE_SKEW_ANGLE
    }

    /** Pre-allocated calibration result structure. */
    public static final class ScaleAndSkewResult {
        /** Detected forward (+X) pod quadrature direction. */
        public DeadWheelSpinCalibrator.EncoderDirection forwardPodDirection =
                DeadWheelSpinCalibrator.EncoderDirection.FORWARD;

        /** Detected strafe (+Y) pod quadrature direction. */
        public DeadWheelSpinCalibrator.EncoderDirection strafePodDirection =
                DeadWheelSpinCalibrator.EncoderDirection.FORWARD;

        /** Detected forward (+X) pod polarity multiplier (+1.0 or -1.0). */
        public double forwardPolaritySign = 1.0;

        /** Detected strafe (+Y) pod polarity multiplier (+1.0 or -1.0). */
        public double strafePolaritySign = 1.0;

        /** True if forward axis push passed travel and cross-axis gates. */
        public boolean forwardPolarityValid = false;

        /** True if strafe axis push passed travel and cross-axis gates. */
        public boolean strafePolarityValid = false;

        /** True if both forward and strafe axis pushes passed without fault. */
        public boolean polarityValid = false;

        /** Solved forward (+X) pod encoder resolution in ticks per millimeter on foam mat. */
        public double ticksPerMmX = NOMINAL_TICKS_PER_MM;

        /** Solved strafe (+Y) pod encoder resolution in ticks per millimeter on foam mat. */
        public double ticksPerMmY = NOMINAL_TICKS_PER_MM;

        /** Mean encoder resolution 0.5 * (ticksPerMmX + ticksPerMmY) in ticks per millimeter. */
        public double ticksPerMmMean = NOMINAL_TICKS_PER_MM;

        /** Signed forward push/pull directional scale asymmetry (k_+ - k_-) / (k_+ + k_-). */
        public double fwdDirectionalAsymmetry = 0.0;

        /** Signed strafe push/pull directional scale asymmetry (k_+ - k_-) / (k_+ + k_-). */
        public double strDirectionalAsymmetry = 0.0;

        /** Solved forward pod angular skew CCW from +X in radians. */
        public double fwdSkewRad = 0.0;

        /** Solved strafe pod angular skew CCW from +Y in radians. */
        public double strSkewRad = 0.0;

        /** Precomputed inverse skew matrix entry (0, 0): cos(strSkew) / cos(fwdSkew - strSkew). */
        public double deskewM00 = 1.0;

        /** Precomputed inverse skew matrix entry (0, 1): -sin(fwdSkew) / cos(fwdSkew - strSkew). */
        public double deskewM01 = 0.0;

        /** Precomputed inverse skew matrix entry (1, 0): +sin(strSkew) / cos(fwdSkew - strSkew). */
        public double deskewM10 = 0.0;

        /** Precomputed inverse skew matrix entry (1, 1): cos(fwdSkew) / cos(fwdSkew - strSkew). */
        public double deskewM11 = 1.0;

        /**
         * True when |ticksPerMmX - ticksPerMmY| / ticksPerMmMean > 0.003 or
         * max(|fwdSkewRad|, |strSkewRad|) > 0.30 deg, recommending raw-tick software de-skewing.
         */
        public boolean requiresSoftwareDeskew = false;

        /** Active diagnostic fault code ({@link FaultCode#NONE} when valid). */
        public FaultCode faultCode = FaultCode.NONE;

        /** True if bidirectional wall-rail calibration passed all symmetry and skew gates. */
        public boolean passed = false;

        /**
         * Applies the precomputed \(2 \times 2\) de-skew matrix to rotation-compensated pod
         * displacements {@code (corrDsx, corrDsy)} into {@code outDxDy2} with zero allocations.
         *
         * @param corrDsx  forward pod displacement corrected for lever-arm rotation
         * @param corrDsy  strafe pod displacement corrected for lever-arm rotation
         * @param outDxDy2 pre-allocated output array of length {@code >= 2} receiving {@code [dx, dy]}
         */
        public void deskewInto(double corrDsx, double corrDsy, double[] outDxDy2) {
            outDxDy2[0] = deskewM00 * corrDsx + deskewM01 * corrDsy;
            outDxDy2[1] = deskewM10 * corrDsx + deskewM11 * corrDsy;
        }
    }

    /** Factory nominal ticks/mm for a 48.00 mm omni wheel with a 3000-count quadrature encoder. */
    public static final double NOMINAL_TICKS_PER_MM = 3000.0 / (Math.PI * 48.0);

    /** Minimum manual push travel in millimeters (120 mm = 0.12 m) for axis polarity detection. */
    public static final double MIN_AXIS_PUSH_TRAVEL_MM = 120.0;

    /** Minimum reference travel in millimeters for a multi-tile wall-rail calibration run. */
    public static final double MIN_WALL_RUN_DISTANCE_MM = 300.0;

    /** Maximum cross-axis encoder ratio allowed during a guided single-axis push (15%). */
    public static final double MAX_CROSS_AXIS_LEAKAGE_RATIO = 0.15;

    /** Cross-axis encoder ratio threshold indicating swapped X/Y pod cables (> 50%). */
    public static final double SWAPPED_CABLE_CROSS_RATIO = 0.50;

    /** Maximum allowed IMU heading excursion during a wall-rail run (0.35 deg in radians). */
    public static final double MAX_WALL_HEADING_EXCURSION_RAD = Math.toRadians(0.35);

    /** Maximum allowed bidirectional push/pull scale asymmetry (0.30% = 0.0030). */
    public static final double MAX_DIRECTIONAL_ASYMMETRY = 0.0030;

    /** Maximum allowed pod angular skew magnitude before mechanical bracket shimming (1.50 deg). */
    public static final double MAX_ALLOWED_SKEW_RAD = Math.toRadians(1.50);

    /** X/Y scale mismatch fraction above which software raw-tick integration is recommended (0.30%). */
    public static final double SOFTWARE_DESKEW_SCALE_DIFF_THRESHOLD = 0.0030;

    /** Pod skew angle (radians) above which software 2x2 de-skewing is recommended (0.30 deg). */
    public static final double SOFTWARE_DESKEW_ANGLE_THRESHOLD_RAD = Math.toRadians(0.30);

    /** Maximum pre-allocated wall-rail runs per axis. */
    public static final int MAX_WALL_RUNS = 16;

    private final double[] fwdRunRefDistMm = new double[MAX_WALL_RUNS];
    private final double[] fwdRunDirSign = new double[MAX_WALL_RUNS];
    private final double[] fwdRunDeltaFwdCounts = new double[MAX_WALL_RUNS];
    private final double[] fwdRunDeltaStrCounts = new double[MAX_WALL_RUNS];
    private final double[] fwdRunDeltaHeadingRad = new double[MAX_WALL_RUNS];
    private int fwdRunCount = 0;

    private final double[] strRunRefDistMm = new double[MAX_WALL_RUNS];
    private final double[] strRunDirSign = new double[MAX_WALL_RUNS];
    private final double[] strRunDeltaFwdCounts = new double[MAX_WALL_RUNS];
    private final double[] strRunDeltaStrCounts = new double[MAX_WALL_RUNS];
    private final double[] strRunDeltaHeadingRad = new double[MAX_WALL_RUNS];
    private int strRunCount = 0;

    private double nominalTicksPerMm = NOMINAL_TICKS_PER_MM;
    private double approxYFwdMm = 0.0;
    private double approxXStrafeMm = 0.0;

    private final ScaleAndSkewResult res = new ScaleAndSkewResult();

    /** Constructs a pre-allocated zero-allocation odometry scale and skew solver. */
    public OdometryScaleAndSkewSolver() {
    }

    /** Resets both axis-push polarity state and all recorded wall-rail runs. */
    public void reset() {
        resetPolarityOnly();
        resetWallRunsOnly();
    }

    /** Resets only the axis-push polarity state, reverting polarity multipliers to +1.0. */
    public void resetPolarityOnly() {
        res.forwardPodDirection = DeadWheelSpinCalibrator.EncoderDirection.FORWARD;
        res.strafePodDirection = DeadWheelSpinCalibrator.EncoderDirection.FORWARD;
        res.forwardPolaritySign = 1.0;
        res.strafePolaritySign = 1.0;
        res.forwardPolarityValid = false;
        res.strafePolarityValid = false;
        res.polarityValid = false;
        res.faultCode = FaultCode.NONE;
    }

    /** Resets only the recorded forward and strafe wall-rail runs while preserving polarity state. */
    public void resetWallRunsOnly() {
        fwdRunCount = 0;
        strRunCount = 0;
        res.ticksPerMmX = nominalTicksPerMm;
        res.ticksPerMmY = nominalTicksPerMm;
        res.ticksPerMmMean = nominalTicksPerMm;
        res.fwdDirectionalAsymmetry = 0.0;
        res.strDirectionalAsymmetry = 0.0;
        res.fwdSkewRad = 0.0;
        res.strSkewRad = 0.0;
        res.deskewM00 = 1.0;
        res.deskewM01 = 0.0;
        res.deskewM10 = 0.0;
        res.deskewM11 = 1.0;
        res.requiresSoftwareDeskew = false;
        res.passed = false;
        if (res.polarityValid) {
            res.faultCode = FaultCode.NONE;
        }
    }

    /**
     * Configures approximate pod lever-arm offsets (in millimeters) used to subtract tiny residual
     * wall-rail heading rotations (\(\le 0.35^\circ\)) from cross-axis skew measurements.
     *
     * @param yFwdMm    approximate lateral (+Y left) offset of forward pod in millimeters
     * @param xStrafeMm approximate longitudinal (+X forward) offset of strafe pod in millimeters
     */
    public void setApproximatePodOffsetsMm(double yFwdMm, double xStrafeMm) {
        if (Double.isFinite(yFwdMm) && Double.isFinite(xStrafeMm)) {
            this.approxYFwdMm = yFwdMm;
            this.approxXStrafeMm = xStrafeMm;
        }
    }

    /**
     * Explicitly configures known pod encoder polarity signs ({@code +1.0} or {@code -1.0}).
     *
     * @param forwardSign forward (+X) pod polarity sign
     * @param strafeSign  strafe (+Y) pod polarity sign
     */
    public void setPodPolarities(double forwardSign, double strafeSign) {
        if (!Double.isFinite(forwardSign) || !Double.isFinite(strafeSign)
                || forwardSign == 0.0 || strafeSign == 0.0) {
            return;
        }
        res.forwardPolaritySign = forwardSign >= 0.0 ? 1.0 : -1.0;
        res.strafePolaritySign = strafeSign >= 0.0 ? 1.0 : -1.0;
        res.forwardPodDirection = forwardSign >= 0.0
                ? DeadWheelSpinCalibrator.EncoderDirection.FORWARD
                : DeadWheelSpinCalibrator.EncoderDirection.REVERSED;
        res.strafePodDirection = strafeSign >= 0.0
                ? DeadWheelSpinCalibrator.EncoderDirection.FORWARD
                : DeadWheelSpinCalibrator.EncoderDirection.REVERSED;
        res.forwardPolarityValid = true;
        res.strafePolarityValid = true;
        res.polarityValid = true;
    }

    /**
     * Configures the nominal factory encoder resolution in ticks/mm used for axis-push travel gates.
     *
     * @param nominalTicksPerMm nominal encoder counts per millimeter ({@code > 0})
     */
    public void setNominalTicksPerMm(double nominalTicksPerMm) {
        if (Double.isFinite(nominalTicksPerMm) && nominalTicksPerMm > 0.1) {
            this.nominalTicksPerMm = nominalTicksPerMm;
        }
    }

    /**
     * Auto-detects forward (+X) pod encoder polarity from a guided manual forward push while
     * checking for swapped X/Y pod cables and excessive cross-axis leakage.
     *
     * @param deltaFwdCounts    raw forward pod encoder count delta during a +X push
     * @param deltaStrafeCounts raw strafe pod encoder count delta during the same +X push
     * @return {@code true} if forward polarity passed all travel and orthogonality gates
     */
    public boolean recordForwardAxisPush(double deltaFwdCounts, double deltaStrafeCounts) {
        res.forwardPolarityValid = false;
        res.polarityValid = false;
        if (!Double.isFinite(deltaFwdCounts) || !Double.isFinite(deltaStrafeCounts)) {
            res.faultCode = FaultCode.INSUFFICIENT_TRAVEL;
            return false;
        }

        double absPrimary = Math.abs(deltaFwdCounts);
        double absCross = Math.abs(deltaStrafeCounts);
        double minCounts = MIN_AXIS_PUSH_TRAVEL_MM * nominalTicksPerMm;

        if (Math.hypot(absPrimary, absCross) < minCounts) {
            res.faultCode = FaultCode.INSUFFICIENT_TRAVEL;
            return false;
        }
        if (absCross > SWAPPED_CABLE_CROSS_RATIO * absPrimary) {
            res.faultCode = FaultCode.SWAPPED_POD_CABLES;
            return false;
        }
        if (absPrimary < minCounts) {
            res.faultCode = FaultCode.INSUFFICIENT_TRAVEL;
            return false;
        }
        if (absCross >= MAX_CROSS_AXIS_LEAKAGE_RATIO * absPrimary) {
            res.faultCode = FaultCode.EXCESSIVE_CROSS_AXIS_LEAKAGE;
            return false;
        }

        res.forwardPolaritySign = deltaFwdCounts >= 0.0 ? 1.0 : -1.0;
        res.forwardPodDirection = deltaFwdCounts >= 0.0
                ? DeadWheelSpinCalibrator.EncoderDirection.FORWARD
                : DeadWheelSpinCalibrator.EncoderDirection.REVERSED;
        res.forwardPolarityValid = true;
        res.polarityValid = res.strafePolarityValid;
        res.faultCode = FaultCode.NONE;
        return true;
    }

    /**
     * Auto-detects strafe (+Y left) pod encoder polarity from a guided manual left push while
     * checking for swapped X/Y pod cables and excessive cross-axis leakage.
     *
     * @param deltaFwdCounts    raw forward pod encoder count delta during a +Y (left) push
     * @param deltaStrafeCounts raw strafe pod encoder count delta during the same +Y (left) push
     * @return {@code true} if strafe polarity passed all travel and orthogonality gates
     */
    public boolean recordStrafeAxisPush(double deltaFwdCounts, double deltaStrafeCounts) {
        res.strafePolarityValid = false;
        res.polarityValid = false;
        if (!Double.isFinite(deltaFwdCounts) || !Double.isFinite(deltaStrafeCounts)) {
            res.faultCode = FaultCode.INSUFFICIENT_TRAVEL;
            return false;
        }

        double absPrimary = Math.abs(deltaStrafeCounts);
        double absCross = Math.abs(deltaFwdCounts);
        double minCounts = MIN_AXIS_PUSH_TRAVEL_MM * nominalTicksPerMm;

        if (Math.hypot(absPrimary, absCross) < minCounts) {
            res.faultCode = FaultCode.INSUFFICIENT_TRAVEL;
            return false;
        }
        if (absCross > SWAPPED_CABLE_CROSS_RATIO * absPrimary) {
            res.faultCode = FaultCode.SWAPPED_POD_CABLES;
            return false;
        }
        if (absPrimary < minCounts) {
            res.faultCode = FaultCode.INSUFFICIENT_TRAVEL;
            return false;
        }
        if (absCross >= MAX_CROSS_AXIS_LEAKAGE_RATIO * absPrimary) {
            res.faultCode = FaultCode.EXCESSIVE_CROSS_AXIS_LEAKAGE;
            return false;
        }

        res.strafePolaritySign = deltaStrafeCounts >= 0.0 ? 1.0 : -1.0;
        res.strafePodDirection = deltaStrafeCounts >= 0.0
                ? DeadWheelSpinCalibrator.EncoderDirection.FORWARD
                : DeadWheelSpinCalibrator.EncoderDirection.REVERSED;
        res.strafePolarityValid = true;
        res.polarityValid = res.forwardPolarityValid;
        res.faultCode = FaultCode.NONE;
        return true;
    }

    /**
     * Records a longitudinal (+X or -X) wall-rail push/pull run over tape-measured span
     * {@code refDistanceMm} while a side bumper rides flush against the rigid perimeter wall.
     *
     * @param refDistanceMm          reference travel span in millimeters (e.g., {@code 2438.4} for 4 tiles;
     *                               may be positive or signed)
     * @param deltaFwdCounts         raw forward pod count change across the run
     * @param deltaStrafeCounts      raw strafe pod count change across the run
     * @param deltaHeadingRad        net IMU heading change across the run (radians)
     * @param maxHeadingExcursionRad peak absolute IMU heading excursion during the run (radians)
     * @return {@code true} if the run passed travel, cable-swap, and {@code <= 0.35 deg} heading gates
     */
    public boolean recordForwardWallRun(
            double refDistanceMm,
            double deltaFwdCounts,
            double deltaStrafeCounts,
            double deltaHeadingRad,
            double maxHeadingExcursionRad) {
        if (fwdRunCount >= MAX_WALL_RUNS) {
            return false;
        }
        if (!Double.isFinite(refDistanceMm)
                || !Double.isFinite(deltaFwdCounts)
                || !Double.isFinite(deltaStrafeCounts)
                || !Double.isFinite(deltaHeadingRad)
                || !Double.isFinite(maxHeadingExcursionRad)) {
            return false;
        }

        double absRefMm = Math.abs(refDistanceMm);
        if (absRefMm < MIN_WALL_RUN_DISTANCE_MM) {
            res.faultCode = FaultCode.INSUFFICIENT_TRAVEL;
            return false;
        }
        if (Math.abs(maxHeadingExcursionRad) > MAX_WALL_HEADING_EXCURSION_RAD
                || Math.abs(deltaHeadingRad) > MAX_WALL_HEADING_EXCURSION_RAD) {
            res.faultCode = FaultCode.HEADING_EXCURSION_EXCEEDED;
            return false;
        }

        double absPrimary = Math.abs(deltaFwdCounts);
        double absCross = Math.abs(deltaStrafeCounts);
        if (absPrimary < 0.5 * absRefMm * nominalTicksPerMm) {
            if (absCross > SWAPPED_CABLE_CROSS_RATIO * Math.max(1.0, absPrimary)) {
                res.faultCode = FaultCode.SWAPPED_POD_CABLES;
            } else {
                res.faultCode = FaultCode.INSUFFICIENT_TRAVEL;
            }
            return false;
        }
        if (absCross > SWAPPED_CABLE_CROSS_RATIO * absPrimary) {
            res.faultCode = FaultCode.SWAPPED_POD_CABLES;
            return false;
        }

        double polFwd = res.forwardPolaritySign * deltaFwdCounts;
        double dirSign = (!res.forwardPolarityValid && refDistanceMm < 0.0)
                ? -1.0
                : (polFwd >= 0.0 ? 1.0 : -1.0);

        fwdRunRefDistMm[fwdRunCount] = absRefMm;
        fwdRunDirSign[fwdRunCount] = dirSign;
        fwdRunDeltaFwdCounts[fwdRunCount] = deltaFwdCounts;
        fwdRunDeltaStrCounts[fwdRunCount] = deltaStrafeCounts;
        fwdRunDeltaHeadingRad[fwdRunCount] = deltaHeadingRad;
        fwdRunCount++;
        return true;
    }

    /**
     * Records a lateral (+Y or -Y) wall-rail push/pull run over tape-measured span
     * {@code refDistanceMm} while the front or rear bumper rides flush against the perimeter wall.
     *
     * @param refDistanceMm          reference travel span in millimeters (e.g., {@code 2438.4} for 4 tiles;
     *                               may be positive or signed)
     * @param deltaFwdCounts         raw forward pod count change across the run
     * @param deltaStrafeCounts      raw strafe pod count change across the run
     * @param deltaHeadingRad        net IMU heading change across the run (radians)
     * @param maxHeadingExcursionRad peak absolute IMU heading excursion during the run (radians)
     * @return {@code true} if the run passed travel, cable-swap, and {@code <= 0.35 deg} heading gates
     */
    public boolean recordStrafeWallRun(
            double refDistanceMm,
            double deltaFwdCounts,
            double deltaStrafeCounts,
            double deltaHeadingRad,
            double maxHeadingExcursionRad) {
        if (strRunCount >= MAX_WALL_RUNS) {
            return false;
        }
        if (!Double.isFinite(refDistanceMm)
                || !Double.isFinite(deltaFwdCounts)
                || !Double.isFinite(deltaStrafeCounts)
                || !Double.isFinite(deltaHeadingRad)
                || !Double.isFinite(maxHeadingExcursionRad)) {
            return false;
        }

        double absRefMm = Math.abs(refDistanceMm);
        if (absRefMm < MIN_WALL_RUN_DISTANCE_MM) {
            res.faultCode = FaultCode.INSUFFICIENT_TRAVEL;
            return false;
        }
        if (Math.abs(maxHeadingExcursionRad) > MAX_WALL_HEADING_EXCURSION_RAD
                || Math.abs(deltaHeadingRad) > MAX_WALL_HEADING_EXCURSION_RAD) {
            res.faultCode = FaultCode.HEADING_EXCURSION_EXCEEDED;
            return false;
        }

        double absPrimary = Math.abs(deltaStrafeCounts);
        double absCross = Math.abs(deltaFwdCounts);
        if (absPrimary < 0.5 * absRefMm * nominalTicksPerMm) {
            if (absCross > SWAPPED_CABLE_CROSS_RATIO * Math.max(1.0, absPrimary)) {
                res.faultCode = FaultCode.SWAPPED_POD_CABLES;
            } else {
                res.faultCode = FaultCode.INSUFFICIENT_TRAVEL;
            }
            return false;
        }
        if (absCross > SWAPPED_CABLE_CROSS_RATIO * absPrimary) {
            res.faultCode = FaultCode.SWAPPED_POD_CABLES;
            return false;
        }

        double polStr = res.strafePolaritySign * deltaStrafeCounts;
        double dirSign = (!res.strafePolarityValid && refDistanceMm < 0.0)
                ? -1.0
                : (polStr >= 0.0 ? 1.0 : -1.0);

        strRunRefDistMm[strRunCount] = absRefMm;
        strRunDirSign[strRunCount] = dirSign;
        strRunDeltaFwdCounts[strRunCount] = deltaFwdCounts;
        strRunDeltaStrCounts[strRunCount] = deltaStrafeCounts;
        strRunDeltaHeadingRad[strRunCount] = deltaHeadingRad;
        strRunCount++;
        return true;
    }

    /**
     * Updates approximate pod lever-arm offsets and solves for effective {@code ticksPerMmX/Y},
     * pod angular skews {@code (fwdSkewRad, strSkewRad)}, and the \(2 \times 2\) de-skew matrix.
     *
     * @param yFwdMm    approximate lateral (+Y left) offset of forward pod in millimeters
     * @param xStrafeMm approximate longitudinal (+X forward) offset of strafe pod in millimeters
     * @return pre-allocated {@link ScaleAndSkewResult}
     */
    public ScaleAndSkewResult solve(double yFwdMm, double xStrafeMm) {
        setApproximatePodOffsetsMm(yFwdMm, xStrafeMm);
        return solve();
    }

    /**
     * Solves for effective {@code ticksPerMmX}, {@code ticksPerMmY}, {@code ticksPerMmMean},
     * bidirectional push/pull asymmetry, pod skew angles {@code (fwdSkewRad, strSkewRad)},
     * the \(2 \times 2\) inverse skew matrix, and {@code requiresSoftwareDeskew}.
     *
     * @return pre-allocated {@link ScaleAndSkewResult}
     */
    public ScaleAndSkewResult solve() {
        if (fwdRunCount < 1 || strRunCount < 1) {
            res.passed = false;
            res.faultCode = FaultCode.INSUFFICIENT_WALL_RUNS;
            return res;
        }

        double kx = nominalTicksPerMm;
        double ky = nominalTicksPerMm;
        double alphaFwd = 0.0;
        double alphaStr = 0.0;
        double kxPlus = 0.0;
        double kxMinus = 0.0;
        double kyPlus = 0.0;
        double kyMinus = 0.0;
        int nFwdPlus = 0;
        int nFwdMinus = 0;
        int nStrPlus = 0;
        int nStrMinus = 0;

        for (int iter = 0; iter < 4; iter++) {
            double sumSinStrPlus = 0.0;
            double sumSinStrMinus = 0.0;
            nFwdPlus = 0;
            nFwdMinus = 0;
            for (int i = 0; i < fwdRunCount; i++) {
                double polCy = res.strafePolaritySign * fwdRunDeltaStrCounts[i];
                double dsyCorrMm = (polCy / ky) - approxXStrafeMm * fwdRunDeltaHeadingRad[i];
                double sinStr = -dsyCorrMm / (fwdRunDirSign[i] * fwdRunRefDistMm[i]);
                if (fwdRunDirSign[i] >= 0.0) {
                    sumSinStrPlus += sinStr;
                    nFwdPlus++;
                } else {
                    sumSinStrMinus += sinStr;
                    nFwdMinus++;
                }
            }
            double meanSinStr;
            if (nFwdPlus > 0 && nFwdMinus > 0) {
                meanSinStr = 0.5 * ((sumSinStrPlus / nFwdPlus) + (sumSinStrMinus / nFwdMinus));
            } else {
                meanSinStr = (sumSinStrPlus + sumSinStrMinus) / fwdRunCount;
            }
            alphaStr = Math.asin(MathUtil.clamp(meanSinStr, -1.0, 1.0));

            double sumSinFwdPlus = 0.0;
            double sumSinFwdMinus = 0.0;
            nStrPlus = 0;
            nStrMinus = 0;
            for (int i = 0; i < strRunCount; i++) {
                double polCx = res.forwardPolaritySign * strRunDeltaFwdCounts[i];
                double dsxCorrMm = (polCx / kx) + approxYFwdMm * strRunDeltaHeadingRad[i];
                double sinFwd = dsxCorrMm / (strRunDirSign[i] * strRunRefDistMm[i]);
                if (strRunDirSign[i] >= 0.0) {
                    sumSinFwdPlus += sinFwd;
                    nStrPlus++;
                } else {
                    sumSinFwdMinus += sinFwd;
                    nStrMinus++;
                }
            }
            double meanSinFwd;
            if (nStrPlus > 0 && nStrMinus > 0) {
                meanSinFwd = 0.5 * ((sumSinFwdPlus / nStrPlus) + (sumSinFwdMinus / nStrMinus));
            } else {
                meanSinFwd = (sumSinFwdPlus + sumSinFwdMinus) / strRunCount;
            }
            alphaFwd = Math.asin(MathUtil.clamp(meanSinFwd, -1.0, 1.0));

            double cosFwd = Math.max(0.5, Math.cos(alphaFwd));
            double sumKxPlus = 0.0;
            double sumKxMinus = 0.0;
            for (int i = 0; i < fwdRunCount; i++) {
                double polCx = res.forwardPolaritySign * fwdRunDeltaFwdCounts[i];
                double corrCx = polCx + kx * approxYFwdMm * fwdRunDeltaHeadingRad[i];
                double kRun = Math.abs(corrCx) / (fwdRunRefDistMm[i] * cosFwd);
                if (fwdRunDirSign[i] >= 0.0) {
                    sumKxPlus += kRun;
                } else {
                    sumKxMinus += kRun;
                }
            }
            kxPlus = nFwdPlus > 0 ? (sumKxPlus / nFwdPlus) : 0.0;
            kxMinus = nFwdMinus > 0 ? (sumKxMinus / nFwdMinus) : 0.0;
            if (nFwdPlus > 0 && nFwdMinus > 0) {
                kx = 0.5 * (kxPlus + kxMinus);
            } else {
                kx = (sumKxPlus + sumKxMinus) / fwdRunCount;
            }

            double cosStr = Math.max(0.5, Math.cos(alphaStr));
            double sumKyPlus = 0.0;
            double sumKyMinus = 0.0;
            for (int i = 0; i < strRunCount; i++) {
                double polCy = res.strafePolaritySign * strRunDeltaStrCounts[i];
                double corrCy = polCy - ky * approxXStrafeMm * strRunDeltaHeadingRad[i];
                double kRun = Math.abs(corrCy) / (strRunRefDistMm[i] * cosStr);
                if (strRunDirSign[i] >= 0.0) {
                    sumKyPlus += kRun;
                } else {
                    sumKyMinus += kRun;
                }
            }
            kyPlus = nStrPlus > 0 ? (sumKyPlus / nStrPlus) : 0.0;
            kyMinus = nStrMinus > 0 ? (sumKyMinus / nStrMinus) : 0.0;
            if (nStrPlus > 0 && nStrMinus > 0) {
                ky = 0.5 * (kyPlus + kyMinus);
            } else {
                ky = (sumKyPlus + sumKyMinus) / strRunCount;
            }
        }

        double kMean = 0.5 * (kx + ky);
        boolean bidirectionalComplete = (nFwdPlus > 0 && nFwdMinus > 0 && nStrPlus > 0 && nStrMinus > 0);
        double asymX = (nFwdPlus > 0 && nFwdMinus > 0 && (kxPlus + kxMinus) > MathUtil.EPSILON)
                ? ((kxPlus - kxMinus) / (kxPlus + kxMinus))
                : 0.0;
        double asymY = (nStrPlus > 0 && nStrMinus > 0 && (kyPlus + kyMinus) > MathUtil.EPSILON)
                ? ((kyPlus - kyMinus) / (kyPlus + kyMinus))
                : 0.0;

        double det = Math.cos(alphaFwd - alphaStr);
        double invDet = Math.abs(det) > 1.0e-6 ? (1.0 / det) : 1.0;

        res.ticksPerMmX = kx;
        res.ticksPerMmY = ky;
        res.ticksPerMmMean = kMean;
        res.fwdDirectionalAsymmetry = asymX;
        res.strDirectionalAsymmetry = asymY;
        res.fwdSkewRad = alphaFwd;
        res.strSkewRad = alphaStr;
        res.deskewM00 = Math.cos(alphaStr) * invDet;
        res.deskewM01 = -Math.sin(alphaFwd) * invDet;
        res.deskewM10 = Math.sin(alphaStr) * invDet;
        res.deskewM11 = Math.cos(alphaFwd) * invDet;

        double scaleMismatch = kMean > MathUtil.EPSILON ? (Math.abs(kx - ky) / kMean) : 0.0;
        double maxAbsSkew = Math.max(Math.abs(alphaFwd), Math.abs(alphaStr));
        res.requiresSoftwareDeskew = (scaleMismatch > SOFTWARE_DESKEW_SCALE_DIFF_THRESHOLD)
                || (maxAbsSkew > SOFTWARE_DESKEW_ANGLE_THRESHOLD_RAD);

        if (!bidirectionalComplete) {
            res.faultCode = FaultCode.INSUFFICIENT_WALL_RUNS;
            res.passed = false;
        } else if (Math.abs(asymX) > MAX_DIRECTIONAL_ASYMMETRY
                || Math.abs(asymY) > MAX_DIRECTIONAL_ASYMMETRY) {
            res.faultCode = FaultCode.BIDIRECTIONAL_ASYMMETRY_EXCEEDED;
            res.passed = false;
        } else if (maxAbsSkew > MAX_ALLOWED_SKEW_RAD) {
            res.faultCode = FaultCode.EXCESSIVE_SKEW_ANGLE;
            res.passed = false;
        } else {
            res.faultCode = FaultCode.NONE;
            res.passed = true;
        }
        return res;
    }

    public ScaleAndSkewResult getResult() {
        return res;
    }

    public int getForwardWallRunCount() {
        return fwdRunCount;
    }

    public int getStrafeWallRunCount() {
        return strRunCount;
    }
}
