package org.kodikas.ftclib.calibration;

import org.kodikas.ftclib.ballistics.SotmSolver;
import org.kodikas.ftclib.math.MathUtil;

/**
 * Pure-JVM multi-distance, dual-approach Variable Projection (VarPro) optical/laser sightline
 * triangulator for calibrating 5-parameter turret azimuth geometry and gear-train backlash
 * (Stage 6 of the metrology order-of-operations pipeline).
 *
 * <p>Given observations \((\theta_{\text{robot},i}, u_{\text{pwm},i}, D_i, s_i)\) where the robot
 * rotates in place at distance \(D_i\) from a fixed target marker and aims the turret centerline
 * sight at the marker with final approach direction sign \(s_i \in \{-1, 0, +1\}\), solves the
 * planar sightline triangulation model:</p>
 * \[
 *   \psi_i(x_t, y_t) = \operatorname{atan2}(-D_i \sin\theta_i - y_t,\ D_i \cos\theta_i - x_t)
 *   = k_{\text{rad/pwm}} \cdot (u_{\text{pwm},i} - u_{\text{center}}) - s_i\,\delta\psi_{\text{bl}}
 * \]
 * <p>Automatically detects parameter observability from the recorded dataset:</p>
 * <ul>
 *   <li>Solves gear-train half-backlash \(\delta\psi_{\text{bl}} \ge 0\) via an inner \(3 \times 3\)
 *       linear least-squares projection (with exact KKT active-set clamping to \(2 \times 2\) OLS
 *       when \(\delta\psi_{\text{bl}} \le 0\)) only when dual approach directions (\(+1\) and \(-1\))
 *       are both present.</li>
 *   <li>Solves 2D pivot coordinates \((x_t, y_t)\) when multi-distance spread (\(&gt; 0.20\text{ m}\))
 *       or {@code solvePivotOffsetY} is active; otherwise solves 1D \(x_t\) (when
 *       {@code solvePivotOffsetX} is enabled) or uses fixed CAD pivot offsets.</li>
 * </ul>
 */
public final class TurretAimCalibrator {

    /** Pre-allocated calibration result structure. */
    public static final class TurretCalibrationResult {
        /** Solved normalized PWM corresponding to 0.0 rad (+X robot forward centerline). */
        public double centerPwm = SotmSolver.DEFAULT_CENTER_PWM;

        /** Solved angular scale in turret radians per unit normalized PWM span. */
        public double effectiveRadPerPwm =
                Math.toRadians(SotmSolver.DEFAULT_SERVO_MAX_DEG / SotmSolver.DEFAULT_GEAR_RATIO);

        /** Solved external gear reduction ratio (e.g., 2.75 for a 350 deg servo). */
        public double measuredGearRatio = SotmSolver.DEFAULT_GEAR_RATIO;

        /** Solved physical hard-stop half-angle in degrees (e.g., +/-63.64 deg). */
        public double physicalHardStopDeg = SotmSolver.DEFAULT_PHYSICAL_HARD_STOP_DEG;

        /** Solved longitudinal turret pivot offset from robot origin (+X forward, meters). */
        public double turretOffsetXMeters = 0.0;

        /** Solved lateral turret pivot offset from robot origin (+Y left, meters). */
        public double turretOffsetYMeters = 0.0;

        /** Solved mechanical gear-train half-backlash deadband in radians (>= 0). */
        public double backlashHalfAngleRad = 0.0;

        /** Solved full peak-to-peak mechanical gear-train backlash (2 * halfAngle) in degrees. */
        public double fullBacklashDeg = 0.0;

        /** Coefficient of determination R^2 of the angular fit. */
        public double r2Fit = 0.0;

        /** Root-mean-square angular residual in radians. */
        public double rmsErrorRad = 0.0;

        /** True if the calibration converged with R^2 > 0.999, valid gear ratio, and backlash <= 1.5 deg. */
        public boolean valid = false;
    }

    /** Maximum number of pre-allocated sightline observations. */
    public static final int MAX_OBSERVATIONS = 32;

    /** Minimum required sightline observations (3 headings). */
    public static final int MIN_OBSERVATIONS = 3;

    /** Minimum observation count required for automatic multi-distance pivot offset solving. */
    public static final int MIN_MULTI_DISTANCE_OBSERVATIONS = 4;

    /** Minimum distance spread (meters) required for automatic multi-distance pivot offset solving. */
    public static final double MIN_MULTI_DISTANCE_SPREAD_M = 0.20;

    /** Maximum allowed full mechanical backlash (2 * delta_psi_bl) in degrees before re-meshing gears. */
    public static final double MAX_FULL_BACKLASH_DEG = 1.50;

    private static final double MIN_SEARCH_X_M = -0.30;
    private static final double MAX_SEARCH_X_M = 0.30;
    private static final double MIN_SEARCH_Y_M = -0.18;
    private static final double MAX_SEARCH_Y_M = 0.18;
    private static final double INV_PHI = 0.6180339887498949;
    private static final double INV_SQRT2 = 0.7071067811865475;

    private final double[] robotHeadingsRad = new double[MAX_OBSERVATIONS];
    private final double[] servoPwms = new double[MAX_OBSERVATIONS];
    private final double[] targetDistancesMeters = new double[MAX_OBSERVATIONS];
    private final int[] approachSigns = new int[MAX_OBSERVATIONS];
    private final double[] scratchAnglesRad = new double[MAX_OBSERVATIONS];
    private final double[] scratchOls3 = new double[3];
    private final double[] scratchMat9 = new double[9];
    private final double[] scratchRhs3 = new double[3];
    private final double[] scratchSol3 = new double[3];
    private final double[] innerFit4 = new double[4];
    private final double[] bestXY2 = new double[2];

    private int observationCount = 0;
    private double programmedServoMaxDeg = SotmSolver.DEFAULT_SERVO_MAX_DEG;
    private double nominalGearRatio = SotmSolver.DEFAULT_GEAR_RATIO;
    private double fixedTurretOffsetXMeters = -0.055;
    private double fixedTurretOffsetYMeters = 0.0;
    private boolean solvePivotOffsetX = false;
    private boolean solvePivotOffsetY = false;

    private final TurretCalibrationResult result = new TurretCalibrationResult();

    /** Constructs a pre-allocated zero-allocation turret sight triangulator. */
    public TurretAimCalibrator() {
    }

    /** Clears all recorded sightline observations. */
    public void reset() {
        observationCount = 0;
        result.valid = false;
        result.r2Fit = 0.0;
        result.rmsErrorRad = 0.0;
        result.backlashHalfAngleRad = 0.0;
        result.fullBacklashDeg = 0.0;
    }

    /**
     * Records a sightline observation at a known target marker distance \(D\) without directional
     * backlash tagging ({@code approachDirectionSign = 0}).
     *
     * @param robotHeadingRad      measured robot heading in radians (+CCW, 0 = facing marker directly)
     * @param servoPwmNormalized   turret servo normalized command in {@code [0.0, 1.0]} when aimed at marker
     * @param targetDistanceMeters distance from robot origin to the fixed marker in meters
     * @return {@code true} if the observation was recorded
     */
    public boolean recordObservation(
            double robotHeadingRad,
            double servoPwmNormalized,
            double targetDistanceMeters) {
        return recordObservation(robotHeadingRad, servoPwmNormalized, targetDistanceMeters, 0);
    }

    /**
     * Records a sightline observation at target marker distance \(D\) with final turret jog
     * approach direction sign \(s_i \in \{-1, 0, +1\}\).
     *
     * @param robotHeadingRad       measured robot heading in radians (+CCW, 0 = facing marker directly)
     * @param servoPwmNormalized    turret servo normalized command in {@code [0.0, 1.0]} when aimed at marker
     * @param targetDistanceMeters  distance from robot origin to the fixed marker in meters
     * @param approachDirectionSign {@code +1} if aligned moving CCW (+psi), {@code -1} if aligned moving CW (-psi),
     *                              or {@code 0} if unrecorded
     * @return {@code true} if the observation was recorded
     */
    public boolean recordObservation(
            double robotHeadingRad,
            double servoPwmNormalized,
            double targetDistanceMeters,
            int approachDirectionSign) {
        if (observationCount >= MAX_OBSERVATIONS) {
            return false;
        }
        if (!Double.isFinite(robotHeadingRad)
                || !Double.isFinite(servoPwmNormalized)
                || !Double.isFinite(targetDistanceMeters)
                || targetDistanceMeters <= 0.10) {
            return false;
        }
        int normSign = approachDirectionSign > 0 ? 1 : (approachDirectionSign < 0 ? -1 : 0);
        robotHeadingsRad[observationCount] = robotHeadingRad;
        servoPwms[observationCount] = servoPwmNormalized;
        targetDistancesMeters[observationCount] = targetDistanceMeters;
        approachSigns[observationCount] = normSign;
        observationCount++;
        return true;
    }

    /**
     * Convenience method to record and solve a 3-heading calibration at a fixed marker distance \(D\).
     *
     * @param targetDistanceMeters distance from robot origin to fixed marker in meters
     * @param theta0Rad            first robot heading in radians (e.g., 0.0 rad centerline)
     * @param pwm0                 first turret servo normalized PWM
     * @param theta1Rad            second robot heading in radians
     * @param pwm1                 second turret servo normalized PWM
     * @param theta2Rad            third robot heading in radians
     * @param pwm2                 third turret servo normalized PWM
     * @return solved {@link TurretCalibrationResult}
     */
    public TurretCalibrationResult solve3Heading(
            double targetDistanceMeters,
            double theta0Rad,
            double pwm0,
            double theta1Rad,
            double pwm1,
            double theta2Rad,
            double pwm2) {
        reset();
        recordObservation(theta0Rad, pwm0, targetDistanceMeters);
        recordObservation(theta1Rad, pwm1, targetDistanceMeters);
        recordObservation(theta2Rad, pwm2, targetDistanceMeters);
        return solve();
    }

    /**
     * Solves for {@code centerPwm}, {@code effectiveRadPerPwm}, {@code measuredGearRatio},
     * {@code turretOffsetXMeters}, {@code turretOffsetYMeters}, and {@code backlashHalfAngleRad}
     * via Variable Projection over the recorded sightline observations.
     *
     * @return pre-allocated {@link TurretCalibrationResult}
     */
    public TurretCalibrationResult solve() {
        if (observationCount < MIN_OBSERVATIONS) {
            result.valid = false;
            return result;
        }

        boolean multiDist = hasMultiDistanceSpread();
        boolean useBacklash = hasDualApproachSigns() && observationCount >= 4;
        int linParams = useBacklash ? 3 : 2;

        boolean canSolve2D = (multiDist || (solvePivotOffsetX && solvePivotOffsetY))
                && (observationCount >= linParams + 2);
        boolean canSolve1DX = !canSolve2D && (solvePivotOffsetX || multiDist)
                && (observationCount >= linParams + 1);
        boolean canSolve1DY = !canSolve2D && !canSolve1DX && solvePivotOffsetY
                && (observationCount >= linParams + 1);

        double solvedOffsetX = fixedTurretOffsetXMeters;
        double solvedOffsetY = fixedTurretOffsetYMeters;

        if (canSolve2D) {
            solveOuter2DVarPro(useBacklash);
            solvedOffsetX = bestXY2[0];
            solvedOffsetY = bestXY2[1];
        } else if (canSolve1DX) {
            solvedOffsetX = solveOuter1DXVarPro(fixedTurretOffsetYMeters, useBacklash);
        } else if (canSolve1DY) {
            solvedOffsetY = solveOuter1DYVarPro(fixedTurretOffsetXMeters, useBacklash);
        }

        evaluateCandidateLinearFit(solvedOffsetX, solvedOffsetY, useBacklash);
        double slopeRadPerPwm = innerFit4[0];
        double interceptRad = innerFit4[1];
        double backlashHalfRad = innerFit4[2];
        double sse = innerFit4[3];

        if (Math.abs(slopeRadPerPwm) < 1.0e-6) {
            result.valid = false;
            return result;
        }

        double centerPwm = -interceptRad / slopeRadPerPwm;
        double absSpanRad = Math.abs(slopeRadPerPwm);
        double measuredRatio = Math.toRadians(programmedServoMaxDeg) / absSpanRad;
        double hardStopDeg = 0.5 * Math.toDegrees(absSpanRad);
        double fullBacklashDeg = Math.toDegrees(2.0 * backlashHalfRad);

        double meanAngle = 0.0;
        for (int i = 0; i < observationCount; i++) {
            meanAngle += scratchAnglesRad[i];
        }
        meanAngle /= observationCount;
        double ssTot = 0.0;
        for (int i = 0; i < observationCount; i++) {
            double da = scratchAnglesRad[i] - meanAngle;
            ssTot += da * da;
        }
        double r2;
        if (ssTot <= MathUtil.EPSILON) {
            r2 = sse <= MathUtil.EPSILON ? 1.0 : 0.0;
        } else {
            r2 = MathUtil.clamp(1.0 - (sse / ssTot), 0.0, 1.0);
        }
        double rmsErr = Math.sqrt(sse / observationCount);

        result.centerPwm = centerPwm;
        result.effectiveRadPerPwm = slopeRadPerPwm;
        result.measuredGearRatio = measuredRatio;
        result.physicalHardStopDeg = hardStopDeg;
        result.turretOffsetXMeters = solvedOffsetX;
        result.turretOffsetYMeters = solvedOffsetY;
        result.backlashHalfAngleRad = backlashHalfRad;
        result.fullBacklashDeg = fullBacklashDeg;
        result.r2Fit = r2;
        result.rmsErrorRad = rmsErr;
        result.valid = (r2 > 0.999)
                && (centerPwm >= 0.25 && centerPwm <= 0.75)
                && (measuredRatio >= 1.5 && measuredRatio <= 4.5)
                && (fullBacklashDeg <= MAX_FULL_BACKLASH_DEG);
        return result;
    }

    private double solveOuter1DXVarPro(double fixedY, boolean useBacklash) {
        int gridSteps = 120;
        double bestX = fixedTurretOffsetXMeters;
        double bestCost = Double.POSITIVE_INFINITY;
        double worstCost = 0.0;

        for (int i = 0; i <= gridSteps; i++) {
            double candidateX = MIN_SEARCH_X_M
                    + (MAX_SEARCH_X_M - MIN_SEARCH_X_M) * ((double) i / gridSteps);
            double cost = evaluateCandidateCost(candidateX, fixedY, useBacklash);
            if (cost < bestCost) {
                bestCost = cost;
                bestX = candidateX;
            }
            if (cost > worstCost) {
                worstCost = cost;
            }
        }

        if (worstCost - bestCost < 1.0e-10) {
            return fixedTurretOffsetXMeters;
        }

        double step = (MAX_SEARCH_X_M - MIN_SEARCH_X_M) / gridSteps;
        return goldenSectionLineSearch(
                bestX, fixedY, 1.0, 0.0, -step, step, useBacklash, true);
    }

    private double solveOuter1DYVarPro(double fixedX, boolean useBacklash) {
        int gridSteps = 100;
        double bestY = fixedTurretOffsetYMeters;
        double bestCost = Double.POSITIVE_INFINITY;
        double worstCost = 0.0;

        for (int i = 0; i <= gridSteps; i++) {
            double candidateY = MIN_SEARCH_Y_M
                    + (MAX_SEARCH_Y_M - MIN_SEARCH_Y_M) * ((double) i / gridSteps);
            double cost = evaluateCandidateCost(fixedX, candidateY, useBacklash);
            if (cost < bestCost) {
                bestCost = cost;
                bestY = candidateY;
            }
            if (cost > worstCost) {
                worstCost = cost;
            }
        }

        if (worstCost - bestCost < 1.0e-10) {
            return fixedTurretOffsetYMeters;
        }

        double step = (MAX_SEARCH_Y_M - MIN_SEARCH_Y_M) / gridSteps;
        return goldenSectionLineSearch(
                fixedX, bestY, 0.0, 1.0, -step, step, useBacklash, false);
    }

    private void solveOuter2DVarPro(boolean useBacklash) {
        int gridX = 30;
        int gridY = 24;
        double bestX = fixedTurretOffsetXMeters;
        double bestY = fixedTurretOffsetYMeters;
        double bestCost = evaluateCandidateCost(bestX, bestY, useBacklash);
        double worstCost = bestCost;

        for (int ix = 0; ix <= gridX; ix++) {
            double cx = MIN_SEARCH_X_M + (MAX_SEARCH_X_M - MIN_SEARCH_X_M) * ((double) ix / gridX);
            for (int iy = 0; iy <= gridY; iy++) {
                double cy = MIN_SEARCH_Y_M + (MAX_SEARCH_Y_M - MIN_SEARCH_Y_M) * ((double) iy / gridY);
                double cost = evaluateCandidateCost(cx, cy, useBacklash);
                if (cost < bestCost) {
                    bestCost = cost;
                    bestX = cx;
                    bestY = cy;
                }
                if (cost > worstCost) {
                    worstCost = cost;
                }
            }
        }

        if (worstCost - bestCost < 1.0e-10) {
            bestXY2[0] = fixedTurretOffsetXMeters;
            bestXY2[1] = fixedTurretOffsetYMeters;
            return;
        }

        double rx = (MAX_SEARCH_X_M - MIN_SEARCH_X_M) / gridX;
        double ry = (MAX_SEARCH_Y_M - MIN_SEARCH_Y_M) / gridY;

        for (int level = 0; level < 14; level++) {
            double centerX = bestX;
            double centerY = bestY;
            for (int ix = -2; ix <= 2; ix++) {
                double cx = MathUtil.clamp(centerX + 0.5 * ix * rx, MIN_SEARCH_X_M, MAX_SEARCH_X_M);
                for (int iy = -2; iy <= 2; iy++) {
                    double cy = MathUtil.clamp(centerY + 0.5 * iy * ry, MIN_SEARCH_Y_M, MAX_SEARCH_Y_M);
                    double cost = evaluateCandidateCost(cx, cy, useBacklash);
                    if (cost < bestCost) {
                        bestCost = cost;
                        bestX = cx;
                        bestY = cy;
                    }
                }
            }
            rx *= 0.55;
            ry *= 0.55;
        }

        double polishRadius = 2.0e-3;
        for (int pass = 0; pass < 6; pass++) {
            double tX = goldenSectionDisplacement(
                    bestX, bestY, 1.0, 0.0, -polishRadius, polishRadius, useBacklash);
            bestX = MathUtil.clamp(bestX + tX, MIN_SEARCH_X_M, MAX_SEARCH_X_M);

            double tY = goldenSectionDisplacement(
                    bestX, bestY, 0.0, 1.0, -polishRadius, polishRadius, useBacklash);
            bestY = MathUtil.clamp(bestY + tY, MIN_SEARCH_Y_M, MAX_SEARCH_Y_M);

            double tD1 = goldenSectionDisplacement(
                    bestX, bestY, INV_SQRT2, INV_SQRT2, -polishRadius, polishRadius, useBacklash);
            bestX = MathUtil.clamp(bestX + INV_SQRT2 * tD1, MIN_SEARCH_X_M, MAX_SEARCH_X_M);
            bestY = MathUtil.clamp(bestY + INV_SQRT2 * tD1, MIN_SEARCH_Y_M, MAX_SEARCH_Y_M);

            double tD2 = goldenSectionDisplacement(
                    bestX, bestY, INV_SQRT2, -INV_SQRT2, -polishRadius, polishRadius, useBacklash);
            bestX = MathUtil.clamp(bestX + INV_SQRT2 * tD2, MIN_SEARCH_X_M, MAX_SEARCH_X_M);
            bestY = MathUtil.clamp(bestY - INV_SQRT2 * tD2, MIN_SEARCH_Y_M, MAX_SEARCH_Y_M);

            polishRadius *= 0.45;
        }

        bestXY2[0] = bestX;
        bestXY2[1] = bestY;
    }

    private double goldenSectionLineSearch(
            double baseX,
            double baseY,
            double dirX,
            double dirY,
            double minT,
            double maxT,
            boolean useBacklash,
            boolean returnX) {
        double bestT = goldenSectionDisplacement(baseX, baseY, dirX, dirY, minT, maxT, useBacklash);
        if (returnX) {
            return MathUtil.clamp(baseX + dirX * bestT, MIN_SEARCH_X_M, MAX_SEARCH_X_M);
        }
        return MathUtil.clamp(baseY + dirY * bestT, MIN_SEARCH_Y_M, MAX_SEARCH_Y_M);
    }

    private double goldenSectionDisplacement(
            double baseX,
            double baseY,
            double dirX,
            double dirY,
            double left,
            double right,
            boolean useBacklash) {
        double t1 = right - INV_PHI * (right - left);
        double t2 = left + INV_PHI * (right - left);
        double f1 = evaluateCandidateCost(
                MathUtil.clamp(baseX + dirX * t1, MIN_SEARCH_X_M, MAX_SEARCH_X_M),
                MathUtil.clamp(baseY + dirY * t1, MIN_SEARCH_Y_M, MAX_SEARCH_Y_M),
                useBacklash);
        double f2 = evaluateCandidateCost(
                MathUtil.clamp(baseX + dirX * t2, MIN_SEARCH_X_M, MAX_SEARCH_X_M),
                MathUtil.clamp(baseY + dirY * t2, MIN_SEARCH_Y_M, MAX_SEARCH_Y_M),
                useBacklash);

        for (int iter = 0; iter < 42; iter++) {
            if (f1 < f2) {
                right = t2;
                t2 = t1;
                f2 = f1;
                t1 = right - INV_PHI * (right - left);
                f1 = evaluateCandidateCost(
                        MathUtil.clamp(baseX + dirX * t1, MIN_SEARCH_X_M, MAX_SEARCH_X_M),
                        MathUtil.clamp(baseY + dirY * t1, MIN_SEARCH_Y_M, MAX_SEARCH_Y_M),
                        useBacklash);
            } else {
                left = t1;
                t1 = t2;
                f1 = f2;
                t2 = left + INV_PHI * (right - left);
                f2 = evaluateCandidateCost(
                        MathUtil.clamp(baseX + dirX * t2, MIN_SEARCH_X_M, MAX_SEARCH_X_M),
                        MathUtil.clamp(baseY + dirY * t2, MIN_SEARCH_Y_M, MAX_SEARCH_Y_M),
                        useBacklash);
            }
        }
        return 0.5 * (left + right);
    }

    private boolean hasDualApproachSigns() {
        boolean hasPos = false;
        boolean hasNeg = false;
        for (int i = 0; i < observationCount; i++) {
            if (approachSigns[i] > 0) {
                hasPos = true;
            } else if (approachSigns[i] < 0) {
                hasNeg = true;
            }
        }
        return hasPos && hasNeg;
    }

    private boolean hasMultiDistanceSpread() {
        if (observationCount < MIN_MULTI_DISTANCE_OBSERVATIONS) {
            return false;
        }
        double minD = targetDistancesMeters[0];
        double maxD = targetDistancesMeters[0];
        for (int i = 1; i < observationCount; i++) {
            double d = targetDistancesMeters[i];
            if (d < minD) {
                minD = d;
            }
            if (d > maxD) {
                maxD = d;
            }
        }
        return (maxD - minD) > MIN_MULTI_DISTANCE_SPREAD_M;
    }

    private void populateAnglesForOffset(double candidateOffsetX, double candidateOffsetY) {
        for (int i = 0; i < observationCount; i++) {
            double d = targetDistancesMeters[i];
            double theta = robotHeadingsRad[i];
            double localTargetX = d * Math.cos(theta) - candidateOffsetX;
            double localTargetY = -d * Math.sin(theta) - candidateOffsetY;
            scratchAnglesRad[i] = Math.atan2(localTargetY, localTargetX);
        }
    }

    private double evaluateCandidateCost(double candidateOffsetX, double candidateOffsetY, boolean useBacklash) {
        evaluateCandidateLinearFit(candidateOffsetX, candidateOffsetY, useBacklash);
        return innerFit4[3];
    }

    private void evaluateCandidateLinearFit(
            double candidateOffsetX,
            double candidateOffsetY,
            boolean useBacklash) {
        populateAnglesForOffset(candidateOffsetX, candidateOffsetY);

        if (useBacklash) {
            double sUU = 0.0;
            double sU1 = 0.0;
            double sUS = 0.0;
            double s11 = observationCount;
            double s1S = 0.0;
            double sSS = 0.0;
            double bU = 0.0;
            double b1 = 0.0;
            double bS = 0.0;

            for (int i = 0; i < observationCount; i++) {
                double u = servoPwms[i];
                double s = approachSigns[i];
                double y = scratchAnglesRad[i];
                sUU += u * u;
                sU1 += u;
                sUS += u * s;
                s1S += s;
                sSS += s * s;
                bU += u * y;
                b1 += y;
                bS += s * y;
            }

            scratchMat9[0] = sUU;
            scratchMat9[1] = sU1;
            scratchMat9[2] = sUS;
            scratchMat9[3] = sU1;
            scratchMat9[4] = s11;
            scratchMat9[5] = s1S;
            scratchMat9[6] = sUS;
            scratchMat9[7] = s1S;
            scratchMat9[8] = sSS;

            scratchRhs3[0] = bU;
            scratchRhs3[1] = b1;
            scratchRhs3[2] = bS;

            if (MathUtil.solve3x3Into(scratchMat9, scratchRhs3, scratchSol3)) {
                double slope = scratchSol3[0];
                double intercept = scratchSol3[1];
                double backlashHalf = -scratchSol3[2];
                if (backlashHalf >= 0.0 && Math.abs(slope) > 1.0e-9) {
                    double sse = 0.0;
                    for (int i = 0; i < observationCount; i++) {
                        double pred = slope * servoPwms[i] + intercept
                                - approachSigns[i] * backlashHalf;
                        double err = scratchAnglesRad[i] - pred;
                        sse += err * err;
                    }
                    innerFit4[0] = slope;
                    innerFit4[1] = intercept;
                    innerFit4[2] = backlashHalf;
                    innerFit4[3] = sse;
                    return;
                }
            }
        }

        MathUtil.olsLinearInto(servoPwms, scratchAnglesRad, observationCount, scratchOls3);
        double slope = scratchOls3[0];
        double intercept = scratchOls3[1];
        double sse = 0.0;
        for (int i = 0; i < observationCount; i++) {
            double pred = slope * servoPwms[i] + intercept;
            double err = scratchAnglesRad[i] - pred;
            sse += err * err;
        }
        innerFit4[0] = slope;
        innerFit4[1] = intercept;
        innerFit4[2] = 0.0;
        innerFit4[3] = sse;
    }

    public void setFixedTurretOffsetXMeters(double offsetXM) {
        if (Double.isFinite(offsetXM)) {
            this.fixedTurretOffsetXMeters = MathUtil.clamp(offsetXM, -0.35, 0.35);
        }
    }

    public double getFixedTurretOffsetXMeters() {
        return fixedTurretOffsetXMeters;
    }

    public void setFixedTurretOffsetYMeters(double offsetYM) {
        if (Double.isFinite(offsetYM)) {
            this.fixedTurretOffsetYMeters = MathUtil.clamp(offsetYM, -0.25, 0.25);
        }
    }

    public double getFixedTurretOffsetYMeters() {
        return fixedTurretOffsetYMeters;
    }

    public void setSolvePivotOffsetX(boolean solveOffset) {
        this.solvePivotOffsetX = solveOffset;
    }

    public boolean isSolvePivotOffsetX() {
        return solvePivotOffsetX;
    }

    public void setSolvePivotOffsetY(boolean solveOffset) {
        this.solvePivotOffsetY = solveOffset;
    }

    public boolean isSolvePivotOffsetY() {
        return solvePivotOffsetY;
    }

    public TurretCalibrationResult getResult() {
        return result;
    }

    public int getObservationCount() {
        return observationCount;
    }

    public void setNominalHardwareSpecs(double programmedServoMaxDeg, double nominalGearRatio) {
        this.programmedServoMaxDeg = Math.max(10.0, programmedServoMaxDeg);
        this.nominalGearRatio = Math.max(0.1, nominalGearRatio);
    }

    public double getNominalGearRatio() {
        return nominalGearRatio;
    }
}
