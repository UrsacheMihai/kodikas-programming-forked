package org.kodikas.ftclib.localization;

import org.kodikas.ftclib.math.ChassisSpeeds;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Twist2d;

/**
 * Zero-allocation \(SE(2)\) odometry and low-authority advisory vision pose estimator.
 *
 * <p>Combines high-rate dead-wheel odometry (goBILDA Pinpoint) integrated via exact \(SE(2)\)
 * exponential map twists ({@link Twist2d#expInto}) with a multi-stage plausibility filter:</p>
 * <ul>
 *   <li><b>Pinpoint ESD / {@code NaN} Plausibility Gate</b>: Rejects any frame containing non-finite
 *       numbers or a single-tick translational jump \(\|\Delta p\| > 0.20\text{ m/tick}\). On a glitch,
 *       increments {@link #getEsdGlitchCount()} and coasts for 1 tick using the last valid robot
 *       velocity vector \(\text{Twist2d}(v_x \Delta t, v_y \Delta t, \omega \Delta t)\).</li>
 *   <li><b>Low-Authority Advisory Fiducial Drift Nudge</b>: Rejects vision measurements during
 *       camera pitch servo transit (\(< 120\text{ ms}\)), high chassis rotation (\(|\omega| > 115^\circ/\text{s}\)),
 *       or large position discrepancy (\(> 0.45\text{ m}\)). Valid observations apply a gentle
 *       complementary drift nudge (\(\alpha = 0.06\)) clamped to at most \(15\text{ mm/frame}\)
 *       (\(0.015\text{ m}\)) after compensating for camera-to-turret parallax.</li>
 * </ul>
 *
 * <p>Allocation guarantee: {@code 0 bytes/tick} in {@link #updateOdometry} and {@link #fuseVision}.</p>
 */
public final class PoseEstimator {

    /** Maximum plausible single-tick odometry displacement in meters before ESD glitch rejection. */
    public static final double DEFAULT_MAX_STEP_METERS_PER_TICK = 0.20;

    /** Maximum plausible single-tick odometry heading jump in radians before ESD glitch rejection. */
    public static final double DEFAULT_MAX_HEADING_STEP_RAD_PER_TICK = 0.55;

    /** Maximum consecutive ESD glitch ticks allowed to coast on last valid velocity before zeroing velocity. */
    public static final int MAX_CONSECUTIVE_GLITCH_COAST_TICKS = 5;

    /** Low-authority complementary filter gain for advisory AprilTag translation drift nudges. */
    public static final double DEFAULT_VISION_ALPHA = 0.06;

    /** Maximum translational vision correction step per frame in meters (15 mm/frame). */
    public static final double DEFAULT_MAX_VISION_NUDGE_METERS = 0.015;

    /** Maximum allowable vision-to-odometry discrepancy in meters before outlier rejection. */
    public static final double DEFAULT_MAX_VISION_OUTLIER_METERS = 0.45;

    /** Mandatory vision blankout window in seconds after a camera pitch servo movement (120 ms). */
    public static final double DEFAULT_PITCH_TRANSIT_BLANKOUT_SEC = 0.120;

    /** Maximum robot angular speed in deg/s for accepting fiducial pose measurements. */
    public static final double DEFAULT_MAX_VISION_OMEGA_DEG_PER_SEC = 115.0;

    /** Minimum confirmed multi-tag count required for post-ESD vision heading re-anchoring. */
    public static final int DEFAULT_MIN_HEADING_REANCHOR_TAG_COUNT = 2;

    /** Maximum average fiducial distance in meters for high-confidence multi-tag heading re-anchoring. */
    public static final double DEFAULT_MAX_HEADING_REANCHOR_DIST_METERS = 2.20;

    /** Complementary heading blend factor applied during post-ESD multi-tag heading re-anchoring. */
    public static final double DEFAULT_HEADING_REANCHOR_ALPHA = 0.65;

    /** Residual heading discrepancy threshold in radians below which post-ESD re-anchoring marks converged. */
    public static final double HEADING_REANCHOR_CONVERGED_RAD = Math.toRadians(1.5);

    private static final int HISTORY_CAPACITY = 64;
    private static final double MAX_LATENCY_COMPENSATION_SEC = 0.25;
    private static final double SMALL_ANGLE_EPS = 1.0e-5;

    private final Pose2d estimatedPose = new Pose2d();
    private final Pose2d lastRawPinpointPose = new Pose2d();
    private final Pose2d lastGlitchCandidateRawPose = new Pose2d();
    private final ChassisSpeeds lastValidRobotVelocity = new ChassisSpeeds();
    private final ChassisSpeeds lastValidFieldVelocity = new ChassisSpeeds();

    private final Twist2d scratchTwist = new Twist2d();
    private final Pose2d scratchCorrectedVisionPose = new Pose2d();

    private final double[] histTimeSec = new double[HISTORY_CAPACITY];
    private final double[] histX = new double[HISTORY_CAPACITY];
    private final double[] histY = new double[HISTORY_CAPACITY];
    private final double[] histHeading = new double[HISTORY_CAPACITY];
    private int histHead = 0;
    private int histCount = 0;
    private double elapsedTimeSec = 0.0;

    private double maxStepMetersPerTick = DEFAULT_MAX_STEP_METERS_PER_TICK;
    private double maxHeadingStepRadPerTick = DEFAULT_MAX_HEADING_STEP_RAD_PER_TICK;
    private double visionAlpha = DEFAULT_VISION_ALPHA;
    private double maxVisionNudgeMeters = DEFAULT_MAX_VISION_NUDGE_METERS;
    private double maxVisionOutlierMeters = DEFAULT_MAX_VISION_OUTLIER_METERS;
    private double pitchTransitBlankoutSec = DEFAULT_PITCH_TRANSIT_BLANKOUT_SEC;
    private double maxVisionOmegaRadPerSec = Math.toRadians(DEFAULT_MAX_VISION_OMEGA_DEG_PER_SEC);

    private double camOffsetXMeters = 0.0;
    private double camOffsetYMeters = 0.0;
    private double turretOffsetXMeters = 0.0;
    private double turretOffsetYMeters = 0.0;
    private boolean applyCameraToTurretParallax = false;

    private boolean initialized = false;
    private boolean hasGlitchCandidatePose = false;
    private boolean headingReanchorNeeded = false;
    private boolean autoVisionHeadingReanchorOnEsd = true;
    private int consecutiveGlitchTicks = 0;
    private int esdGlitchCount = 0;
    private int visionAcceptedCount = 0;
    private int visionRejectedCount = 0;
    private int visionHeadingReanchorCount = 0;

    /** Constructs a pose estimator initialized at the field origin \((0, 0, 0)\). */
    public PoseEstimator() {
    }

    /**
     * Constructs a pose estimator seeded at the specified initial field pose.
     *
     * @param initialPose initial robot pose in field NWU coordinates
     */
    public PoseEstimator(Pose2d initialPose) {
        resetPose(initialPose);
    }

    /**
     * Resets the estimated pose and raw odometry anchor to {@code pose}.
     *
     * @param pose new robot pose in field NWU coordinates
     */
    public void resetPose(Pose2d pose) {
        resetPose(pose.x, pose.y, pose.heading);
    }

    /**
     * Resets the estimated pose and raw odometry anchor to \((x, y, \text{headingRad})\).
     *
     * @param x          field X in meters (NWU)
     * @param y          field Y in meters (NWU)
     * @param headingRad field heading in radians (NWU, +CCW)
     */
    public void resetPose(double x, double y, double headingRad) {
        double wrappedHeading = MathUtil.wrapAngleRad(headingRad);
        this.estimatedPose.set(x, y, wrappedHeading);
        this.lastRawPinpointPose.set(x, y, wrappedHeading);
        this.lastValidRobotVelocity.clear();
        this.lastValidFieldVelocity.clear();
        this.initialized = true;
        this.hasGlitchCandidatePose = false;
        this.headingReanchorNeeded = false;
        this.consecutiveGlitchTicks = 0;
        this.histHead = 0;
        this.histCount = 0;
        pushHistory(this.elapsedTimeSec, x, y, wrappedHeading);
    }

    /**
     * Resets the estimated field pose while anchoring the raw Pinpoint baseline separately.
     *
     * @param fieldPose       initial robot field pose
     * @param rawPinpointPose current raw Pinpoint sensor reading
     */
    public void resetPose(Pose2d fieldPose, Pose2d rawPinpointPose) {
        double wrappedFieldH = MathUtil.wrapAngleRad(fieldPose.heading);
        this.estimatedPose.set(fieldPose.x, fieldPose.y, wrappedFieldH);
        this.lastRawPinpointPose.set(
                rawPinpointPose.x,
                rawPinpointPose.y,
                MathUtil.wrapAngleRad(rawPinpointPose.heading));
        this.lastValidRobotVelocity.clear();
        this.lastValidFieldVelocity.clear();
        this.initialized = true;
        this.hasGlitchCandidatePose = false;
        this.headingReanchorNeeded = false;
        this.consecutiveGlitchTicks = 0;
        this.histHead = 0;
        this.histCount = 0;
        pushHistory(this.elapsedTimeSec, fieldPose.x, fieldPose.y, wrappedFieldH);
    }

    private void pushHistory(double timeSec, double x, double y, double heading) {
        histTimeSec[histHead] = timeSec;
        histX[histHead] = x;
        histY[histHead] = y;
        histHeading[histHead] = heading;
        histHead = (histHead + 1) & (HISTORY_CAPACITY - 1);
        if (histCount < HISTORY_CAPACITY) {
            histCount++;
        }
    }

    /**
     * Updates the \(SE(2)\) odometry estimate from a raw Pinpoint sensor read, enforcing the
     * ESD / {@code NaN} plausibility gate (\(\|\Delta p\| \le 0.20\text{ m/tick}\) and
     * \(|\Delta\theta| \le 0.55\text{ rad/tick}\)).
     *
     * <p>If a corrupt sample ({@code NaN}/{@code Inf} or step jump) is detected,
     * the sample is rejected, {@link #getEsdGlitchCount()} is incremented, and the estimator
     * coasts for up to {@link #MAX_CONSECUTIVE_GLITCH_COAST_TICKS} ticks using
     * {@code lastValidRobotVelocity * dtSeconds} via {@link Twist2d#expInto}.</p>
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param rawX          raw Pinpoint X position in meters
     * @param rawY          raw Pinpoint Y position in meters
     * @param rawHeadingRad raw Pinpoint heading in radians
     * @param rawVxRobot    raw robot-frame forward velocity (+X) in m/s
     * @param rawVyRobot    raw robot-frame lateral velocity (+Y) in m/s
     * @param rawOmega      raw angular velocity (+CCW) in rad/s
     * @param dtSeconds     loop delta time in seconds
     * @return {@code true} if the sample was valid and integrated; {@code false} if rejected as an ESD glitch
     */
    public boolean updateOdometry(
            double rawX,
            double rawY,
            double rawHeadingRad,
            double rawVxRobot,
            double rawVyRobot,
            double rawOmega,
            double dtSeconds) {

        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > 0.0) ? Math.min(dtSeconds, 0.10) : 0.0;
        elapsedTimeSec += safeDt;
        boolean finitePose = Double.isFinite(rawX) && Double.isFinite(rawY) && Double.isFinite(rawHeadingRad);
        boolean finiteVel = Double.isFinite(rawVxRobot) && Double.isFinite(rawVyRobot) && Double.isFinite(rawOmega);

        if (!initialized) {
            if (!finitePose) {
                esdGlitchCount++;
                return false;
            }
            double wrapped = MathUtil.wrapAngleRad(rawHeadingRad);
            estimatedPose.set(rawX, rawY, wrapped);
            lastRawPinpointPose.set(rawX, rawY, wrapped);
            if (finiteVel) {
                lastValidRobotVelocity.set(rawVxRobot, rawVyRobot, rawOmega);
                lastValidRobotVelocity.robotToFieldInto(estimatedPose.heading, lastValidFieldVelocity);
            }
            initialized = true;
            consecutiveGlitchTicks = 0;
            pushHistory(elapsedTimeSec, estimatedPose.x, estimatedPose.y, estimatedPose.heading);
            return true;
        }

        if (!finitePose) {
            coastOnGlitch(safeDt);
            hasGlitchCandidatePose = false;
            pushHistory(elapsedTimeSec, estimatedPose.x, estimatedPose.y, estimatedPose.heading);
            return false;
        }

        double wrappedRawHeading = MathUtil.wrapAngleRad(rawHeadingRad);

        // If the previous tick had a finite jump glitch, check whether Pinpoint permanently re-anchored
        if (hasGlitchCandidatePose) {
            double distFromAnchor = Math.hypot(rawX - lastRawPinpointPose.x, rawY - lastRawPinpointPose.y);
            double distFromCandidate = Math.hypot(rawX - lastGlitchCandidateRawPose.x, rawY - lastGlitchCandidateRawPose.y);
            double headFromAnchor = Math.abs(MathUtil.angleDiffRad(wrappedRawHeading, lastRawPinpointPose.heading));
            double headFromCandidate = Math.abs(MathUtil.angleDiffRad(wrappedRawHeading, lastGlitchCandidateRawPose.heading));
            if ((distFromAnchor > maxStepMetersPerTick || headFromAnchor > maxHeadingStepRadPerTick)
                    && distFromCandidate <= maxStepMetersPerTick
                    && headFromCandidate <= maxHeadingStepRadPerTick) {
                if (headFromAnchor > maxHeadingStepRadPerTick) {
                    headingReanchorNeeded = true;
                }
                lastRawPinpointPose.copyFrom(lastGlitchCandidateRawPose);
            }
            hasGlitchCandidatePose = false;
        }

        double deltaFieldX = rawX - lastRawPinpointPose.x;
        double deltaFieldY = rawY - lastRawPinpointPose.y;
        double stepDistance = Math.hypot(deltaFieldX, deltaFieldY);

        double prevRawHeading = lastRawPinpointPose.heading;
        double dtheta = MathUtil.angleDiffRad(wrappedRawHeading, prevRawHeading);

        if (stepDistance > maxStepMetersPerTick || Math.abs(dtheta) > maxHeadingStepRadPerTick) {
            if (Math.abs(dtheta) > maxHeadingStepRadPerTick) {
                headingReanchorNeeded = true;
            }
            lastGlitchCandidateRawPose.set(rawX, rawY, wrappedRawHeading);
            hasGlitchCandidatePose = true;
            coastOnGlitch(safeDt);
            pushHistory(elapsedTimeSec, estimatedPose.x, estimatedPose.y, estimatedPose.heading);
            return false;
        }

        consecutiveGlitchTicks = 0;

        // Rotate raw field displacement into the previous raw body frame
        double cosPrev = Math.cos(prevRawHeading);
        double sinPrev = Math.sin(prevRawHeading);
        double dxBody = deltaFieldX * cosPrev + deltaFieldY * sinPrev;
        double dyBody = -deltaFieldX * sinPrev + deltaFieldY * cosPrev;

        // Exact SE(2) logarithm to recover local twist (dx, dy, dtheta)
        double halfDtheta = 0.5 * dtheta;
        double sOverNormSq;
        double cOverNormSq = halfDtheta;
        if (Math.abs(dtheta) < SMALL_ANGLE_EPS) {
            sOverNormSq = 1.0 - (dtheta * dtheta) / 12.0;
        } else {
            sOverNormSq = halfDtheta / Math.tan(halfDtheta);
        }

        double twistDx = sOverNormSq * dxBody + cOverNormSq * dyBody;
        double twistDy = -cOverNormSq * dxBody + sOverNormSq * dyBody;

        scratchTwist.set(twistDx, twistDy, dtheta);
        scratchTwist.expInto(estimatedPose, estimatedPose);
        lastRawPinpointPose.set(rawX, rawY, wrappedRawHeading);

        if (finiteVel) {
            lastValidRobotVelocity.set(rawVxRobot, rawVyRobot, rawOmega);
            lastValidRobotVelocity.robotToFieldInto(estimatedPose.heading, lastValidFieldVelocity);
        } else if (safeDt > 1.0e-5) {
            lastValidRobotVelocity.set(twistDx / safeDt, twistDy / safeDt, dtheta / safeDt);
            lastValidRobotVelocity.robotToFieldInto(estimatedPose.heading, lastValidFieldVelocity);
        }

        pushHistory(elapsedTimeSec, estimatedPose.x, estimatedPose.y, estimatedPose.heading);
        return true;
    }

    private void coastOnGlitch(double dtSeconds) {
        esdGlitchCount++;
        consecutiveGlitchTicks++;
        headingReanchorNeeded = true;
        if (consecutiveGlitchTicks > MAX_CONSECUTIVE_GLITCH_COAST_TICKS) {
            lastValidRobotVelocity.clear();
            lastValidFieldVelocity.clear();
            return;
        }
        if (dtSeconds > 0.0) {
            scratchTwist.set(
                    lastValidRobotVelocity.vx * dtSeconds,
                    lastValidRobotVelocity.vy * dtSeconds,
                    lastValidRobotVelocity.omega * dtSeconds);
            scratchTwist.expInto(estimatedPose, estimatedPose);
            scratchTwist.expInto(lastRawPinpointPose, lastRawPinpointPose);
            lastValidRobotVelocity.robotToFieldInto(estimatedPose.heading, lastValidFieldVelocity);
        }
    }

    /**
     * Fuses a low-authority advisory AprilTag vision measurement into the translational pose estimate.
     *
     * <p>Rejects the measurement if:</p>
     * <ul>
     *   <li>{@code !measurement.valid} or non-finite coordinates,</li>
     *   <li>{@code timeSincePitchServoMoveSec < 0.120} (120 ms pitch servo transit blankout),</li>
     *   <li>{@code |currentOmegaRadPerSec| > toRadians(115.0)}, or</li>
     *   <li>Latency-compensated position discrepancy \(\|p_{\text{vis}} - p_{\text{hist}}\| > 0.45\text{ m}\).</li>
     * </ul>
     *
     * <p>When accepted, applies the distance/area-weighted advisory nudge
     * \(\Delta p = \alpha_{\text{eff}} (p_{\text{vis}} - p_{\text{hist}})\), vector-clamped so
     * \(\|\Delta p\| \le 0.015\text{ m}\) (15 mm/frame).</p>
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param measurement                pre-allocated vision observation
     * @param currentOmegaRadPerSec      current robot yaw rate in rad/s
     * @param timeSincePitchServoMoveSec elapsed time in seconds since the last camera pitch servo command
     * @return {@code true} if the vision measurement was accepted and fused; {@code false} if rejected
     */
    public boolean fuseVision(
            VisionMeasurement measurement,
            double currentOmegaRadPerSec,
            double timeSincePitchServoMoveSec) {
        if (measurement == null || !measurement.valid) {
            visionRejectedCount++;
            return false;
        }
        if (!Double.isFinite(measurement.measuredFieldPose.x)
                || !Double.isFinite(measurement.measuredFieldPose.y)) {
            visionRejectedCount++;
            return false;
        }
        if (timeSincePitchServoMoveSec < pitchTransitBlankoutSec) {
            visionRejectedCount++;
            return false;
        }
        if (!Double.isFinite(currentOmegaRadPerSec)
                || Math.abs(currentOmegaRadPerSec) > maxVisionOmegaRadPerSec) {
            visionRejectedCount++;
            return false;
        }

        double refX = estimatedPose.x;
        double refY = estimatedPose.y;
        double refHeading = estimatedPose.heading;

        if (Double.isFinite(measurement.latencySeconds)
                && measurement.latencySeconds > 0.0
                && histCount > 0) {
            double clampedLatency = MathUtil.clamp(measurement.latencySeconds, 0.0, MAX_LATENCY_COMPENSATION_SEC);
            double targetTime = elapsedTimeSec - clampedLatency;
            int newestIdx = (histHead - 1 + HISTORY_CAPACITY) & (HISTORY_CAPACITY - 1);
            int oldestIdx = (histHead - histCount + HISTORY_CAPACITY) & (HISTORY_CAPACITY - 1);
            if (targetTime >= histTimeSec[newestIdx]) {
                refX = histX[newestIdx];
                refY = histY[newestIdx];
                refHeading = histHeading[newestIdx];
            } else if (targetTime <= histTimeSec[oldestIdx]) {
                refX = histX[oldestIdx];
                refY = histY[oldestIdx];
                refHeading = histHeading[oldestIdx];
            } else {
                for (int s = 0; s < histCount - 1; s++) {
                    int idx1 = (newestIdx - s + HISTORY_CAPACITY) & (HISTORY_CAPACITY - 1);
                    int idx0 = (idx1 - 1 + HISTORY_CAPACITY) & (HISTORY_CAPACITY - 1);
                    double t0 = histTimeSec[idx0];
                    double t1 = histTimeSec[idx1];
                    if (targetTime >= t0 && targetTime <= t1) {
                        double span = t1 - t0;
                        double frac = (span > 1.0e-9) ? ((targetTime - t0) / span) : 1.0;
                        refX = histX[idx0] + frac * (histX[idx1] - histX[idx0]);
                        refY = histY[idx0] + frac * (histY[idx1] - histY[idx0]);
                        refHeading = MathUtil.wrapAngleRad(
                                histHeading[idx0] + frac * MathUtil.angleDiffRad(histHeading[idx1], histHeading[idx0]));
                        break;
                    }
                }
            }
        }

        if (applyCameraToTurretParallax) {
            measurement.applyCameraToTurretParallaxInto(
                    camOffsetXMeters,
                    camOffsetYMeters,
                    turretOffsetXMeters,
                    turretOffsetYMeters,
                    refHeading,
                    scratchCorrectedVisionPose);
        } else {
            scratchCorrectedVisionPose.copyFrom(measurement.measuredFieldPose);
        }

        double errX = scratchCorrectedVisionPose.x - refX;
        double errY = scratchCorrectedVisionPose.y - refY;
        double discrepancyMeters = Math.hypot(errX, errY);

        if (discrepancyMeters > maxVisionOutlierMeters) {
            visionRejectedCount++;
            return false;
        }

        double distanceWeight = 1.0;
        if (Double.isFinite(measurement.tagDistanceMeters) && measurement.tagDistanceMeters > 0.0) {
            distanceWeight = MathUtil.clamp(
                    1.5 / Math.max(0.75, measurement.tagDistanceMeters),
                    0.4,
                    1.35);
        }
        double areaWeight = 1.0;
        if (Double.isFinite(measurement.tagAreaPercent) && measurement.tagAreaPercent > 0.0) {
            areaWeight = MathUtil.clamp(0.85 + 0.10 * measurement.tagAreaPercent, 0.75, 1.25);
        }
        double effectiveAlpha = MathUtil.clamp(visionAlpha * distanceWeight * areaWeight, 0.0, 1.0);

        double nudgeX = effectiveAlpha * errX;
        double nudgeY = effectiveAlpha * errY;
        double nudgeMag = Math.hypot(nudgeX, nudgeY);

        if (nudgeMag > maxVisionNudgeMeters && nudgeMag > 1.0e-12) {
            double scale = maxVisionNudgeMeters / nudgeMag;
            nudgeX *= scale;
            nudgeY *= scale;
        }

        estimatedPose.x += nudgeX;
        estimatedPose.y += nudgeY;
        for (int i = 0; i < histCount; i++) {
            int idx = (histHead - 1 - i + HISTORY_CAPACITY) & (HISTORY_CAPACITY - 1);
            histX[idx] += nudgeX;
            histY[idx] += nudgeY;
        }

        if (autoVisionHeadingReanchorOnEsd
                && headingReanchorNeeded
                && measurement.tagCount >= DEFAULT_MIN_HEADING_REANCHOR_TAG_COUNT
                && Double.isFinite(measurement.tagDistanceMeters)
                && measurement.tagDistanceMeters > 0.0
                && measurement.tagDistanceMeters <= DEFAULT_MAX_HEADING_REANCHOR_DIST_METERS
                && Double.isFinite(measurement.measuredFieldPose.heading)) {
            applyLatencyCompensatedHeadingBlend(
                    measurement.measuredFieldPose.heading,
                    refHeading,
                    DEFAULT_HEADING_REANCHOR_ALPHA);
        }

        visionAcceptedCount++;
        return true;
    }

    private void applyLatencyCompensatedHeadingBlend(
            double measuredHeadingRad,
            double historicalRefHeadingRad,
            double blendAlpha) {
        double headingDeltaSinceCapture = MathUtil.angleDiffRad(estimatedPose.heading, historicalRefHeadingRad);
        double latencyCompVisionHeading = MathUtil.wrapAngleRad(measuredHeadingRad + headingDeltaSinceCapture);
        double headingErr = MathUtil.angleDiffRad(latencyCompVisionHeading, estimatedPose.heading);
        double stepRad = MathUtil.clamp(blendAlpha, 0.0, 1.0) * headingErr;
        estimatedPose.heading = MathUtil.wrapAngleRad(estimatedPose.heading + stepRad);
        for (int i = 0; i < histCount; i++) {
            int idx = (histHead - 1 - i + HISTORY_CAPACITY) & (HISTORY_CAPACITY - 1);
            histHeading[idx] = MathUtil.wrapAngleRad(histHeading[idx] + stepRad);
        }
        lastValidRobotVelocity.robotToFieldInto(estimatedPose.heading, lastValidFieldVelocity);
        if (Math.abs(headingErr - stepRad) <= HEADING_REANCHOR_CONVERGED_RAD) {
            headingReanchorNeeded = false;
        }
        visionHeadingReanchorCount++;
    }

    /**
     * Re-anchors robot heading from a high-confidence multi-tag fiducial observation
     * ({@code tagCount >= 2 && avgDistMeters <= 2.20 m}) following an IMU reset or ESD coast event,
     * while preserving Pinpoint gyro authority during normal play when {@code !isHeadingReanchorNeeded()}.
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param measurement                pre-allocated vision observation containing {@code measuredFieldPose.heading}
     * @param tagCount                   number of confirmed fiducial markers in the multi-tag solve
     * @param avgDistMeters              average camera-to-tag distance in meters
     * @param currentOmegaRadPerSec      current robot yaw rate in rad/s
     * @param timeSincePitchServoMoveSec elapsed time in seconds since the last camera pitch servo command
     * @return {@code true} if heading was re-anchored; {@code false} if gates were not satisfied
     */
    public boolean fuseVisionHeading(
            VisionMeasurement measurement,
            int tagCount,
            double avgDistMeters,
            double currentOmegaRadPerSec,
            double timeSincePitchServoMoveSec) {
        if (!headingReanchorNeeded || measurement == null || !measurement.valid) {
            return false;
        }
        if (tagCount < DEFAULT_MIN_HEADING_REANCHOR_TAG_COUNT
                || !Double.isFinite(avgDistMeters)
                || avgDistMeters <= 0.0
                || avgDistMeters > DEFAULT_MAX_HEADING_REANCHOR_DIST_METERS
                || !Double.isFinite(measurement.measuredFieldPose.heading)) {
            return false;
        }
        if (timeSincePitchServoMoveSec < pitchTransitBlankoutSec) {
            return false;
        }
        if (!Double.isFinite(currentOmegaRadPerSec)
                || Math.abs(currentOmegaRadPerSec) > maxVisionOmegaRadPerSec) {
            return false;
        }
        double refHeading = estimatedPose.heading;
        if (Double.isFinite(measurement.latencySeconds)
                && measurement.latencySeconds > 0.0
                && histCount > 0) {
            double clampedLatency = MathUtil.clamp(measurement.latencySeconds, 0.0, MAX_LATENCY_COMPENSATION_SEC);
            double targetTime = elapsedTimeSec - clampedLatency;
            int newestIdx = (histHead - 1 + HISTORY_CAPACITY) & (HISTORY_CAPACITY - 1);
            int oldestIdx = (histHead - histCount + HISTORY_CAPACITY) & (HISTORY_CAPACITY - 1);
            if (targetTime >= histTimeSec[newestIdx]) {
                refHeading = histHeading[newestIdx];
            } else if (targetTime <= histTimeSec[oldestIdx]) {
                refHeading = histHeading[oldestIdx];
            } else {
                for (int s = 0; s < histCount - 1; s++) {
                    int idx1 = (newestIdx - s + HISTORY_CAPACITY) & (HISTORY_CAPACITY - 1);
                    int idx0 = (idx1 - 1 + HISTORY_CAPACITY) & (HISTORY_CAPACITY - 1);
                    double t0 = histTimeSec[idx0];
                    double t1 = histTimeSec[idx1];
                    if (targetTime >= t0 && targetTime <= t1) {
                        double span = t1 - t0;
                        double frac = (span > 1.0e-9) ? ((targetTime - t0) / span) : 1.0;
                        refHeading = MathUtil.wrapAngleRad(
                                histHeading[idx0] + frac * MathUtil.angleDiffRad(histHeading[idx1], histHeading[idx0]));
                        break;
                    }
                }
            }
        }
        applyLatencyCompensatedHeadingBlend(
                measurement.measuredFieldPose.heading,
                refHeading,
                1.0);
        return true;
    }

    /** Marks the heading estimate as requiring a multi-tag vision heading re-anchor (e.g., after IMU/Pinpoint reset). */
    public void requestVisionHeadingReanchor() {
        this.headingReanchorNeeded = true;
    }

    /** Clears any pending post-ESD vision heading re-anchor request. */
    public void clearVisionHeadingReanchor() {
        this.headingReanchorNeeded = false;
    }

    /** Returns {@code true} if an IMU reset or ESD coast event has armed multi-tag vision heading re-anchoring. */
    public boolean isHeadingReanchorNeeded() {
        return headingReanchorNeeded;
    }

    /** Enables or disables automatic multi-tag heading re-anchoring inside {@link #fuseVision} after ESD events. */
    public void setAutoVisionHeadingReanchorOnEsd(boolean enabled) {
        this.autoVisionHeadingReanchorOnEsd = enabled;
    }

    public boolean isAutoVisionHeadingReanchorOnEsd() {
        return autoVisionHeadingReanchorOnEsd;
    }

    public int getVisionHeadingReanchorCount() {
        return visionHeadingReanchorCount;
    }

    /**
     * Configures the camera and turret planar offsets in the robot NWU frame for automatic
     * parallax compensation during {@link #fuseVision}.
     *
     * @param camOffsetXMeters    camera forward offset (+X, meters)
     * @param camOffsetYMeters    camera lateral offset (+Y, meters)
     * @param turretOffsetXMeters turret pivot forward offset (+X, meters)
     * @param turretOffsetYMeters turret pivot lateral offset (+Y, meters)
     */
    public void setParallaxOffsets(
            double camOffsetXMeters,
            double camOffsetYMeters,
            double turretOffsetXMeters,
            double turretOffsetYMeters) {
        this.camOffsetXMeters = camOffsetXMeters;
        this.camOffsetYMeters = camOffsetYMeters;
        this.turretOffsetXMeters = turretOffsetXMeters;
        this.turretOffsetYMeters = turretOffsetYMeters;
    }

    /**
     * Configures whether {@link #fuseVision} should subtract the camera-to-turret planar lever arm
     * from {@link VisionMeasurement#measuredFieldPose}. Defaults to {@code false} because Limelight
     * {@code botpose_MT2} / {@code botpose} is already expressed at robot center.
     *
     * @param apply {@code true} to apply camera-to-turret parallax subtraction; {@code false} for robot-center botpose
     */
    public void setApplyCameraToTurretParallax(boolean apply) {
        this.applyCameraToTurretParallax = apply;
    }

    public boolean isApplyCameraToTurretParallax() {
        return applyCameraToTurretParallax;
    }

    public void setMaxHeadingStepRadPerTick(double maxHeadingStepRadPerTick) {
        this.maxHeadingStepRadPerTick = Math.max(0.05, maxHeadingStepRadPerTick);
    }

    public double getMaxHeadingStepRadPerTick() {
        return maxHeadingStepRadPerTick;
    }

    public Pose2d getEstimatedPose() {
        return estimatedPose;
    }

    public void getEstimatedPoseInto(Pose2d outPose) {
        outPose.copyFrom(estimatedPose);
    }

    public Pose2d getLastRawPinpointPose() {
        return lastRawPinpointPose;
    }

    public ChassisSpeeds getLastValidRobotVelocity() {
        return lastValidRobotVelocity;
    }

    public ChassisSpeeds getLastValidFieldVelocity() {
        return lastValidFieldVelocity;
    }

    public int getEsdGlitchCount() {
        return esdGlitchCount;
    }

    public int getVisionAcceptedCount() {
        return visionAcceptedCount;
    }

    public int getVisionRejectedCount() {
        return visionRejectedCount;
    }

    public void setMaxStepMetersPerTick(double maxStepMetersPerTick) {
        this.maxStepMetersPerTick = Math.max(0.01, maxStepMetersPerTick);
    }

    public double getMaxStepMetersPerTick() {
        return maxStepMetersPerTick;
    }

    public void setVisionParameters(
            double visionAlpha,
            double maxVisionNudgeMeters,
            double maxVisionOutlierMeters,
            double pitchTransitBlankoutSec,
            double maxVisionOmegaDegPerSec) {
        this.visionAlpha = MathUtil.clamp(visionAlpha, 0.0, 1.0);
        this.maxVisionNudgeMeters = Math.max(0.0, maxVisionNudgeMeters);
        this.maxVisionOutlierMeters = Math.max(0.0, maxVisionOutlierMeters);
        this.pitchTransitBlankoutSec = Math.max(0.0, pitchTransitBlankoutSec);
        this.maxVisionOmegaRadPerSec = Math.toRadians(Math.max(0.0, maxVisionOmegaDegPerSec));
    }
}
