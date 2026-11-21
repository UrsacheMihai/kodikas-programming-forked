package org.kodikas.ftclib.kodipursuit;

import org.kodikas.ftclib.command.KodiScheduler;
import org.kodikas.ftclib.math.ChassisSpeeds;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

/**
 * Zero-Allocation ({@code 0 bytes/tick}) Holistic Spatial Trajectory Follower combining
 * 3-step damped Newton-Raphson projection ({@link ArcLengthTable}), Algebraic Unit-Norm
 * Guided Vector Fields ({@link GuidedVectorField}), Analytical Curvature Dynamic Braking
 * ({@link VelocityEnvelope}), and Feedforward-PD Heading Control ({@link HeadingController}).
 *
 * <p>Distinguishes seamlessly between intermediate fly-by transitions ({@code endVelocityMPerS > 0})
 * and terminal spatial PD settle hold ({@code endVelocityMPerS == 0}) at {@code B(1.0)}.</p>
 */
public final class KodiPursuitFollower {
    private static final double DEFAULT_FLY_BY_RADIUS_M = 0.085;
    private static final double TERMINAL_HOLD_KP = 4.2;
    private static final double MAX_PINNED_SPEED_LEAD_M_PER_S = 0.55;
    /** Default terminal carpet stiction breakaway speed floor in meters/second ({@code 0.10 m/s}). */
    public static final double DEFAULT_MIN_TRANSLATIONAL_SPEED_M_PER_S = 0.10;
    /** Legacy alias for {@link #DEFAULT_MIN_TRANSLATIONAL_SPEED_M_PER_S}. */
    public static final double DEFAULT_MIN_STICTION_SPEED_M_PER_S = DEFAULT_MIN_TRANSLATIONAL_SPEED_M_PER_S;
    public static final double DEFAULT_TERMINAL_SETTLE_TIMEOUT_SEC = 1.25;

    private final GuidedVectorField gvf = new GuidedVectorField();
    private final VelocityEnvelope velocityEnvelope = new VelocityEnvelope();
    private final HeadingController headingController = new HeadingController();

    private final Vec2d scratchRobotPos = new Vec2d();
    private final Vec2d scratchGvfDir = new Vec2d();
    private final Vec2d scratchTangent = new Vec2d();
    private final Vec2d scratchNormalLeft = new Vec2d();
    private final Vec2d scratchCentripetal = new Vec2d();
    private final Vec2d scratchEndPoint = new Vec2d();
    private final Vec2d scratchFieldVel = new Vec2d();
    private final ChassisSpeeds scratchFieldSpeeds = new ChassisSpeeds();

    private KodiPathChain activeChain = null;
    private int currentSegmentIndex = 0;
    private double currentT = 0.0;
    private double commandedSpeedMPerS = 0.0;
    private double flyByRadiusMeters = DEFAULT_FLY_BY_RADIUS_M;
    private double minTranslationalSpeedOverrideMPerS = Double.NaN;
    private double terminalSettleTimeoutSec = DEFAULT_TERMINAL_SETTLE_TIMEOUT_SEC;
    private double terminalHoldElapsedSec = 0.0;
    private boolean active = false;
    private boolean finished = true;

    /** Constructs a pre-allocated {@link KodiPursuitFollower}. */
    public KodiPursuitFollower() {
    }

    /**
     * Starts following {@code chain} from segment {@code 0} and resets all segment spatial triggers.
     *
     * @param chain pre-built path chain to follow
     */
    public void start(KodiPathChain chain) {
        this.activeChain = chain;
        this.currentSegmentIndex = 0;
        this.currentT = 0.0;
        this.commandedSpeedMPerS = 0.0;
        this.terminalHoldElapsedSec = 0.0;
        if (chain == null || chain.size() == 0) {
            this.active = false;
            this.finished = true;
            return;
        }
        for (int i = 0; i < chain.size(); i++) {
            chain.getSegment(i).resetTriggers();
        }
        this.active = true;
        this.finished = false;
    }

    /**
     * Cancels the currently active path chain and marks the follower inactive.
     */
    public void cancel() {
        this.active = false;
        this.finished = true;
        this.commandedSpeedMPerS = 0.0;
        this.terminalHoldElapsedSec = 0.0;
    }

    /**
     * Configures the lookahead hand-off radius in meters for intermediate fly-by segments
     * ({@code endVelocityMPerS > 0}).
     *
     * @param flyByRadiusMeters hand-off distance threshold in meters
     */
    public void setFlyByRadiusMeters(double flyByRadiusMeters) {
        this.flyByRadiusMeters = Math.max(0.01, flyByRadiusMeters);
    }

    /**
     * Configures an explicit follower-wide minimum translational breakaway speed in meters/second
     * applied when {@code distToEnd > positionToleranceM} to overcome foam-tile stiction.
     *
     * @param minTranslationalSpeedMPerS minimum translational speed in m/s ({@code >= 0.0})
     */
    public void setMinTranslationalSpeedMPerS(double minTranslationalSpeedMPerS) {
        if (Double.isFinite(minTranslationalSpeedMPerS)) {
            this.minTranslationalSpeedOverrideMPerS = Math.max(0.0, minTranslationalSpeedMPerS);
        }
    }

    /**
     * Returns the configured minimum translational breakaway speed in meters/second.
     *
     * @return minimum translational speed in m/s
     */
    public double getMinTranslationalSpeedMPerS() {
        return Double.isFinite(minTranslationalSpeedOverrideMPerS)
                ? minTranslationalSpeedOverrideMPerS
                : DEFAULT_MIN_TRANSLATIONAL_SPEED_M_PER_S;
    }

    public void setMinStictionSpeedMPerS(double minStictionSpeedMPerS) {
        setMinTranslationalSpeedMPerS(minStictionSpeedMPerS);
    }

    public double getMinStictionSpeedMPerS() {
        return getMinTranslationalSpeedMPerS();
    }

    public void setTerminalSettleTimeoutSec(double terminalSettleTimeoutSec) {
        this.terminalSettleTimeoutSec = Math.max(0.10, terminalSettleTimeoutSec);
    }

    public double getTerminalSettleTimeoutSec() {
        return terminalSettleTimeoutSec;
    }

    /**
     * Executes one control loop update without a {@link KodiScheduler} reference and writes
     * robot-centric NWU {@link ChassisSpeeds} into {@code outRobotSpeeds}.
     *
     * @param currentPose         current estimated robot pose in field NWU coordinates
     * @param measuredRobotSpeeds current measured robot-centric speeds (may be {@code null})
     * @param dtSeconds           loop timestep in seconds
     * @param outRobotSpeeds      pre-allocated destination struct for robot-centric velocity commands
     */
    public void update(
            Pose2d currentPose,
            ChassisSpeeds measuredRobotSpeeds,
            double dtSeconds,
            ChassisSpeeds outRobotSpeeds) {
        update(currentPose, measuredRobotSpeeds, dtSeconds, null, outRobotSpeeds);
    }

    /**
     * Executes one control loop update with strictly {@code 0 bytes/tick} heap allocations:
     * projects pose onto the active spline, fires spatial event triggers on {@code scheduler},
     * handles fly-by vs. spatial-settle segment transitions, evaluates GVF + curvature braking +
     * heading PD/FF, and writes robot-centric NWU {@code (vx, vy, omega)} into {@code outRobotSpeeds}.
     *
     * @param currentPose         current estimated robot pose in field NWU coordinates
     * @param measuredRobotSpeeds current measured robot-centric speeds (may be {@code null})
     * @param dtSeconds           loop timestep in seconds
     * @param scheduler           command scheduler for spatial triggers (may be {@code null})
     * @param outRobotSpeeds      pre-allocated destination struct for robot-centric velocity commands
     */
    public void update(
            Pose2d currentPose,
            ChassisSpeeds measuredRobotSpeeds,
            double dtSeconds,
            KodiScheduler scheduler,
            ChassisSpeeds outRobotSpeeds) {
        if (!active || finished || activeChain == null || currentSegmentIndex >= activeChain.size()) {
            outRobotSpeeds.clear();
            active = false;
            finished = true;
            return;
        }

        currentPose.positionInto(scratchRobotPos);

        KodiPathSegment seg = activeChain.getSegment(currentSegmentIndex);
        BezierCurve curve = seg.curve;
        ArcLengthTable table = seg.arcLengthTable;
        PathConstraints constraints = seg.constraints;

        currentT = table.project(curve, scratchRobotPos, currentT);
        double sCurr = table.sAtT(currentT);
        double sTotal = table.totalLength();
        double sRem = Math.max(0.0, sTotal - sCurr);

        seg.evaluateTriggers(currentT, sRem, scheduler);

        boolean isFlyBy = seg.endVelocityMPerS > MathUtil.EPSILON;
        if (isFlyBy && (currentT >= 0.99 || sRem <= flyByRadiusMeters)) {
            seg.evaluateTriggers(1.0, 0.0, scheduler);
            if (currentSegmentIndex + 1 < activeChain.size()) {
                currentSegmentIndex++;
                seg = activeChain.getSegment(currentSegmentIndex);
                curve = seg.curve;
                table = seg.arcLengthTable;
                constraints = seg.constraints;
                currentT = table.project(curve, scratchRobotPos, 0.0);
                sCurr = table.sAtT(currentT);
                sTotal = table.totalLength();
                sRem = Math.max(0.0, sTotal - sCurr);
                seg.evaluateTriggers(currentT, sRem, scheduler);
                isFlyBy = seg.endVelocityMPerS > MathUtil.EPSILON;
            } else {
                active = false;
                finished = true;
                outRobotSpeeds.clear();
                return;
            }
        }

        gvf.computeInto(curve, currentT, scratchRobotPos, constraints.kGvf, scratchGvfDir);
        gvf.getLastUnitTangentInto(scratchTangent);
        gvf.getLastUnitNormalLeftInto(scratchNormalLeft);

        double targetSpeed = velocityEnvelope.computeTargetSpeed(
                curve, table, currentT, constraints, seg.endVelocityMPerS);

        double measuredLinearSpeed = (measuredRobotSpeeds != null)
                ? Math.sqrt(measuredRobotSpeeds.vx * measuredRobotSpeeds.vx
                        + measuredRobotSpeeds.vy * measuredRobotSpeeds.vy)
                : Double.NaN;
        double dt = Math.max(0.0, dtSeconds);
        if (dt > 0.0) {
            double maxStepUp = constraints.maxAccelMPerS2 * dt;
            double antiWindupPrev = Double.isFinite(measuredLinearSpeed)
                    ? Math.min(commandedSpeedMPerS, measuredLinearSpeed + MAX_PINNED_SPEED_LEAD_M_PER_S)
                    : commandedSpeedMPerS;
            double seedSpeed = Math.max(antiWindupPrev, 0.20);
            if (targetSpeed > seedSpeed + maxStepUp) {
                commandedSpeedMPerS = seedSpeed + maxStepUp;
            } else {
                commandedSpeedMPerS = targetSpeed;
            }
        } else {
            commandedSpeedMPerS = targetSpeed;
        }

        curve.evalInto(1.0, scratchEndPoint);
        double dxEnd = scratchEndPoint.x - scratchRobotPos.x;
        double dyEnd = scratchEndPoint.y - scratchRobotPos.y;
        double distToEnd = Math.sqrt(dxEnd * dxEnd + dyEnd * dyEnd);
        double kappa = curve.curvature(currentT);

        boolean inTerminalHold = !isFlyBy && (currentT >= 0.98 || sRem <= 0.12 || distToEnd <= 0.12);
        double configuredStictionFloor = Double.isFinite(minTranslationalSpeedOverrideMPerS)
                ? minTranslationalSpeedOverrideMPerS
                : Math.max(0.0, constraints.minTranslationalSpeedMPerS);
        double stictionFloor = Math.min(configuredStictionFloor, constraints.maxVelMPerS);
        double fvx;
        double fvy;

        if (inTerminalHold) {
            terminalHoldElapsedSec += dt;
            double holdSpeed;
            if (distToEnd <= constraints.positionToleranceM) {
                holdSpeed = 0.0;
            } else {
                double propSpeed = Math.min(constraints.maxVelMPerS, TERMINAL_HOLD_KP * distToEnd);
                double decelEnvelope = Math.sqrt(2.0 * Math.max(constraints.maxDecelMPerS2, 0.5) * distToEnd);
                double rawHoldSpeed = Math.min(propSpeed, decelEnvelope);
                holdSpeed = Math.max(rawHoldSpeed, stictionFloor);
            }
            commandedSpeedMPerS = holdSpeed;
            if (distToEnd > MathUtil.EPSILON && holdSpeed > 0.0) {
                fvx = holdSpeed * (dxEnd / distToEnd);
                fvy = holdSpeed * (dyEnd / distToEnd);
            } else {
                fvx = 0.0;
                fvy = 0.0;
            }
        } else {
            terminalHoldElapsedSec = 0.0;
            if (distToEnd > constraints.positionToleranceM && commandedSpeedMPerS < stictionFloor) {
                commandedSpeedMPerS = stictionFloor;
            }
            velocityEnvelope.computeCentripetalFeedforwardInto(
                    commandedSpeedMPerS,
                    kappa,
                    scratchNormalLeft,
                    constraints.kCentripetal,
                    scratchCentripetal);
            double latNorm = 1.0 / Math.max(constraints.maxLateralAccelMPerS2, 1.0);
            double latRatio = MathUtil.clamp(
                    constraints.kCentripetal * commandedSpeedMPerS * commandedSpeedMPerS * kappa * latNorm,
                    -0.35,
                    0.35);
            double vCent = latRatio * commandedSpeedMPerS * 0.25;
            double rawVx = commandedSpeedMPerS * scratchGvfDir.x + vCent * scratchNormalLeft.x;
            double rawVy = commandedSpeedMPerS * scratchGvfDir.y + vCent * scratchNormalLeft.y;
            double rawMag = Math.sqrt(rawVx * rawVx + rawVy * rawVy);
            if (rawMag > commandedSpeedMPerS && rawMag > MathUtil.EPSILON) {
                double scale = commandedSpeedMPerS / rawMag;
                rawVx *= scale;
                rawVy *= scale;
            }
            fvx = rawVx;
            fvy = rawVy;
        }

        scratchFieldVel.set(fvx, fvy);

        double baseProgress = (sTotal > MathUtil.EPSILON) ? (sCurr / sTotal) : 1.0;
        double progressFraction;
        if (inTerminalHold) {
            double holdSpan = Math.max(1.0e-3, 0.12 - constraints.positionToleranceM);
            double holdBlend = MathUtil.clamp(
                    (0.12 - Math.max(distToEnd, constraints.positionToleranceM)) / holdSpan,
                    0.0,
                    1.0);
            progressFraction = baseProgress + holdBlend * (1.0 - baseProgress);
        } else {
            progressFraction = baseProgress;
        }
        double measuredOmega = (measuredRobotSpeeds != null) ? measuredRobotSpeeds.omega : 0.0;
        double omegaCmd = headingController.computeOmega(
                seg.headingMode,
                currentPose,
                measuredOmega,
                scratchTangent,
                kappa,
                commandedSpeedMPerS,
                scratchFieldVel,
                progressFraction,
                sTotal,
                seg.startHeadingRad,
                seg.endHeadingRad,
                seg.targetLockPoint,
                constraints);

        if (!isFlyBy) {
            double evalMeasuredSpeed = Double.isFinite(measuredLinearSpeed)
                    ? measuredLinearSpeed
                    : commandedSpeedMPerS;
            double headingErrorAbs = (seg.headingMode == HeadingController.HeadingMode.CONSTANT
                    || seg.headingMode == HeadingController.HeadingMode.INTERPOLATED)
                    ? Math.abs(MathUtil.angleDiffRad(seg.endHeadingRad, currentPose.heading))
                    : Math.abs(headingController.getLastHeadingErrorRad());
            boolean settledNormally = distToEnd <= constraints.positionToleranceM
                    && headingErrorAbs <= constraints.headingToleranceRad
                    && (evalMeasuredSpeed <= constraints.settleVelocityMPerS
                            && commandedSpeedMPerS <= constraints.settleVelocityMPerS);
            double timeoutPosScale = (evalMeasuredSpeed <= constraints.settleVelocityMPerS) ? 2.50 : 1.75;
            double timeoutHeadingScale = (evalMeasuredSpeed <= constraints.settleVelocityMPerS) ? 2.00 : 1.75;
            boolean settledByTimeout = terminalHoldElapsedSec >= terminalSettleTimeoutSec
                    && distToEnd <= timeoutPosScale * constraints.positionToleranceM
                    && headingErrorAbs <= timeoutHeadingScale * constraints.headingToleranceRad;
            if (settledNormally || settledByTimeout) {
                seg.evaluateTriggers(1.0, 0.0, scheduler);
                if (currentSegmentIndex + 1 < activeChain.size()) {
                    currentSegmentIndex++;
                    currentT = 0.0;
                    commandedSpeedMPerS = 0.0;
                    terminalHoldElapsedSec = 0.0;
                } else {
                    active = false;
                    finished = true;
                    outRobotSpeeds.clear();
                    return;
                }
            }
        }

        scratchFieldSpeeds.set(fvx, fvy, omegaCmd);
        scratchFieldSpeeds.fieldToRobotInto(currentPose.heading, outRobotSpeeds);
    }

    /**
     * Returns {@code true} while the follower is actively tracking a path chain.
     *
     * @return {@code true} if active
     */
    public boolean isActive() {
        return active && !finished;
    }

    /**
     * Returns {@code true} once the active path chain has completed all segments and settled.
     *
     * @return {@code true} if finished
     */
    public boolean isFinished() {
        return finished;
    }

    /**
     * Returns the index of the currently tracked {@link KodiPathSegment}.
     *
     * @return current segment index
     */
    public int getCurrentSegmentIndex() {
        return currentSegmentIndex;
    }

    /**
     * Returns the most recently projected spline parameter {@code t^* in [0, 1]}.
     *
     * @return projected curve parameter
     */
    public double getCurrentT() {
        return currentT;
    }

    /**
     * Returns the most recently commanded translational speed in meters/second.
     *
     * @return commanded speed in m/s
     */
    public double getCommandedSpeedMPerS() {
        return commandedSpeedMPerS;
    }

    /**
     * Returns the signed normal cross-track error {@code e_n} from the most recent tick in meters.
     *
     * @return signed cross-track error in meters
     */
    public double getLastSignedCrossTrackError() {
        return gvf.getLastSignedCrossTrackError();
    }

    /**
     * Returns the unsigned Euclidean cross-track distance {@code ||p - B(t^*)||} from the most
     * recent tick in meters.
     *
     * @return unsigned cross-track error in meters
     */
    public double getLastCrossTrackErrorAbs() {
        return gvf.getLastCrossTrackErrorAbs();
    }

    /**
     * Returns the signed heading error in radians from the most recent tick.
     *
     * @return signed heading error in radians
     */
    public double getLastHeadingErrorRad() {
        return headingController.getLastHeadingErrorRad();
    }
}
