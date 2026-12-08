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
    private static final double MAX_PINNED_SPEED_LEAD_M_PER_S = 0.55;
    private static final double APPROACH_BRAKING_LEAD_SEC = 0.112;
    private static final double APPROACH_OVERSPEED_GAIN = 2.25;
    private static final double TERMINAL_ACTUATOR_LEAD_SEC = 0.030;
    private static final double TERMINAL_MOTOR_LAG_LEAD_SEC = 0.158;
    private static final double TERMINAL_SENSOR_DELAY_COMP_SEC = 0.004;
    private static final double MAX_SETTLE_OMEGA_RAD_PER_SEC = 0.08;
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
    private final Vec2d scratchEndTangent = new Vec2d();
    private final Vec2d scratchFieldVel = new Vec2d();
    private final ChassisSpeeds scratchFieldSpeeds = new ChassisSpeeds();
    private final ChassisSpeeds scratchGvfRobotSpeeds = new ChassisSpeeds();

    private KodiPathChain activeChain = null;
    private int currentSegmentIndex = 0;
    private double currentT = 0.0;
    private double commandedSpeedMPerS = 0.0;
    private double flyByRadiusMeters = DEFAULT_FLY_BY_RADIUS_M;
    private double minTranslationalSpeedOverrideMPerS = Double.NaN;
    private double terminalSettleTimeoutSec = DEFAULT_TERMINAL_SETTLE_TIMEOUT_SEC;
    private double terminalHoldElapsedSec = 0.0;
    private double intExBody = 0.0;
    private double intEyBody = 0.0;
    private double intEHead = 0.0;
    private double settleDwellElapsedSec = 0.0;
    private double lastHeadingErrorRad = 0.0;
    private double termRefDistM = 0.0;
    private double termRefVelMPerS = 0.0;
    private double termRefDecelMPerS2 = 0.0;
    private boolean termProfileInitialized = false;
    private boolean terminalCaptureLatched = false;
    private boolean terminalFullAuthorityLatched = false;
    private boolean active = false;
    private boolean finished = true;

    /** Constructs a pre-allocated {@link KodiPursuitFollower}. */
    public KodiPursuitFollower() {
    }

    private void resetTerminalState() {
        this.terminalHoldElapsedSec = 0.0;
        this.intExBody = 0.0;
        this.intEyBody = 0.0;
        this.intEHead = 0.0;
        this.settleDwellElapsedSec = 0.0;
        this.termRefDistM = 0.0;
        this.termRefVelMPerS = 0.0;
        this.termRefDecelMPerS2 = 0.0;
        this.termProfileInitialized = false;
        this.terminalCaptureLatched = false;
        this.terminalFullAuthorityLatched = false;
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
        this.lastHeadingErrorRad = 0.0;
        resetTerminalState();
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
        resetTerminalState();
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
                resetTerminalState();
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
                resetTerminalState();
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
        if (!isFlyBy) {
            double aDecel = Math.max(constraints.maxDecelMPerS2, 1.0e-3);
            double aTau = aDecel * APPROACH_BRAKING_LEAD_SEC;
            double leadLimit = Math.max(0.0, Math.sqrt(aTau * aTau + 2.0 * aDecel * sRem) - aTau);
            if (leadLimit < targetSpeed) {
                targetSpeed = leadLimit;
            }
        }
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

        double rCap = Math.max(constraints.positionToleranceM, constraints.terminalCaptureRadiusM);
        boolean entersTerminalCapture = !isFlyBy
                && (currentT >= 0.94 || sRem <= rCap)
                && distToEnd <= rCap;
        if (!isFlyBy) {
            if (entersTerminalCapture) {
                terminalCaptureLatched = true;
            } else if (terminalCaptureLatched && distToEnd > 2.5 * rCap) {
                resetTerminalState();
            }
        } else if (terminalCaptureLatched) {
            resetTerminalState();
        }
        boolean inTerminalCapture = !isFlyBy && terminalCaptureLatched;

        boolean activeApproachOverspeedBraking = false;
        double approachOverspeed = 0.0;
        double approachBrakeWeight = 0.0;
        double preBrakeSpeedMPerS = targetSpeed;
        if (!isFlyBy
                && !terminalFullAuthorityLatched
                && Double.isFinite(measuredLinearSpeed)
                && sRem < 0.85
                && measuredLinearSpeed > targetSpeed + 0.02) {
            approachOverspeed = measuredLinearSpeed - (targetSpeed + 0.02);
            approachBrakeWeight = MathUtil.clamp((0.85 - sRem) / 0.45, 0.25, 1.0);
            commandedSpeedMPerS = Math.max(
                    0.0,
                    targetSpeed - APPROACH_OVERSPEED_GAIN * approachBrakeWeight * approachOverspeed);
            activeApproachOverspeedBraking = true;
        }

        double configuredStictionFloor = Double.isFinite(minTranslationalSpeedOverrideMPerS)
                ? minTranslationalSpeedOverrideMPerS
                : Math.max(0.0, constraints.minTranslationalSpeedMPerS);
        double stictionFloor = Math.min(configuredStictionFloor, constraints.maxVelMPerS);
        if (!inTerminalCapture
                && !activeApproachOverspeedBraking
                && distToEnd > constraints.positionToleranceM
                && commandedSpeedMPerS < stictionFloor) {
            commandedSpeedMPerS = stictionFloor;
        }

        velocityEnvelope.computeCentripetalFeedforwardInto(
                commandedSpeedMPerS,
                kappa,
                scratchNormalLeft,
                constraints.kCentripetal,
                scratchCentripetal);
        double centMag = scratchCentripetal.x * scratchNormalLeft.x + scratchCentripetal.y * scratchNormalLeft.y;
        double vCent = MathUtil.clamp(0.68 * centMag, -0.55 * Math.max(commandedSpeedMPerS, 0.25), 0.55 * Math.max(commandedSpeedMPerS, 0.25));
        boolean hasMeasured = (measuredRobotSpeeds != null);
        double vNormMeas = 0.0;
        if (hasMeasured && Double.isFinite(measuredRobotSpeeds.vx) && Double.isFinite(measuredRobotSpeeds.vy)) {
            double cosHApp = Math.cos(currentPose.heading);
            double sinHApp = Math.sin(currentPose.heading);
            double measFieldVx = measuredRobotSpeeds.vx * cosHApp - measuredRobotSpeeds.vy * sinHApp;
            double measFieldVy = measuredRobotSpeeds.vx * sinHApp + measuredRobotSpeeds.vy * cosHApp;
            vNormMeas = measFieldVx * scratchNormalLeft.x + measFieldVy * scratchNormalLeft.y;
        }
        double rawVx;
        double rawVy;
        double speedCap;
        if (activeApproachOverspeedBraking) {
            double gvfTan = scratchGvfDir.x * scratchTangent.x + scratchGvfDir.y * scratchTangent.y;
            double gvfNorm = scratchGvfDir.x * scratchNormalLeft.x + scratchGvfDir.y * scratchNormalLeft.y;
            double vTan = Math.max(
                    -0.55,
                    targetSpeed * gvfTan - APPROACH_OVERSPEED_GAIN * approachBrakeWeight * approachOverspeed);
            double normDriveSpeed = Math.max(preBrakeSpeedMPerS, Math.min(constraints.maxVelMPerS, 1.15));
            double vNormGvf = normDriveSpeed * gvfNorm;
            double vNorm = vNormGvf + vCent - (hasMeasured ? 0.65 * (vNormMeas - vNormGvf) : 0.0);
            rawVx = vTan * scratchTangent.x + vNorm * scratchNormalLeft.x;
            rawVy = vTan * scratchTangent.y + vNorm * scratchNormalLeft.y;
            speedCap = Math.min(Math.max(preBrakeSpeedMPerS, 0.70), constraints.maxVelMPerS);
        } else {
            double gvfTan = scratchGvfDir.x * scratchTangent.x + scratchGvfDir.y * scratchTangent.y;
            double gvfNorm = scratchGvfDir.x * scratchNormalLeft.x + scratchGvfDir.y * scratchNormalLeft.y;
            double vTan = commandedSpeedMPerS * gvfTan;
            double normDriveSpeed = (!isFlyBy && distToEnd > rCap)
                    ? Math.max(commandedSpeedMPerS, Math.min(constraints.maxVelMPerS, 0.85))
                    : commandedSpeedMPerS;
            double vNormGvf = normDriveSpeed * gvfNorm;
            double vNorm = vNormGvf + vCent - (hasMeasured ? 0.55 * (vNormMeas - vNormGvf) : 0.0);
            rawVx = vTan * scratchTangent.x + vNorm * scratchNormalLeft.x;
            rawVy = vTan * scratchTangent.y + vNorm * scratchNormalLeft.y;
            speedCap = commandedSpeedMPerS;
        }
        double rawMag = Math.sqrt(rawVx * rawVx + rawVy * rawVy);
        if (rawMag > speedCap && rawMag > MathUtil.EPSILON) {
            double scale = speedCap / rawMag;
            rawVx *= scale;
            rawVy *= scale;
        }
        scratchFieldVel.set(rawVx, rawVy);

        double baseProgress = (sTotal > MathUtil.EPSILON) ? (sCurr / sTotal) : 1.0;
        double progressFraction;
        if (inTerminalCapture) {
            double holdSpan = Math.max(1.0e-3, rCap - constraints.positionToleranceM);
            double holdBlend = MathUtil.clamp(
                    (rCap - Math.max(distToEnd, constraints.positionToleranceM)) / holdSpan,
                    0.0,
                    1.0);
            progressFraction = baseProgress + holdBlend * (1.0 - baseProgress);
        } else {
            progressFraction = baseProgress;
        }
        double measuredOmega = (hasMeasured && Double.isFinite(measuredRobotSpeeds.omega))
                ? measuredRobotSpeeds.omega
                : 0.0;
        double omegaGvf = headingController.computeOmega(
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
        this.lastHeadingErrorRad = headingController.getLastHeadingErrorRad();

        if (!inTerminalCapture) {
            resetTerminalState();
            scratchFieldSpeeds.set(rawVx, rawVy, omegaGvf);
            scratchFieldSpeeds.fieldToRobotInto(currentPose.heading, outRobotSpeeds);
            return;
        }

        terminalHoldElapsedSec += dt;
        scratchFieldSpeeds.set(rawVx, rawVy, omegaGvf);
        scratchFieldSpeeds.fieldToRobotInto(currentPose.heading, scratchGvfRobotSpeeds);

        double rFull = 0.94 * rCap;
        if (distToEnd <= rFull || currentT >= 0.99) {
            terminalFullAuthorityLatched = true;
        }
        double beta;
        if (terminalFullAuthorityLatched) {
            beta = 1.0;
        } else {
            double span = Math.max(1.0e-6, rCap - rFull);
            double u = MathUtil.clamp((rCap - distToEnd) / span, 0.0, 1.0);
            beta = u * u * (3.0 - 2.0 * u);
        }

        double targetTermHeading;
        if (seg.headingMode == HeadingController.HeadingMode.TANGENT) {
            curve.unitTangentInto(1.0, scratchEndTangent);
            targetTermHeading = Math.atan2(scratchEndTangent.y, scratchEndTangent.x);
        } else if (seg.headingMode == HeadingController.HeadingMode.TARGET_LOCK) {
            double dxLock = seg.targetLockPoint.x - currentPose.x;
            double dyLock = seg.targetLockPoint.y - currentPose.y;
            if (dxLock * dxLock + dyLock * dyLock > 1.0e-4) {
                targetTermHeading = Math.atan2(dyLock, dxLock);
            } else {
                targetTermHeading = currentPose.heading;
            }
        } else {
            targetTermHeading = seg.endHeadingRad;
        }

        double cosH = Math.cos(currentPose.heading);
        double sinH = Math.sin(currentPose.heading);
        double exB = dxEnd * cosH + dyEnd * sinH;
        double eyB = -dxEnd * sinH + dyEnd * cosH;
        double eHead = MathUtil.angleDiffRad(targetTermHeading, currentPose.heading);

        double vxM = (hasMeasured && Double.isFinite(measuredRobotSpeeds.vx)) ? measuredRobotSpeeds.vx : 0.0;
        double vyM = (hasMeasured && Double.isFinite(measuredRobotSpeeds.vy)) ? measuredRobotSpeeds.vy : 0.0;
        double wM = measuredOmega;

        double maxIntPos = (constraints.kITerminalPos > 1.0e-9)
                ? (Math.max(0.0, constraints.maxTerminalIntegralVelMPerS) / constraints.kITerminalPos)
                : 0.0;
        double maxIntHead = (constraints.kITerminalHeading > 1.0e-9)
                ? (Math.max(0.0, constraints.maxTerminalIntegralOmegaRadPerSec) / constraints.kITerminalHeading)
                : 0.0;
        intExBody = updateBoundedIntegral(
                intExBody,
                exB,
                constraints.terminalIntegralWindowM,
                0.25 * constraints.positionToleranceM,
                maxIntPos,
                dt);
        intEyBody = updateBoundedIntegral(
                intEyBody,
                eyB,
                constraints.terminalIntegralWindowM,
                0.25 * constraints.positionToleranceM,
                maxIntPos,
                dt);
        intEHead = updateBoundedIntegral(
                intEHead,
                eHead,
                constraints.terminalIntegralWindowRad,
                0.25 * constraints.headingToleranceRad,
                maxIntHead,
                dt);

        double aTerm = Math.max(constraints.maxDecelMPerS2, 1.0e-3);
        curve.unitTangentInto(1.0, scratchEndTangent);
        double axEndBx = scratchEndTangent.x * cosH + scratchEndTangent.y * sinH;
        double axEndBy = -scratchEndTangent.x * sinH + scratchEndTangent.y * cosH;
        double sAlong = exB * axEndBx + eyB * axEndBy;
        double vAlong = vxM * axEndBx + vyM * axEndBy;

        if (!termProfileInitialized) {
            if (terminalFullAuthorityLatched) {
                termProfileInitialized = true;
                termRefDistM = Math.max(0.0, sAlong);
                termRefVelMPerS = Math.max(0.0, vAlong);
                double effectiveStopDist = Math.max(
                        0.02,
                        termRefDistM - TERMINAL_SENSOR_DELAY_COMP_SEC * termRefVelMPerS);
                if (termRefVelMPerS > 0.45 && termRefDistM > 0.04) {
                    double neededDecel = (termRefVelMPerS * termRefVelMPerS) / (2.0 * effectiveStopDist);
                    if (neededDecel >= 0.45 * aTerm) {
                        termRefDecelMPerS2 = MathUtil.clamp(neededDecel, 0.45 * aTerm, 0.96 * aTerm);
                    } else {
                        termRefDecelMPerS2 = 0.0;
                    }
                } else {
                    termRefDecelMPerS2 = 0.0;
                }
            }
        } else if (termRefDecelMPerS2 > 0.0 && dt > 0.0) {
            if (sAlong <= 0.0 || termRefVelMPerS <= 0.0) {
                termRefVelMPerS = 0.0;
                termRefDistM = 0.0;
                termRefDecelMPerS2 = 0.0;
            } else {
                double prevVel = termRefVelMPerS;
                termRefVelMPerS = Math.max(0.0, termRefVelMPerS - termRefDecelMPerS2 * dt);
                termRefDistM = Math.max(0.0, termRefDistM - 0.5 * (prevVel + termRefVelMPerS) * dt);
                if (termRefVelMPerS <= 0.0 || termRefDistM <= 0.0) {
                    termRefVelMPerS = 0.0;
                    termRefDistM = 0.0;
                    termRefDecelMPerS2 = 0.0;
                }
            }
        }

        double vFfAlong = 0.0;
        double refExB = 0.0;
        double refEyB = 0.0;
        double refVxB = 0.0;
        double refVyB = 0.0;
        if (termRefDecelMPerS2 > 0.0 && termRefVelMPerS > 0.0) {
            double vFuture = Math.max(0.0, termRefVelMPerS - termRefDecelMPerS2 * TERMINAL_ACTUATOR_LEAD_SEC);
            double decelLead = (vFuture > 0.0)
                    ? termRefDecelMPerS2 * TERMINAL_MOTOR_LAG_LEAD_SEC * MathUtil.clamp(vFuture / 0.09, 0.0, 1.0)
                    : 0.0;
            vFfAlong = Math.max(-0.45, vFuture - decelLead);
            refExB = termRefDistM * axEndBx;
            refEyB = termRefDistM * axEndBy;
            refVxB = termRefVelMPerS * axEndBx;
            refVyB = termRefVelMPerS * axEndBy;
        }

        // Unified 2-DOF SE(2) terminal PIDF with genuine active reverse-plugging damping (-kD * v_meas)
        double vxPidB = vFfAlong * axEndBx
                + constraints.kPTerminalPosX * (exB - refExB)
                + constraints.kITerminalPos * intExBody
                - constraints.kDTerminalPosX * (vxM - refVxB);
        double vyPidB = vFfAlong * axEndBy
                + constraints.kPTerminalPosY * (eyB - refEyB)
                + constraints.kITerminalPos * intEyBody
                - constraints.kDTerminalPosY * (vyM - refVyB);
        double omegaPid = constraints.kPTerminalHeading * eHead
                + constraints.kITerminalHeading * intEHead
                - constraints.kDTerminalHeading * wM;

        double curvSpeedCap = (Math.abs(kappa) > 1.0e-5)
                ? Math.sqrt(Math.max(constraints.maxLateralAccelMPerS2, 1.0e-3) / Math.abs(kappa))
                : constraints.maxVelMPerS;
        double maxTermSpeed = Math.min(constraints.maxVelMPerS, Math.max(1.40, curvSpeedCap));
        double pidSpeedMag = Math.hypot(vxPidB, vyPidB);
        if (pidSpeedMag > maxTermSpeed && pidSpeedMag > MathUtil.EPSILON) {
            double s = maxTermSpeed / pidSpeedMag;
            vxPidB *= s;
            vyPidB *= s;
        }
        omegaPid = MathUtil.clamp(omegaPid, -constraints.maxOmegaRadPerSec, constraints.maxOmegaRadPerSec);

        double oneMinusBeta = 1.0 - beta;
        double vxCmdB = oneMinusBeta * scratchGvfRobotSpeeds.vx + beta * vxPidB;
        double vyCmdB = oneMinusBeta * scratchGvfRobotSpeeds.vy + beta * vyPidB;
        double omegaCmdB = oneMinusBeta * scratchGvfRobotSpeeds.omega + beta * omegaPid;

        this.commandedSpeedMPerS = Math.hypot(vxCmdB, vyCmdB);
        if (beta >= 0.5) {
            this.lastHeadingErrorRad = eHead;
        }

        boolean linVelOk = !hasMeasured
                || (Double.isFinite(measuredLinearSpeed) && measuredLinearSpeed <= constraints.settleVelocityMPerS);
        boolean angVelOk = !hasMeasured || (Math.abs(wM) <= MAX_SETTLE_OMEGA_RAD_PER_SEC);
        double headingErrorAbs = Math.abs(eHead);
        boolean inDwellGate = (distToEnd <= constraints.positionToleranceM)
                && (headingErrorAbs <= constraints.headingToleranceRad)
                && linVelOk
                && angVelOk;
        if (inDwellGate) {
            settleDwellElapsedSec += dt;
        } else {
            settleDwellElapsedSec = 0.0;
        }
        double reqDwell = Math.max(0.0, constraints.settleDwellSec);
        boolean settledNormally = inDwellGate && (settleDwellElapsedSec >= reqDwell - 1.0e-9);

        double evalMeasuredSpeed = (hasMeasured && Double.isFinite(measuredLinearSpeed))
                ? measuredLinearSpeed
                : commandedSpeedMPerS;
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
                resetTerminalState();
                outRobotSpeeds.clear();
                return;
            } else {
                active = false;
                finished = true;
                commandedSpeedMPerS = 0.0;
                resetTerminalState();
                outRobotSpeeds.clear();
                return;
            }
        }

        outRobotSpeeds.set(vxCmdB, vyCmdB, omegaCmdB);
    }

    private static double updateBoundedIntegral(
            double integral,
            double err,
            double window,
            double deadband,
            double maxAbsIntegral,
            double dt) {
        if (window <= 0.0 || maxAbsIntegral <= 0.0) {
            return 0.0;
        }
        if (Math.abs(err) > window || integral * err < 0.0) {
            return 0.0;
        }
        if (Math.abs(err) <= deadband || dt <= 0.0) {
            return MathUtil.clamp(integral, -maxAbsIntegral, maxAbsIntegral);
        }
        return MathUtil.clamp(integral + err * dt, -maxAbsIntegral, maxAbsIntegral);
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
        return lastHeadingErrorRad;
    }

    /**
     * Returns the accumulated continuous in-tolerance terminal dwell duration in seconds.
     *
     * @return current terminal settle dwell time in seconds
     */
    public double getSettleDwellElapsedSec() {
        return settleDwellElapsedSec;
    }
}
