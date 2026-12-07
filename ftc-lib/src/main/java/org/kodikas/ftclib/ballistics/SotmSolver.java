package org.kodikas.ftclib.ballistics;

import org.kodikas.ftclib.math.ChassisSpeeds;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

/**
 * Zero-allocation 4-step fixed-point contraction Shoot-on-the-Move (SOTM) ballistic solver.
 *
 * <p>Solves the coupled nonlinear time-of-flight equation in the right-handed NWU frame
 * ({@code +X = Forward}, {@code +Y = Left}, {@code +Yaw = Counter-Clockwise}):</p>
 * <ol>
 *   <li>Transforms the turret pivot offset \((x_t, y_t)\) into field-frame launch coordinates
 *       \(p_{\text{launch}}\) and tangential velocity \(v_{\text{launch}} = v_{\text{robot}} + \omega \times r_{\text{turret}}\).</li>
 *   <li>Executes 4 fixed-point contraction iterations:
 *       \(d^{(k)} = \|p_{\text{virt}}^{(k)} - p_{\text{launch}}\|\),
 *       \(p_{\text{virt}}^{(k+1)} = p_{\text{target}} - v_{\text{launch}} T_{\text{of}}(d^{(k)})\).</li>
 *   <li>Applies line-of-sight angular rate feedforward \(\dot{\psi}_{\text{los}}\) and servo transit
 *       phase-lag compensation \(\tau_{\text{servo}} = 0.035\text{ s}\).</li>
 *   <li>Partitions control across the \(\pm 63.64^\circ\) (\(350^\circ / 2.75\)) physical travel,
 *       \(\pm 60.0^\circ\) software soft stop, \(\pm 55.0^\circ\) drivetrain heading-assist hand-off,
 *       \(> 70.0^\circ\) rear blind-spot / front-extension stow law at \(0.0^\circ\), and Schmitt-trigger
 *       firing interlock (\(\le 1.8^\circ\) entry, \(\le 3.5^\circ\) hold).</li>
 * </ol>
 *
 * <p>Allocation guarantee: {@code 0 bytes/tick} inside all {@code solve(...)} methods.</p>
 */
public final class SotmSolver {

    /** Number of fixed-point contraction iterations for virtual target convergence. */
    public static final int CONTRACTION_ITERATIONS = 4;

    /** Maximum fixed-point contraction iterations with early convergence check. */
    public static final int MAX_CONTRACTION_ITERATIONS = 8;

    /** Convergence tolerance in meters for fixed-point virtual target iteration. */
    public static final double CONTRACTION_CONVERGENCE_TOL_M = 1.0e-4;

    /** Default Axon Max MK2 programmed total travel in degrees. */
    public static final double DEFAULT_SERVO_MAX_DEG = 350.0;

    /** Default external turret ring-to-pinion gear reduction ratio (2.75 : 1). */
    public static final double DEFAULT_GEAR_RATIO = 2.75;

    /**
     * Physical hard-stop half-angle in degrees: {@code 350.0 / (2.0 * 2.75) = 63.63636363636363 deg}.
     */
    public static final double DEFAULT_PHYSICAL_HARD_STOP_DEG =
            DEFAULT_SERVO_MAX_DEG / (2.0 * DEFAULT_GEAR_RATIO);

    /** Software soft-stop half-angle in degrees (3.64 deg safety margin before physical hard stop). */
    public static final double DEFAULT_SOFT_LIMIT_DEG = 60.0;

    /** Heading-assist onset half-angle in degrees (5.0 deg before software soft stop). */
    public static final double DEFAULT_ASSIST_ONSET_DEG = 55.0;

    /** Rear blind-spot threshold half-angle in degrees beyond which the turret stows at 0 deg. */
    public static final double DEFAULT_BLIND_SPOT_DEG = 70.0;

    /** Recommended rear blind-spot Schmitt-trigger entry threshold in degrees. */
    public static final double DEFAULT_BLIND_SPOT_ENTER_DEG = 72.0;

    /** Recommended rear blind-spot Schmitt-trigger exit threshold in degrees. */
    public static final double DEFAULT_BLIND_SPOT_EXIT_DEG = 64.0;

    /** Recommended EMA smoothing factor alpha in (0, 1] for 250 Hz chassis velocity filtering. */
    public static final double DEFAULT_FILTER_ALPHA = 0.22;

    /** Default time-invariant velocity EMA filter time constant in seconds (16 ms). */
    public static final double DEFAULT_VELOCITY_FILTER_TAU_SEC = 0.016;

    /** Default loop timestep in seconds assumed by legacy {@code solve(...)} overloads without explicit {@code dtSeconds}. */
    public static final double DEFAULT_SOLVE_DT_SEC = 0.008;

    /** Recommended post-EMA stationary linear velocity deadband in m/s. */
    public static final double DEFAULT_STATIONARY_VEL_DEADBAND_M_PER_S = 0.03;

    /** Recommended post-EMA stationary angular velocity deadband in rad/s. */
    public static final double DEFAULT_STATIONARY_OMEGA_DEADBAND_RAD_PER_SEC = 0.04;

    /** Minimum allowed velocity EMA smoothing factor alpha. */
    private static final double MIN_FILTER_ALPHA = 0.01;

    /** Maximum allowed velocity EMA smoothing factor alpha (1.0 = unsmoothed passthrough). */
    private static final double MAX_FILTER_ALPHA = 1.0;

    /** Angular reversal deadband in radians before flipping gear backlash compensation sign. */
    private static final double BACKLASH_HYSTERESIS_RAD = Math.toRadians(0.15);

    /** Default turret servo transit phase lag in seconds (35 ms). */
    public static final double DEFAULT_SERVO_PHASE_LAG_SEC = 0.035;

    /** Default Schmitt-trigger aim entry tolerance in degrees (<= 1.8 deg). */
    public static final double DEFAULT_ENTER_TOLERANCE_DEG = 1.8;

    /** Default Schmitt-trigger aim hold tolerance in degrees (<= 3.5 deg). */
    public static final double DEFAULT_HOLD_TOLERANCE_DEG = 3.5;

    /** Default proportional gain (1/s) for soft-stop chassis heading assist. */
    public static final double DEFAULT_ASSIST_KP = 3.2;

    /** Default maximum chassis rotational assist velocity in rad/s. */
    public static final double DEFAULT_MAX_ASSIST_OMEGA_RAD_PER_SEC = 3.5;

    /** Default normalized center PWM corresponding to 0.0 deg (+X robot centerline). */
    public static final double DEFAULT_CENTER_PWM = 0.50;

    private BallisticProfile profile;
    private double turretOffsetXMeters;
    private double turretOffsetYMeters;

    private double servoMaxDeg;
    private double gearRatio;
    private double physicalHardStopRad;
    private double softLimitRad;
    private double assistOnsetRad;
    private double blindSpotRad;
    private double blindSpotEnterRad;
    private double blindSpotExitRad;
    private double servoPhaseLagSec;
    private double enterToleranceRad;
    private double holdToleranceRad;
    private double kPAssist;
    private double maxAssistOmegaRadPerSec;
    private double centerPwm;
    private double dragVelocityInheritance = 1.0;

    private double velocityFilterAlpha = MAX_FILTER_ALPHA;
    private double velocityFilterTimeConstantSec = DEFAULT_VELOCITY_FILTER_TAU_SEC;
    private boolean useTimeConstantFilter = false;
    private double stationaryVelDeadbandMPerS = 0.0;
    private double stationaryOmegaDeadbandRadPerSec = 0.0;
    private boolean filterInitialized = false;
    private double filteredFieldVx = 0.0;
    private double filteredFieldVy = 0.0;
    private double filteredOmega = 0.0;

    private double feederLatencySec = 0.0;
    private double backlashHalfAngleRad = 0.0;
    private double backlashAnchorYawRad = 0.0;
    private double lastTurretDirectionSign = 0.0;
    private boolean turretDirectionInitialized = false;

    private boolean readyLatched;
    private boolean blindSpotLatched;
    private double blindSpotTurnSign = 0.0;

    /**
     * Constructs a solver using the given {@link BallisticProfile} and default physical constants.
     *
     * @param profile empirical distance-to-hood/ToF/power lookup profile
     */
    public SotmSolver(BallisticProfile profile) {
        this(profile, 0.0, 0.0);
    }

    /**
     * Constructs a solver with explicit turret pivot offsets in the robot NWU frame.
     *
     * @param profile             empirical distance-to-hood/ToF/power lookup profile
     * @param turretOffsetXMeters longitudinal offset of turret pivot from robot center (+X forward, meters)
     * @param turretOffsetYMeters lateral offset of turret pivot from robot center (+Y left, meters)
     */
    public SotmSolver(
            BallisticProfile profile,
            double turretOffsetXMeters,
            double turretOffsetYMeters) {
        if (profile == null) {
            throw new IllegalArgumentException("BallisticProfile must not be null");
        }
        this.profile = profile;
        this.turretOffsetXMeters = turretOffsetXMeters;
        this.turretOffsetYMeters = turretOffsetYMeters;

        this.servoMaxDeg = DEFAULT_SERVO_MAX_DEG;
        this.gearRatio = DEFAULT_GEAR_RATIO;
        this.physicalHardStopRad = Math.toRadians(DEFAULT_PHYSICAL_HARD_STOP_DEG);
        this.softLimitRad = Math.toRadians(DEFAULT_SOFT_LIMIT_DEG);
        this.assistOnsetRad = Math.toRadians(DEFAULT_ASSIST_ONSET_DEG);
        this.blindSpotRad = Math.toRadians(DEFAULT_BLIND_SPOT_DEG);
        this.blindSpotEnterRad = this.blindSpotRad;
        this.blindSpotExitRad = this.blindSpotRad;
        this.servoPhaseLagSec = DEFAULT_SERVO_PHASE_LAG_SEC;
        this.enterToleranceRad = Math.toRadians(DEFAULT_ENTER_TOLERANCE_DEG);
        this.holdToleranceRad = Math.toRadians(DEFAULT_HOLD_TOLERANCE_DEG);
        this.kPAssist = DEFAULT_ASSIST_KP;
        this.maxAssistOmegaRadPerSec = DEFAULT_MAX_ASSIST_OMEGA_RAD_PER_SEC;
        this.centerPwm = DEFAULT_CENTER_PWM;
        this.velocityFilterAlpha = MAX_FILTER_ALPHA;
        this.velocityFilterTimeConstantSec = DEFAULT_VELOCITY_FILTER_TAU_SEC;
        this.useTimeConstantFilter = false;
        this.stationaryVelDeadbandMPerS = 0.0;
        this.stationaryOmegaDeadbandRadPerSec = 0.0;
        this.filterInitialized = false;
        this.filteredFieldVx = 0.0;
        this.filteredFieldVy = 0.0;
        this.filteredOmega = 0.0;
        this.feederLatencySec = 0.0;
        this.backlashHalfAngleRad = 0.0;
        this.backlashAnchorYawRad = 0.0;
        this.lastTurretDirectionSign = 0.0;
        this.turretDirectionInitialized = false;
        this.readyLatched = false;
        this.blindSpotLatched = false;
    }

    /**
     * Solves the complete Shoot-on-the-Move ballistic solution in-place with zero heap allocations.
     *
     * <p>Assumes the turret servo tracks the commanded clamped turret angle when computing aim error.
     * Use {@link #solve(Pose2d, ChassisSpeeds, Vec2d, int, boolean, boolean, boolean, double, ShotSolution)}
     * when comparing against an externally measured or rate-estimated turret azimuth.</p>
     *
     * @param robotPose              current robot pose in field NWU coordinates
     * @param fieldVelocity          current robot velocity in field NWU coordinates (vx, vy, omega)
     * @param targetFieldPos         fixed goal coordinates in field NWU coordinates
     * @param gamePieceCount         current number of game pieces held
     * @param intakeActive           true if intake is actively running
     * @param frontExtensionDeployed true if the front intake mechanism is deployed
     * @param shootRequested         true if the driver/auton is actively requesting a shot
     * @param outSolution            pre-allocated output structure populated in-place
     */
    public void solve(
            Pose2d robotPose,
            ChassisSpeeds fieldVelocity,
            Vec2d targetFieldPos,
            int gamePieceCount,
            boolean intakeActive,
            boolean frontExtensionDeployed,
            boolean shootRequested,
            ShotSolution outSolution) {
        solvePrimitives(
                robotPose.x,
                robotPose.y,
                robotPose.heading,
                fieldVelocity.vx,
                fieldVelocity.vy,
                fieldVelocity.omega,
                targetFieldPos.x,
                targetFieldPos.y,
                gamePieceCount,
                intakeActive,
                frontExtensionDeployed,
                shootRequested,
                Double.NaN,
                DEFAULT_SOLVE_DT_SEC,
                outSolution);
    }

    /**
     * Solves the complete Shoot-on-the-Move ballistic solution in-place with explicit loop timestep
     * {@code dtSeconds} for time-invariant velocity EMA filtering.
     *
     * @param robotPose              current robot pose in field NWU coordinates
     * @param fieldVelocity          current robot velocity in field NWU coordinates (vx, vy, omega)
     * @param targetFieldPos         fixed goal coordinates in field NWU coordinates
     * @param dtSeconds              loop timestep in seconds
     * @param gamePieceCount         current number of game pieces held
     * @param intakeActive           true if intake is actively running
     * @param frontExtensionDeployed true if the front intake mechanism is deployed
     * @param shootRequested         true if the driver/auton is actively requesting a shot
     * @param outSolution            pre-allocated output structure populated in-place
     */
    public void solve(
            Pose2d robotPose,
            ChassisSpeeds fieldVelocity,
            Vec2d targetFieldPos,
            double dtSeconds,
            int gamePieceCount,
            boolean intakeActive,
            boolean frontExtensionDeployed,
            boolean shootRequested,
            ShotSolution outSolution) {
        solvePrimitives(
                robotPose.x,
                robotPose.y,
                robotPose.heading,
                fieldVelocity.vx,
                fieldVelocity.vy,
                fieldVelocity.omega,
                targetFieldPos.x,
                targetFieldPos.y,
                gamePieceCount,
                intakeActive,
                frontExtensionDeployed,
                shootRequested,
                Double.NaN,
                dtSeconds,
                outSolution);
    }

    /**
     * Solves the complete Shoot-on-the-Move ballistic solution in-place using an explicit
     * measured/estimated relative turret azimuth for Schmitt-trigger readiness gating.
     *
     * @param robotPose              current robot pose in field NWU coordinates
     * @param fieldVelocity          current robot velocity in field NWU coordinates (vx, vy, omega)
     * @param targetFieldPos         fixed goal coordinates in field NWU coordinates
     * @param gamePieceCount         current number of game pieces held
     * @param intakeActive           true if intake is actively running
     * @param frontExtensionDeployed true if the front intake mechanism is deployed
     * @param shootRequested         true if the driver/auton is actively requesting a shot
     * @param measuredTurretYawRad   current actual/estimated turret yaw in robot NWU radians
     * @param outSolution            pre-allocated output structure populated in-place
     */
    public void solve(
            Pose2d robotPose,
            ChassisSpeeds fieldVelocity,
            Vec2d targetFieldPos,
            int gamePieceCount,
            boolean intakeActive,
            boolean frontExtensionDeployed,
            boolean shootRequested,
            double measuredTurretYawRad,
            ShotSolution outSolution) {
        solvePrimitives(
                robotPose.x,
                robotPose.y,
                robotPose.heading,
                fieldVelocity.vx,
                fieldVelocity.vy,
                fieldVelocity.omega,
                targetFieldPos.x,
                targetFieldPos.y,
                gamePieceCount,
                intakeActive,
                frontExtensionDeployed,
                shootRequested,
                measuredTurretYawRad,
                DEFAULT_SOLVE_DT_SEC,
                outSolution);
    }

    /**
     * Solves the complete Shoot-on-the-Move ballistic solution in-place using an explicit
     * measured/estimated relative turret azimuth and explicit loop timestep {@code dtSeconds}.
     *
     * @param robotPose              current robot pose in field NWU coordinates
     * @param fieldVelocity          current robot velocity in field NWU coordinates (vx, vy, omega)
     * @param targetFieldPos         fixed goal coordinates in field NWU coordinates
     * @param gamePieceCount         current number of game pieces held
     * @param intakeActive           true if intake is actively running
     * @param frontExtensionDeployed true if the front intake mechanism is deployed
     * @param shootRequested         true if the driver/auton is actively requesting a shot
     * @param measuredTurretYawRad   current actual/estimated turret yaw in robot NWU radians
     * @param dtSeconds              loop timestep in seconds
     * @param outSolution            pre-allocated output structure populated in-place
     */
    public void solve(
            Pose2d robotPose,
            ChassisSpeeds fieldVelocity,
            Vec2d targetFieldPos,
            int gamePieceCount,
            boolean intakeActive,
            boolean frontExtensionDeployed,
            boolean shootRequested,
            double measuredTurretYawRad,
            double dtSeconds,
            ShotSolution outSolution) {
        solvePrimitives(
                robotPose.x,
                robotPose.y,
                robotPose.heading,
                fieldVelocity.vx,
                fieldVelocity.vy,
                fieldVelocity.omega,
                targetFieldPos.x,
                targetFieldPos.y,
                gamePieceCount,
                intakeActive,
                frontExtensionDeployed,
                shootRequested,
                measuredTurretYawRad,
                dtSeconds,
                outSolution);
    }

    /**
     * Primitive zero-allocation fixed-point contraction solver assuming default loop timestep
     * {@link #DEFAULT_SOLVE_DT_SEC}.
     */
    public void solvePrimitives(
            double robotX,
            double robotY,
            double robotHeadingRad,
            double fieldVx,
            double fieldVy,
            double omegaRadPerSec,
            double targetX,
            double targetY,
            int gamePieceCount,
            boolean intakeActive,
            boolean frontExtensionDeployed,
            boolean shootRequested,
            double measuredTurretYawRad,
            ShotSolution outSolution) {
        solvePrimitives(
                robotX,
                robotY,
                robotHeadingRad,
                fieldVx,
                fieldVy,
                omegaRadPerSec,
                targetX,
                targetY,
                gamePieceCount,
                intakeActive,
                frontExtensionDeployed,
                shootRequested,
                measuredTurretYawRad,
                DEFAULT_SOLVE_DT_SEC,
                outSolution);
    }

    /**
     * Primitive zero-allocation fixed-point contraction solver with explicit loop timestep {@code dtSeconds}.
     *
     * @param robotX                 robot X position in field NWU meters
     * @param robotY                 robot Y position in field NWU meters
     * @param robotHeadingRad        robot heading in field NWU radians (+CCW)
     * @param fieldVx                robot field-frame X velocity in m/s
     * @param fieldVy                robot field-frame Y velocity in m/s
     * @param omegaRadPerSec         robot yaw angular rate in rad/s (+CCW)
     * @param targetX                goal X position in field NWU meters
     * @param targetY                goal Y position in field NWU meters
     * @param gamePieceCount         number of game pieces held
     * @param intakeActive           true if intake is running
     * @param frontExtensionDeployed true if front intake extension is deployed
     * @param shootRequested         true if firing is actively requested
     * @param measuredTurretYawRad   actual turret yaw in radians, or {@code Double.NaN} to compare against commanded clamped yaw
     * @param dtSeconds              loop timestep in seconds
     * @param outSolution            pre-allocated output struct
     */
    public void solvePrimitives(
            double robotX,
            double robotY,
            double robotHeadingRad,
            double fieldVx,
            double fieldVy,
            double omegaRadPerSec,
            double targetX,
            double targetY,
            int gamePieceCount,
            boolean intakeActive,
            boolean frontExtensionDeployed,
            boolean shootRequested,
            double measuredTurretYawRad,
            double dtSeconds,
            ShotSolution outSolution) {

        double rawVx = Double.isFinite(fieldVx) ? fieldVx : 0.0;
        double rawVy = Double.isFinite(fieldVy) ? fieldVy : 0.0;
        double rawOmega = Double.isFinite(omegaRadPerSec) ? omegaRadPerSec : 0.0;

        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > 0.0)
                ? Math.min(dtSeconds, 0.25)
                : DEFAULT_SOLVE_DT_SEC;
        double effectiveAlpha;
        if (useTimeConstantFilter && velocityFilterTimeConstantSec > 1.0e-6) {
            effectiveAlpha = MathUtil.clamp(
                    1.0 - Math.exp(-safeDt / velocityFilterTimeConstantSec),
                    MIN_FILTER_ALPHA,
                    MAX_FILTER_ALPHA);
            this.velocityFilterAlpha = effectiveAlpha;
        } else {
            effectiveAlpha = this.velocityFilterAlpha;
        }

        if (effectiveAlpha < MAX_FILTER_ALPHA) {
            if (!filterInitialized) {
                filteredFieldVx = rawVx;
                filteredFieldVy = rawVy;
                filteredOmega = rawOmega;
                filterInitialized = true;
            } else {
                filteredFieldVx += effectiveAlpha * (rawVx - filteredFieldVx);
                filteredFieldVy += effectiveAlpha * (rawVy - filteredFieldVy);
                filteredOmega += effectiveAlpha * (rawOmega - filteredOmega);
            }
        } else {
            filteredFieldVx = rawVx;
            filteredFieldVy = rawVy;
            filteredOmega = rawOmega;
        }

        double speed = Math.hypot(filteredFieldVx, filteredFieldVy);
        double effVx = (speed < stationaryVelDeadbandMPerS) ? 0.0 : filteredFieldVx;
        double effVy = (speed < stationaryVelDeadbandMPerS) ? 0.0 : filteredFieldVy;
        double effOmega = (Math.abs(filteredOmega) < stationaryOmegaDeadbandRadPerSec) ? 0.0 : filteredOmega;

        double predX = robotX + effVx * feederLatencySec;
        double predY = robotY + effVy * feederLatencySec;
        double predHeading = (feederLatencySec > 0.0)
                ? MathUtil.wrapAngleRad(robotHeadingRad + effOmega * feederLatencySec)
                : robotHeadingRad;

        double cosTheta = Math.cos(predHeading);
        double sinTheta = Math.sin(predHeading);

        // Step 1: Turret launch pivot position in field frame
        double rotOffsetX = turretOffsetXMeters * cosTheta - turretOffsetYMeters * sinTheta;
        double rotOffsetY = turretOffsetXMeters * sinTheta + turretOffsetYMeters * cosTheta;
        double launchX = predX + rotOffsetX;
        double launchY = predY + rotOffsetY;

        // Step 2: Turret launch pivot velocity in field frame: v_pivot = v_robot + omega x r_turret
        double pivotVx = effVx - effOmega * rotOffsetY;
        double pivotVy = effVy + effOmega * rotOffsetX;
        double launchVx = pivotVx * dragVelocityInheritance;
        double launchVy = pivotVy * dragVelocityInheritance;

        // Step 3: Up to 8-step fixed-point contraction for virtual target p_virt with early convergence
        double virtX = targetX;
        double virtY = targetY;
        double dist = 0.0;
        double tof = 0.0;
        double prevDist = -1.0;

        for (int k = 0; k < MAX_CONTRACTION_ITERATIONS; k++) {
            double dx = virtX - launchX;
            double dy = virtY - launchY;
            dist = Math.hypot(dx, dy);
            tof = profile.evaluateTimeOfFlight(dist);
            virtX = targetX - launchVx * tof;
            virtY = targetY - launchVy * tof;
            if (prevDist >= 0.0 && Math.abs(dist - prevDist) < CONTRACTION_CONVERGENCE_TOL_M) {
                break;
            }
            prevDist = dist;
        }

        double deltaX = virtX - launchX;
        double deltaY = virtY - launchY;
        dist = Math.hypot(deltaX, deltaY);
        tof = profile.evaluateTimeOfFlight(dist);
        virtX = targetX - launchVx * tof;
        virtY = targetY - launchVy * tof;
        deltaX = virtX - launchX;
        deltaY = virtY - launchY;
        double distSq = deltaX * deltaX + deltaY * deltaY;
        dist = Math.sqrt(distSq);

        // Step 4: Field azimuth, geometric line-of-sight angular rate (unscaled pivot velocity), and servo phase-lag lead
        double psiField = Math.atan2(deltaY, deltaX);
        double denom = Math.max(distSq, 1.0e-6);
        double losRate = (deltaX * (-pivotVy) - deltaY * (-pivotVx)) / denom;

        double psiInst = MathUtil.wrapAngleRad(psiField - predHeading);
        double relRate = losRate - effOmega;
        double phaseLeadRad = relRate * servoPhaseLagSec;

        outSolution.virtualTargetX = virtX;
        outSolution.virtualTargetY = virtY;
        outSolution.virtualDistanceMeters = dist;
        outSolution.timeOfFlightSeconds = tof;
        outSolution.lineOfSightRateRadPerSec = losRate;
        outSolution.desiredTurretYawUnclampedRad = psiInst;
        outSolution.hoodPitchNormalized = profile.evaluateHoodPitch(dist);
        outSolution.flywheelPower = profile.computeTargetFlywheelPower(dist, gamePieceCount, intakeActive);

        double absPsiInst = Math.abs(psiInst);
        if (!blindSpotLatched) {
            blindSpotLatched = absPsiInst > blindSpotEnterRad;
        } else {
            blindSpotLatched = absPsiInst >= blindSpotExitRad;
        }
        boolean blindSpot = blindSpotLatched;
        outSolution.inRearBlindSpot = blindSpot;

        if (!shootRequested || absPsiInst <= 0.50 * Math.PI) {
            blindSpotTurnSign = 0.0;
        }

        boolean shouldStow = frontExtensionDeployed || (blindSpot && !shootRequested);
        outSolution.phaseLeadRad = shouldStow ? 0.0 : phaseLeadRad;
        if (shouldStow) {
            outSolution.stowed = true;
            outSolution.inSoftStopAssistZone = false;
            outSolution.turretYawRad = 0.0;
            outSolution.turretServoNormalized = yawRadToServoNormalized(0.0);
            outSolution.headingAssistOmegaRadPerSec = 0.0;
            double actualYaw = Double.isNaN(measuredTurretYawRad) ? 0.0 : measuredTurretYawRad;
            outSolution.aimErrorRad = MathUtil.wrapAngleRad(psiInst - actualYaw);
            backlashAnchorYawRad = 0.0;
            readyLatched = false;
            outSolution.isReadyToFire = false;
            return;
        }

        outSolution.stowed = false;
        double signedInstPsi = psiInst;
        double signedLeadedPsi = psiInst + phaseLeadRad;
        if (shootRequested && Math.abs(psiInst) > 0.75 * Math.PI) {
            if (blindSpotTurnSign == 0.0) {
                blindSpotTurnSign = (psiInst >= 0.0) ? 1.0 : -1.0;
            }
            signedInstPsi = Math.copySign(Math.abs(psiInst), blindSpotTurnSign);
            signedLeadedPsi = signedInstPsi + phaseLeadRad;
        }
        double clampedInstYaw = MathUtil.clamp(signedInstPsi, -softLimitRad, softLimitRad);
        double clampedLeadedYaw = MathUtil.clamp(signedLeadedPsi, -softLimitRad, softLimitRad);

        updateTurretBacklashDirection(clampedLeadedYaw, relRate);
        double servoCmdYaw = clampedLeadedYaw + lastTurretDirectionSign * backlashHalfAngleRad;

        outSolution.turretYawRad = clampedInstYaw;
        outSolution.turretServoNormalized = yawRadToServoNormalized(servoCmdYaw);

        if (Math.abs(signedInstPsi) <= assistOnsetRad) {
            outSolution.inSoftStopAssistZone = false;
            outSolution.headingAssistOmegaRadPerSec = 0.0;
        } else {
            outSolution.inSoftStopAssistZone = true;
            double assistError = signedInstPsi - MathUtil.clamp(signedInstPsi, -assistOnsetRad, assistOnsetRad);
            outSolution.headingAssistOmegaRadPerSec = MathUtil.clamp(
                    kPAssist * assistError,
                    -maxAssistOmegaRadPerSec,
                    maxAssistOmegaRadPerSec);
        }

        double referenceTurretYaw = Double.isNaN(measuredTurretYawRad)
                ? clampedInstYaw
                : measuredTurretYawRad;
        double aimError = MathUtil.wrapAngleRad(psiInst - referenceTurretYaw);
        outSolution.aimErrorRad = aimError;

        readyLatched = MathUtil.schmittTrigger(
                Math.abs(aimError),
                enterToleranceRad,
                holdToleranceRad,
                readyLatched);
        outSolution.isReadyToFire = readyLatched;
    }

    /**
     * Evaluates and updates the internal Schmitt-trigger aim readiness state for an arbitrary
     * azimuth error in radians.
     *
     * @param aimErrorRad     signed or unsigned azimuth error in radians
     * @param currentlyStowed true if the turret is currently stowed
     * @return updated latched readiness state
     */
    public boolean evaluateAimReadiness(double aimErrorRad, boolean currentlyStowed) {
        if (currentlyStowed) {
            readyLatched = false;
            return false;
        }
        readyLatched = MathUtil.schmittTrigger(
                Math.abs(aimErrorRad),
                enterToleranceRad,
                holdToleranceRad,
                readyLatched);
        return readyLatched;
    }

    /**
     * Converts a relative turret yaw angle (NWU radians, {@code + = CCW}) to a normalized
     * servo command in {@code [0.0, 1.0]} across the \(\pm 63.64^\circ\) physical range.
     *
     * @param yawRad desired turret yaw in radians
     * @return normalized servo position in {@code [0.0, 1.0]}
     */
    public double yawRadToServoNormalized(double yawRad) {
        double clampedPhysical = MathUtil.clamp(yawRad, -physicalHardStopRad, physicalHardStopRad);
        double totalPhysicalSpanRad = 2.0 * physicalHardStopRad;
        double pwm = centerPwm + (clampedPhysical / totalPhysicalSpanRad);
        return MathUtil.clamp(pwm, 0.0, 1.0);
    }

    /**
     * Converts a normalized servo position in {@code [0.0, 1.0]} back into turret yaw
     * in robot NWU radians.
     *
     * @param servoNormalized normalized servo PWM in {@code [0.0, 1.0]}
     * @return corresponding turret yaw in radians
     */
    public double servoNormalizedToYawRad(double servoNormalized) {
        double totalPhysicalSpanRad = 2.0 * physicalHardStopRad;
        return (servoNormalized - centerPwm) * totalPhysicalSpanRad;
    }

    private void updateTurretBacklashDirection(double clampedLeadedYaw, double relRateRadPerSec) {
        if (!turretDirectionInitialized) {
            backlashAnchorYawRad = clampedLeadedYaw;
            if (Math.abs(relRateRadPerSec) > 1.0e-3) {
                lastTurretDirectionSign = (relRateRadPerSec >= 0.0) ? 1.0 : -1.0;
            } else if (Math.abs(clampedLeadedYaw) > 1.0e-6) {
                lastTurretDirectionSign = (clampedLeadedYaw >= 0.0) ? 1.0 : -1.0;
            } else {
                lastTurretDirectionSign = 0.0;
            }
            turretDirectionInitialized = true;
            return;
        }

        double deltaYaw = clampedLeadedYaw - backlashAnchorYawRad;
        if (lastTurretDirectionSign > 0.0) {
            if (deltaYaw > 0.0) {
                backlashAnchorYawRad = clampedLeadedYaw;
            } else if (deltaYaw < -BACKLASH_HYSTERESIS_RAD) {
                lastTurretDirectionSign = -1.0;
                backlashAnchorYawRad = clampedLeadedYaw;
            }
        } else if (lastTurretDirectionSign < 0.0) {
            if (deltaYaw < 0.0) {
                backlashAnchorYawRad = clampedLeadedYaw;
            } else if (deltaYaw > BACKLASH_HYSTERESIS_RAD) {
                lastTurretDirectionSign = 1.0;
                backlashAnchorYawRad = clampedLeadedYaw;
            }
        } else if (Math.abs(deltaYaw) > BACKLASH_HYSTERESIS_RAD) {
            lastTurretDirectionSign = (deltaYaw > 0.0) ? 1.0 : -1.0;
            backlashAnchorYawRad = clampedLeadedYaw;
        }
    }

    public void resetReadinessLatch() {
        this.readyLatched = false;
        this.blindSpotLatched = false;
        this.blindSpotTurnSign = 0.0;
        this.turretDirectionInitialized = false;
        this.lastTurretDirectionSign = 0.0;
        this.backlashAnchorYawRad = 0.0;
    }

    /**
     * Configures the zero-allocation EMA low-pass filter and post-filter stationary deadbands
     * applied to field-frame chassis velocities inside {@link #solvePrimitives}.
     *
     * @param alpha                            EMA smoothing factor clamped to {@code [0.01, 1.0]} ({@code 1.0} = unsmoothed)
     * @param stationaryVelDeadbandMPerS       linear speed deadband in m/s (clamped to {@code >= 0.0})
     * @param stationaryOmegaDeadbandRadPerSec yaw rate deadband in rad/s (clamped to {@code >= 0.0})
     */
    public void setVelocityFilterParameters(
            double alpha,
            double stationaryVelDeadbandMPerS,
            double stationaryOmegaDeadbandRadPerSec) {
        this.useTimeConstantFilter = false;
        if (Double.isFinite(alpha)) {
            this.velocityFilterAlpha = MathUtil.clamp(alpha, MIN_FILTER_ALPHA, MAX_FILTER_ALPHA);
        }
        if (Double.isFinite(stationaryVelDeadbandMPerS)) {
            this.stationaryVelDeadbandMPerS = Math.max(0.0, stationaryVelDeadbandMPerS);
        }
        if (Double.isFinite(stationaryOmegaDeadbandRadPerSec)) {
            this.stationaryOmegaDeadbandRadPerSec = Math.max(0.0, stationaryOmegaDeadbandRadPerSec);
        }
    }

    /**
     * Configures a {@code dt}-invariant continuous-time exponential velocity filter time constant
     * {@code tauSec} ({@code alpha(dt) = 1 - exp(-dt / tauSec)}). Passing {@code <= 0} disables
     * smoothing ({@code alpha = 1.0}).
     *
     * @param tauSec filter time constant in seconds (recommended {@code 0.016 s})
     */
    public void setVelocityFilterTimeConstantSec(double tauSec) {
        if (!Double.isFinite(tauSec)) {
            return;
        }
        if (tauSec <= 0.0) {
            this.velocityFilterTimeConstantSec = 0.0;
            this.useTimeConstantFilter = false;
            this.velocityFilterAlpha = MAX_FILTER_ALPHA;
        } else {
            this.velocityFilterTimeConstantSec = tauSec;
            this.useTimeConstantFilter = true;
        }
    }

    public double getVelocityFilterTimeConstantSec() {
        return velocityFilterTimeConstantSec;
    }

    /**
     * Configures the feeder-to-muzzle launch latency in seconds used to project the robot launch
     * pose forward to the predicted ball-exit instant.
     *
     * @param tauFeedSec feeder transit latency in seconds (clamped to {@code [0.0, 0.50]})
     */
    public void setFeederLatencySec(double tauFeedSec) {
        if (Double.isFinite(tauFeedSec)) {
            this.feederLatencySec = MathUtil.clamp(tauFeedSec, 0.0, 0.50);
        }
    }

    public double getFeederLatencySec() {
        return feederLatencySec;
    }

    /**
     * Configures the half-backlash gear lash compensation angle in radians ({@code delta_bl / 2})
     * added with directional hysteresis to the turret servo command prior to PWM conversion.
     *
     * @param halfBacklashRad half of total gear-train backlash in radians ({@code >= 0.0})
     */
    public void setBacklashHalfAngleRad(double halfBacklashRad) {
        if (Double.isFinite(halfBacklashRad)) {
            this.backlashHalfAngleRad = MathUtil.clamp(halfBacklashRad, 0.0, Math.toRadians(5.0));
        }
    }

    public double getBacklashHalfAngleRad() {
        return backlashHalfAngleRad;
    }

    public double getLastTurretDirectionSign() {
        return lastTurretDirectionSign;
    }

    /**
     * Resets the internal EMA velocity filter state so the next {@code solve(...)} call re-seeds cleanly.
     */
    public void resetVelocityFilter() {
        this.filterInitialized = false;
        this.filteredFieldVx = 0.0;
        this.filteredFieldVy = 0.0;
        this.filteredOmega = 0.0;
    }

    /**
     * Configures Schmitt-trigger hysteresis thresholds (in degrees) for the rear blind-spot stow zone,
     * guaranteeing {@code exitRad <= enterRad}.
     *
     * @param enterDeg half-angle threshold in degrees above which rear blind-spot latches active
     * @param exitDeg  half-angle threshold in degrees below which rear blind-spot unlatches
     */
    public void setBlindSpotHysteresisDeg(double enterDeg, double exitDeg) {
        if (!Double.isFinite(enterDeg) || !Double.isFinite(exitDeg)) {
            return;
        }
        double safeEnterDeg = Math.max(0.0, enterDeg);
        double safeExitDeg = Math.min(safeEnterDeg, Math.max(0.0, exitDeg));
        this.blindSpotEnterRad = Math.toRadians(safeEnterDeg);
        this.blindSpotExitRad = Math.toRadians(safeExitDeg);
        this.blindSpotRad = this.blindSpotEnterRad;
    }

    public boolean isReadyLatched() {
        return readyLatched;
    }

    public BallisticProfile getProfile() {
        return profile;
    }

    public void setProfile(BallisticProfile profile) {
        if (profile == null) {
            throw new IllegalArgumentException("BallisticProfile must not be null");
        }
        this.profile = profile;
    }

    public void setTurretPivotOffset(double xMeters, double yMeters) {
        this.turretOffsetXMeters = xMeters;
        this.turretOffsetYMeters = yMeters;
    }

    public double getTurretOffsetXMeters() {
        return turretOffsetXMeters;
    }

    public double getTurretOffsetYMeters() {
        return turretOffsetYMeters;
    }

    public void setGearReduction(double servoMaxDeg, double gearRatio) {
        if (servoMaxDeg <= 0.0 || gearRatio <= 0.0) {
            throw new IllegalArgumentException("Servo travel and gear ratio must be positive");
        }
        this.servoMaxDeg = servoMaxDeg;
        this.gearRatio = gearRatio;
        this.physicalHardStopRad = Math.toRadians(servoMaxDeg / (2.0 * gearRatio));
    }

    public void setAngularLimitsDeg(double softLimitDeg, double assistOnsetDeg, double blindSpotDeg) {
        this.softLimitRad = Math.toRadians(softLimitDeg);
        this.assistOnsetRad = Math.toRadians(assistOnsetDeg);
        double blindRad = Math.toRadians(blindSpotDeg);
        this.blindSpotRad = blindRad;
        this.blindSpotEnterRad = blindRad;
        this.blindSpotExitRad = blindRad;
    }

    public void setSchmittTolerancesDeg(double enterToleranceDeg, double holdToleranceDeg) {
        this.enterToleranceRad = Math.toRadians(enterToleranceDeg);
        this.holdToleranceRad = Math.toRadians(holdToleranceDeg);
    }

    public void setServoPhaseLagSec(double servoPhaseLagSec) {
        this.servoPhaseLagSec = Math.max(0.0, servoPhaseLagSec);
    }

    public void setHeadingAssistGains(double kPAssist, double maxAssistOmegaRadPerSec) {
        this.kPAssist = kPAssist;
        this.maxAssistOmegaRadPerSec = Math.max(0.0, maxAssistOmegaRadPerSec);
    }

    public void setCenterPwm(double centerPwm) {
        this.centerPwm = MathUtil.clamp(centerPwm, 0.1, 0.9);
    }

    public double getCenterPwm() {
        return centerPwm;
    }

    /**
     * Configures the aerodynamic drag velocity inheritance factor {@code k_drag in [0.40, 1.00]}
     * scaling how much chassis translational velocity is preserved over the projectile flight time.
     *
     * @param factor drag velocity inheritance factor
     */
    public void setDragVelocityInheritance(double factor) {
        if (Double.isFinite(factor)) {
            this.dragVelocityInheritance = MathUtil.clamp(factor, 0.40, 1.00);
        }
    }

    public double getDragVelocityInheritance() {
        return dragVelocityInheritance;
    }

    public double getPhysicalHardStopRad() {
        return physicalHardStopRad;
    }

    public double getPhysicalHardStopDeg() {
        return Math.toDegrees(physicalHardStopRad);
    }

    public double getSoftLimitRad() {
        return softLimitRad;
    }

    public double getSoftLimitDeg() {
        return Math.toDegrees(softLimitRad);
    }

    public double getAssistOnsetRad() {
        return assistOnsetRad;
    }

    public double getAssistOnsetDeg() {
        return Math.toDegrees(assistOnsetRad);
    }

    public double getBlindSpotRad() {
        return blindSpotRad;
    }

    public double getBlindSpotDeg() {
        return Math.toDegrees(blindSpotRad);
    }

    public double getBlindSpotEnterRad() {
        return blindSpotEnterRad;
    }

    public double getBlindSpotEnterDeg() {
        return Math.toDegrees(blindSpotEnterRad);
    }

    public double getBlindSpotExitRad() {
        return blindSpotExitRad;
    }

    public double getBlindSpotExitDeg() {
        return Math.toDegrees(blindSpotExitRad);
    }

    public double getVelocityFilterAlpha() {
        return velocityFilterAlpha;
    }

    public double getStationaryVelDeadbandMPerS() {
        return stationaryVelDeadbandMPerS;
    }

    public double getStationaryOmegaDeadbandRadPerSec() {
        return stationaryOmegaDeadbandRadPerSec;
    }

    public double getServoPhaseLagSec() {
        return servoPhaseLagSec;
    }

    public double getEnterToleranceRad() {
        return enterToleranceRad;
    }

    public double getHoldToleranceRad() {
        return holdToleranceRad;
    }

    public double getServoMaxDeg() {
        return servoMaxDeg;
    }

    public double getGearRatio() {
        return gearRatio;
    }
}
