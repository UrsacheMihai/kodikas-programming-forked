package org.kodikas.ftclib.sim;

import java.util.Random;
import org.kodikas.ftclib.ballistics.BallisticProfile;
import org.kodikas.ftclib.hardware.PowerBudgeter;
import org.kodikas.ftclib.localization.VisionMeasurement;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Twist2d;

/**
 * Pure-JVM 2000 Hz dirty-hardware physics plant modeling real-world FTC mecanum chassis,
 * Thevenin battery sag, transport latency, loop jitter, Pinpoint odometry imperfections,
 * Limelight latency/noise/flips, open-loop turret backlash/lag, and flywheel droop dynamics.
 *
 * <p>All hot-loop simulation, ring-buffer lookup, and sensor-sampling methods operate exclusively
 * on pre-allocated primitive arrays and caller-provided structs ({@code 0 bytes/tick}).</p>
 */
public final class DirtyHardwareChassisPlant {

    /** Fixed physics sub-stepping resolution (2000 Hz = 0.0005 s). */
    public static final double PHYSICS_SUBSTEP_SEC = 0.0005;

    /** Capacity of the 2000 Hz primitive circular state/actuator/turret ring buffers (1.024 s). */
    private static final int RING_CAPACITY = 2048;
    private static final int RING_MASK = RING_CAPACITY - 1;

    /** Maximum number of simultaneously queued projectiles in the feeder transit pipeline. */
    private static final int MAX_PENDING_SHOTS = 8;

    /** Maximum recorded projectile impact events retained in pre-allocated telemetry arrays. */
    public static final int MAX_IMPACT_HISTORY = 32;

    /** Mecanum wheel radius in meters (48 mm). */
    public static final double WHEEL_RADIUS_M = 0.048;

    /** Effective rotational lever arm (trackWidth + wheelbase) / 2 in meters. */
    public static final double L_EFF_M = 0.260;

    /** Nominal 435 RPM drivetrain motor torque constant (N*m/A). */
    public static final double MOTOR_KT = 0.199;

    /** Nominal 435 RPM drivetrain motor back-EMF constant (V*s/rad). */
    public static final double MOTOR_KE = 0.263;

    /** Nominal 435 RPM drivetrain motor armature winding resistance (Ohms). */
    public static final double MOTOR_R_NOM = 1.30;

    /** Pre-allocated Pinpoint sensor reading output struct (0 bytes/tick). */
    public static final class PinpointReading {
        public double rawX;
        public double rawY;
        public double rawHeadingRad;
        public double rawVxRobot;
        public double rawVyRobot;
        public double rawOmegaRadPerSec;
        public double batteryVoltage;

        public void clear() {
            rawX = 0.0;
            rawY = 0.0;
            rawHeadingRad = 0.0;
            rawVxRobot = 0.0;
            rawVyRobot = 0.0;
            rawOmegaRadPerSec = 0.0;
            batteryVoltage = 12.6;
        }
    }

    /** Pre-allocated physical projectile landing record (0 bytes/tick). */
    public static final class ProjectileImpact {
        public double exitTimeSec;
        public double launchX;
        public double launchY;
        public double landX;
        public double landY;
        public double actualTurretYawRad;
        public double actualFlywheelRpm;
        public double nominalExitRpm;
        public double actualRangeM;
        public double actualTofSec;
        public boolean valid;

        public void clear() {
            exitTimeSec = 0.0;
            launchX = 0.0;
            launchY = 0.0;
            landX = 0.0;
            landY = 0.0;
            actualTurretYawRad = 0.0;
            actualFlywheelRpm = 0.0;
            nominalExitRpm = 0.0;
            actualRangeM = 0.0;
            actualTofSec = 0.0;
            valid = false;
        }
    }

    private final Random rng;

    // -------------------------------------------------------------------------
    // True SE(2) state (field NWU) and body velocities
    // -------------------------------------------------------------------------
    public double x;
    public double y;
    public double heading;
    public double vxBody;
    public double vyBody;
    public double omega;
    public double axBody;
    public double ayBody;
    public double alphaBody;
    public double batteryVoltage = 12.6;
    public double minObservedBatteryVoltage = 12.6;
    public double simTimeSec = 0.0;

    // -------------------------------------------------------------------------
    // Configurable hardware imperfection parameters
    // -------------------------------------------------------------------------
    public double vOpenCircuit = 12.8;
    public double rInternalOhm = 0.075;
    public double baseLoadCurrentAmps = 1.2;
    public double massKg = 12.2;
    public double izzKgM2 = 0.25;
    public double comOffsetXM = -0.055;
    public double comOffsetYM = 0.010;
    public double muLong = 0.58;
    public double muLat = 0.40;
    public double stictionForceN = 15.5;
    public double coulombForceN = 9.5;
    public double stribeckVelMPerS = 0.06;
    public double lateralRollerEfficiency = 0.89;
    public final double[] motorResistanceScale = new double[] {1.00, 1.05, 0.96, 1.04};

    // -------------------------------------------------------------------------
    // Transport delay & loop jitter parameters
    // -------------------------------------------------------------------------
    public double actuatorDelaySec = 0.0;
    public double sensorDelaySec = 0.0;
    public double nominalLoopDtSec = 0.006;
    public double nominalDtJitterStdSec = 0.0004;
    public double loopSpikeProbability = 0.03;
    public double minSpikeDtSec = 0.018;
    public double maxSpikeDtSec = 0.035;
    public int periodicSpikeEveryTicks = 0;
    public double periodicSpikeDtSec = 0.025;
    private int loopDtTickCounter = 0;
    private int loopSpikeCount = 0;

    // -------------------------------------------------------------------------
    // Pinpoint dead-wheel + IMU sensor model parameters & internal state
    // -------------------------------------------------------------------------
    public double yawScaleFactor = 1.012;
    public double gyroBiasRadPerSec = Math.toRadians(0.03);
    public double gyroRateNoiseStdRadPerSec = Math.toRadians(0.12);
    public double podFwdSkewRad = 0.0;
    public double podStrSkewRad = 0.0;
    public boolean tileSeamBounceEnabled = true;
    public double tileSeamSpacingM = 0.6096;
    public double seamBounceMinSpeedMPerS = 0.35;
    public double seamBounceSpikeMPerS = 0.65;

    private double pinpointRawX = 0.0;
    private double pinpointRawY = 0.0;
    private double pinpointRawHeading = 0.0;
    private double lastSeamIndexX = 0;
    private boolean seamIndexInitialized = false;
    private double pendingSeamVelSpikeX = 0.0;
    private double pendingSeamVelSpikeY = 0.0;
    private int pendingSeamSpikeReads = 0;
    private double pendingGyroShockRateRadPerSec = 0.0;
    private int pendingGyroShockRateTicks = 0;
    private final Twist2d scratchPinpointTwist = new Twist2d();

    // -------------------------------------------------------------------------
    // Limelight vision model parameters
    // -------------------------------------------------------------------------
    public double minVisionLatencySec = 0.060;
    public double maxVisionLatencySec = 0.110;
    public double visionPositionNoiseCoeff = 0.015;
    public double mt1HeadingNoiseStdRad = Math.toRadians(0.22);
    public double singleTagFlipMinDistM = 1.80;
    public double singleTagFlipProbability = 0.15;
    public double singleTagFlipYawJumpRad = Math.toRadians(25.0);
    private int singleTagFlipInjectedCount = 0;

    // -------------------------------------------------------------------------
    // Turret servo & flywheel inertia model parameters & internal state
    // -------------------------------------------------------------------------
    public double turretDeadTimeSec = 0.020;
    public double turretMaxSlewRadPerSec = Math.toRadians(220.0);
    public double turretLagTauSec = 0.025;
    public double turretBacklashHalfRad = Math.toRadians(0.5);
    public double turretPhysicalHardStopRad = Math.toRadians(350.0 / (2.0 * 2.75));
    public double turretCommandedYawRad = 0.0;
    public double turretSlewStateRad = 0.0;
    public double turretGearAngleRad = 0.0;
    public double turretActualYawRad = 0.0;

    public double flywheelMaxRpm = 6000.0;
    public double flywheelInertiaKgM2 = 2.0e-4;
    public double flywheelArmatureOhm = 0.667;
    public double flywheelEnergyDroopFrac = 0.14;
    public double flywheelBiteDurationSec = 0.018;
    public double feederMinLatencySec = 0.080;
    public double feederMaxLatencySec = 0.125;
    public double flywheelCommandPower = 0.0;
    private double flywheelOmegaRadPerSec = 0.0;
    private double flywheelCurrentAmps = 0.0;

    // -------------------------------------------------------------------------
    // Pre-allocated primitive circular ring buffers (2000 Hz)
    // -------------------------------------------------------------------------
    private final double[] histTimeSec = new double[RING_CAPACITY];
    private final double[] histTrueX = new double[RING_CAPACITY];
    private final double[] histTrueY = new double[RING_CAPACITY];
    private final double[] histTrueHeading = new double[RING_CAPACITY];
    private final double[] histPinpointX = new double[RING_CAPACITY];
    private final double[] histPinpointY = new double[RING_CAPACITY];
    private final double[] histPinpointHeading = new double[RING_CAPACITY];
    private final double[] histPinpointVxBody = new double[RING_CAPACITY];
    private final double[] histPinpointVyBody = new double[RING_CAPACITY];
    private final double[] histPinpointOmega = new double[RING_CAPACITY];
    private final double[] histBatteryVoltage = new double[RING_CAPACITY];
    private int histHead = 0;
    private int histCount = 0;

    private final double[] actTimeSec = new double[RING_CAPACITY];
    private final double[] actUFL = new double[RING_CAPACITY];
    private final double[] actUFR = new double[RING_CAPACITY];
    private final double[] actUBL = new double[RING_CAPACITY];
    private final double[] actUBR = new double[RING_CAPACITY];
    private int actHead = 0;
    private int actCount = 0;

    private final double[] turretCmdTimeSec = new double[RING_CAPACITY];
    private final double[] turretCmdYawRad = new double[RING_CAPACITY];
    private int turretCmdHead = 0;
    private int turretCmdCount = 0;

    // -------------------------------------------------------------------------
    // Pre-allocated feeder & projectile impact buffers
    // -------------------------------------------------------------------------
    private final boolean[] shotSlotActive = new boolean[MAX_PENDING_SHOTS];
    private final boolean[] shotBiteStarted = new boolean[MAX_PENDING_SHOTS];
    private final double[] shotBiteStartTimeSec = new double[MAX_PENDING_SHOTS];
    private final double[] shotExitTimeSec = new double[MAX_PENDING_SHOTS];
    private final double[] shotEnergyToRemoveJ = new double[MAX_PENDING_SHOTS];
    private final double[] shotTargetRpm = new double[MAX_PENDING_SHOTS];
    private final double[] shotHoodPitch = new double[MAX_PENDING_SHOTS];
    private final double[] shotTurretOffsetX = new double[MAX_PENDING_SHOTS];
    private final double[] shotTurretOffsetY = new double[MAX_PENDING_SHOTS];
    private final double[] shotDragInheritance = new double[MAX_PENDING_SHOTS];
    private final BallisticProfile[] shotProfiles = new BallisticProfile[MAX_PENDING_SHOTS];

    private final ProjectileImpact[] impactHistory = new ProjectileImpact[MAX_IMPACT_HISTORY];
    private int impactCount = 0;

    /** Constructs a plant with a deterministic default seed. */
    public DirtyHardwareChassisPlant() {
        this(0x51A70026L);
    }

    /**
     * Constructs a plant with an explicit deterministic PRNG seed.
     *
     * @param seed deterministic seed for {@link Random}
     */
    public DirtyHardwareChassisPlant(long seed) {
        this.rng = new Random(seed);
        for (int i = 0; i < MAX_IMPACT_HISTORY; i++) {
            this.impactHistory[i] = new ProjectileImpact();
        }
        reset(0.0, 0.0, 0.0, seed);
    }

    /**
     * Resets all dynamic state, history ring buffers, and PRNG state to a clean initial pose.
     *
     * @param initX       initial field X in meters
     * @param initY       initial field Y in meters
     * @param initHeading initial field heading in radians
     * @param seed        new PRNG seed
     */
    public void reset(double initX, double initY, double initHeading, long seed) {
        this.rng.setSeed(seed);
        double wrappedH = MathUtil.wrapAngleRad(initHeading);
        this.x = initX;
        this.y = initY;
        this.heading = wrappedH;
        this.vxBody = 0.0;
        this.vyBody = 0.0;
        this.omega = 0.0;
        this.axBody = 0.0;
        this.ayBody = 0.0;
        this.alphaBody = 0.0;
        this.batteryVoltage = this.vOpenCircuit;
        this.minObservedBatteryVoltage = this.vOpenCircuit;
        this.simTimeSec = 0.0;

        this.loopDtTickCounter = 0;
        this.loopSpikeCount = 0;

        this.pinpointRawX = initX;
        this.pinpointRawY = initY;
        this.pinpointRawHeading = wrappedH;
        this.lastSeamIndexX = Math.floor(initX / Math.max(0.05, this.tileSeamSpacingM));
        this.seamIndexInitialized = true;
        this.pendingSeamVelSpikeX = 0.0;
        this.pendingSeamVelSpikeY = 0.0;
        this.pendingSeamSpikeReads = 0;
        this.pendingGyroShockRateRadPerSec = 0.0;
        this.pendingGyroShockRateTicks = 0;
        this.singleTagFlipInjectedCount = 0;

        this.turretCommandedYawRad = 0.0;
        this.turretSlewStateRad = 0.0;
        this.turretGearAngleRad = 0.0;
        this.turretActualYawRad = 0.0;

        this.flywheelCommandPower = 0.0;
        this.flywheelOmegaRadPerSec = 0.0;
        this.flywheelCurrentAmps = 0.0;

        this.histHead = 0;
        this.histCount = 0;
        this.actHead = 0;
        this.actCount = 0;
        this.turretCmdHead = 0;
        this.turretCmdCount = 0;
        this.impactCount = 0;

        for (int i = 0; i < MAX_PENDING_SHOTS; i++) {
            shotSlotActive[i] = false;
            shotBiteStarted[i] = false;
            shotProfiles[i] = null;
        }
        for (int i = 0; i < MAX_IMPACT_HISTORY; i++) {
            impactHistory[i].clear();
        }

        pushStateHistory(0.0, initX, initY, wrappedH, initX, initY, wrappedH, 0.0, 0.0, 0.0, batteryVoltage);
        pushActuatorHistory(0.0, 0.0, 0.0, 0.0, 0.0);
        pushTurretCmdHistory(0.0, 0.0);
    }

    /**
     * Configures Thevenin battery open-circuit voltage and internal series resistance.
     *
     * @param vOpenCircuit open-circuit voltage in volts
     * @param rInternalOhm internal battery + harness series resistance in Ohms
     */
    public void setBatteryModel(double vOpenCircuit, double rInternalOhm) {
        this.vOpenCircuit = vOpenCircuit;
        this.rInternalOhm = Math.max(0.0, rInternalOhm);
        this.batteryVoltage = vOpenCircuit;
        this.minObservedBatteryVoltage = vOpenCircuit;
    }

    /**
     * Configures actuator and sensor transport delays in seconds (zero allocation).
     *
     * @param actuatorDelaySec actuator write transport delay in seconds
     * @param sensorDelaySec   sensor read transport delay in seconds
     */
    public void setTransportDelays(double actuatorDelaySec, double sensorDelaySec) {
        this.actuatorDelaySec = Math.max(0.0, actuatorDelaySec);
        this.sensorDelaySec = Math.max(0.0, sensorDelaySec);
    }

    /**
     * Configures deterministic loop jitter and periodic/probabilistic GC/USB stall spikes.
     *
     * @param nominalLoopDtSec      nominal control period (e.g. {@code 0.006 s})
     * @param spikeProbability      per-tick probability of a GC/USB spike (e.g. {@code 0.03})
     * @param minSpikeDtSec         minimum spike {@code dt} (e.g. {@code 0.018 s})
     * @param maxSpikeDtSec         maximum spike {@code dt} (e.g. {@code 0.035 s})
     * @param periodicSpikeEveryTicks optional deterministic periodic spike interval ({@code <= 0} to disable)
     * @param periodicSpikeDtSec    duration of periodic spikes in seconds
     */
    public void setLoopJitterModel(
            double nominalLoopDtSec,
            double spikeProbability,
            double minSpikeDtSec,
            double maxSpikeDtSec,
            int periodicSpikeEveryTicks,
            double periodicSpikeDtSec) {
        this.nominalLoopDtSec = Math.max(0.001, nominalLoopDtSec);
        this.loopSpikeProbability = MathUtil.clamp(spikeProbability, 0.0, 1.0);
        this.minSpikeDtSec = Math.max(this.nominalLoopDtSec, minSpikeDtSec);
        this.maxSpikeDtSec = Math.max(this.thisMinSpike(minSpikeDtSec), maxSpikeDtSec);
        this.periodicSpikeEveryTicks = periodicSpikeEveryTicks;
        this.periodicSpikeDtSec = Math.max(this.nominalLoopDtSec, periodicSpikeDtSec);
    }

    private double thisMinSpike(double minSpike) {
        return Math.max(this.nominalLoopDtSec, minSpike);
    }

    /**
     * Configures non-orthogonal Pinpoint dead-wheel pod mounting skew angles in radians.
     *
     * @param fwdSkewRad forward pod angular skew from +X (+CCW, radians)
     * @param strSkewRad strafe pod angular skew from +Y (+CCW, radians)
     */
    public void setPodSkewAnglesRad(double fwdSkewRad, double strSkewRad) {
        this.podFwdSkewRad = fwdSkewRad;
        this.podStrSkewRad = strSkewRad;
    }

    /**
     * Draws the next deterministic control loop timestep {@code dt} in seconds,
     * generating nominal {@code ~6 ms} loops with periodic/probabilistic {@code 18–35 ms} spikes.
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @return variable loop timestep in seconds
     */
    public double nextLoopDtSec() {
        loopDtTickCounter++;
        if (periodicSpikeEveryTicks > 0 && (loopDtTickCounter % periodicSpikeEveryTicks) == 0) {
            loopSpikeCount++;
            return periodicSpikeDtSec;
        }
        if (rng.nextDouble() < loopSpikeProbability) {
            loopSpikeCount++;
            return minSpikeDtSec + rng.nextDouble() * (maxSpikeDtSec - minSpikeDtSec);
        }
        double jittered = nominalLoopDtSec + rng.nextGaussian() * nominalDtJitterStdSec;
        return MathUtil.clamp(jittered, 0.004, 0.009);
    }

    /**
     * Injects a sub-threshold mechanical impact gyro jump into the Pinpoint heading stream
     * (and a 1-read angular-rate spike so kinematic shock detectors can observe the collision).
     *
     * @param deltaHeadingRad instantaneous angular jump in radians (e.g. {@code +5.5 deg})
     */
    public void injectGyroShockRad(double deltaHeadingRad) {
        pinpointRawHeading = MathUtil.wrapAngleRad(pinpointRawHeading + deltaHeadingRad);
        double estDt = Math.max(nominalLoopDtSec, 0.004);
        pendingGyroShockRateRadPerSec = deltaHeadingRad / estDt;
        pendingGyroShockRateTicks = 1;
        // Also update the newest heading history entry so zero-delay reads see the jump
        if (histCount > 0) {
            int newest = (histHead - 1 + RING_CAPACITY) & RING_MASK;
            histPinpointHeading[newest] = pinpointRawHeading;
        }
    }

    /**
     * Sets the open-loop turret servo angle command and flywheel normalized power command.
     *
     * @param turretYawCmdRad desired turret relative yaw in radians (pre-PWM equivalent)
     * @param flywheelPower   commanded normalized flywheel power in {@code [0.0, 1.0]}
     */
    public void setShooterCommands(double turretYawCmdRad, double flywheelPower) {
        this.turretCommandedYawRad = MathUtil.clamp(
                turretYawCmdRad,
                -turretPhysicalHardStopRad,
                turretPhysicalHardStopRad);
        this.flywheelCommandPower = MathUtil.clamp(flywheelPower, 0.0, 1.0);
    }

    /**
     * Immediately spins up the flywheel to steady-state speed matching {@code initialPower}
     * at nominal 12.0 V (useful at the start of SOTM verification runs).
     *
     * @param initialPower normalized flywheel power in {@code [0.0, 1.0]}
     */
    public void preSpinFlywheel(double initialPower) {
        double p = MathUtil.clamp(initialPower, 0.0, 1.0);
        this.flywheelCommandPower = p;
        double maxOmega = flywheelMaxRpm * (2.0 * Math.PI / 60.0);
        this.flywheelOmegaRadPerSec = p * maxOmega;
    }

    /**
     * Sets the turret position immediately without lag (useful at initialization).
     *
     * @param yawRad initial turret relative yaw in radians
     */
    public void resetTurretYawRad(double yawRad) {
        double clamped = MathUtil.clamp(yawRad, -turretPhysicalHardStopRad, turretPhysicalHardStopRad);
        this.turretCommandedYawRad = clamped;
        this.turretSlewStateRad = clamped;
        this.turretGearAngleRad = clamped;
        this.turretActualYawRad = clamped;
        this.turretCmdHead = 0;
        this.turretCmdCount = 0;
        pushTurretCmdHistory(this.simTimeSec, clamped);
    }

    /**
     * Queues a projectile launch through the stochastic feeder latency and 18 ms flywheel bite window.
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param targetFlywheelRpm     nominal target flywheel RPM for this shot
     * @param commandedHoodPitch    commanded normalized hood pitch in {@code [0, 1]}
     * @param turretOffsetXM        turret longitudinal offset (+X, meters)
     * @param turretOffsetYM        turret lateral offset (+Y, meters)
     * @param dragVelocityInherit   drag velocity inheritance factor {@code k_drag}
     * @param profile               empirical ballistic profile used for nominal range/ToF evaluation
     * @return {@code true} if queued into a free pre-allocated slot
     */
    public boolean triggerFeederShot(
            double targetFlywheelRpm,
            double commandedHoodPitch,
            double turretOffsetXM,
            double turretOffsetYM,
            double dragVelocityInherit,
            BallisticProfile profile) {
        for (int i = 0; i < MAX_PENDING_SHOTS; i++) {
            if (!shotSlotActive[i]) {
                double feedLatency = feederMinLatencySec
                        + rng.nextDouble() * (feederMaxLatencySec - feederMinLatencySec);
                double exitT = simTimeSec + feedLatency;
                double biteStartT = Math.max(simTimeSec, exitT - flywheelBiteDurationSec);
                shotSlotActive[i] = true;
                shotBiteStarted[i] = false;
                shotBiteStartTimeSec[i] = biteStartT;
                shotExitTimeSec[i] = exitT;
                shotEnergyToRemoveJ[i] = 0.0;
                shotTargetRpm[i] = targetFlywheelRpm;
                shotHoodPitch[i] = commandedHoodPitch;
                shotTurretOffsetX[i] = turretOffsetXM;
                shotTurretOffsetY[i] = turretOffsetYM;
                shotDragInheritance[i] = dragVelocityInherit;
                shotProfiles[i] = profile;
                return true;
            }
        }
        return false;
    }

    /**
     * Advances the entire plant over {@code dtTotalSec} at 2000 Hz while enforcing
     * {@link #actuatorDelaySec} via the pre-allocated actuator ring buffer.
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     */
    public void stepControlLoopTick(
            double uFL, double uFR, double uBL, double uBR,
            double auxCurrentAmps, double dtTotalSec) {
        if (dtTotalSec <= 0.0) {
            return;
        }
        int subSteps = Math.max(1, (int) Math.ceil(dtTotalSec / PHYSICS_SUBSTEP_SEC));
        double h = dtTotalSec / subSteps;
        for (int s = 0; s < subSteps; s++) {
            pushActuatorHistory(simTimeSec, uFL, uFR, uBL, uBR);
            double queryT = simTimeSec - actuatorDelaySec;
            double effUFL = lookupRingArray(actTimeSec, actUFL, actHead, actCount, queryT, uFL);
            double effUFR = lookupRingArray(actTimeSec, actUFR, actHead, actCount, queryT, uFR);
            double effUBL = lookupRingArray(actTimeSec, actUBL, actHead, actCount, queryT, uBL);
            double effUBR = lookupRingArray(actTimeSec, actUBR, actHead, actCount, queryT, uBR);
            stepSinglePhysicsSubstep(effUFL, effUFR, effUBL, effUBR, auxCurrentAmps, h);
        }
    }

    /**
     * Sub-steps chassis, armature, Pinpoint, turret, and flywheel physics at 2000 Hz (0.5 ms)
     * without actuator delay (matches DOC 2 Section 4b signature).
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     */
    public void stepPhysics(
            double uFL, double uFR, double uBL, double uBR,
            double auxCurrentAmps, double dtTotalSec) {
        if (dtTotalSec <= 0.0) {
            return;
        }
        int subSteps = Math.max(1, (int) Math.ceil(dtTotalSec / PHYSICS_SUBSTEP_SEC));
        double h = dtTotalSec / subSteps;
        for (int s = 0; s < subSteps; s++) {
            pushActuatorHistory(simTimeSec, uFL, uFR, uBL, uBR);
            stepSinglePhysicsSubstep(uFL, uFR, uBL, uBR, auxCurrentAmps, h);
        }
    }

    private void stepSinglePhysicsSubstep(
            double uFL, double uFR, double uBL, double uBR,
            double auxCurrentAmps, double h) {
        // 1. Flywheel electrical/mechanical substep + projectile KE droop
        stepFlywheelSubstep(h);

        // 2. Wheel angular velocities from body twist (exact mecanum inverse kinematics)
        double wFL = (vxBody - vyBody - omega * L_EFF_M) / WHEEL_RADIUS_M;
        double wFR = (vxBody + vyBody + omega * L_EFF_M) / WHEEL_RADIUS_M;
        double wBL = (vxBody + vyBody - omega * L_EFF_M) / WHEEL_RADIUS_M;
        double wBR = (vxBody - vyBody + omega * L_EFF_M) / WHEEL_RADIUS_M;

        // 3. Motor currents & torques (handles passive BRAKE at u == 0 via back-EMF shorting)
        double iFL = computeMotorCurrent(uFL, wFL, MOTOR_R_NOM * motorResistanceScale[0]);
        double iFR = computeMotorCurrent(uFR, wFR, MOTOR_R_NOM * motorResistanceScale[1]);
        double iBL = computeMotorCurrent(uBL, wBL, MOTOR_R_NOM * motorResistanceScale[2]);
        double iBR = computeMotorCurrent(uBR, wBR, MOTOR_R_NOM * motorResistanceScale[3]);

        // 4. Thevenin battery sag (clamped to realistic brownout floor 8.0 V)
        double iTotal = baseLoadCurrentAmps + auxCurrentAmps + flywheelCurrentAmps
                + Math.abs(iFL) + Math.abs(iFR) + Math.abs(iBL) + Math.abs(iBR);
        batteryVoltage = Math.max(8.0, vOpenCircuit - iTotal * rInternalOhm);
        if (batteryVoltage < minObservedBatteryVoltage) {
            minObservedBatteryVoltage = batteryVoltage;
        }

        // 5. Wheel tangential forces
        double fFL = (MOTOR_KT * iFL) / WHEEL_RADIUS_M;
        double fFR = (MOTOR_KT * iFR) / WHEEL_RADIUS_M;
        double fBL = (MOTOR_KT * iBL) / WHEEL_RADIUS_M;
        double fBR = (MOTOR_KT * iBR) / WHEEL_RADIUS_M;

        // 6. Net body forces + mecanum roller lateral loss + anisotropic traction ellipse
        double fxDrive = fFL + fFR + fBL + fBR;
        double fyDrive = (-fFL + fFR + fBL - fBR) * lateralRollerEfficiency;
        double tauDrive = (-fFL + fFR - fBL + fBR) * L_EFF_M;

        double fMaxX = muLong * massKg * 9.81;
        double fMaxY = muLat * massKg * 9.81;
        double ellip = Math.hypot(fxDrive / fMaxX, fyDrive / fMaxY);
        if (ellip > 1.0) {
            fxDrive /= ellip;
            fyDrive /= ellip;
            tauDrive /= ellip;
        }

        // 7. Smooth Stribeck friction opposing motion
        double speed = Math.hypot(vxBody, vyBody);
        double fFricMag = coulombForceN
                + (stictionForceN - coulombForceN)
                        * Math.exp(-(speed * speed) / (stribeckVelMPerS * stribeckVelMPerS));
        double fxNet = applyFrictionAxis(fxDrive, vxBody, fFricMag * (speed > 1.0e-4 ? Math.abs(vxBody) / speed : 1.0));
        double fyNet = applyFrictionAxis(fyDrive, vyBody, fFricMag * (speed > 1.0e-4 ? Math.abs(vyBody) / speed : 1.0));

        double ax = fxNet / massKg;
        double ay = fyNet / massKg;

        // 8. CoM parasitic yaw torque + rotational Stribeck friction
        double tauCom = -massKg * ay * comOffsetXM + massKg * ax * comOffsetYM;
        double tauFric = (stictionForceN * 0.20) * Math.tanh(omega / 0.03);
        double alpha = (tauDrive + tauCom - tauFric) / izzKgM2;

        this.axBody = ax;
        this.ayBody = ay;
        this.alphaBody = alpha;

        // 9. Semi-implicit Euler + exact midpoint SE(2) integration
        double prevVx = vxBody;
        double prevVy = vyBody;
        double prevOmega = omega;
        vxBody += ax * h;
        vyBody += ay * h;
        omega += alpha * h;

        double avgVx = 0.5 * (prevVx + vxBody);
        double avgVy = 0.5 * (prevVy + vyBody);
        double avgOmega = 0.5 * (prevOmega + omega);

        double midHeading = heading + 0.5 * avgOmega * h;
        double cosM = Math.cos(midHeading);
        double sinM = Math.sin(midHeading);
        double dxBody = avgVx * h;
        double dyBody = avgVy * h;
        x += dxBody * cosM - dyBody * sinM;
        y += dxBody * sinM + dyBody * cosM;
        heading = MathUtil.wrapAngleRad(heading + avgOmega * h);

        simTimeSec += h;

        // 10. Advance Pinpoint dead-wheel + IMU sensor model
        stepPinpointSubstep(dxBody, dyBody, avgOmega, h);

        // 11. Advance open-loop turret servo dead-time, slew, lag, backlash
        stepTurretSubstep(h);

        // 12. Check scheduled projectile releases inside feeder queue
        evaluatePendingShotsAtCurrentTime();

        // 13. Record 2000 Hz state history for delayed sensor & vision lookup
        double ppVx = avgVx * Math.cos(podFwdSkewRad) + avgVy * Math.sin(podFwdSkewRad);
        double ppVy = -avgVx * Math.sin(podStrSkewRad) + avgVy * Math.cos(podStrSkewRad);
        double ppOmega = yawScaleFactor * avgOmega + gyroBiasRadPerSec;
        pushStateHistory(
                simTimeSec,
                x,
                y,
                heading,
                pinpointRawX,
                pinpointRawY,
                pinpointRawHeading,
                ppVx,
                ppVy,
                ppOmega,
                batteryVoltage);
    }

    private void stepPinpointSubstep(double dxTrueBody, double dyTrueBody, double trueOmega, double h) {
        double dxSkew = dxTrueBody * Math.cos(podFwdSkewRad) + dyTrueBody * Math.sin(podFwdSkewRad);
        double dySkew = -dxTrueBody * Math.sin(podStrSkewRad) + dyTrueBody * Math.cos(podStrSkewRad);
        double dthetaMeas = (yawScaleFactor * trueOmega + gyroBiasRadPerSec) * h;

        scratchPinpointTwist.set(dxSkew, dySkew, dthetaMeas);
        // Integrate into raw Pinpoint pose via exact SE(2) exponential map
        double prevH = pinpointRawHeading;
        double cosH = Math.cos(prevH);
        double sinH = Math.sin(prevH);
        double s;
        double c;
        if (Math.abs(dthetaMeas) < 1.0e-5) {
            double d2 = dthetaMeas * dthetaMeas;
            s = 1.0 - d2 / 6.0;
            c = 0.5 * dthetaMeas - (dthetaMeas * d2) / 24.0;
        } else {
            s = Math.sin(dthetaMeas) / dthetaMeas;
            c = (1.0 - Math.cos(dthetaMeas)) / dthetaMeas;
        }
        double localDx = s * dxSkew - c * dySkew;
        double localDy = c * dxSkew + s * dySkew;
        pinpointRawX += localDx * cosH - localDy * sinH;
        pinpointRawY += localDx * sinH + localDy * cosH;
        pinpointRawHeading = MathUtil.wrapAngleRad(prevH + dthetaMeas);

        if (tileSeamBounceEnabled && tileSeamSpacingM > 0.05) {
            double seamIdx = Math.floor(x / tileSeamSpacingM);
            if (!seamIndexInitialized) {
                lastSeamIndexX = seamIdx;
                seamIndexInitialized = true;
            } else if (seamIdx != lastSeamIndexX) {
                lastSeamIndexX = seamIdx;
                if (Math.hypot(vxBody, vyBody) > seamBounceMinSpeedMPerS) {
                    pendingSeamVelSpikeX = Math.copySign(seamBounceSpikeMPerS, vxBody != 0.0 ? vxBody : 1.0);
                    pendingSeamVelSpikeY = 0.25 * seamBounceSpikeMPerS;
                    pendingSeamSpikeReads = 1;
                }
            }
        }
    }

    private void stepTurretSubstep(double h) {
        pushTurretCmdHistory(simTimeSec, turretCommandedYawRad);
        double delayedCmd = lookupRingArray(
                turretCmdTimeSec,
                turretCmdYawRad,
                turretCmdHead,
                turretCmdCount,
                simTimeSec - turretDeadTimeSec,
                turretCommandedYawRad);

        double maxSlewStep = turretMaxSlewRadPerSec * h;
        double slewDelta = delayedCmd - turretSlewStateRad;
        if (Math.abs(slewDelta) > maxSlewStep) {
            turretSlewStateRad += Math.copySign(maxSlewStep, slewDelta);
        } else {
            turretSlewStateRad = delayedCmd;
        }

        if (turretLagTauSec > 1.0e-6) {
            double alpha = 1.0 - Math.exp(-h / turretLagTauSec);
            turretGearAngleRad += alpha * (turretSlewStateRad - turretGearAngleRad);
        } else {
            turretGearAngleRad = turretSlewStateRad;
        }

        double lashDiff = turretGearAngleRad - turretActualYawRad;
        if (lashDiff > turretBacklashHalfRad) {
            turretActualYawRad = turretGearAngleRad - turretBacklashHalfRad;
        } else if (lashDiff < -turretBacklashHalfRad) {
            turretActualYawRad = turretGearAngleRad + turretBacklashHalfRad;
        }
    }

    private void stepFlywheelSubstep(double h) {
        double maxOmega = flywheelMaxRpm * (2.0 * Math.PI / 60.0);
        double keFw = 12.0 / Math.max(1.0, maxOmega);
        double ktFw = keFw;
        double iFw = (flywheelCommandPower * batteryVoltage - keFw * flywheelOmegaRadPerSec) / flywheelArmatureOhm;
        flywheelCurrentAmps = Math.max(0.0, Math.abs(iFw));
        double tauFw = ktFw * iFw;
        flywheelOmegaRadPerSec = Math.max(0.0, flywheelOmegaRadPerSec + (tauFw / flywheelInertiaKgM2) * h);

        for (int i = 0; i < MAX_PENDING_SHOTS; i++) {
            if (!shotSlotActive[i]) {
                continue;
            }
            if (simTimeSec >= shotBiteStartTimeSec[i]) {
                if (!shotBiteStarted[i]) {
                    shotBiteStarted[i] = true;
                    double preEnergy = 0.5 * flywheelInertiaKgM2 * flywheelOmegaRadPerSec * flywheelOmegaRadPerSec;
                    shotEnergyToRemoveJ[i] = flywheelEnergyDroopFrac * preEnergy;
                }
                double frac = h / Math.max(1.0e-4, flywheelBiteDurationSec);
                double dE = shotEnergyToRemoveJ[i] * frac;
                double curE = 0.5 * flywheelInertiaKgM2 * flywheelOmegaRadPerSec * flywheelOmegaRadPerSec;
                double nextE = Math.max(0.0, curE - dE);
                flywheelOmegaRadPerSec = Math.sqrt((2.0 * nextE) / flywheelInertiaKgM2);
            }
        }
    }

    private void evaluatePendingShotsAtCurrentTime() {
        for (int i = 0; i < MAX_PENDING_SHOTS; i++) {
            if (!shotSlotActive[i] || simTimeSec < shotExitTimeSec[i]) {
                continue;
            }
            shotSlotActive[i] = false;
            BallisticProfile profile = shotProfiles[i];
            shotProfiles[i] = null;
            if (profile == null || impactCount >= MAX_IMPACT_HISTORY) {
                continue;
            }

            double cosH = Math.cos(heading);
            double sinH = Math.sin(heading);
            double rotX = shotTurretOffsetX[i] * cosH - shotTurretOffsetY[i] * sinH;
            double rotY = shotTurretOffsetX[i] * sinH + shotTurretOffsetY[i] * cosH;
            double launchX = x + rotX;
            double launchY = y + rotY;

            double fieldVx = vxBody * cosH - vyBody * sinH;
            double fieldVy = vxBody * sinH + vyBody * cosH;
            double pivotVx = fieldVx - omega * rotY;
            double pivotVy = fieldVy + omega * rotX;

            double nomDist = invertHoodPitchToDistance(profile, shotHoodPitch[i]);
            double nomTof = profile.evaluateTimeOfFlight(nomDist);
            double nomExitRpm = Math.sqrt(Math.max(0.01, 1.0 - flywheelEnergyDroopFrac)) * shotTargetRpm[i];
            double actualRpm = getFlywheelRpm();
            double speedRatio = (nomExitRpm > 1.0) ? (actualRpm / nomExitRpm) : 1.0;

            double actualTof = nomTof * speedRatio;
            double actualRange = nomDist * speedRatio * speedRatio;
            double psiField = heading + turretActualYawRad;

            double landX = launchX
                    + actualRange * Math.cos(psiField)
                    + shotDragInheritance[i] * pivotVx * actualTof;
            double landY = launchY
                    + actualRange * Math.sin(psiField)
                    + shotDragInheritance[i] * pivotVy * actualTof;

            ProjectileImpact rec = impactHistory[impactCount++];
            rec.exitTimeSec = simTimeSec;
            rec.launchX = launchX;
            rec.launchY = launchY;
            rec.landX = landX;
            rec.landY = landY;
            rec.actualTurretYawRad = turretActualYawRad;
            rec.actualFlywheelRpm = actualRpm;
            rec.nominalExitRpm = nomExitRpm;
            rec.actualRangeM = actualRange;
            rec.actualTofSec = actualTof;
            rec.valid = true;
        }
    }

    private static double invertHoodPitchToDistance(BallisticProfile profile, double targetHoodPitch) {
        int knots = profile.getKnotCount();
        double lo = profile.getDistanceKnot(0);
        double hi = profile.getDistanceKnot(knots - 1);
        if (targetHoodPitch <= profile.evaluateHoodPitch(lo)) {
            return lo;
        }
        if (targetHoodPitch >= profile.evaluateHoodPitch(hi)) {
            return hi;
        }
        for (int iter = 0; iter < 24; iter++) {
            double mid = 0.5 * (lo + hi);
            double pitch = profile.evaluateHoodPitch(mid);
            if (pitch < targetHoodPitch) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return 0.5 * (lo + hi);
    }

    private double computeMotorCurrent(double u, double omegaW, double rArm) {
        if (Math.abs(u) < 1.0e-6) {
            return (-MOTOR_KE * omegaW) / (rArm + 0.15);
        }
        return (u * batteryVoltage - MOTOR_KE * omegaW) / rArm;
    }

    private static double applyFrictionAxis(double fDrive, double vel, double fFric) {
        if (Math.abs(vel) < 1.0e-3 && Math.abs(fDrive) <= fFric) {
            return -vel * 80.0;
        }
        return fDrive - fFric * Math.tanh(vel / 0.008);
    }

    /**
     * Reads the Pinpoint sensor frame subject to {@link #sensorDelaySec}, skewed pods,
     * gyro scale/bias/noise, and injectable tile-seam velocity spikes.
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param outReading pre-allocated output struct
     */
    public void readPinpointDelayedInto(PinpointReading outReading) {
        double queryT = simTimeSec - sensorDelaySec;
        outReading.rawX = lookupRingArray(histTimeSec, histPinpointX, histHead, histCount, queryT, pinpointRawX);
        outReading.rawY = lookupRingArray(histTimeSec, histPinpointY, histHead, histCount, queryT, pinpointRawY);
        outReading.rawHeadingRad = lookupRingAngleArray(
                histTimeSec, histPinpointHeading, histHead, histCount, queryT, pinpointRawHeading);

        double vx = lookupRingArray(histTimeSec, histPinpointVxBody, histHead, histCount, queryT, 0.0);
        double vy = lookupRingArray(histTimeSec, histPinpointVyBody, histHead, histCount, queryT, 0.0);
        double w = lookupRingArray(histTimeSec, histPinpointOmega, histHead, histCount, queryT, 0.0);

        if (pendingSeamSpikeReads > 0) {
            vx += pendingSeamVelSpikeX;
            vy += pendingSeamVelSpikeY;
            pendingSeamSpikeReads--;
        }
        if (pendingGyroShockRateTicks > 0) {
            w += pendingGyroShockRateRadPerSec;
            pendingGyroShockRateTicks--;
        }
        w += rng.nextGaussian() * gyroRateNoiseStdRadPerSec;

        outReading.rawVxRobot = vx;
        outReading.rawVyRobot = vy;
        outReading.rawOmegaRadPerSec = w;
        outReading.batteryVoltage = lookupRingArray(
                histTimeSec, histBatteryVoltage, histHead, histCount, queryT, batteryVoltage);
    }

    /**
     * Samples a realistic delayed Limelight AprilTag observation (with separate MT1 optical yaw
     * and MT2 IMU-locked yaw, distance-quadratic noise, and single-tag PnP flips).
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param tagDistanceMeters   camera-to-tag distance in meters
     * @param tagCount            number of visible AprilTags ({@code 1} or {@code >= 2})
     * @param sentRobotHeadingRad robot heading sent to Limelight for MegaTag2
     * @param forceSingleTagFlip  if {@code true} and {@code tagCount == 1}, forces a PnP flip
     * @param outMeasurement      pre-allocated vision observation struct
     */
    public void sampleLimelightObservationInto(
            double tagDistanceMeters,
            int tagCount,
            double sentRobotHeadingRad,
            boolean forceSingleTagFlip,
            VisionMeasurement outMeasurement) {
        double latencySec = minVisionLatencySec
                + rng.nextDouble() * Math.max(0.0, maxVisionLatencySec - minVisionLatencySec);
        double queryT = simTimeSec - latencySec;

        double trueHistX = lookupRingArray(histTimeSec, histTrueX, histHead, histCount, queryT, x);
        double trueHistY = lookupRingArray(histTimeSec, histTrueY, histHead, histCount, queryT, y);
        double trueHistH = lookupRingAngleArray(
                histTimeSec, histTrueHeading, histHead, histCount, queryT, heading);

        double sigmaXy = visionPositionNoiseCoeff * tagDistanceMeters * tagDistanceMeters;
        double measX = trueHistX + rng.nextGaussian() * sigmaXy;
        double measY = trueHistY + rng.nextGaussian() * sigmaXy;

        double mt2Heading = MathUtil.wrapAngleRad(sentRobotHeadingRad);
        double mt1Heading = MathUtil.wrapAngleRad(trueHistH + rng.nextGaussian() * mt1HeadingNoiseStdRad);

        boolean flip = (tagCount == 1)
                && (forceSingleTagFlip
                        || (tagDistanceMeters > singleTagFlipMinDistM
                                && rng.nextDouble() < singleTagFlipProbability));
        if (flip) {
            mt1Heading = MathUtil.wrapAngleRad(mt1Heading + singleTagFlipYawJumpRad);
            mt2Heading = MathUtil.wrapAngleRad(mt2Heading + singleTagFlipYawJumpRad);
            singleTagFlipInjectedCount++;
        }

        double areaPct = MathUtil.clamp(2.8 / Math.max(0.25, tagDistanceMeters * tagDistanceMeters), 0.15, 6.0);
        outMeasurement.set(
                measX,
                measY,
                mt2Heading,
                latencySec,
                areaPct,
                tagDistanceMeters,
                10 + tagCount,
                tagCount,
                mt1Heading,
                true);
    }

    /**
     * Computes closed-loop flywheel power combining {@link PowerBudgeter} Tier-1 voltage lock,
     * active bang-bang recovery boost during post-shot droop, and proportional RPM feedback.
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param targetRpm           desired flywheel speed in RPM
     * @param powerBudgeter       power budgeter updated with current battery voltage
     * @param measuredFlywheelRpm current measured flywheel speed in RPM
     * @return normalized flywheel motor command in {@code [0.0, 1.0]}
     */
    public double computeClosedLoopFlywheelPower(
            double targetRpm,
            PowerBudgeter powerBudgeter,
            double measuredFlywheelRpm) {
        double nominalPower = MathUtil.clamp(targetRpm / Math.max(1.0, flywheelMaxRpm), 0.0, 1.0);
        double ffPower = nominalPower * powerBudgeter.getVoltageCompensationScale();
        double rpmError = targetRpm - measuredFlywheelRpm;
        if (rpmError > 160.0) {
            return 1.0;
        }
        return MathUtil.clamp(ffPower + 0.0018 * rpmError, 0.0, 1.0);
    }

    private void pushStateHistory(
            double timeSec,
            double tx, double ty, double th,
            double px, double py, double ph,
            double pvx, double pvy, double po,
            double vBatt) {
        histTimeSec[histHead] = timeSec;
        histTrueX[histHead] = tx;
        histTrueY[histHead] = ty;
        histTrueHeading[histHead] = th;
        histPinpointX[histHead] = px;
        histPinpointY[histHead] = py;
        histPinpointHeading[histHead] = ph;
        histPinpointVxBody[histHead] = pvx;
        histPinpointVyBody[histHead] = pvy;
        histPinpointOmega[histHead] = po;
        histBatteryVoltage[histHead] = vBatt;
        histHead = (histHead + 1) & RING_MASK;
        if (histCount < RING_CAPACITY) {
            histCount++;
        }
    }

    private void pushActuatorHistory(double timeSec, double uFL, double uFR, double uBL, double uBR) {
        actTimeSec[actHead] = timeSec;
        actUFL[actHead] = uFL;
        actUFR[actHead] = uFR;
        actUBL[actHead] = uBL;
        actUBR[actHead] = uBR;
        actHead = (actHead + 1) & RING_MASK;
        if (actCount < RING_CAPACITY) {
            actCount++;
        }
    }

    private void pushTurretCmdHistory(double timeSec, double cmdRad) {
        turretCmdTimeSec[turretCmdHead] = timeSec;
        turretCmdYawRad[turretCmdHead] = cmdRad;
        turretCmdHead = (turretCmdHead + 1) & RING_MASK;
        if (turretCmdCount < RING_CAPACITY) {
            turretCmdCount++;
        }
    }

    private static double lookupRingArray(
            double[] times, double[] values, int head, int count, double targetTime, double fallback) {
        if (count <= 0) {
            return fallback;
        }
        int newest = (head - 1 + RING_CAPACITY) & RING_MASK;
        int oldest = (head - count + RING_CAPACITY) & RING_MASK;
        if (targetTime >= times[newest]) {
            return values[newest];
        }
        if (targetTime <= times[oldest]) {
            return values[oldest];
        }
        for (int s = 0; s < count - 1; s++) {
            int idx1 = (newest - s + RING_CAPACITY) & RING_MASK;
            int idx0 = (idx1 - 1 + RING_CAPACITY) & RING_MASK;
            double t0 = times[idx0];
            double t1 = times[idx1];
            if (targetTime >= t0 && targetTime <= t1) {
                double span = t1 - t0;
                double frac = (span > 1.0e-9) ? ((targetTime - t0) / span) : 1.0;
                return values[idx0] + frac * (values[idx1] - values[idx0]);
            }
        }
        return values[oldest];
    }

    private static double lookupRingAngleArray(
            double[] times, double[] angles, int head, int count, double targetTime, double fallback) {
        if (count <= 0) {
            return fallback;
        }
        int newest = (head - 1 + RING_CAPACITY) & RING_MASK;
        int oldest = (head - count + RING_CAPACITY) & RING_MASK;
        if (targetTime >= times[newest]) {
            return angles[newest];
        }
        if (targetTime <= times[oldest]) {
            return angles[oldest];
        }
        for (int s = 0; s < count - 1; s++) {
            int idx1 = (newest - s + RING_CAPACITY) & RING_MASK;
            int idx0 = (idx1 - 1 + RING_CAPACITY) & RING_MASK;
            double t0 = times[idx0];
            double t1 = times[idx1];
            if (targetTime >= t0 && targetTime <= t1) {
                double span = t1 - t0;
                double frac = (span > 1.0e-9) ? ((targetTime - t0) / span) : 1.0;
                return MathUtil.wrapAngleRad(
                        angles[idx0] + frac * MathUtil.angleDiffRad(angles[idx1], angles[idx0]));
            }
        }
        return angles[oldest];
    }

    public double getFlywheelRpm() {
        return flywheelOmegaRadPerSec * (60.0 / (2.0 * Math.PI));
    }

    public double getFlywheelCurrentAmps() {
        return flywheelCurrentAmps;
    }

    public int getPendingShotCount() {
        int active = 0;
        for (int i = 0; i < MAX_PENDING_SHOTS; i++) {
            if (shotSlotActive[i]) {
                active++;
            }
        }
        return active;
    }

    public int getImpactCount() {
        return impactCount;
    }

    public ProjectileImpact getImpact(int index) {
        return impactHistory[index];
    }

    public int getLoopSpikeCount() {
        return loopSpikeCount;
    }

    public int getSingleTagFlipInjectedCount() {
        return singleTagFlipInjectedCount;
    }

    public double getPinpointRawX() {
        return pinpointRawX;
    }

    public double getPinpointRawY() {
        return pinpointRawY;
    }

    public double getPinpointRawHeadingRad() {
        return pinpointRawHeading;
    }
}
