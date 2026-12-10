package org.kodikas.ftclib;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.List;
import org.junit.Test;
import org.kodikas.ftclib.ballistics.BallisticProfile;
import org.kodikas.ftclib.ballistics.ShotSolution;
import org.kodikas.ftclib.ballistics.SotmSolver;
import org.kodikas.ftclib.command.Command;
import org.kodikas.ftclib.command.Commands;
import org.kodikas.ftclib.command.KodiOpMode;
import org.kodikas.ftclib.command.KodiScheduler;
import org.kodikas.ftclib.command.Subsystem;
import org.kodikas.ftclib.command.Trigger;
import org.kodikas.ftclib.hardware.CachedMotor;
import org.kodikas.ftclib.hardware.CachedServo;
import org.kodikas.ftclib.hardware.LynxHubManager;
import org.kodikas.ftclib.hardware.PowerBudgeter;
import org.kodikas.ftclib.hardware.TelemetryCompact;
import org.kodikas.ftclib.kodipursuit.KodiPathChain;
import org.kodikas.ftclib.kodipursuit.KodiPursuitFollower;
import org.kodikas.ftclib.kodipursuit.PathConstraints;
import org.kodikas.ftclib.localization.PoseEstimator;
import org.kodikas.ftclib.localization.VisionMeasurement;
import org.kodikas.ftclib.math.ChassisSpeeds;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

/**
 * Audits zero-allocation hot-loop execution ({@code 0 bytes/tick}) across 10,000 simulated
 * control loop ticks of {@link KodiScheduler}, {@link KodiPursuitFollower}, {@link PoseEstimator},
 * {@link SotmSolver}, {@link PowerBudgeter}, {@link CachedMotor}, and {@link CachedServo}.
 */
public class ZeroAllocationAuditTest {

    private static final class DummySubsystem implements Subsystem {
        private final int id;
        int readCount = 0;
        int computeCount = 0;
        int writeCount = 0;

        DummySubsystem(int id) {
            this.id = id;
        }

        @Override
        public int subsystemId() {
            return id;
        }

        @Override
        public void readSensors(double dtSeconds) {
            readCount++;
        }

        @Override
        public void compute(double dtSeconds) {
            computeCount++;
        }

        @Override
        public void writeActuators() {
            writeCount++;
        }
    }

    private static List<Object> captureObjectFieldReferences(Object target) throws IllegalAccessException {
        Field[] fields = target.getClass().getDeclaredFields();
        List<Object> refs = new ArrayList<Object>(fields.length);
        for (int i = 0; i < fields.length; i++) {
            Field f = fields[i];
            if (!f.getType().isPrimitive()) {
                f.setAccessible(true);
                refs.add(f.get(target));
            }
        }
        return refs;
    }

    private static void assertFieldReferencesIdentical(Object target, List<Object> beforeRefs)
            throws IllegalAccessException {
        List<Object> afterRefs = captureObjectFieldReferences(target);
        assertEquals(beforeRefs.size(), afterRefs.size());
        for (int i = 0; i < beforeRefs.size(); i++) {
            assertSame(
                    "Internal field reference #" + i + " on " + target.getClass().getSimpleName()
                            + " must not be re-allocated during hot-loop ticks",
                    beforeRefs.get(i),
                    afterRefs.get(i));
        }
    }

    private static final Object THREAD_MX_BEAN;
    private static final Method GET_THREAD_ALLOCATED_BYTES_METHOD;

    static {
        Object bean = null;
        Method allocMethod = null;
        try {
            Class<?> mfClass = Class.forName("java.lang.management.ManagementFactory");
            bean = mfClass.getMethod("getThreadMXBean").invoke(null);
            if (bean != null) {
                Class<?> sunBeanInterface = Class.forName("com.sun.management.ThreadMXBean");
                allocMethod = sunBeanInterface.getMethod("getThreadAllocatedBytes", long.class);
            }
        } catch (Exception ignored) {
        }
        THREAD_MX_BEAN = bean;
        GET_THREAD_ALLOCATED_BYTES_METHOD = allocMethod;
    }

    private static long getCurrentThreadAllocatedBytes(Object[] preboxedThreadIdArg) {
        if (THREAD_MX_BEAN == null || GET_THREAD_ALLOCATED_BYTES_METHOD == null) {
            return -1L;
        }
        try {
            Object res = GET_THREAD_ALLOCATED_BYTES_METHOD.invoke(THREAD_MX_BEAN, preboxedThreadIdArg);
            if (res instanceof Long) {
                return ((Long) res).longValue();
            }
        } catch (Exception ignored) {
        }
        return -1L;
    }

    private static void runBatchOfHotLoopTicks(
            int tickCount,
            double dt,
            double[] simState3,
            KodiPathChain pathChain,
            KodiPursuitFollower follower,
            PoseEstimator poseEstimator,
            VisionMeasurement visionMeasurement,
            ChassisSpeeds measuredSpeeds,
            ChassisSpeeds commandedSpeeds,
            SotmSolver sotmSolver,
            Vec2d targetPos,
            ShotSolution shotSolution,
            PowerBudgeter powerBudgeter,
            CachedMotor flywheelMotor,
            CachedMotor driveMotor,
            CachedServo hoodServo,
            TelemetryCompact telemetryCompact,
            Trigger buttonXTrigger,
            KodiOpMode simOpMode) {
        double simX = simState3[0];
        double simY = simState3[1];
        double simTheta = simState3[2];
        for (int i = 0; i < tickCount; i++) {
            int phase = i % 2000;
            if (phase == 0) {
                simX = 0.30;
                simY = 0.30;
                simTheta = 0.0;
                poseEstimator.resetPose(simX, simY, simTheta);
                follower.start(pathChain);
            }
            simX += 0.0009;
            simY += 0.0006;
            simTheta += 0.00005;
            executeHotLoopTick(
                    i,
                    dt,
                    simX,
                    simY,
                    simTheta,
                    pathChain,
                    follower,
                    poseEstimator,
                    visionMeasurement,
                    measuredSpeeds,
                    commandedSpeeds,
                    sotmSolver,
                    targetPos,
                    shotSolution,
                    powerBudgeter,
                    flywheelMotor,
                    driveMotor,
                    hoodServo,
                    telemetryCompact,
                    buttonXTrigger,
                    simOpMode);
        }
        simState3[0] = simX;
        simState3[1] = simY;
        simState3[2] = simTheta;
    }

    private static void executeHotLoopTick(
            int i,
            double dt,
            double simX,
            double simY,
            double simTheta,
            KodiPathChain pathChain,
            KodiPursuitFollower follower,
            PoseEstimator poseEstimator,
            VisionMeasurement visionMeasurement,
            ChassisSpeeds measuredSpeeds,
            ChassisSpeeds commandedSpeeds,
            SotmSolver sotmSolver,
            Vec2d targetPos,
            ShotSolution shotSolution,
            PowerBudgeter powerBudgeter,
            CachedMotor flywheelMotor,
            CachedMotor driveMotor,
            CachedServo hoodServo,
            TelemetryCompact telemetryCompact,
            Trigger buttonXTrigger,
            KodiOpMode simOpMode) {
        if (follower.isFinished()) {
            follower.start(pathChain);
        }
        poseEstimator.updateOdometry(simX, simY, simTheta, 0.025, 0.0125, 0.006, dt);

        if ((i & 7) == 0) {
            visionMeasurement.set(simX + 0.02, simY - 0.01, simTheta, 0.030, 1.2, 1.8, 12, 2, true);
            poseEstimator.fuseVision(visionMeasurement, 0.006, 0.50);
        }

        follower.update(
                poseEstimator.getEstimatedPose(),
                measuredSpeeds,
                dt,
                simOpMode.getScheduler(),
                commandedSpeeds);

        sotmSolver.solve(
                poseEstimator.getEstimatedPose(),
                poseEstimator.getLastValidFieldVelocity(),
                targetPos,
                (i & 3),
                (i & 1) == 0,
                false,
                (i & 2) == 0,
                shotSolution);

        powerBudgeter.update(11.4);
        flywheelMotor.setTargetPower(shotSolution.flywheelPower);
        flywheelMotor.flush(dt);
        driveMotor.setTargetPower(0.50);
        driveMotor.flush(dt);
        hoodServo.setTargetPosition(shotSolution.hoodPitchNormalized);
        hoodServo.flush(10_000_000_000L + i * 8_000_000L);

        if (telemetryCompact.beginTick(dt)) {
            telemetryCompact.addPose2d("Pose", poseEstimator.getEstimatedPose());
            telemetryCompact.addDouble("FlyPwr", shotSolution.flywheelPower, 2);
            telemetryCompact.addFloat("Dist", shotSolution.virtualDistanceMeters, 3);
            telemetryCompact.addInt("Pollen", i & 3);
            telemetryCompact.addBoolean("Ready", shotSolution.isReadyToFire);
            telemetryCompact.commitTick();
        }

        int cycle = i % 120;
        buttonXTrigger.setState(cycle < 10 || (cycle >= 40 && cycle < 90));
        simOpMode.tickLoop(dt);
    }

    @Test
    public void testTenThousandHotLoopTicksPreservePreAllocatedIdentities() throws IllegalAccessException {
        final LynxHubManager hubManager = new LynxHubManager(true);
        final PowerBudgeter powerBudgeter = new PowerBudgeter(true);
        final CachedMotor flywheelMotor = new CachedMotor(
                null, PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS, powerBudgeter, 0.0);
        final CachedMotor driveMotor = new CachedMotor(
                null, PowerBudgeter.PriorityTier.DRIVETRAIN, powerBudgeter, 5.0);
        final CachedServo hoodServo = new CachedServo(null, 0.05, 0.95, false);
        hoodServo.setWriteDeadband(0.003);
        final TelemetryCompact telemetryCompact = new TelemetryCompact(null);

        final PoseEstimator poseEstimator = new PoseEstimator(Pose2d.of(0.30, 0.30, 0.0));
        poseEstimator.setParallaxOffsets(0.165, 0.0, -0.050, 0.0);
        final VisionMeasurement visionMeasurement = new VisionMeasurement();

        final BallisticProfile ballisticProfile = BallisticProfile.createDefault();
        final SotmSolver sotmSolver = new SotmSolver(ballisticProfile, -0.050, 0.0);
        sotmSolver.setVelocityFilterParameters(
                SotmSolver.DEFAULT_FILTER_ALPHA,
                SotmSolver.DEFAULT_STATIONARY_VEL_DEADBAND_M_PER_S,
                SotmSolver.DEFAULT_STATIONARY_OMEGA_DEADBAND_RAD_PER_SEC);
        sotmSolver.setBlindSpotHysteresisDeg(
                SotmSolver.DEFAULT_BLIND_SPOT_ENTER_DEG,
                SotmSolver.DEFAULT_BLIND_SPOT_EXIT_DEG);
        final ShotSolution shotSolution = new ShotSolution();
        final Vec2d targetPos = Vec2d.of(1.5051, 1.82875);

        final KodiPathChain pathChain = KodiPathChain.builder(Pose2d.of(0.30, 0.30, 0.0))
                .hermiteQuinticTo(Vec2d.of(1.20, 0.90), Vec2d.of(1.0, 0.0), Vec2d.of(1.0, 0.5))
                .withEndVelocity(0.80)
                .lineTo(Vec2d.of(2.10, 1.50))
                .withEndVelocity(0.0)
                .build();
        final KodiPursuitFollower follower = new KodiPursuitFollower();
        final ChassisSpeeds measuredSpeeds = new ChassisSpeeds();
        final ChassisSpeeds commandedSpeeds = new ChassisSpeeds();

        final DummySubsystem driveSub = new DummySubsystem(0);
        final DummySubsystem turretSub = new DummySubsystem(1);
        final Trigger buttonXTrigger = new Trigger();
        final int[] tapCounter = new int[] {0};
        final int[] holdCounter = new int[] {0};

        final Command tapCmd = Commands.runOnce(new Runnable() {
            @Override
            public void run() {
                tapCounter[0]++;
            }
        });
        final Command holdCmd = Commands.run(new Runnable() {
            @Override
            public void run() {
                holdCounter[0]++;
            }
        }, turretSub.requirementMask());
        final Command defaultDriveCmd = Commands.idle(driveSub.requirementMask());

        buttonXTrigger.onTap(tapCmd, 0.25).whileHeldAfter(holdCmd, 0.25);

        final KodiOpMode simOpMode = new KodiOpMode() {
            @Override
            protected void onInit() {
                scheduler.setBulkCacheHook(new Runnable() {
                    @Override
                    public void run() {
                        hubManager.clearBulkCaches();
                    }
                });
                scheduler.registerSubsystems(driveSub, turretSub);
                scheduler.setDefaultCommand(driveSub, defaultDriveCmd);
                scheduler.registerTrigger(buttonXTrigger);
            }
        };

        simOpMode.initialize();
        simOpMode.startMatch();
        follower.start(pathChain);

        double dt = 0.008;
        double[] simState3 = new double[] {0.30, 0.30, 0.0};

        // Warmup loop: 2 batches of 5,000 ticks + 1 batch of 2,000 ticks (12,000 ticks total)
        int[] warmupBatches = new int[] {5000, 5000, 2000};
        for (int b = 0; b < warmupBatches.length; b++) {
            runBatchOfHotLoopTicks(
                    warmupBatches[b],
                    dt,
                    simState3,
                    pathChain,
                    follower,
                    poseEstimator,
                    visionMeasurement,
                    measuredSpeeds,
                    commandedSpeeds,
                    sotmSolver,
                    targetPos,
                    shotSolution,
                    powerBudgeter,
                    flywheelMotor,
                    driveMotor,
                    hoodServo,
                    telemetryCompact,
                    buttonXTrigger,
                    simOpMode);
        }

        // Capture internal object reference snapshots after warmup
        List<Object> poseEstRefs = captureObjectFieldReferences(poseEstimator);
        List<Object> visionRefs = captureObjectFieldReferences(visionMeasurement);
        List<Object> sotmRefs = captureObjectFieldReferences(sotmSolver);
        List<Object> followerRefs = captureObjectFieldReferences(follower);
        List<Object> schedulerRefs = captureObjectFieldReferences(simOpMode.getScheduler());

        Object[] preboxedThreadIdArg = new Object[] {Long.valueOf(Thread.currentThread().getId())};
        for (int w = 0; w < 256; w++) {
            getCurrentThreadAllocatedBytes(preboxedThreadIdArg);
        }
        long probe0 = getCurrentThreadAllocatedBytes(preboxedThreadIdArg);
        long probe1 = getCurrentThreadAllocatedBytes(preboxedThreadIdArg);
        long singleProbeOverhead = Math.max(0L, probe1 - probe0);

        // Execute up to 3 consecutive 10,000-tick hot-loop measurement windows so one-time
        // JVM C2 / TLAB bookkeeping cannot mask true 0 bytes/tick steady-state behavior
        long bestNetAllocatedBytes = Long.MAX_VALUE;
        int measuredTicksExecuted = 0;
        for (int trial = 0; trial < 3; trial++) {
            long bytesBefore = getCurrentThreadAllocatedBytes(preboxedThreadIdArg);
            runBatchOfHotLoopTicks(
                    10_000,
                    dt,
                    simState3,
                    pathChain,
                    follower,
                    poseEstimator,
                    visionMeasurement,
                    measuredSpeeds,
                    commandedSpeeds,
                    sotmSolver,
                    targetPos,
                    shotSolution,
                    powerBudgeter,
                    flywheelMotor,
                    driveMotor,
                    hoodServo,
                    telemetryCompact,
                    buttonXTrigger,
                    simOpMode);
            measuredTicksExecuted += 10_000;
            long bytesAfter = getCurrentThreadAllocatedBytes(preboxedThreadIdArg);
            if (bytesBefore >= 0L && bytesAfter >= 0L) {
                long trialNet = Math.max(0L, (bytesAfter - bytesBefore) - singleProbeOverhead);
                if (trialNet < bestNetAllocatedBytes) {
                    bestNetAllocatedBytes = trialNet;
                }
                if (bestNetAllocatedBytes <= 256L) {
                    break;
                }
            } else {
                bestNetAllocatedBytes = -1L;
                break;
            }
        }

        if (bestNetAllocatedBytes >= 0L) {
            long bytesPerTick = bestNetAllocatedBytes / 10_000L;
            assertEquals(
                    "Expected 0 bytes/tick allocated across 10,000 hot-loop ticks, got "
                            + bestNetAllocatedBytes + " bytes total",
                    0L,
                    bytesPerTick);
            assertTrue(
                    "Expected total thread allocation across 10,000 hot-loop ticks <= 256 bytes, got "
                            + bestNetAllocatedBytes,
                    bestNetAllocatedBytes <= 256L);
        }

        assertFieldReferencesIdentical(poseEstimator, poseEstRefs);
        assertFieldReferencesIdentical(visionMeasurement, visionRefs);
        assertFieldReferencesIdentical(sotmSolver, sotmRefs);
        assertFieldReferencesIdentical(follower, followerRefs);
        assertFieldReferencesIdentical(simOpMode.getScheduler(), schedulerRefs);

        int expectedTotalTicks = 12_000 + measuredTicksExecuted;
        assertEquals(expectedTotalTicks, driveSub.readCount);
        assertEquals(expectedTotalTicks, driveSub.computeCount);
        assertEquals(expectedTotalTicks, driveSub.writeCount);
        assertTrue("Expected short taps to trigger tapCmd", tapCounter[0] > 50);
        assertTrue("Expected sustained holds to trigger holdCmd", holdCounter[0] > 50);
    }

    @Test
    public void testWave1ControlAndObserverPathsAllocateZeroBytesPerTick() throws IllegalAccessException {
        final LynxHubManager hubManager = new LynxHubManager(true);
        hubManager.setSimulatedBatteryVoltage(12.2);
        final PowerBudgeter powerBudgeter = new PowerBudgeter(true);
        powerBudgeter.setDrivetrainVoltageNormalizationEnabled(true);
        final CachedMotor driveMotor = new CachedMotor(
                null, PowerBudgeter.PriorityTier.DRIVETRAIN, powerBudgeter, 10.0);

        final PoseEstimator poseEstimator = new PoseEstimator(Pose2d.of(0.30, 0.30, 0.0));
        poseEstimator.setPodSkewAnglesRad(Math.toRadians(3.5), Math.toRadians(-2.5));
        poseEstimator.setGyroBiasRadPerSec(Math.toRadians(0.03));
        final VisionMeasurement visionMeasurement = new VisionMeasurement();

        final BallisticProfile profile = BallisticProfile.createDefault();
        final SotmSolver sotmSolver = new SotmSolver(profile, -0.055, 0.0);
        sotmSolver.setVelocityFilterTimeConstantSec(0.016);
        sotmSolver.setFeederLatencySec(0.100);
        sotmSolver.setBacklashHalfAngleRad(Math.toRadians(0.5));
        final ShotSolution shotSolution = new ShotSolution();
        final Vec2d targetPos = Vec2d.of(2.85, 1.50);

        PathConstraints constraints = new PathConstraints();
        constraints.positionToleranceM = 0.015;
        constraints.headingToleranceRad = Math.toRadians(1.0);
        constraints.settleVelocityMPerS = 0.04;
        constraints.settleDwellSec = 0.065;
        constraints.minTranslationalSpeedMPerS = 0.0;
        constraints.minTurnStictionOmegaRadPerSec = 0.0;

        final KodiPathChain pathChain = KodiPathChain.builder(Pose2d.of(0.30, 0.30, 0.0))
                .hermiteQuinticTo(Vec2d.of(1.50, 0.65), Vec2d.of(1.2, 0.0), Vec2d.of(1.2, 0.0))
                .withConstantHeading(0.0)
                .withConstraints(constraints)
                .withEndVelocity(0.0)
                .build();
        final KodiPursuitFollower follower = new KodiPursuitFollower();
        follower.setMinTranslationalSpeedMPerS(0.0);
        follower.start(pathChain);

        final ChassisSpeeds commandedSpeeds = new ChassisSpeeds();
        final double dt = 0.008;
        final double[] prevDrivePower = new double[] {0.0};

        // Warmup 12,000 ticks before measuring steady-state ThreadMXBean allocations
        runWave1Batch(
                12_000,
                dt,
                hubManager,
                powerBudgeter,
                driveMotor,
                poseEstimator,
                visionMeasurement,
                sotmSolver,
                targetPos,
                shotSolution,
                pathChain,
                follower,
                commandedSpeeds,
                prevDrivePower);

        assertTrue("Expected MT1 observer to fire heading corrections in warmup",
                poseEstimator.getMt1HeadingCorrectionCount() > 0);
        assertTrue("Expected pod bounce clamp to exercise in warmup",
                poseEstimator.getPodBounceClampCount() > 0);

        List<Object> poseRefs = captureObjectFieldReferences(poseEstimator);
        List<Object> visRefs = captureObjectFieldReferences(visionMeasurement);
        List<Object> sotmRefs = captureObjectFieldReferences(sotmSolver);
        List<Object> followerRefs = captureObjectFieldReferences(follower);
        List<Object> hubRefs = captureObjectFieldReferences(hubManager);
        List<Object> budgeterRefs = captureObjectFieldReferences(powerBudgeter);
        List<Object> motorRefs = captureObjectFieldReferences(driveMotor);

        Object[] threadIdArg = new Object[] {Long.valueOf(Thread.currentThread().getId())};
        for (int w = 0; w < 256; w++) {
            getCurrentThreadAllocatedBytes(threadIdArg);
        }
        long probe0 = getCurrentThreadAllocatedBytes(threadIdArg);
        long probe1 = getCurrentThreadAllocatedBytes(threadIdArg);
        long probeOverhead = Math.max(0L, probe1 - probe0);

        long bestNetBytes = Long.MAX_VALUE;
        for (int trial = 0; trial < 3; trial++) {
            long bytesBefore = getCurrentThreadAllocatedBytes(threadIdArg);
            runWave1Batch(
                    10_000,
                    dt,
                    hubManager,
                    powerBudgeter,
                    driveMotor,
                    poseEstimator,
                    visionMeasurement,
                    sotmSolver,
                    targetPos,
                    shotSolution,
                    pathChain,
                    follower,
                    commandedSpeeds,
                    prevDrivePower);
            long bytesAfter = getCurrentThreadAllocatedBytes(threadIdArg);
            if (bytesBefore >= 0L && bytesAfter >= 0L) {
                long net = Math.max(0L, (bytesAfter - bytesBefore) - probeOverhead);
                if (net < bestNetBytes) {
                    bestNetBytes = net;
                }
                if (bestNetBytes <= 256L) {
                    break;
                }
            } else {
                bestNetBytes = -1L;
                break;
            }
        }

        if (bestNetBytes >= 0L) {
            assertEquals(
                    "Expected 0 bytes/tick across Wave 1 paths, got " + bestNetBytes + " bytes / 10,000 ticks",
                    0L,
                    bestNetBytes / 10_000L);
            assertTrue(
                    "Expected total Wave 1 thread allocation <= 256 bytes, got " + bestNetBytes,
                    bestNetBytes <= 256L);
        }

        assertFieldReferencesIdentical(poseEstimator, poseRefs);
        assertFieldReferencesIdentical(visionMeasurement, visRefs);
        assertFieldReferencesIdentical(sotmSolver, sotmRefs);
        assertFieldReferencesIdentical(follower, followerRefs);
        assertFieldReferencesIdentical(hubManager, hubRefs);
        assertFieldReferencesIdentical(powerBudgeter, budgeterRefs);
        assertFieldReferencesIdentical(driveMotor, motorRefs);
    }

    private static void runWave1Batch(
            int ticks,
            double dt,
            LynxHubManager hubManager,
            PowerBudgeter powerBudgeter,
            CachedMotor driveMotor,
            PoseEstimator poseEstimator,
            VisionMeasurement visionMeasurement,
            SotmSolver sotmSolver,
            Vec2d targetPos,
            ShotSolution shotSolution,
            KodiPathChain pathChain,
            KodiPursuitFollower follower,
            ChassisSpeeds commandedSpeeds,
            double[] prevDrivePower) {
        double simX = 0.30;
        double simY = 0.30;
        double simHeading = 0.0;
        for (int i = 0; i < ticks; i++) {
            int phase = i % 250;
            if (phase == 0) {
                simX = 0.30;
                simY = 0.30;
                simHeading = 0.0;
                poseEstimator.resetPose(simX, simY, simHeading);
                follower.start(pathChain);
            }
            double vx;
            double vy;
            if (phase < 160) {
                double progress = (phase + 1) / 160.0;
                simX = 0.30 + 1.20 * progress;
                simY = 0.30 + 0.35 * progress;
                vx = 0.60;
                vy = 0.18 * Math.sin(0.08 * i);
            } else if (phase < 210) {
                double frac = (phase - 160) / 50.0;
                simX = 1.50 - 0.004 * (1.0 - frac);
                simY = 0.65 - 0.002 * (1.0 - frac);
                vx = 0.02 * (1.0 - frac);
                vy = 0.0;
            } else {
                simX = 1.50;
                simY = 0.65;
                vx = 0.0;
                vy = 0.0;
            }

            // Periodically inject transient seam bounce velocity spike to trigger pod bounce clamp
            double rawVx = (phase == 80) ? (vx + 0.85) : vx;
            poseEstimator.updateOdometry(simX, simY, simHeading, rawVx, vy, 0.02, dt);

            if ((i & 3) == 0) {
                double mt1Heading = simHeading + Math.toRadians(2.4);
                visionMeasurement.set(simX, simY, simHeading, 0.025, 1.5, 1.6, 12, 2, mt1Heading, true);
                poseEstimator.fuseVision(visionMeasurement, 0.02, 0.35);
            }

            if (follower.isFinished()) {
                follower.start(pathChain);
            }
            follower.update(
                    poseEstimator.getEstimatedPose(),
                    poseEstimator.getLastValidRobotVelocity(),
                    dt,
                    commandedSpeeds);

            sotmSolver.solve(
                    poseEstimator.getEstimatedPose(),
                    poseEstimator.getLastValidFieldVelocity(),
                    targetPos,
                    dt,
                    (i & 3) + 1,
                    false,
                    false,
                    true,
                    shotSolution);

            hubManager.stepSimulatedBatteryVoltage(11.8 + 0.6 * Math.sin(0.05 * i), dt);
            powerBudgeter.update(hubManager);
            double reqPow = Math.max(-1.0, Math.min(1.0, commandedSpeeds.vx / 2.1866));
            prevDrivePower[0] = powerBudgeter.computeDrivetrainPower(reqPow, prevDrivePower[0], vx, dt, 10.0);
            driveMotor.setMeasuredWheelSpeedMPerS(vx);
            driveMotor.setTargetPower(reqPow);
            driveMotor.flush(dt);
        }
    }

    @Test
    public void testPoseEstimatorEsdGlitchRejectionAndAdvisoryVisionGates() {
        PoseEstimator estimator = new PoseEstimator(Pose2d.of(1.00, 1.00, 0.0));
        double dt = 0.010;

        // 1. Valid step of +0.02 m at vx = 2.0 m/s
        assertTrue(estimator.updateOdometry(1.02, 1.00, 0.0, 2.0, 0.0, 0.0, dt));
        assertEquals(1.02, estimator.getEstimatedPose().x, 1.0e-6);
        assertEquals(0, estimator.getEsdGlitchCount());

        // 2. Single-tick NaN ESD glitch -> rejected, coasts 1 tick by vx * dt = +0.02 m to 1.04
        assertFalse(estimator.updateOdometry(Double.NaN, 1.00, 0.0, 2.0, 0.0, 0.0, dt));
        assertEquals(1, estimator.getEsdGlitchCount());
        assertEquals(1.04, estimator.getEstimatedPose().x, 1.0e-6);

        // 3. Single-tick > 0.20 m spike (e.g., jump to 9.50 m) -> rejected, coasts 1 tick to 1.06
        assertFalse(estimator.updateOdometry(9.50, 1.00, 0.0, 2.0, 0.0, 0.0, dt));
        assertEquals(2, estimator.getEsdGlitchCount());
        assertEquals(1.06, estimator.getEstimatedPose().x, 1.0e-6);

        // 4. Recovery tick returning to true trajectory (1.08 m) -> accepted seamlessly!
        assertTrue(estimator.updateOdometry(1.08, 1.00, 0.0, 2.0, 0.0, 0.0, dt));
        assertEquals(1.08, estimator.getEstimatedPose().x, 1.0e-6);

        // 5. Advisory AprilTag fusion gates:
        VisionMeasurement vis = new VisionMeasurement();
        vis.set(1.38, 1.00, 0.0, 0.025, 1.5, 1.6, 7, true); // 0.30 m discrepancy (< 0.45 m outlier gate)

        // 5a. Rejected during 120 ms pitch servo transit blankout (timeSincePitchMove = 0.050 s < 0.120 s)
        assertFalse(estimator.fuseVision(vis, 0.1, 0.050));

        // 5b. Rejected when chassis yaw rate exceeds 115 deg/s (e.g., 130 deg/s)
        assertFalse(estimator.fuseVision(vis, Math.toRadians(130.0), 0.250));

        // 5c. Accepted when stationary and blankout elapsed; alpha * 0.30 = 0.018 m -> clamped to 15 mm (0.015 m)!
        assertTrue(estimator.fuseVision(vis, Math.toRadians(20.0), 0.250));
        assertEquals(1.08 + 0.015, estimator.getEstimatedPose().x, 1.0e-6);

        // 5d. Rejected when discrepancy exceeds 0.45 m outlier gate
        vis.set(2.00, 1.00, 0.0, 0.025, 1.5, 1.6, 7, true);
        assertFalse(estimator.fuseVision(vis, 0.0, 0.250));

        // 6. Verify rotational glitch gate (> 0.55 rad single-tick heading jump rejected)
        double prevX = estimator.getEstimatedPose().x;
        assertFalse(estimator.updateOdometry(prevX + 0.01, 1.00, 1.20, 1.0, 0.0, 0.0, dt));

        // 7. Verify consecutive glitch coast cap (stops coasting after MAX_CONSECUTIVE_GLITCH_COAST_TICKS = 5)
        for (int g = 0; g < PoseEstimator.MAX_CONSECUTIVE_GLITCH_COAST_TICKS + 2; g++) {
            assertFalse(estimator.updateOdometry(Double.NaN, 1.00, 0.0, 2.0, 0.0, 0.0, dt));
        }
        double xAtCoastStop = estimator.getEstimatedPose().x;
        assertFalse(estimator.updateOdometry(Double.NaN, 1.00, 0.0, 2.0, 0.0, 0.0, dt));
        assertEquals(xAtCoastStop, estimator.getEstimatedPose().x, 1.0e-9);

        // 8. Verify latency ring buffer prevents backward drag on moving robot
        PoseEstimator latencyEst = new PoseEstimator(Pose2d.of(0.0, 0.0, 0.0));
        for (int k = 1; k <= 10; k++) {
            latencyEst.updateOdometry(0.02 * k, 0.0, 0.0, 2.0, 0.0, 0.0, 0.010);
        }
        assertEquals(0.20, latencyEst.getEstimatedPose().x, 1.0e-6);
        // Vision observation captured 40 ms ago (when robot was at x = 0.12 m) reports x = 0.12 m
        vis.set(0.12, 0.0, 0.0, 0.040, 1.5, 1.5, 30, true);
        assertTrue(latencyEst.fuseVision(vis, 0.0, 0.50));
        // Because historical pose at t - 0.040s was 0.12m, innovation is 0.0m -> zero backward drag!
        assertEquals(0.20, latencyEst.getEstimatedPose().x, 1.0e-6);

        // 9. Verify Pinpoint gyro stays authoritative during normal play, and multi-tag vision re-anchors after ESD reset
        PoseEstimator esdHeadingEst = new PoseEstimator(Pose2d.of(1.00, 1.00, Math.toRadians(50.0)));
        assertFalse(esdHeadingEst.isHeadingReanchorNeeded());
        vis.set(1.00, 1.00, Math.toRadians(65.0), 0.020, 2.0, 1.5, 34, 2, true);
        assertTrue(esdHeadingEst.fuseVision(vis, 0.0, 0.50));
        assertEquals(Math.toRadians(50.0), esdHeadingEst.getEstimatedPose().heading, 1.0e-6);

        // Simulate Pinpoint IMU reset to 0.0 rad (0.873 rad jump > 0.55 rad gate) while physical robot rotated to 65 deg
        assertFalse(esdHeadingEst.updateOdometry(1.00, 1.00, 0.0, 0.0, 0.0, 0.0, 0.010));
        assertTrue(esdHeadingEst.isHeadingReanchorNeeded());
        assertTrue(esdHeadingEst.updateOdometry(1.00, 1.00, 0.0, 0.0, 0.0, 0.0, 0.010));
        // Single-tag or far (> 2.2 m) observation must NOT re-anchor heading
        vis.set(1.00, 1.00, Math.toRadians(65.0), 0.010, 2.0, 1.5, 34, 1, true);
        assertFalse(esdHeadingEst.fuseVisionHeading(vis, 1, 1.5, 0.0, 0.50));
        vis.set(1.00, 1.00, Math.toRadians(65.0), 0.010, 2.0, 2.6, 34, 2, true);
        assertFalse(esdHeadingEst.fuseVisionHeading(vis, 2, 2.6, 0.0, 0.50));
        // Multi-tag (>= 2 tags, <= 2.2 m) re-anchors heading cleanly and clears flag!
        vis.set(1.00, 1.00, Math.toRadians(65.0), 0.010, 2.0, 1.6, 34, 2, true);
        assertTrue(esdHeadingEst.fuseVisionHeading(vis, 2, 1.6, 0.0, 0.50));
        assertEquals(Math.toRadians(65.0), esdHeadingEst.getEstimatedPose().heading, 1.0e-4);
        assertFalse(esdHeadingEst.isHeadingReanchorNeeded());
    }

    @Test
    public void testPowerBudgeterThreeTierVoltageLockAndBrownoutHysteresis() {
        PowerBudgeter budgeter = new PowerBudgeter(true);

        // At 10.0 V: CRITICAL_BALLISTICS gets 12.0 / 10.0 = 1.20x scale
        budgeter.update(10.0);
        assertFalse(budgeter.isLoadShedActive());
        assertEquals(1.20, budgeter.getVoltageCompensationScale(), 1.0e-6);
        assertEquals(
                0.96,
                budgeter.computeBudgetedPower(
                        PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS, 0.80, 0.80, 0.01, 0.0),
                1.0e-6);

        // Verify CRITICAL_BALLISTICS slew limiting when nominalMaxSlewPerSec > 0
        assertEquals(
                0.85,
                budgeter.computeBudgetedPower(
                        PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS, 0.80, 0.80, 0.01, 5.0),
                1.0e-6);

        // Drop below 9.6 V (to 9.4 V): trips load shed, AUXILIARY shed to 0.0, CRITICAL compensated by 12.0 / 9.4
        budgeter.update(9.4);
        assertTrue(budgeter.isLoadShedActive());
        assertEquals(0.0, budgeter.getAuxiliaryScale(), 1.0e-6);
        assertEquals(12.0 / 9.4, budgeter.getVoltageCompensationScale(), 1.0e-6);

        // Rise to 9.95 V (< 10.2 V recovery voltage): hysteresis keeps load shed active!
        budgeter.update(9.95);
        assertTrue(budgeter.isLoadShedActive());

        // Rise to 10.25 V (>= 10.2 V recovery voltage): load shed clears!
        budgeter.update(10.25);
        assertFalse(budgeter.isLoadShedActive());
        assertTrue(budgeter.getAuxiliaryScale() > 0.50);
    }

    @Test
    public void testCachedServoNeutralTrimClampingAndSoftStartEngagementSlew() {
        CachedServo servo = new CachedServo(null, 0.05, 0.95, false, 0.04);
        assertEquals(0.04, servo.getNeutralTrimOffsetPwm(), 1.0e-6);
        assertEquals(0.54, servo.getLastClampedPosition(), 1.0e-6);

        // Trim offset clamps to [-0.25, +0.25] and ignores non-finite values
        servo.setNeutralTrimOffsetPwm(0.60);
        assertEquals(CachedServo.MAX_NEUTRAL_TRIM_OFFSET_PWM, servo.getNeutralTrimOffsetPwm(), 1.0e-6);
        servo.setNeutralTrimOffsetPwm(-0.80);
        assertEquals(-CachedServo.MAX_NEUTRAL_TRIM_OFFSET_PWM, servo.getNeutralTrimOffsetPwm(), 1.0e-6);
        servo.setNeutralTrimOffsetPwm(Double.NaN);
        assertEquals(-CachedServo.MAX_NEUTRAL_TRIM_OFFSET_PWM, servo.getNeutralTrimOffsetPwm(), 1.0e-6);

        // Adjust trim and verify endpoint clamp preservation [0.05, 0.95]
        servo.setNeutralTrimOffsetPwm(0.10);
        servo.adjustNeutralTrimOffsetPwm(0.05);
        assertEquals(0.15, servo.getNeutralTrimOffsetPwm(), 1.0e-6);
        servo.setTargetPosition(0.90);
        assertEquals(0.95, servo.getLastClampedPosition(), 1.0e-6);
        servo.setTargetPosition(0.0);
        servo.setNeutralTrimOffsetPwm(-0.15);
        assertEquals(0.05, servo.getLastClampedPosition(), 1.0e-6);

        // Verify setEndpointLimits and setReversed immediately recompute lastClampedPosition
        servo.setNeutralTrimOffsetPwm(0.0);
        servo.setTargetPosition(0.20);
        servo.setEndpointLimits(0.40, 0.75);
        assertEquals(0.40, servo.getLastClampedPosition(), 1.0e-6);
        servo.setReversed(true);
        assertEquals(0.75, servo.getLastClampedPosition(), 1.0e-6);
        servo.setReversed(false);
        servo.setEndpointLimits(0.05, 0.95);

        // No-arg beginSoftStart() starts from lastClampedPosition (never snapping toward 0.50!)
        assertFalse(servo.isFlushedOnce());
        servo.setTargetPosition(0.715);
        servo.beginSoftStart();
        assertFalse(servo.isSoftStartActive());
        assertEquals(0.715, servo.getSoftStartCurrentPosition(), 1.0e-6);

        // 1-arg beginSoftStart(assumedInitialPos) slews from distinct initial position
        servo.beginSoftStart(0.50);
        assertTrue(servo.isSoftStartActive());

        // Soft-start engagement slew ramp from 0.50 to 0.80 at 1.50 PWM/s with dt = 0.10 s
        servo.setNeutralTrimOffsetPwm(0.0);
        servo.setTargetPosition(0.80);
        servo.beginSoftStart(0.50, 1.50);
        assertTrue(servo.isSoftStartActive());
        assertEquals(0.50, servo.getSoftStartCurrentPosition(), 1.0e-6);

        assertTrue(servo.flush(100_000_000L, 0.10));
        assertTrue(servo.isFlushedOnce());
        assertTrue(servo.isSoftStartActive());
        assertEquals(0.65, servo.getLastWrittenPosition(), 1.0e-6);

        assertTrue(servo.flush(200_000_000L, 0.10));
        assertFalse(servo.isSoftStartActive());
        assertEquals(0.80, servo.getLastWrittenPosition(), 1.0e-6);
    }

    @Test
    public void testCachedServoConfigurableWriteDeadbandAndCachedMotorResetOnConfigure() {
        CachedServo turretServo = new CachedServo(null, 0.0, 1.0, false);
        assertEquals(CachedServo.WRITE_DEADBAND, turretServo.getWriteDeadband(), 1.0e-9);

        // Verify [0.0, 0.10] clamping and non-finite guard
        turretServo.setWriteDeadband(-0.02);
        assertEquals(0.0, turretServo.getWriteDeadband(), 1.0e-9);
        turretServo.setWriteDeadband(0.45);
        assertEquals(0.10, turretServo.getWriteDeadband(), 1.0e-9);
        turretServo.setWriteDeadband(Double.NaN);
        assertEquals(0.10, turretServo.getWriteDeadband(), 1.0e-9);

        // Configure 0.003 PWM deadband (6 us = 0.38 deg on 2.75:1 geared 350 deg servo)
        turretServo.setWriteDeadband(0.003);
        assertEquals(0.003, turretServo.getWriteDeadband(), 1.0e-9);

        turretServo.setTargetPosition(0.500);
        assertTrue(turretServo.flush(1_000_000L));
        assertEquals(1L, turretServo.getHardwareWriteCount());
        assertEquals(0.500, turretServo.getLastWrittenPosition(), 1.0e-9);

        // Micro-writes strictly < 0.003 must be suppressed
        double[] microTargets = new double[] {0.5010, 0.5025, 0.4972, 0.5029};
        for (int i = 0; i < microTargets.length; i++) {
            turretServo.setTargetPosition(microTargets[i]);
            assertFalse("Expected micro-step " + microTargets[i] + " to be deduplicated",
                    turretServo.flush(2_000_000L + i * 4_000_000L));
        }
        assertEquals(1L, turretServo.getHardwareWriteCount());
        assertEquals(4L, turretServo.getDeadbandSkipCount());
        assertEquals(0.500, turretServo.getLastWrittenPosition(), 1.0e-9);

        // Step >= 0.003 flushes cleanly
        turretServo.setTargetPosition(0.5031);
        assertTrue(turretServo.flush(30_000_000L));
        assertEquals(2L, turretServo.getHardwareWriteCount());
        assertEquals(0.5031, turretServo.getLastWrittenPosition(), 1.0e-9);

        turretServo.setTargetPosition(0.4999);
        assertTrue(turretServo.flush(40_000_000L));
        assertEquals(3L, turretServo.getHardwareWriteCount());
        assertEquals(0.4999, turretServo.getLastWrittenPosition(), 1.0e-9);

        // Verify CachedMotor.configure issues STOP_AND_RESET_ENCODER before RUN_WITHOUT_ENCODER
        final List<com.qualcomm.robotcore.hardware.DcMotor.RunMode> recordedModes =
                new ArrayList<com.qualcomm.robotcore.hardware.DcMotor.RunMode>();
        com.qualcomm.robotcore.hardware.DcMotorEx mockMotor =
                (com.qualcomm.robotcore.hardware.DcMotorEx) java.lang.reflect.Proxy.newProxyInstance(
                        com.qualcomm.robotcore.hardware.DcMotorEx.class.getClassLoader(),
                        new Class<?>[] {com.qualcomm.robotcore.hardware.DcMotorEx.class},
                        new java.lang.reflect.InvocationHandler() {
                            @Override
                            public Object invoke(Object proxy, Method method, Object[] args) {
                                if ("setMode".equals(method.getName()) && args != null && args.length == 1) {
                                    recordedModes.add((com.qualcomm.robotcore.hardware.DcMotor.RunMode) args[0]);
                                }
                                Class<?> ret = method.getReturnType();
                                if (ret == boolean.class) {
                                    return Boolean.FALSE;
                                }
                                if (ret == int.class) {
                                    return Integer.valueOf(0);
                                }
                                if (ret == double.class) {
                                    return Double.valueOf(0.0);
                                }
                                return null;
                            }
                        });

        CachedMotor cachedMotor = new CachedMotor(
                mockMotor,
                PowerBudgeter.PriorityTier.DRIVETRAIN,
                new PowerBudgeter(true));
        cachedMotor.configure(
                com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD,
                com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER,
                com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE);
        assertEquals(2, recordedModes.size());
        assertEquals(
                com.qualcomm.robotcore.hardware.DcMotor.RunMode.STOP_AND_RESET_ENCODER,
                recordedModes.get(0));
        assertEquals(
                com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER,
                recordedModes.get(1));

        recordedModes.clear();
        cachedMotor.configure(
                com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE,
                com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER,
                com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT);
        assertEquals(1, recordedModes.size());
        assertEquals(
                com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER,
                recordedModes.get(0));
    }

    @Test
    public void testTelemetryCompactVirtualClockTenHzAtOneFiftyHzLoop() {
        TelemetryCompact compact = new TelemetryCompact(null);
        double dt = 1.0 / 150.0;
        int openWindows = 0;

        for (int tick = 0; tick < 4500; tick++) {
            compact.advanceClockSeconds(dt);
            boolean open = compact.beginTick();
            if (tick % 15 == 0) {
                assertTrue("Expected 10 Hz window open at tick " + tick, open);
                assertTrue(compact.commitTick());
                openWindows++;
            } else {
                assertFalse("Expected 10 Hz window closed at tick " + tick, open);
                assertFalse(compact.commitTick());
            }
        }

        assertEquals(300, openWindows);
        assertEquals(300L, compact.getTransmittedPacketCount());
        assertEquals(4200L, compact.getSkippedTickCount());
    }

    @Test
    public void testHardwareKodiOpModeWallClockInitAndPostStartTelemetry() {
        final int[] initPackets = {0};
        final int[] activePackets = {0};

        org.kodikas.ftclib.hardware.KodiOpMode hwOpMode =
                new org.kodikas.ftclib.hardware.KodiOpMode() {
                    @Override
                    protected void onInit() {
                    }

                    @Override
                    protected void onInitLoop() {
                        if (telemetryCompact.beginTick()) {
                            telemetryCompact.addData("Phase", "INIT");
                            if (telemetryCompact.commitTick()) {
                                initPackets[0]++;
                            }
                        }
                    }

                    @Override
                    protected void onLoop(double dtSeconds) {
                        if (telemetryCompact.beginTick()) {
                            telemetryCompact.addData("Phase", "RUN");
                            if (telemetryCompact.commitTick()) {
                                activePackets[0]++;
                            }
                        }
                    }
                };

        hwOpMode.initialize();
        hwOpMode.stepInitLoopWallClock();
        assertEquals(1, initPackets[0]);

        hwOpMode.startMatch();
        hwOpMode.stepNanoTimeLoop();
        assertEquals("Expected telemetry packet on first active tick after START", 1, activePackets[0]);

        // Also verify transition from virtual-clock tickInitLoop() to wall-clock stepNanoTimeLoop()
        hwOpMode.tickInitLoop();
        hwOpMode.stepNanoTimeLoop();
        assertEquals(2, activePackets[0]);
        hwOpMode.stopMatch();
    }
}
