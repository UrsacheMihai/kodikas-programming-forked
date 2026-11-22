package org.kodikas.ftclib;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.kodikas.ftclib.ballistics.BallisticProfile;
import org.kodikas.ftclib.ballistics.ShotSolution;
import org.kodikas.ftclib.ballistics.SotmSolver;
import org.kodikas.ftclib.math.ChassisSpeeds;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

/**
 * Unit test suite for {@link BallisticProfile}, {@link ShotSolution}, and {@link SotmSolver}.
 */
public class SotmBallisticSolverTest {

    @Test
    public void testBallisticProfileMonotonicInterpolationAndHoodClamp() {
        double[] distances = new double[] {1.00, 1.80, 2.60, 3.40};
        double[] pitches = new double[] {0.01, 0.38, 0.72, 0.99};
        double[] tofs = new double[] {0.20, 0.35, 0.51, 0.68};
        double[] powers = new double[] {0.75, 0.81, 0.87, 0.93};

        BallisticProfile profile = new BallisticProfile(distances, pitches, tofs, powers);

        // Verify strict +/-5% [0.05, 0.95] default software clamp on hood pitch knots and extreme distances
        assertEquals(0.05, profile.evaluateHoodPitch(0.30), 1.0e-9);
        assertEquals(0.05, profile.evaluateHoodPitch(1.00), 1.0e-9);
        assertEquals(0.38, profile.evaluateHoodPitch(1.80), 1.0e-9);
        assertEquals(0.72, profile.evaluateHoodPitch(2.60), 1.0e-9);
        assertEquals(0.95, profile.evaluateHoodPitch(3.40), 1.0e-9);
        assertEquals(0.95, profile.evaluateHoodPitch(5.00), 1.0e-9);

        // Verify setHoodSafetyClamps(0.02, 0.98) honors [0.02, 0.98] while clamping < 0.0 / > 1.0
        profile.setHoodSafetyClamps(0.02, 0.98);
        assertEquals(0.02, profile.getHoodMinClamp(), 1.0e-9);
        assertEquals(0.98, profile.getHoodMaxClamp(), 1.0e-9);
        assertEquals(0.02, profile.evaluateHoodPitch(0.30), 1.0e-9);
        assertEquals(0.98, profile.evaluateHoodPitch(5.00), 1.0e-9);

        profile.setHoodSafetyClamps(-0.25, 1.35);
        assertEquals(0.0, profile.getHoodMinClamp(), 1.0e-9);
        assertEquals(1.0, profile.getHoodMaxClamp(), 1.0e-9);

        // Restore [0.05, 0.95] for the monotonicity sweep below
        profile.setHoodSafetyClamps(0.05, 0.95);

        // Verify strict monotonicity across 200 fine distance samples
        double prevPitch = profile.evaluateHoodPitch(1.00);
        double prevTof = profile.evaluateTimeOfFlight(1.00);
        double prevPower = profile.evaluateScoringPower(1.00);

        for (int i = 1; i <= 200; i++) {
            double d = 1.00 + (2.40 * i) / 200.0;
            double pitch = profile.evaluateHoodPitch(d);
            double tof = profile.evaluateTimeOfFlight(d);
            double power = profile.evaluateScoringPower(d);

            assertTrue("Hood pitch must be monotonic non-decreasing", pitch >= prevPitch - 1.0e-12);
            assertTrue("Hood pitch must stay within [0.05, 0.95]", pitch >= 0.05 && pitch <= 0.95);
            assertTrue("Time of flight must be strictly increasing", tof >= prevTof - 1.0e-12);
            assertTrue("Scoring power must be monotonic non-decreasing", power >= prevPower - 1.0e-12);

            prevPitch = pitch;
            prevTof = tof;
            prevPower = power;
        }
    }

    @Test
    public void testTwoStageAutomaticFlywheelSpeedProfile() {
        BallisticProfile profile = BallisticProfile.createDefault();
        double dist = 2.00;
        double expectedScoringPower = profile.evaluateScoringPower(dist);

        // Stage 1: Warm idle (0.55) when empty (0 pieces) and intake inactive
        assertEquals(
                BallisticProfile.DEFAULT_WARM_IDLE_POWER,
                profile.computeTargetFlywheelPower(dist, 0, false),
                1.0e-9);

        // Stage 2a: Immediate boost to scoring speed as soon as intake becomes active (even with 0 pieces)
        assertEquals(
                expectedScoringPower,
                profile.computeTargetFlywheelPower(dist, 0, true),
                1.0e-9);

        // Stage 2b: Remains at scoring speed whenever gamePieceCount >= 1 (even if intake stops)
        assertEquals(
                expectedScoringPower,
                profile.computeTargetFlywheelPower(dist, 1, false),
                1.0e-9);
        assertEquals(
                expectedScoringPower,
                profile.computeTargetFlywheelPower(dist, 4, false),
                1.0e-9);
    }

    @Test
    public void testFourStepFixedPointContractionConvergenceAndPivotOffset() {
        BallisticProfile profile = BallisticProfile.createDefault();
        double turretOffsetX = -0.055;
        double turretOffsetY = 0.020;
        SotmSolver solver = new SotmSolver(profile, turretOffsetX, turretOffsetY);

        Pose2d robotPose = Pose2d.of(0.65, 1.10, Math.toRadians(28.0));
        ChassisSpeeds fieldVel = ChassisSpeeds.of(1.35, -0.85, 1.40);
        Vec2d targetPos = Vec2d.of(2.45, 1.85);
        ShotSolution solution = new ShotSolution();

        solver.solve(robotPose, fieldVel, targetPos, 2, false, false, true, solution);

        // Compute exact launch point and velocity with turret offset
        double cos = Math.cos(robotPose.heading);
        double sin = Math.sin(robotPose.heading);
        double rx = turretOffsetX * cos - turretOffsetY * sin;
        double ry = turretOffsetX * sin + turretOffsetY * cos;
        double launchX = robotPose.x + rx;
        double launchY = robotPose.y + ry;
        double launchVx = fieldVel.vx - fieldVel.omega * ry;
        double launchVy = fieldVel.vy + fieldVel.omega * rx;

        double convergedDist = Math.hypot(
                solution.virtualTargetX - launchX,
                solution.virtualTargetY - launchY);
        double expectedTof = profile.evaluateTimeOfFlight(convergedDist);

        double expectedVirtX = targetPos.x - launchVx * expectedTof;
        double expectedVirtY = targetPos.y - launchVy * expectedTof;

        double residualMeters = Math.hypot(
                solution.virtualTargetX - expectedVirtX,
                solution.virtualTargetY - expectedVirtY);

        assertTrue(
                "4-step fixed-point contraction residual must be < 0.5 mm (0.0005 m), got " + residualMeters,
                residualMeters < 5.0e-4);
        assertEquals(convergedDist, solution.virtualDistanceMeters, 1.0e-6);
    }

    @Test
    public void testServoPhaseLagLeadCompensation() {
        BallisticProfile profile = BallisticProfile.createDefault();
        SotmSolver solver = new SotmSolver(profile, 0.0, 0.0);
        Pose2d pose = Pose2d.of(0.0, 0.0, 0.0);
        Vec2d target = Vec2d.of(2.0, 0.0);

        // Pure chassis rotation at +2.0 rad/s (CCW) while stationary at origin
        ChassisSpeeds rotatingVel = ChassisSpeeds.of(0.0, 0.0, 2.0);
        ShotSolution solWithLag = new ShotSolution();
        solver.setServoPhaseLagSec(0.035);
        solver.solve(pose, rotatingVel, target, 1, false, false, true, solWithLag);

        // turretYawRad & aimErrorRad track un-leaded psiInst (0.0 rad), while turretServoNormalized leads by -omega * tau_servo = -0.070 rad
        assertEquals(0.0, solWithLag.turretYawRad, 1.0e-6);
        assertEquals(0.0, solWithLag.aimErrorRad, 1.0e-6);
        assertEquals(-2.0 * 0.035, solver.servoNormalizedToYawRad(solWithLag.turretServoNormalized), 1.0e-6);
    }

    @Test
    public void testTurretHardStopSoftLimitHeadingAssistAndStowLaws() {
        BallisticProfile profile = BallisticProfile.createDefault();
        SotmSolver solver = new SotmSolver(profile, 0.0, 0.0);
        ShotSolution solution = new ShotSolution();

        // 1. Verify 350.0 / (2 * 2.75) = 63.63636363636363 deg physical hard stop & servo PWM mapping
        assertEquals(350.0 / 5.5, solver.getPhysicalHardStopDeg(), 1.0e-9);
        assertEquals(0.50, solver.yawRadToServoNormalized(0.0), 1.0e-9);
        assertEquals(1.00, solver.yawRadToServoNormalized(solver.getPhysicalHardStopRad()), 1.0e-9);
        assertEquals(0.00, solver.yawRadToServoNormalized(-solver.getPhysicalHardStopRad()), 1.0e-9);

        ChassisSpeeds zeroVel = ChassisSpeeds.of(0.0, 0.0, 0.0);
        Vec2d targetAhead = Vec2d.of(2.0, 0.0);

        // 2. Inside +/-55 deg independent cone (e.g., robot heading = -40 deg -> desired turret yaw = +40 deg)
        Pose2d pose40 = Pose2d.of(0.0, 0.0, Math.toRadians(-40.0));
        solver.solve(pose40, zeroVel, targetAhead, 1, false, false, false, solution);
        assertFalse(solution.stowed);
        assertFalse(solution.inSoftStopAssistZone);
        assertEquals(Math.toRadians(40.0), solution.turretYawRad, 1.0e-6);
        assertEquals(0.0, solution.headingAssistOmegaRadPerSec, 1.0e-9);

        // 3. Between 55 deg and 70 deg (e.g., robot heading = -64 deg -> desired turret yaw = +64 deg)
        // Turret clamps at +60.0 deg soft limit while drivetrain receives positive CCW heading assist
        Pose2d pose64 = Pose2d.of(0.0, 0.0, Math.toRadians(-64.0));
        solver.solve(pose64, zeroVel, targetAhead, 1, false, false, false, solution);
        assertFalse(solution.stowed);
        assertTrue(solution.inSoftStopAssistZone);
        assertEquals(Math.toRadians(60.0), solution.turretYawRad, 1.0e-6);
        assertTrue("Heading assist must rotate chassis CCW (+omega)", solution.headingAssistOmegaRadPerSec > 0.1);

        // 4. Rear blind spot (> 70 deg, e.g., desired yaw = +110 deg) while shootRequested == false -> STOWED at 0 deg
        Pose2d pose110 = Pose2d.of(0.0, 0.0, Math.toRadians(-110.0));
        solver.solve(pose110, zeroVel, targetAhead, 1, false, false, false, solution);
        assertTrue(solution.inRearBlindSpot);
        assertTrue(solution.stowed);
        assertEquals(0.0, solution.turretYawRad, 1.0e-9);
        assertEquals(0.50, solution.turretServoNormalized, 1.0e-9);
        assertEquals(0.0, solution.headingAssistOmegaRadPerSec, 1.0e-9);
        assertFalse(solution.isReadyToFire);

        // 5. Rear blind spot (> 70 deg) when shootRequested == true -> auto-rotates chassis into firing cone
        solver.solve(pose110, zeroVel, targetAhead, 1, false, false, true, solution);
        assertFalse(solution.stowed);
        assertTrue(solution.inSoftStopAssistZone);
        assertEquals(Math.toRadians(60.0), solution.turretYawRad, 1.0e-6);
        assertTrue(solution.headingAssistOmegaRadPerSec > 0.5);

        // 6. Front extension deployed -> unconditionally STOWED at 0.0 deg centerline even when shootRequested == true
        solver.solve(pose40, zeroVel, targetAhead, 1, true, true, false, solution);
        assertTrue(solution.stowed);
        assertEquals(0.0, solution.turretYawRad, 1.0e-9);
        assertEquals(0.0, solution.phaseLeadRad, 1.0e-9);
        assertFalse(solution.isReadyToFire);

        solver.solve(pose40, zeroVel, targetAhead, 1, true, true, true, solution);
        assertTrue("Front extension deployed must stow turret even if shootRequested is true", solution.stowed);
        assertEquals(0.0, solution.turretYawRad, 1.0e-9);
        assertEquals(0.0, solution.phaseLeadRad, 1.0e-9);
        assertFalse(solution.isReadyToFire);

        // 7. Drag velocity inheritance (< 1.0) scales virtual target lead, while geometric losRate uses unscaled pivot velocity
        solver.setDragVelocityInheritance(0.85);
        assertEquals(0.85, solver.getDragVelocityInheritance(), 1.0e-9);
        ChassisSpeeds lateralMove = ChassisSpeeds.of(0.0, 1.20, 0.0);
        solver.solve(Pose2d.of(0.0, 0.0, 0.0), lateralMove, targetAhead, 1, false, false, true, solution);
        assertEquals(-1.20 * 0.85 * solution.timeOfFlightSeconds, solution.virtualTargetY, 1.0e-5);
        double dxVirt = solution.virtualTargetX;
        double dyVirt = solution.virtualTargetY;
        double distSqVirt = dxVirt * dxVirt + dyVirt * dyVirt;
        double expectedUnscaledLosRate = (dxVirt * (-1.20)) / distSqVirt;
        assertEquals(expectedUnscaledLosRate, solution.lineOfSightRateRadPerSec, 1.0e-6);

        // 8. Linear close-range (< 0.90 m) time-of-flight scaling
        double tofAt090 = profile.evaluateTimeOfFlight(0.90);
        double tofAt045 = profile.evaluateTimeOfFlight(0.45);
        assertEquals(0.5 * tofAt090, tofAt045, 1.0e-6);
    }

    @Test
    public void testSchmittTriggerAimReadinessHysteresis() {
        BallisticProfile profile = BallisticProfile.createDefault();
        SotmSolver solver = new SotmSolver(profile, 0.0, 0.0);
        solver.resetReadinessLatch();

        // 1. Error = 2.2 deg (> 1.8 deg entry threshold) -> NOT ready
        assertFalse(solver.evaluateAimReadiness(Math.toRadians(2.2), false));

        // 2. Error drops to 1.75 deg (<= 1.8 deg entry threshold) -> LATCHES ready
        assertTrue(solver.evaluateAimReadiness(Math.toRadians(1.75), false));

        // 3. Error widens to 3.4 deg (<= 3.5 deg hold threshold) -> HOLDS ready
        assertTrue(solver.evaluateAimReadiness(Math.toRadians(3.40), false));

        // 4. Error exceeds 3.6 deg (> 3.5 deg hold threshold) -> DROPS ready
        assertFalse(solver.evaluateAimReadiness(Math.toRadians(3.60), false));

        // 5. Error returns to 2.5 deg (inside hold, but outside 1.8 deg entry) -> stays NOT ready
        assertFalse(solver.evaluateAimReadiness(Math.toRadians(2.50), false));

        // 6. Error re-enters 1.5 deg (<= 1.8 deg entry) -> LATCHES ready again
        assertTrue(solver.evaluateAimReadiness(Math.toRadians(1.50), false));

        // 7. Stowing immediately clears latch
        assertFalse(solver.evaluateAimReadiness(Math.toRadians(0.20), true));
    }

    @Test
    public void testVelocityEmaFilterAndStationaryDeadbandSuppress250HzJitterAndTrackMotion() {
        BallisticProfile profile = BallisticProfile.createDefault();
        SotmSolver solver = new SotmSolver(profile, -0.050, 0.0);
        ShotSolution solution = new ShotSolution();
        ShotSolution copied = new ShotSolution();

        // Verify defaults are unsmoothed (alpha = 1.0, deadbands = 0.0)
        assertEquals(1.0, solver.getVelocityFilterAlpha(), 1.0e-9);
        assertEquals(0.0, solver.getStationaryVelDeadbandMPerS(), 1.0e-9);
        assertEquals(0.0, solver.getStationaryOmegaDeadbandRadPerSec(), 1.0e-9);

        // Verify parameter clamping and non-finite guards
        solver.setVelocityFilterParameters(-0.5, -1.0, -2.0);
        assertEquals(0.01, solver.getVelocityFilterAlpha(), 1.0e-9);
        assertEquals(0.0, solver.getStationaryVelDeadbandMPerS(), 1.0e-9);
        assertEquals(0.0, solver.getStationaryOmegaDeadbandRadPerSec(), 1.0e-9);

        solver.setVelocityFilterParameters(5.0, Double.NaN, Double.POSITIVE_INFINITY);
        assertEquals(1.0, solver.getVelocityFilterAlpha(), 1.0e-9);

        // Configure recommended 250 Hz bring-up filter + deadbands
        solver.setVelocityFilterParameters(
                SotmSolver.DEFAULT_FILTER_ALPHA,
                SotmSolver.DEFAULT_STATIONARY_VEL_DEADBAND_M_PER_S,
                SotmSolver.DEFAULT_STATIONARY_OMEGA_DEADBAND_RAD_PER_SEC);
        assertEquals(0.22, solver.getVelocityFilterAlpha(), 1.0e-9);
        assertEquals(0.03, solver.getStationaryVelDeadbandMPerS(), 1.0e-9);
        assertEquals(0.04, solver.getStationaryOmegaDeadbandRadPerSec(), 1.0e-9);

        Pose2d stationaryPose = Pose2d.of(0.19, 0.30, 0.0);
        Vec2d targetPos = Vec2d.of(1.505, 1.436);

        // Verify non-finite raw velocity inputs sanitize cleanly to 0.0 without poisoning EMA state
        solver.resetVelocityFilter();
        solver.solvePrimitives(
                stationaryPose.x,
                stationaryPose.y,
                stationaryPose.heading,
                Double.NaN,
                Double.POSITIVE_INFINITY,
                Double.NEGATIVE_INFINITY,
                targetPos.x,
                targetPos.y,
                2,
                false,
                false,
                false,
                Double.NaN,
                solution);
        assertEquals(targetPos.x, solution.virtualTargetX, 1.0e-9);
        assertEquals(targetPos.y, solution.virtualTargetY, 1.0e-9);
        assertEquals(0.0, solution.phaseLeadRad, 1.0e-9);
        double baselineStationaryPwm = solution.turretServoNormalized;

        // 1. Stationary robot hammered by 250 Hz finite-difference jitter (+/-0.06 m/s, +/-0.08 rad/s)
        // across 500 ticks -> exact 0.0 virtual-target lead and exact 0.0 phaseLeadRad on every tick!
        for (int tick = 0; tick < 500; tick++) {
            double sign = ((tick & 1) == 0) ? 1.0 : -1.0;
            double jitterVx = sign * 0.06;
            double jitterVy = -sign * 0.06;
            double jitterOmega = sign * 0.08;
            solver.solvePrimitives(
                    stationaryPose.x,
                    stationaryPose.y,
                    stationaryPose.heading,
                    jitterVx,
                    jitterVy,
                    jitterOmega,
                    targetPos.x,
                    targetPos.y,
                    2,
                    false,
                    false,
                    false,
                    Double.NaN,
                    solution);
            assertEquals("Virtual target X must have 0.0 jitter at tick " + tick,
                    targetPos.x, solution.virtualTargetX, 1.0e-12);
            assertEquals("Virtual target Y must have 0.0 jitter at tick " + tick,
                    targetPos.y, solution.virtualTargetY, 1.0e-12);
            assertEquals("LOS rate must be exact 0.0 at tick " + tick,
                    0.0, solution.lineOfSightRateRadPerSec, 1.0e-12);
            assertEquals("Phase lead must be exact 0.0 at tick " + tick,
                    0.0, solution.phaseLeadRad, 1.0e-12);
            assertEquals("Servo PWM must be rock-steady at tick " + tick,
                    baselineStationaryPwm, solution.turretServoNormalized, 1.0e-12);
        }

        // Even if filter resets and seeds right on a (+/-0.06, +/-0.08) spike, it settles within 4 ticks (16 ms)
        solver.resetVelocityFilter();
        for (int tick = 0; tick < 200; tick++) {
            double sign = ((tick & 1) == 0) ? 1.0 : -1.0;
            solver.solvePrimitives(
                    stationaryPose.x,
                    stationaryPose.y,
                    stationaryPose.heading,
                    sign * 0.06,
                    0.0,
                    sign * 0.08,
                    targetPos.x,
                    targetPos.y,
                    2,
                    false,
                    false,
                    false,
                    Double.NaN,
                    solution);
            if (tick >= 4) {
                assertEquals(targetPos.x, solution.virtualTargetX, 1.0e-12);
                assertEquals(targetPos.y, solution.virtualTargetY, 1.0e-12);
                assertEquals(0.0, solution.phaseLeadRad, 1.0e-12);
            }
        }

        // 2. Real sustained motion (vx = 1.25 m/s, vy = -0.60 m/s, omega = -1.20 rad/s) + 250 Hz jitter:
        // tracks reference motion smoothly and populates ShotSolution.phaseLeadRad accurately
        SotmSolver cleanReferenceSolver = new SotmSolver(profile, -0.050, 0.0);
        ShotSolution cleanSolution = new ShotSolution();
        cleanReferenceSolver.solve(
                stationaryPose,
                ChassisSpeeds.of(1.25, -0.60, -1.20),
                targetPos,
                2,
                false,
                false,
                true,
                cleanSolution);

        for (int tick = 0; tick < 60; tick++) {
            double sign = ((tick & 1) == 0) ? 1.0 : -1.0;
            solver.solvePrimitives(
                    stationaryPose.x,
                    stationaryPose.y,
                    stationaryPose.heading,
                    1.25 + sign * 0.06,
                    -0.60 - sign * 0.06,
                    -1.20 + sign * 0.08,
                    targetPos.x,
                    targetPos.y,
                    2,
                    false,
                    false,
                    true,
                    Double.NaN,
                    solution);
        }

        assertTrue(Math.abs(cleanSolution.phaseLeadRad) > 0.04);
        assertEquals(cleanSolution.virtualTargetX, solution.virtualTargetX, 0.008);
        assertEquals(cleanSolution.virtualTargetY, solution.virtualTargetY, 0.008);
        assertEquals(cleanSolution.phaseLeadRad, solution.phaseLeadRad, 0.005);
        assertTrue(Math.abs(solution.phaseLeadRad) > 0.04);

        copied.copyFrom(solution);
        assertEquals(solution.phaseLeadRad, copied.phaseLeadRad, 1.0e-12);
        copied.clear();
        assertEquals(0.0, copied.phaseLeadRad, 1.0e-12);
    }

    @Test
    public void testRearBlindSpotSchmittTriggerHysteresis() {
        BallisticProfile profile = BallisticProfile.createDefault();
        SotmSolver solver = new SotmSolver(profile, 0.0, 0.0);
        ShotSolution solution = new ShotSolution();
        ChassisSpeeds zeroVel = ChassisSpeeds.of(0.0, 0.0, 0.0);
        Vec2d targetAhead = Vec2d.of(2.0, 0.0);

        // Verify inverted bounds clamp exitDeg <= enterDeg
        solver.setBlindSpotHysteresisDeg(68.0, 75.0);
        assertEquals(68.0, solver.getBlindSpotEnterDeg(), 1.0e-9);
        assertEquals(68.0, solver.getBlindSpotExitDeg(), 1.0e-9);

        // Configure 72.0 deg enter / 64.0 deg exit hysteresis
        solver.setBlindSpotHysteresisDeg(
                SotmSolver.DEFAULT_BLIND_SPOT_ENTER_DEG,
                SotmSolver.DEFAULT_BLIND_SPOT_EXIT_DEG);
        assertEquals(72.0, solver.getBlindSpotEnterDeg(), 1.0e-9);
        assertEquals(64.0, solver.getBlindSpotExitDeg(), 1.0e-9);

        // 1. At +70.5 deg (<= 72.0 deg enter): stays unlatched and tracking
        solver.solve(Pose2d.of(0.0, 0.0, Math.toRadians(-70.5)), zeroVel, targetAhead, 1, false, false, false, solution);
        assertFalse(solution.inRearBlindSpot);
        assertFalse(solution.stowed);

        // 2. Crosses above +72.0 deg (+72.5 deg): latches rear blind spot -> stows at 0.0 deg
        solver.solve(Pose2d.of(0.0, 0.0, Math.toRadians(-72.5)), zeroVel, targetAhead, 1, false, false, false, solution);
        assertTrue(solution.inRearBlindSpot);
        assertTrue(solution.stowed);
        assertEquals(0.0, solution.turretYawRad, 1.0e-9);

        // 3. Returns to +68.0 deg (between 64.0 and 72.0 deg): Schmitt trigger HOLDS stowed!
        solver.solve(Pose2d.of(0.0, 0.0, Math.toRadians(-68.0)), zeroVel, targetAhead, 1, false, false, false, solution);
        assertTrue(solution.inRearBlindSpot);
        assertTrue(solution.stowed);

        // 4. Returns to +64.1 deg (>= 64.0 deg exit): still holds stowed
        solver.solve(Pose2d.of(0.0, 0.0, Math.toRadians(-64.1)), zeroVel, targetAhead, 1, false, false, false, solution);
        assertTrue(solution.inRearBlindSpot);
        assertTrue(solution.stowed);

        // 5. Drops below 64.0 deg (+63.5 deg): unlatches rear blind spot -> resumes tracking!
        solver.solve(Pose2d.of(0.0, 0.0, Math.toRadians(-63.5)), zeroVel, targetAhead, 1, false, false, false, solution);
        assertFalse(solution.inRearBlindSpot);
        assertFalse(solution.stowed);
        assertEquals(Math.toRadians(60.0), solution.turretYawRad, 1.0e-6);

        // 6. Rises back to +69.0 deg (<= 72.0 deg enter): remains unlatched
        solver.solve(Pose2d.of(0.0, 0.0, Math.toRadians(-69.0)), zeroVel, targetAhead, 1, false, false, false, solution);
        assertFalse(solution.inRearBlindSpot);
        assertFalse(solution.stowed);

        // 7. Re-latch on negative side (-74.0 deg -> psiInst = -74.0 deg), then verify resetReadinessLatch clears it
        solver.solve(Pose2d.of(0.0, 0.0, Math.toRadians(74.0)), zeroVel, targetAhead, 1, false, false, false, solution);
        assertTrue(solution.inRearBlindSpot);
        solver.resetReadinessLatch();
        solver.solve(Pose2d.of(0.0, 0.0, Math.toRadians(69.0)), zeroVel, targetAhead, 1, false, false, false, solution);
        assertFalse(solution.inRearBlindSpot);

        // 8. Verify setAngularLimitsDeg synchronizes blindSpotRad, blindSpotEnterRad, and blindSpotExitRad
        solver.setAngularLimitsDeg(60.0, 55.0, 70.0);
        assertEquals(70.0, solver.getBlindSpotDeg(), 1.0e-9);
        assertEquals(70.0, solver.getBlindSpotEnterDeg(), 1.0e-9);
        assertEquals(70.0, solver.getBlindSpotExitDeg(), 1.0e-9);
    }
}
