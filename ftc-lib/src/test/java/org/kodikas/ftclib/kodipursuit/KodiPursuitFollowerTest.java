package org.kodikas.ftclib.kodipursuit;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.kodikas.ftclib.math.ChassisSpeeds;
import org.kodikas.ftclib.math.Pose2d;
import org.kodikas.ftclib.math.Vec2d;

/**
 * Unit tests for {@link HeadingController} rotational stiction breakaway and
 * {@link KodiPursuitFollower} pinned anti-windup and stalled lip-contact timeout settle.
 */
public class KodiPursuitFollowerTest {

    @Test
    public void testHeadingControllerRotationalStictionBreakawayAndTaper() {
        HeadingController controller = new HeadingController();
        PathConstraints constraints = new PathConstraints();
        Vec2d unitTangent = Vec2d.of(1.0, 0.0);
        Vec2d zeroVel = Vec2d.of(0.0, 0.0);

        // 1. Stalled outside headingToleranceRad (+3.0 deg error, measuredOmega = 0.0 -> >= +0.38 rad/s)
        Pose2d stalledNegHeading = Pose2d.of(0.0, 0.0, Math.toRadians(-3.0));
        double omegaPos = controller.computeOmega(
                HeadingController.HeadingMode.CONSTANT,
                stalledNegHeading,
                0.0,
                unitTangent,
                0.0,
                0.0,
                zeroVel,
                0.0,
                1.0,
                0.0,
                0.0,
                null,
                constraints);
        assertTrue("Expected positive stiction breakaway >= 0.38 rad/s, got " + omegaPos, omegaPos >= 0.38 - 1.0e-9);

        // Symmetric negative error (-3.0 deg error, measuredOmega = 0.0 -> <= -0.38 rad/s)
        Pose2d stalledPosHeading = Pose2d.of(0.0, 0.0, Math.toRadians(3.0));
        double omegaNeg = controller.computeOmega(
                HeadingController.HeadingMode.CONSTANT,
                stalledPosHeading,
                0.0,
                unitTangent,
                0.0,
                0.0,
                zeroVel,
                0.0,
                1.0,
                0.0,
                0.0,
                null,
                constraints);
        assertTrue("Expected negative stiction breakaway <= -0.38 rad/s, got " + omegaNeg, omegaNeg <= -0.38 + 1.0e-9);

        // 2. Inside headingToleranceRad (1.5 deg < 2.2 deg): stiction floor MUST NOT fire
        Pose2d insideTolPose = Pose2d.of(0.0, 0.0, Math.toRadians(-1.5));
        double omegaInsideTol = controller.computeOmega(
                HeadingController.HeadingMode.CONSTANT,
                insideTolPose,
                0.0,
                unitTangent,
                0.0,
                0.0,
                zeroVel,
                0.0,
                1.0,
                0.0,
                0.0,
                null,
                constraints);
        double expectedPurePdInside = constraints.kPHeading * Math.toRadians(1.5);
        assertEquals(expectedPurePdInside, omegaInsideTol, 1.0e-9);
        assertTrue(Math.abs(omegaInsideTol) < constraints.minTurnStictionOmegaRadPerSec);

        // 3. When |measuredOmega| >= turnStictionBreakawayOmegaRadPerSec (0.12 rad/s), stiction boost tapers to 0
        double measuredMoving = 0.12;
        double omegaMoving = controller.computeOmega(
                HeadingController.HeadingMode.CONSTANT,
                stalledNegHeading,
                measuredMoving,
                unitTangent,
                0.0,
                0.0,
                zeroVel,
                0.0,
                1.0,
                0.0,
                0.0,
                null,
                constraints);
        double expectedPurePdMoving =
                constraints.kPHeading * Math.toRadians(3.0) - constraints.kDHeading * measuredMoving;
        assertEquals(expectedPurePdMoving, omegaMoving, 1.0e-9);

        // 4. Verify PathConstraints.copyFrom preserves custom stiction parameters
        PathConstraints custom = new PathConstraints();
        custom.minTranslationalSpeedMPerS = 0.12;
        custom.minTurnStictionOmegaRadPerSec = 0.45;
        custom.turnStictionBreakawayOmegaRadPerSec = 0.16;
        PathConstraints copied = new PathConstraints(custom);
        assertEquals(0.12, copied.minTranslationalSpeedMPerS, 1.0e-9);
        assertEquals(0.45, copied.minTurnStictionOmegaRadPerSec, 1.0e-9);
        assertEquals(0.16, copied.turnStictionBreakawayOmegaRadPerSec, 1.0e-9);

        // 5. Verify default 0.10 m/s terminal carpet stiction floor at 3.5 cm (> 3.2 cm tolerance)
        KodiPursuitFollower stictionFollower = new KodiPursuitFollower();
        assertEquals(0.10, stictionFollower.getMinTranslationalSpeedMPerS(), 1.0e-9);
        KodiPathChain shortHoldChain = KodiPathChain.builder(Pose2d.of(0.0, 0.0, 0.0))
                .lineTo(Vec2d.of(1.00, 0.0))
                .withConstantHeading(0.0)
                .withEndVelocity(0.0)
                .build();
        stictionFollower.start(shortHoldChain);
        ChassisSpeeds stictionOut = new ChassisSpeeds();
        stictionFollower.update(Pose2d.of(0.965, 0.0, 0.0), ChassisSpeeds.of(0.0, 0.0, 0.0), 0.01, stictionOut);
        assertTrue("Expected >= 0.10 m/s breakaway speed at 3.5 cm from endpoint, got " + stictionOut.vx,
                stictionOut.vx >= 0.10 - 1.0e-9);
        for (int k = 0; k < 7; k++) {
            stictionFollower.update(Pose2d.of(0.980, 0.0, 0.0), ChassisSpeeds.of(0.0, 0.0, 0.0), 0.01, stictionOut);
        }
        assertTrue(stictionFollower.isFinished());
        assertEquals(0.0, stictionOut.vx, 1.0e-9);
    }

    @Test
    public void testPinnedRobotAntiWindupAndStalledLipContactTimeoutSettle() {
        PathConstraints constraints = new PathConstraints();
        KodiPathChain longChain = KodiPathChain.builder(Pose2d.of(0.0, 0.0, 0.0))
                .lineTo(Vec2d.of(2.50, 0.0))
                .withConstantHeading(0.0)
                .withConstraints(constraints)
                .withEndVelocity(0.0)
                .build();

        KodiPursuitFollower follower = new KodiPursuitFollower();
        follower.start(longChain);

        Pose2d pinnedPose = Pose2d.of(0.0, 0.0, 0.0);
        ChassisSpeeds zeroMeasured = ChassisSpeeds.of(0.0, 0.0, 0.0);
        ChassisSpeeds outCmd = new ChassisSpeeds();
        double dt = 1.0 / 150.0;
        double maxAllowedPinnedCmd = 0.55 + constraints.maxAccelMPerS2 * dt + 1.0e-9;

        // 1. Pinned at (0, 0, 0) for 1.0 second (150 ticks): commandedSpeedMPerS must NOT wind up to 1.85 m/s
        for (int i = 0; i < 150; i++) {
            follower.update(pinnedPose, zeroMeasured, dt, outCmd);
            assertTrue(
                    "Pinned anti-windup exceeded bound at tick " + i + ": " + follower.getCommandedSpeedMPerS(),
                    follower.getCommandedSpeedMPerS() <= maxAllowedPinnedCmd);
        }

        // 2. Stalled perimeter/lip contact at 7.0 cm from endpoint (<= 2.50 * 0.032 = 0.080 m, > 1.75 * 0.032 = 0.056 m)
        KodiPathChain terminalChain = KodiPathChain.builder(Pose2d.of(0.0, 0.0, 0.0))
                .lineTo(Vec2d.of(1.00, 0.0))
                .withConstantHeading(0.0)
                .withConstraints(constraints)
                .withEndVelocity(0.0)
                .build();
        follower.start(terminalChain);

        Pose2d stalledLipPose = Pose2d.of(0.93, 0.0, Math.toRadians(3.5));

        // If robot is still moving above settleVelocityMPerS (0.25 m/s > 0.08 m/s), 7.0 cm must NOT timeout-settle
        ChassisSpeeds movingMeasured = ChassisSpeeds.of(0.25, 0.0, 0.0);
        for (int i = 0; i < 200; i++) {
            follower.update(stalledLipPose, movingMeasured, 0.01, outCmd);
        }
        assertFalse("Moving robot at 7.0 cm must not prematurely settle on timeout", follower.isFinished());

        // When physically stalled (0.0 m/s <= 0.08 m/s) against perimeter lip at 7.0 cm & 3.5 deg:
        // stays active before terminalSettleTimeoutSec (1.25 s), then settles cleanly at timeout!
        follower.start(terminalChain);
        for (int i = 0; i < 120; i++) { // 1.20 s < 1.25 s
            follower.update(stalledLipPose, zeroMeasured, 0.01, outCmd);
        }
        assertFalse("Follower should remain active before terminalSettleTimeoutSec", follower.isFinished());

        for (int i = 0; i < 10; i++) { // reaches >= 1.25 s
            follower.update(stalledLipPose, zeroMeasured, 0.01, outCmd);
        }
        assertTrue("Stalled robot at 7.0 cm & 3.5 deg must settle cleanly at terminalSettleTimeoutSec",
                follower.isFinished());
        assertEquals(0.0, outCmd.vx, 1.0e-9);
        assertEquals(0.0, outCmd.vy, 1.0e-9);
        assertEquals(0.0, outCmd.omega, 1.0e-9);
    }
}
