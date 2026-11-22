package org.kodikas.ftclib;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Test;
import org.kodikas.ftclib.calibration.CameraExtrinsicSolver;
import org.kodikas.ftclib.calibration.DeadWheelSpinCalibrator;
import org.kodikas.ftclib.calibration.TurretAimCalibrator;

/**
 * Unit test suite for {@link DeadWheelSpinCalibrator}, {@link TurretAimCalibrator},
 * and {@link CameraExtrinsicSolver}.
 */
public class CalibratorRegressionTest {

    @Test
    public void testDeadWheelPolarityAutoDetector() {
        DeadWheelSpinCalibrator calibrator = new DeadWheelSpinCalibrator();

        // 20 cm push forward (+0.20 m) and 20 cm push left (-0.21 m raw -> reversed strafe pod)
        assertTrue(calibrator.detectPolarity(0.205, -0.210));
        assertEquals(
                DeadWheelSpinCalibrator.EncoderDirection.FORWARD,
                calibrator.getResult().forwardPodDirection);
        assertEquals(
                DeadWheelSpinCalibrator.EncoderDirection.REVERSED,
                calibrator.getResult().strafePodDirection);

        // Reversed forward pod (-0.195 m) and forward strafe pod (+0.198 m)
        assertTrue(calibrator.detectPolarity(-0.195, 0.198));
        assertEquals(
                DeadWheelSpinCalibrator.EncoderDirection.REVERSED,
                calibrator.getResult().forwardPodDirection);
        assertEquals(
                DeadWheelSpinCalibrator.EncoderDirection.FORWARD,
                calibrator.getResult().strafePodDirection);

        // Insufficient push (< 8 cm) must be rejected
        assertFalse(calibrator.detectPolarity(0.03, 0.20));
    }

    @Test
    public void testDeadWheelOlsSpinRegressionRecoveryUnderNoise() {
        DeadWheelSpinCalibrator calibrator = new DeadWheelSpinCalibrator();
        Random rng = new Random(20262027L);

        // True pod offsets from legacy-lessons.md Section 3:
        // y_fwd = -84.0 mm (-0.084 m), x_strafe = -168.0 mm (-0.168 m)
        double trueYFwdMm = -84.0;
        double trueXStrafeMm = -168.0;

        int numSamples = 500;
        double totalRotationRad = 3.0 * 2.0 * Math.PI; // 3 full CCW revolutions

        for (int i = 1; i <= numSamples; i++) {
            double dTheta = totalRotationRad * ((double) i / numSamples);
            // Kinematic equations: dSx = -y_fwd * dTheta, dSy = +x_strafe * dTheta
            double noiseX = rng.nextGaussian() * 0.45; // 0.45 mm std dev noise
            double noiseY = rng.nextGaussian() * 0.45;
            double dSxMm = -trueYFwdMm * dTheta + noiseX;
            double dSyMm = trueXStrafeMm * dTheta + noiseY;
            assertTrue(calibrator.recordSpinSample(dTheta, dSxMm, dSyMm));
        }

        DeadWheelSpinCalibrator.SpinCalibrationResult res = calibrator.solveSpinRegression();
        assertTrue("Spin OLS regression must pass with R^2 > 0.999", res.regressionPassed);
        assertTrue("Forward pod R^2 must exceed 0.999, got " + res.r2Forward, res.r2Forward > 0.999);
        assertTrue("Strafe pod R^2 must exceed 0.999, got " + res.r2Strafe, res.r2Strafe > 0.999);
        assertEquals(trueYFwdMm, res.yFwdOffset, 0.15);
        assertEquals(trueXStrafeMm, res.xStrafeOffset, 0.15);
    }

    @Test
    public void testStaticImuDriftAuditPassAndFail() {
        DeadWheelSpinCalibrator calibrator = new DeadWheelSpinCalibrator();
        Random rng = new Random(42L);

        // Case 1: Stable IMU over 10.0 seconds (0.08 deg total drift, small white noise)
        double trueDriftRateRadPerSec = Math.toRadians(0.008);
        for (int i = 0; i <= 250; i++) {
            double t = (10.0 * i) / 250.0;
            double heading = trueDriftRateRadPerSec * t + rng.nextGaussian() * Math.toRadians(0.01);
            calibrator.recordStaticImuSample(t, heading);
        }

        DeadWheelSpinCalibrator.SpinCalibrationResult passResult = calibrator.evaluateStaticImuAudit();
        assertTrue("Stable IMU must pass 10s static drift audit", passResult.imuAuditPassed);
        assertEquals(Math.toRadians(0.08), passResult.imuTotalDriftRad, Math.toRadians(0.01));

        // Case 2: Unstable IMU drifting 1.4 deg over 10.0 seconds (> 0.5 deg max allowed)
        calibrator.reset();
        double badDriftRateRadPerSec = Math.toRadians(0.14);
        for (int i = 0; i <= 250; i++) {
            double t = (10.0 * i) / 250.0;
            double heading = badDriftRateRadPerSec * t;
            calibrator.recordStaticImuSample(t, heading);
        }

        DeadWheelSpinCalibrator.SpinCalibrationResult failResult = calibrator.evaluateStaticImuAudit();
        assertFalse("Excessive IMU drift must fail 10s audit", failResult.imuAuditPassed);
    }

    @Test
    public void testTurretAimCalibratorThreeHeadingTriangulation() {
        TurretAimCalibrator calibrator = new TurretAimCalibrator();
        assertFalse("Default solvePivotOffsetX must be false for 3-heading single-distance stability",
                calibrator.isSolvePivotOffsetX());
        calibrator.setSolvePivotOffsetX(true);

        double trueCenterPwm = 0.506;
        double trueGearRatio = 2.75;
        double servoMaxDeg = 350.0;
        double trueSpanRad = Math.toRadians(servoMaxDeg / trueGearRatio);
        double trueTurretOffsetXMeters = -0.062; // 62 mm behind robot center
        double markerDistanceMeters = 1.80;

        double[] headingsRad = new double[] {
            Math.toRadians(0.0),
            Math.toRadians(24.0),
            Math.toRadians(-48.0)
        };
        double[] pwms = new double[3];

        for (int i = 0; i < 3; i++) {
            double theta = headingsRad[i];
            double localX = markerDistanceMeters * Math.cos(theta) - trueTurretOffsetXMeters;
            double localY = -markerDistanceMeters * Math.sin(theta);
            double psiRel = Math.atan2(localY, localX);
            pwms[i] = trueCenterPwm + (psiRel / trueSpanRad);
        }

        TurretAimCalibrator.TurretCalibrationResult res = calibrator.solve3Heading(
                markerDistanceMeters,
                headingsRad[0], pwms[0],
                headingsRad[1], pwms[1],
                headingsRad[2], pwms[2]);

        assertTrue("Turret calibration must be valid", res.valid);
        assertTrue("Turret R^2 fit must exceed 0.9999", res.r2Fit > 0.9999);
        assertEquals(trueCenterPwm, res.centerPwm, 1.0e-3);
        assertEquals(trueGearRatio, res.measuredGearRatio, 0.03);
        assertEquals(350.0 / 5.5, res.physicalHardStopDeg, 0.80);
        assertEquals(trueTurretOffsetXMeters, res.turretOffsetXMeters, 5.0e-3);
    }

    @Test
    public void testCameraExtrinsicSolverMultiPitchDatumRecovery() {
        CameraExtrinsicSolver solver = new CameraExtrinsicSolver();
        solver.setTargetPitchAnglesDeg(10.0, -22.0);
        assertEquals(-22.0, solver.getTargetFloorDownPitchDeg(), 1.0e-6);

        double trueXCam = 0.165;
        double trueYCam = -0.035;
        double trueZCam = 0.285;
        double trueDatumOffsetRad = Math.toRadians(0.5);
        double trueSlopeRadPerPwm = Math.toRadians(135.0);

        double trueTagX = 1.50;
        double trueTagY = 0.10;
        double trueTagZ = 0.45;

        double[] servoCommands = new double[] {0.35, 0.50, 0.62, 0.74};
        for (int i = 0; i < servoCommands.length; i++) {
            double u = servoCommands[i];
            double pitchRad = trueDatumOffsetRad + trueSlopeRadPerPwm * (u - 0.50);
            double camToTagX = trueTagX - trueXCam;
            double camToTagY = trueTagY - trueYCam;
            double camToTagZ = trueTagZ - trueZCam;

            assertTrue(solver.recordObservation(
                    u,
                    trueTagX,
                    trueTagY,
                    trueTagZ,
                    camToTagX,
                    camToTagY,
                    camToTagZ,
                    pitchRad));
        }

        CameraExtrinsicSolver.CameraExtrinsicResult res = solver.solve();
        assertTrue("Camera extrinsic solve must pass", res.valid);
        assertTrue("Pitch regression R^2 must exceed 0.9999", res.pitchR2 > 0.9999);
        assertEquals(trueXCam, res.xCamMeters, 1.0e-6);
        assertEquals(trueYCam, res.yCamMeters, 1.0e-6);
        assertEquals(trueZCam, res.zCamMeters, 1.0e-6);
        assertEquals(trueDatumOffsetRad, res.datumPitchOffsetRad, 1.0e-6);
        assertEquals(trueSlopeRadPerPwm, res.pitchSlopeRadPerPwm, 1.0e-6);

        // Verify round-trip evaluation at working setpoints relative to 1500 us (0.50) datum
        assertEquals(
                Math.toRadians(10.0),
                res.evaluatePitchRad(res.aprilTagUpServoPwm),
                1.0e-6);
        assertEquals(
                Math.toRadians(-22.0),
                res.evaluatePitchRad(res.floorDownServoPwm),
                1.0e-6);
    }

    @Test
    public void testHighRateImuDecimationNearCenterPodAndSlantRangePinholeExtrinsics() {
        // 1. High-rate 300 Hz static IMU audit over 10.0s (3001 samples > MAX_SAMPLES=2048)
        DeadWheelSpinCalibrator spinCal = new DeadWheelSpinCalibrator();
        assertTrue(spinCal.detectPolarity(0.20, -0.20));
        for (int i = 0; i <= 3000; i++) {
            double t = (10.0 * i) / 3000.0;
            spinCal.recordStaticImuSample(t, Math.toRadians(0.005) * t);
        }
        DeadWheelSpinCalibrator.SpinCalibrationResult imuRes = spinCal.evaluateStaticImuAudit();
        assertTrue("300 Hz 10s IMU audit must pass via automatic 2x decimation", imuRes.imuAuditPassed);

        // 2. resetSpinSamplesOnly() preserves polarityValid and imuAuditPassed; near-centerline pod passes via low RMS
        spinCal.resetSpinSamplesOnly();
        assertTrue(spinCal.getResult().polarityValid);
        assertTrue(spinCal.getResult().imuAuditPassed);
        for (int i = 1; i <= 120; i++) {
            double dTheta = 4.0 * Math.PI * (i / 120.0);
            spinCal.recordSpinSample(dTheta, -0.002 * dTheta, -0.150 * dTheta);
        }
        assertTrue("Near-centerline forward pod (2 mm) must pass spin regression", spinCal.solveSpinRegression().regressionPassed);

        // 3. TurretAimCalibrator accurately recovers non-nominal gear ratio (2.45) even with symmetric 3-heading angles
        TurretAimCalibrator turretCal = new TurretAimCalibrator();
        assertFalse(turretCal.isSolvePivotOffsetX());
        double trueCenter = 0.512;
        double trueRatio = 2.45;
        double trueSpan = Math.toRadians(350.0 / trueRatio);
        double d = 1.80;
        double[] symHeadings = {0.0, Math.toRadians(28.0), Math.toRadians(-28.0)};
        double[] symPwms = new double[3];
        for (int i = 0; i < 3; i++) {
            double th = symHeadings[i];
            double psi = Math.atan2(-d * Math.sin(th), d * Math.cos(th) - (-0.055));
            symPwms[i] = trueCenter + (psi / trueSpan);
        }
        TurretAimCalibrator.TurretCalibrationResult tRes = turretCal.solve3Heading(
                d, symHeadings[0], symPwms[0], symHeadings[1], symPwms[1], symHeadings[2], symPwms[2]);
        assertTrue(tRes.valid);
        assertEquals(-0.055, tRes.turretOffsetXMeters, 1.0e-6);
        assertEquals(trueCenter, tRes.centerPwm, 1.0e-3);
        assertEquals(trueRatio, tRes.measuredGearRatio, 0.02);

        // Multi-distance (>= 4 samples with > 0.20 m spread) automatically solves 3-param x_turret even when solvePivotOffsetX == false
        turretCal.reset();
        double[] multiDists = {1.10, 1.10, 2.20, 2.20};
        double[] multiHeadings = {Math.toRadians(25.0), Math.toRadians(-25.0), Math.toRadians(32.0), Math.toRadians(-32.0)};
        double trueCustomOffset = -0.078;
        for (int i = 0; i < 4; i++) {
            double di = multiDists[i];
            double th = multiHeadings[i];
            double psi = Math.atan2(-di * Math.sin(th), di * Math.cos(th) - trueCustomOffset);
            turretCal.recordObservation(th, trueCenter + (psi / trueSpan), di);
        }
        TurretAimCalibrator.TurretCalibrationResult multiRes = turretCal.solve();
        assertTrue(multiRes.valid);
        assertEquals(trueCustomOffset, multiRes.turretOffsetXMeters, 5.0e-3);

        // 4. CameraExtrinsicSolver recordPinholeObservation slant-range lateral compensation
        CameraExtrinsicSolver camSolver = new CameraExtrinsicSolver();
        double trueXCam = 0.165;
        double trueYCam = -0.040;
        double trueZCam = 0.285;
        double tagX = 1.20;
        double tagY = 0.15;
        double tagZ = 0.88;
        double dxHoriz = tagX - trueXCam;
        double dyHoriz = tagY - trueYCam;
        double dzVert = tagZ - trueZCam;
        double totalRayElevRad = Math.atan2(dzVert, dxHoriz);
        double[] pitchesDeg = {25.0, 35.0, 45.0};
        double[] uCmds = {0.18, 0.10, 0.02};
        for (int i = 0; i < 3; i++) {
            double pitchRad = Math.toRadians(pitchesDeg[i]);
            double tyUpRad = totalRayElevRad - pitchRad;
            double lateralScale = Math.cos(tyUpRad) / Math.cos(pitchRad + tyUpRad);
            double txLeftRad = Math.atan2(dyHoriz, dxHoriz * lateralScale);
            assertTrue(camSolver.recordPinholeObservation(
                    uCmds[i], tagX, tagY, tagZ, dxHoriz, txLeftRad, tyUpRad, pitchRad));
        }
        CameraExtrinsicSolver.CameraExtrinsicResult cRes = camSolver.solve();
        assertTrue(cRes.valid);
        assertEquals(trueYCam, cRes.yCamMeters, 1.0e-5);

        // 5. CameraExtrinsicSolver tilted-plane tag observation (e.g., +30 deg / +60 deg inclined tag plane)
        CameraExtrinsicSolver tiltedSolver = new CameraExtrinsicSolver();
        tiltedSolver.setTargetPitchAnglesDeg(27.5, -25.0);
        double trueTiltedDatumRad = Math.toRadians(-124.75);
        double trueTiltedSlopeRad = Math.toRadians(-350.0);
        double tiltedTagX = 1.45;
        double tiltedTagY = 0.02;
        double tiltedTagZ = 1.2676;
        double tagPlanePitchRad = Math.toRadians(60.0);
        double[] tiltedServoCmds = {0.055, 0.065, 0.080, 0.095};
        for (int i = 0; i < tiltedServoCmds.length; i++) {
            double u = tiltedServoCmds[i];
            double trueCamPitch = trueTiltedDatumRad + trueTiltedSlopeRad * (u - 0.50);
            double relPitch = trueCamPitch - tagPlanePitchRad;
            double dxH = tiltedTagX - trueXCam;
            double dyH = tiltedTagY - trueYCam;
            double dzV = tiltedTagZ - trueZCam;
            double cosP = Math.cos(trueCamPitch);
            double sinP = Math.sin(trueCamPitch);
            double camForward = dxH * cosP + dzV * sinP;
            double camDown = dxH * sinP - dzV * cosP;
            double camRight = -dyH;
            assertTrue(tiltedSolver.recordCameraSpaceObservation(
                    u, tiltedTagX, tiltedTagY, tiltedTagZ, camRight, camDown, camForward, relPitch, tagPlanePitchRad));
        }
        CameraExtrinsicSolver.CameraExtrinsicResult tiltedRes = tiltedSolver.solve();
        assertTrue(tiltedRes.valid);
        assertEquals(trueXCam, tiltedRes.xCamMeters, 1.0e-6);
        assertEquals(trueYCam, tiltedRes.yCamMeters, 1.0e-6);
        assertEquals(trueZCam, tiltedRes.zCamMeters, 1.0e-6);
        assertEquals(trueTiltedDatumRad, tiltedRes.datumPitchOffsetRad, 1.0e-6);
        assertEquals(trueTiltedSlopeRad, tiltedRes.pitchSlopeRadPerPwm, 1.0e-6);
        assertEquals(0.065, tiltedRes.aprilTagUpServoPwm, 1.0e-6);
        assertEquals(0.215, tiltedRes.floorDownServoPwm, 1.0e-6);
    }
}
