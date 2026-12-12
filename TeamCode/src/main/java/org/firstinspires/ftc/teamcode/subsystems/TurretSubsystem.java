package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.kodikas.ftclib.ballistics.BallisticProfile;
import org.kodikas.ftclib.ballistics.SotmSolver;
import org.kodikas.ftclib.command.Subsystem;
import org.kodikas.ftclib.hardware.CachedMotor;
import org.kodikas.ftclib.hardware.CachedServo;
import org.kodikas.ftclib.hardware.LynxHubManager;
import org.kodikas.ftclib.hardware.PowerBudgeter;
import org.kodikas.ftclib.math.MathUtil;

public final class TurretSubsystem implements Subsystem {

    public static final int SUBSYSTEM_ID = 2;

    private static final double ZERO_DOUBLE = 0.0;
    private static final double ONE_DOUBLE = 1.0;
    private static final int ZERO_INT = 0;
    private static final int ONE_INT = 1;
    private static final int FLYWHEEL_RPM_WINDOW_SIZE = 4;
    private static final int TURRET_OBS_RING_SIZE = 64;
    private static final int TURRET_OBS_RING_MASK = TURRET_OBS_RING_SIZE - ONE_INT;
    private static final double DEFAULT_DT_SEC = 0.01;
    private static final double ONE_RPM_THRESHOLD = 50.0;
    private static final double OBS_TIME_EPS_SEC = 1.0e-9;

    private final DcMotorEx rawLeftMotor;
    private final DcMotorEx rawRightMotor;
    private final CachedMotor leftFlywheel;
    private final CachedMotor rightFlywheel;
    private final CachedServo turretServo;
    private final CachedServo hoodServo;
    private final RobotState robotState;
    private final BallisticProfile ballisticProfile;
    private final SotmSolver sotmSolver;
    private LynxHubManager hubManager;

    private final double hoodMinClamp;
    private final double hoodMaxClamp;
    private final double turretPivotOffsetXM;
    private final double turretPivotOffsetYM;

    private double estimatedTurretYawRad = ZERO_DOUBLE;
    private double commandedTurretYawRad = ZERO_DOUBLE;
    private double faultMonitorElapsedSec = ZERO_DOUBLE;
    private double shootBoostElapsedSec = ZERO_DOUBLE;
    private double lastDtSeconds = DEFAULT_DT_SEC;
    private boolean faultMonitorActive = false;
    private boolean shootBoostActive = false;
    private boolean scoringSpeedLatched = false;
    private boolean volleyScoringSpeedReached = false;
    private boolean recoveryKickLatched = false;

    private final double[] leftFlywheelRpmRing = new double[FLYWHEEL_RPM_WINDOW_SIZE];
    private final double[] rightFlywheelRpmRing = new double[FLYWHEEL_RPM_WINDOW_SIZE];
    private int flywheelRpmRingIndex = ZERO_INT;
    private int flywheelRpmSampleCount = ZERO_INT;

    private final double[] turretObsTimeRing = new double[TURRET_OBS_RING_SIZE];
    private final double[] turretObsCmdRing = new double[TURRET_OBS_RING_SIZE];
    private int turretObsHead = ZERO_INT;
    private int turretObsCount = ZERO_INT;
    private double turretObsElapsedSec = ZERO_DOUBLE;
    private double turretObsSlewYawRad = ZERO_DOUBLE;

    public TurretSubsystem(
            DcMotorEx leftTurretMotor,
            DcMotorEx rightTurretMotor,
            Servo rawTurretServo,
            Servo rawHoodServo,
            PowerBudgeter powerBudgeter,
            RobotState robotState) {
        this(
                leftTurretMotor,
                rightTurretMotor,
                rawTurretServo,
                rawHoodServo,
                powerBudgeter,
                null,
                robotState);
    }

    public TurretSubsystem(
            DcMotorEx leftTurretMotor,
            DcMotorEx rightTurretMotor,
            Servo rawTurretServo,
            Servo rawHoodServo,
            PowerBudgeter powerBudgeter,
            LynxHubManager hubManager,
            RobotState robotState) {
        this.rawLeftMotor = leftTurretMotor;
        this.rawRightMotor = rightTurretMotor;
        this.hubManager = hubManager;
        this.robotState = robotState;

        this.hoodMinClamp = TurretConfig.HOOD_MIN_CLAMP;
        this.hoodMaxClamp = TurretConfig.HOOD_MAX_CLAMP;
        this.turretPivotOffsetXM = TurretConfig.TURRET_PIVOT_OFFSET_X_M;
        this.turretPivotOffsetYM = TurretConfig.TURRET_PIVOT_OFFSET_Y_M;
        this.ballisticProfile = TurretConfig.createDefaultBallisticProfile();

        this.sotmSolver = new SotmSolver(
                ballisticProfile,
                this.turretPivotOffsetXM,
                this.turretPivotOffsetYM);
        this.sotmSolver.setGearReduction(
                TurretConfig.TURRET_SERVO_MAX_DEG,
                TurretConfig.TURRET_GEAR_RATIO);
        this.sotmSolver.setAngularLimitsDeg(
                TurretConfig.TURRET_SOFT_LIMIT_DEG,
                TurretConfig.TURRET_ASSIST_ONSET_DEG,
                TurretConfig.TURRET_BLIND_SPOT_STOW_DEG);
        this.sotmSolver.setBlindSpotHysteresisDeg(
                TurretConfig.TURRET_BLIND_SPOT_ENTER_DEG,
                TurretConfig.TURRET_BLIND_SPOT_EXIT_DEG);
        this.sotmSolver.setSchmittTolerancesDeg(
                TurretConfig.AIM_ENTER_TOLERANCE_DEG,
                TurretConfig.AIM_HOLD_TOLERANCE_DEG);
        this.sotmSolver.setServoPhaseLagSec(
                TurretConfig.TURRET_SERVO_PHASE_LAG_SEC
                        + TurretConfig.TURRET_SERVO_DEAD_TIME_SEC
                        + TurretConfig.TURRET_VELOCITY_FILTER_TAU_SEC);
        this.sotmSolver.setHeadingAssistGains(
                TurretConfig.TURRET_ASSIST_KP,
                TurretConfig.TURRET_MAX_ASSIST_OMEGA_RAD_PER_SEC);
        this.sotmSolver.setCenterPwm(TurretConfig.TURRET_CENTER_PWM);
        this.sotmSolver.setDragVelocityInheritance(TurretConfig.DEFAULT_DRAG_INHERITANCE);
        this.sotmSolver.setVelocityFilterParameters(
                TurretConfig.TURRET_VELOCITY_EMA_ALPHA,
                TurretConfig.TURRET_STATIONARY_VEL_DEADBAND_M_PER_S,
                TurretConfig.TURRET_STATIONARY_OMEGA_DEADBAND_RAD_PER_SEC);
        this.sotmSolver.setVelocityFilterTimeConstantSec(TurretConfig.TURRET_VELOCITY_FILTER_TAU_SEC);
        this.sotmSolver.setFeederLatencySec(TurretConfig.TURRET_FEEDER_LATENCY_SEC);
        this.sotmSolver.setBacklashHalfAngleRad(TurretConfig.TURRET_BACKLASH_HALF_RAD);

        this.leftFlywheel = new CachedMotor(
                leftTurretMotor,
                PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS,
                powerBudgeter,
                TurretConfig.FLYWHEEL_SLEW_PER_SEC);
        this.rightFlywheel = new CachedMotor(
                rightTurretMotor,
                PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS,
                powerBudgeter,
                TurretConfig.FLYWHEEL_SLEW_PER_SEC);
        this.leftFlywheel.configure(
                TurretConfig.L_TURRET_DIRECTION,
                TurretConfig.FLYWHEEL_RUN_MODE,
                TurretConfig.FLYWHEEL_ZERO_POWER);
        this.rightFlywheel.configure(
                TurretConfig.R_TURRET_DIRECTION,
                TurretConfig.FLYWHEEL_RUN_MODE,
                TurretConfig.FLYWHEEL_ZERO_POWER);

        this.turretServo = new CachedServo(
                rawTurretServo,
                TurretConfig.TURRET_SERVO_MIN_PWM,
                TurretConfig.TURRET_SERVO_MAX_PWM,
                TurretConfig.TURRET_SERVO_REVERSED,
                ZERO_DOUBLE);
        this.turretServo.setPwmRangeUs(
                TurretConfig.TURRET_PWM_MIN_US,
                TurretConfig.TURRET_PWM_MAX_US);
        this.turretServo.setWriteDeadband(TurretConfig.TURRET_SERVO_WRITE_DEADBAND);
        this.hoodServo = new CachedServo(
                rawHoodServo,
                this.hoodMinClamp,
                this.hoodMaxClamp,
                TurretConfig.HOOD_SERVO_REVERSED,
                ZERO_DOUBLE);
        this.hoodServo.setPwmRangeUs(
                TurretConfig.HOOD_PWM_MIN_US,
                TurretConfig.HOOD_PWM_MAX_US);
    }

    public TurretSubsystem(
            PowerBudgeter powerBudgeter,
            RobotState robotState) {
        this(null, null, null, null, powerBudgeter, null, robotState);
    }

    public void setHubManager(LynxHubManager hubManager) {
        this.hubManager = hubManager;
    }

    @Override
    public int subsystemId() {
        return SUBSYSTEM_ID;
    }

    @Override
    public void readSensors(double dtSeconds) {
        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > ZERO_DOUBLE)
                ? dtSeconds
                : DEFAULT_DT_SEC;
        if (turretObsCount == ZERO_INT) {
            turretObsTimeRing[ZERO_INT] = ZERO_DOUBLE;
            turretObsCmdRing[ZERO_INT] = estimatedTurretYawRad;
            turretObsHead = ONE_INT;
            turretObsCount = ONE_INT;
            turretObsSlewYawRad = estimatedTurretYawRad;
        }
        turretObsElapsedSec += safeDt;
        turretObsTimeRing[turretObsHead] = turretObsElapsedSec;
        turretObsCmdRing[turretObsHead] = commandedTurretYawRad;
        turretObsHead = (turretObsHead + ONE_INT) & TURRET_OBS_RING_MASK;
        if (turretObsCount < TURRET_OBS_RING_SIZE) {
            turretObsCount += ONE_INT;
        }

        double queryT = turretObsElapsedSec - TurretConfig.TURRET_SERVO_DEAD_TIME_SEC;
        int oldestIdx = (turretObsHead - turretObsCount + TURRET_OBS_RING_SIZE) & TURRET_OBS_RING_MASK;
        double delayedTargetYaw = commandedTurretYawRad;
        if (queryT <= turretObsTimeRing[oldestIdx]) {
            delayedTargetYaw = turretObsCmdRing[oldestIdx];
        } else {
            for (int k = ZERO_INT; k < turretObsCount - ONE_INT; k++) {
                int i1 = (turretObsHead - ONE_INT - k + TURRET_OBS_RING_SIZE) & TURRET_OBS_RING_MASK;
                int i0 = (i1 - ONE_INT + TURRET_OBS_RING_SIZE) & TURRET_OBS_RING_MASK;
                double t0 = turretObsTimeRing[i0];
                double t1 = turretObsTimeRing[i1];
                if (queryT >= t0 && queryT <= t1) {
                    double span = t1 - t0;
                    if (span > OBS_TIME_EPS_SEC) {
                        double frac = (queryT - t0) / span;
                        delayedTargetYaw = turretObsCmdRing[i0]
                                + frac * (turretObsCmdRing[i1] - turretObsCmdRing[i0]);
                    } else {
                        delayedTargetYaw = turretObsCmdRing[i1];
                    }
                    break;
                }
            }
        }

        double maxStep = TurretConfig.TURRET_ESTIMATED_MAX_SLEW_RAD_PER_SEC * safeDt;
        double delta = delayedTargetYaw - turretObsSlewYawRad;
        if (Math.abs(delta) <= maxStep) {
            turretObsSlewYawRad = delayedTargetYaw;
        } else {
            turretObsSlewYawRad += Math.copySign(maxStep, delta);
        }
        double settleAlpha = ONE_DOUBLE - Math.exp(-safeDt / TurretConfig.TURRET_SERVO_SETTLE_TAU_SEC);
        estimatedTurretYawRad += settleAlpha * (turretObsSlewYawRad - estimatedTurretYawRad);
        robotState.estimatedTurretYawRad = estimatedTurretYawRad;

        if (rawLeftMotor != null && rawRightMotor != null) {
            double rawLeftVel = rawLeftMotor.getVelocity();
            double rawRightVel = rawRightMotor.getVelocity();
            robotState.leftFlywheelPolarityReversed =
                    Double.isFinite(rawLeftVel) && rawLeftVel < -ONE_RPM_THRESHOLD;
            robotState.rightFlywheelPolarityReversed =
                    Double.isFinite(rawRightVel) && rawRightVel < -ONE_RPM_THRESHOLD;
            double leftTicksPerSec = Math.abs(rawLeftVel);
            double rightTicksPerSec = Math.abs(rawRightVel);
            double leftRpm = (leftTicksPerSec / TurretConfig.FLYWHEEL_TICKS_PER_REV)
                    * TurretConfig.FLYWHEEL_SECONDS_PER_MINUTE;
            double rightRpm = (rightTicksPerSec / TurretConfig.FLYWHEEL_TICKS_PER_REV)
                    * TurretConfig.FLYWHEEL_SECONDS_PER_MINUTE;
            double leftSample = Double.isFinite(leftRpm) ? leftRpm : ZERO_DOUBLE;
            double rightSample = Double.isFinite(rightRpm) ? rightRpm : ZERO_DOUBLE;
            leftFlywheelRpmRing[flywheelRpmRingIndex] = leftSample;
            rightFlywheelRpmRing[flywheelRpmRingIndex] = rightSample;
            flywheelRpmRingIndex = (flywheelRpmRingIndex + ONE_INT) % FLYWHEEL_RPM_WINDOW_SIZE;
            if (flywheelRpmSampleCount < FLYWHEEL_RPM_WINDOW_SIZE) {
                flywheelRpmSampleCount += ONE_INT;
            }
            double leftSum = ZERO_DOUBLE;
            double rightSum = ZERO_DOUBLE;
            for (int i = ZERO_INT; i < flywheelRpmSampleCount; i++) {
                leftSum += leftFlywheelRpmRing[i];
                rightSum += rightFlywheelRpmRing[i];
            }
            robotState.leftFlywheelRpm = leftSum / flywheelRpmSampleCount;
            robotState.rightFlywheelRpm = rightSum / flywheelRpmSampleCount;
        }
    }

    @Override
    public void compute(double dtSeconds) {
        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > ZERO_DOUBLE)
                ? dtSeconds
                : DEFAULT_DT_SEC;
        lastDtSeconds = safeDt;

        boolean feedOrShootActive = robotState.shootRequested
                || robotState.intakeState == IntakeState.FEEDINGTOTURRET;
        boolean holdingOrIntaking = (robotState.intakeState == IntakeState.INTAKE)
                || (robotState.pollenCount > ZERO_INT);

        double heading = robotState.pose.heading;
        double cosHeading = Math.cos(heading);
        double sinHeading = Math.sin(heading);
        double launchX = robotState.pose.x
                + (turretPivotOffsetXM * cosHeading)
                - (turretPivotOffsetYM * sinHeading);
        double launchY = robotState.pose.y
                + (turretPivotOffsetXM * sinHeading)
                + (turretPivotOffsetYM * cosHeading);
        boolean underCanopy = FieldConfig.isUnderHiveCanopy(robotState.pose.x, robotState.pose.y)
                || FieldConfig.isUnderHiveCanopy(launchX, launchY);
        robotState.underHiveCanopy = underCanopy;
        robotState.hiveEntranceReachable =
                FieldConfig.isOnHiveCellEntranceSide(robotState.activeHiveCell, launchY);

        double targetFlywheelPower;
        boolean flywheelSettled;
        boolean recoveryKickActive = false;
        if (underCanopy) {
            sotmSolver.resetReadinessLatch();
            robotState.shotSolution.clear();
            robotState.shotSolution.stowed = true;
            robotState.shotSolution.turretYawRad = ZERO_DOUBLE;
            robotState.shotSolution.turretServoNormalized = TurretConfig.TURRET_CENTER_PWM;
            robotState.shotSolution.hoodPitchNormalized = TurretConfig.DEFAULT_LUT_HOOD_PITCHES[ZERO_INT];
            robotState.shotSolution.headingAssistOmegaRadPerSec = ZERO_DOUBLE;
            robotState.shotSolution.inSoftStopAssistZone = false;
            robotState.shotSolution.isReadyToFire = false;
            robotState.shotSolution.phaseLeadRad = ZERO_DOUBLE;

            commandedTurretYawRad = ZERO_DOUBLE;
            targetFlywheelPower = holdingOrIntaking ? ballisticProfile.getWarmIdlePower() : ZERO_DOUBLE;
            shootBoostActive = false;
            shootBoostElapsedSec = ZERO_DOUBLE;
            scoringSpeedLatched = false;
            volleyScoringSpeedReached = false;
            recoveryKickLatched = false;
            flywheelSettled = false;

            if (holdingOrIntaking) {
                if (hubManager != null) {
                    hubManager.markExpansionReadNeeded();
                }
                if (!faultMonitorActive) {
                    faultMonitorActive = true;
                    faultMonitorElapsedSec = ZERO_DOUBLE;
                } else {
                    faultMonitorElapsedSec += safeDt;
                }
            } else {
                faultMonitorActive = false;
                faultMonitorElapsedSec = ZERO_DOUBLE;
            }
            updateFaultStateOnly(
                    holdingOrIntaking
                            && (faultMonitorElapsedSec >= TurretConfig.FLYWHEEL_BOOST_SETTLE_SEC),
                    targetFlywheelPower);
        } else {
            sotmSolver.solve(
                    robotState.pose,
                    robotState.fieldVelocity,
                    robotState.activeHiveTarget,
                    robotState.pollenCount,
                    feedOrShootActive,
                    robotState.plowDeployed || robotState.turretForceStow,
                    robotState.shootRequested,
                    estimatedTurretYawRad,
                    safeDt,
                    robotState.shotSolution);

            commandedTurretYawRad = robotState.shotSolution.turretYawRad;

            if (feedOrShootActive) {
                targetFlywheelPower = robotState.shotSolution.flywheelPower;
            } else if (holdingOrIntaking) {
                targetFlywheelPower = ballisticProfile.getWarmIdlePower();
            } else {
                targetFlywheelPower = ZERO_DOUBLE;
            }

            boolean wantsBoost = feedOrShootActive || holdingOrIntaking;
            if (wantsBoost && hubManager != null) {
                hubManager.markExpansionReadNeeded();
            }
            if (wantsBoost) {
                if (!faultMonitorActive) {
                    faultMonitorActive = true;
                    faultMonitorElapsedSec = ZERO_DOUBLE;
                } else {
                    faultMonitorElapsedSec += safeDt;
                }
            } else {
                faultMonitorActive = false;
                faultMonitorElapsedSec = ZERO_DOUBLE;
            }

            if (feedOrShootActive) {
                if (!shootBoostActive) {
                    shootBoostActive = true;
                    shootBoostElapsedSec = ZERO_DOUBLE;
                    scoringSpeedLatched = false;
                    volleyScoringSpeedReached = false;
                    recoveryKickLatched = false;
                } else {
                    shootBoostElapsedSec += safeDt;
                }
            } else {
                shootBoostActive = false;
                shootBoostElapsedSec = ZERO_DOUBLE;
                scoringSpeedLatched = false;
                volleyScoringSpeedReached = false;
                recoveryKickLatched = false;
            }

            if (robotState.flywheelFaultDetected) {
                scoringSpeedLatched = false;
            }

            boolean faultTimerSettled = wantsBoost
                    && (faultMonitorElapsedSec >= TurretConfig.FLYWHEEL_BOOST_SETTLE_SEC);
            boolean shootTimerSettled = feedOrShootActive
                    && (shootBoostElapsedSec >= TurretConfig.FLYWHEEL_BOOST_SETTLE_SEC);
            if (rawLeftMotor != null && rawRightMotor != null) {
                double safeVoltage = (Double.isFinite(robotState.batteryVoltage)
                        && robotState.batteryVoltage > ZERO_DOUBLE)
                        ? robotState.batteryVoltage
                        : TurretConfig.FLYWHEEL_NOMINAL_BATTERY_VOLTAGE;
                double voltagePowerCap = MathUtil.clamp(
                        (safeVoltage / TurretConfig.FLYWHEEL_NOMINAL_BATTERY_VOLTAGE)
                                * TurretConfig.FLYWHEEL_SATURATED_LOAD_FACTOR,
                        TurretConfig.FLYWHEEL_MIN_VOLTAGE_POWER_CAP,
                        ONE_DOUBLE);
                double effectiveTargetRpm = Math.min(targetFlywheelPower, voltagePowerCap)
                        * TurretConfig.FLYWHEEL_MAX_RPM;
                double activeTolFrac = (feedOrShootActive && scoringSpeedLatched)
                        ? TurretConfig.FLYWHEEL_RPM_HOLD_TOLERANCE_FRAC
                        : TurretConfig.FLYWHEEL_RPM_ENTER_TOLERANCE_FRAC;
                double minAllowedRpm = effectiveTargetRpm * (ONE_DOUBLE - activeTolFrac);
                double maxRpm = Math.max(robotState.leftFlywheelRpm, robotState.rightFlywheelRpm);
                double minRpm = Math.min(robotState.leftFlywheelRpm, robotState.rightFlywheelRpm);
                boolean bothStalledFault = faultTimerSettled
                        && (targetFlywheelPower > ZERO_DOUBLE)
                        && (maxRpm <= ONE_RPM_THRESHOLD);
                boolean asymmetryFault = faultTimerSettled
                        && (maxRpm > ONE_RPM_THRESHOLD)
                        && (((maxRpm - minRpm) / maxRpm) > TurretConfig.FLYWHEEL_ASYMMETRY_FAULT_FRAC);
                robotState.flywheelFaultDetected = bothStalledFault || asymmetryFault;
                boolean bothAtTarget = (robotState.leftFlywheelRpm >= minAllowedRpm)
                        && (robotState.rightFlywheelRpm >= minAllowedRpm);
                boolean spinupFallbackReady = feedOrShootActive
                        && (shootBoostElapsedSec >= TurretConfig.FLYWHEEL_MAX_SPINUP_WAIT_SEC)
                        && (minRpm >= TurretConfig.FLYWHEEL_MIN_VIABLE_SCORING_RPM);
                flywheelSettled = feedOrShootActive
                        && !robotState.flywheelFaultDetected
                        && (bothAtTarget || spinupFallbackReady);
                scoringSpeedLatched = feedOrShootActive && flywheelSettled;
                if (!feedOrShootActive) {
                    volleyScoringSpeedReached = false;
                    recoveryKickLatched = false;
                } else {
                    if (flywheelSettled) {
                        volleyScoringSpeedReached = true;
                    }
                    if (robotState.flywheelFaultDetected) {
                        recoveryKickLatched = false;
                    } else if (volleyScoringSpeedReached) {
                        double rpmError = effectiveTargetRpm - minRpm;
                        if (!recoveryKickLatched
                                && rpmError > TurretConfig.FLYWHEEL_RECOVERY_KICK_RPM_ERR) {
                            recoveryKickLatched = true;
                        } else if (recoveryKickLatched
                                && rpmError <= TurretConfig.FLYWHEEL_RECOVERY_RELEASE_RPM_ERR) {
                            recoveryKickLatched = false;
                        }
                    }
                }
                recoveryKickActive = feedOrShootActive && recoveryKickLatched;
                if (recoveryKickActive) {
                    targetFlywheelPower = ONE_DOUBLE;
                }
            } else {
                robotState.flywheelFaultDetected = false;
                flywheelSettled = shootTimerSettled;
                scoringSpeedLatched = flywheelSettled;
                if (!feedOrShootActive) {
                    volleyScoringSpeedReached = false;
                } else if (flywheelSettled) {
                    volleyScoringSpeedReached = true;
                }
                recoveryKickLatched = false;
                recoveryKickActive = false;
            }
        }

        double clampedHood = MathUtil.clamp(
                robotState.shotSolution.hoodPitchNormalized,
                hoodMinClamp,
                hoodMaxClamp);

        double flywheelSlewRate = recoveryKickActive
                ? ZERO_DOUBLE
                : TurretConfig.FLYWHEEL_SLEW_PER_SEC;
        leftFlywheel.setMaxSlewRatePerSec(flywheelSlewRate);
        rightFlywheel.setMaxSlewRatePerSec(flywheelSlewRate);

        robotState.flywheelAtScoringSpeed = !underCanopy && flywheelSettled;
        robotState.commandedFlywheelPower = targetFlywheelPower;
        robotState.commandedHoodPitch = clampedHood;
        robotState.readyToFire = !underCanopy
                && robotState.shotSolution.isReadyToFire
                && flywheelSettled
                && robotState.hiveEntranceReachable;

        leftFlywheel.setTargetPower(targetFlywheelPower);
        rightFlywheel.setTargetPower(targetFlywheelPower);
        turretServo.setTargetPosition(robotState.shotSolution.turretServoNormalized);
        hoodServo.setTargetPosition(clampedHood);
    }

    private void updateFaultStateOnly(boolean faultTimerSettled, double targetFlywheelPower) {
        if (rawLeftMotor == null || rawRightMotor == null) {
            robotState.flywheelFaultDetected = false;
            return;
        }
        double maxRpm = Math.max(robotState.leftFlywheelRpm, robotState.rightFlywheelRpm);
        double minRpm = Math.min(robotState.leftFlywheelRpm, robotState.rightFlywheelRpm);
        boolean bothStalledFault = faultTimerSettled
                && (targetFlywheelPower > ZERO_DOUBLE)
                && (maxRpm <= ONE_RPM_THRESHOLD);
        boolean asymmetryFault = faultTimerSettled
                && (maxRpm > ONE_RPM_THRESHOLD)
                && (((maxRpm - minRpm) / maxRpm) > TurretConfig.FLYWHEEL_ASYMMETRY_FAULT_FRAC);
        robotState.flywheelFaultDetected = bothStalledFault || asymmetryFault;
    }

    @Override
    public void writeActuators() {
        leftFlywheel.flush(lastDtSeconds);
        rightFlywheel.flush(lastDtSeconds);
        turretServo.flush();
        hoodServo.flush();
    }

    public CachedMotor getLeftFlywheel() {
        return leftFlywheel;
    }

    public CachedMotor getRightFlywheel() {
        return rightFlywheel;
    }

    public CachedServo getTurretServo() {
        return turretServo;
    }

    public CachedServo getHoodServo() {
        return hoodServo;
    }

    public SotmSolver getSotmSolver() {
        return sotmSolver;
    }

    public BallisticProfile getBallisticProfile() {
        return ballisticProfile;
    }
}
