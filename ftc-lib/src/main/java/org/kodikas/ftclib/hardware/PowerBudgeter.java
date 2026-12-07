package org.kodikas.ftclib.hardware;

import org.kodikas.ftclib.math.MathUtil;

/**
 * Three-tier priority battery power manager with voltage feedforward compensation,
 * anti-brownout Schmitt-trigger hysteresis, and dynamic slew-rate limiting.
 *
 * <p>Allocates available battery headroom across three hardware priority tiers:</p>
 * <ol>
 *   <li>{@link PriorityTier#CRITICAL_BALLISTICS}: Tandem shooter flywheel motors receive
 *       exact voltage feedforward compensation \(k_V = 12.0\text{ V} / \max(V_{\text{batt}}, 9.0\text{ V})\)
 *       to keep projectile launch velocity invariant under battery droop.</li>
 *   <li>{@link PriorityTier#DRIVETRAIN}: Mecanum drive motors operate at full authority when
 *       \(V_{\text{batt}} \ge 10.6\text{ V}\) and smoothly scale down + slew-limit during transient voltage sag.</li>
 *   <li>{@link PriorityTier#AUXILIARY}: High-current intake/transfer motors are shed first when
 *       \(V_{\text{batt}} < 9.6\text{ V}\) and restored with hysteresis once \(V_{\text{batt}} \ge 10.2\text{ V}\).</li>
 * </ol>
 *
 * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
 */
public final class PowerBudgeter {

    /** Hardware actuator priority tier. */
    public enum PriorityTier {
        /** Tier 1: Shooter ballistics (12.0 V / V_batt voltage lock, never shed). */
        CRITICAL_BALLISTICS,
        /** Tier 2: Mecanum drivetrain (attenuated below 10.6 V, preserved under load shed). */
        DRIVETRAIN,
        /** Tier 3: Intake and transfer conveyors (shed below 9.6 V, recovered at 10.2 V). */
        AUXILIARY
    }

    /** Reference nominal battery voltage (volts) for Tier-1 ballistic velocity lock. */
    public static final double NOMINAL_VOLTAGE = 12.0;

    /** Minimum battery voltage floor (volts) for linear Tier-1 voltage compensation. */
    public static final double MIN_COMPENSATION_VOLTAGE = 9.0;

    /** Battery voltage threshold (volts) below which Tier-2/3 gain clamping begins. */
    public static final double VOLTAGE_CLAMP_THRESHOLD = 10.6;

    /** Battery voltage threshold (volts) at which Tier-3 load shedding trips. */
    public static final double LOAD_SHED_THRESHOLD = 9.6;

    /** Hysteresis recovery voltage (volts) required to clear Tier-3 load shedding. */
    public static final double RECOVERY_VOLTAGE = 10.2;

    /** Default maximum power slew rate (normalized power units per second) under normal voltage. */
    public static final double DEFAULT_MAX_SLEW_PER_SEC = 5.0;

    /** Reduced maximum power slew rate (1/s) applied to Tier-2/3 motors when V_batt < VOLTAGE_CLAMP_THRESHOLD. */
    public static final double DROOP_MAX_SLEW_PER_SEC = 2.2;

    /** Minimum drivetrain power scale preserved during deep brownout load shedding. */
    public static final double DRIVETRAIN_MIN_SHED_SCALE = 0.55;

    /** Minimum auxiliary power scale during load shedding. */
    public static final double AUXILIARY_SHED_SCALE = 0.0;

    /** Minimum bounded drivetrain voltage normalization scale above {@link #VOLTAGE_CLAMP_THRESHOLD}. */
    public static final double DRIVETRAIN_VOLTAGE_NORM_MIN = 0.85;

    /** Maximum bounded drivetrain voltage normalization scale above {@link #VOLTAGE_CLAMP_THRESHOLD}. */
    public static final double DRIVETRAIN_VOLTAGE_NORM_MAX = 1.15;

    /** Default maximum reverse-plugging power slew rate (1/s) under nominal battery voltage. */
    public static final double DEFAULT_REVERSE_PLUG_SLEW_PER_SEC = 18.0;

    /** Reduced maximum reverse-plugging power slew rate (1/s) when V_batt &lt; {@link #VOLTAGE_CLAMP_THRESHOLD}. */
    public static final double DROOP_REVERSE_PLUG_SLEW_PER_SEC = 8.0;

    /** Maximum safe transient armature plugging current (amps) per drivetrain motor. */
    public static final double MAX_SAFE_PLUGGING_CURRENT_AMPS = 6.5;

    /** Nominal drivetrain motor armature winding resistance (ohms). */
    public static final double DRIVE_MOTOR_ARMATURE_RESISTANCE_OHMS = 1.30;

    /** Drivetrain motor back-EMF constant referenced to wheel axle angular velocity (V*s/rad). */
    public static final double DRIVE_MOTOR_BACK_EMF_V_SEC_PER_RAD = 0.263;

    /** Nominal drivetrain wheel radius (meters). */
    public static final double DRIVE_WHEEL_RADIUS_METERS = 0.048;

    /** Minimum reverse-plugging power cap preserved at high wheel speeds. */
    public static final double MIN_REVERSE_PLUG_POWER_CAP = 0.15;

    private double voltageClampThreshold = VOLTAGE_CLAMP_THRESHOLD;
    private double loadShedThreshold = LOAD_SHED_THRESHOLD;
    private double recoveryVoltage = RECOVERY_VOLTAGE;

    private double currentBatteryVoltage = NOMINAL_VOLTAGE;
    private double voltageCompensationScale = 1.0;
    private double drivetrainScale = 1.0;
    private double auxiliaryScale = 1.0;
    private boolean loadShedActive = false;
    private boolean externalServoPowerInjector = true;
    private boolean drivetrainVoltageNormalizationEnabled = false;

    /** Constructs a power budgeter initialized at nominal 12.0 V. */
    public PowerBudgeter() {
        update(NOMINAL_VOLTAGE);
    }

    /**
     * Constructs a power budgeter configured with external Servo Power Injector awareness.
     *
     * @param externalServoPowerInjector {@code true} if servos are powered by an external Servo Power Injector
     */
    public PowerBudgeter(boolean externalServoPowerInjector) {
        this.externalServoPowerInjector = externalServoPowerInjector;
        update(NOMINAL_VOLTAGE);
    }

    /**
     * Updates the power budget state from a {@link LynxHubManager}'s latest bulk battery voltage read.
     *
     * @param hubManager hub manager holding the latest Control Hub battery voltage
     */
    public void update(LynxHubManager hubManager) {
        if (hubManager != null) {
            this.externalServoPowerInjector = hubManager.hasExternalServoPowerInjector();
            update(hubManager.getLatestBatteryVoltage());
        }
    }

    /**
     * Updates voltage compensation gains and anti-brownout hysteresis state for the current
     * battery voltage \(V_{\text{batt}}\).
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param batteryVoltageVolts measured battery voltage in volts
     */
    public void update(double batteryVoltageVolts) {
        double vBatt = (Double.isFinite(batteryVoltageVolts) && batteryVoltageVolts > 0.0)
                ? batteryVoltageVolts
                : NOMINAL_VOLTAGE;
        this.currentBatteryVoltage = vBatt;

        // Schmitt-trigger brownout hysteresis: shed < loadShedThreshold, recover >= recoveryVoltage
        if (!loadShedActive && vBatt < loadShedThreshold) {
            loadShedActive = true;
        } else if (loadShedActive && vBatt >= recoveryVoltage) {
            loadShedActive = false;
        }

        // Tier 1: 12.0 V / max(V_batt, 9.0 V) feedforward compensation
        double compDenom = Math.max(vBatt, MIN_COMPENSATION_VOLTAGE);
        this.voltageCompensationScale = NOMINAL_VOLTAGE / compDenom;

        // Tier 2 & Tier 3 voltage droop scaling
        if (loadShedActive) {
            this.drivetrainScale = DRIVETRAIN_MIN_SHED_SCALE;
            this.auxiliaryScale = AUXILIARY_SHED_SCALE;
        } else if (vBatt < voltageClampThreshold) {
            double span = Math.max(1.0e-3, voltageClampThreshold - loadShedThreshold);
            double ratio = MathUtil.clamp((vBatt - loadShedThreshold) / span, 0.0, 1.0);
            this.drivetrainScale = DRIVETRAIN_MIN_SHED_SCALE + (1.0 - DRIVETRAIN_MIN_SHED_SCALE) * ratio;
            this.auxiliaryScale = 0.35 + 0.65 * ratio;
        } else {
            this.drivetrainScale = 1.0;
            this.auxiliaryScale = 1.0;
        }
    }

    /**
     * Customizes the voltage clamp, load shed, and hysteresis recovery voltage thresholds in volts.
     *
     * @param clampThresholdVolts    voltage below which Tier-2/3 scaling begins
     * @param loadShedThresholdVolts voltage below which Tier-3 load shedding trips
     * @param recoveryVoltageVolts   voltage at or above which Tier-3 load shedding clears
     */
    public void setThresholds(
            double clampThresholdVolts,
            double loadShedThresholdVolts,
            double recoveryVoltageVolts) {
        if (Double.isFinite(clampThresholdVolts)
                && Double.isFinite(loadShedThresholdVolts)
                && Double.isFinite(recoveryVoltageVolts)
                && loadShedThresholdVolts > 0.0
                && recoveryVoltageVolts >= loadShedThresholdVolts
                && clampThresholdVolts >= recoveryVoltageVolts) {
            this.voltageClampThreshold = clampThresholdVolts;
            this.loadShedThreshold = loadShedThresholdVolts;
            this.recoveryVoltage = recoveryVoltageVolts;
            update(this.currentBatteryVoltage);
        }
    }

    /**
     * Alias for {@link #computeBudgetedPower(PriorityTier, double, double, double, double)}.
     */
    public double scaleAndSlew(
            PriorityTier tier,
            double requestedPower,
            double previousAppliedPower,
            double dtSeconds,
            double nominalMaxSlewPerSec) {
        return computeBudgetedPower(
                tier,
                requestedPower,
                previousAppliedPower,
                dtSeconds,
                nominalMaxSlewPerSec);
    }

    /**
     * Computes the voltage-scaled and slew-rate-limited motor power for the given priority tier
     * (assuming zero measured wheel speed for reverse-plugging back-EMF estimation).
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param tier                  motor priority tier
     * @param requestedPower        target normalized power in {@code [-1.0, 1.0]}
     * @param previousAppliedPower  power applied on the previous tick
     * @param dtSeconds             loop delta time in seconds
     * @param nominalMaxSlewPerSec  configured maximum slew rate (1/s), or {@code <= 0} for unlimited slew when \(V_{\text{batt}} \ge 10.6\text{ V}\)
     * @return budgeted normalized motor power in {@code [-1.0, 1.0]}
     */
    public double computeBudgetedPower(
            PriorityTier tier,
            double requestedPower,
            double previousAppliedPower,
            double dtSeconds,
            double nominalMaxSlewPerSec) {
        return computeBudgetedPower(
                tier,
                requestedPower,
                previousAppliedPower,
                0.0,
                dtSeconds,
                nominalMaxSlewPerSec);
    }

    /**
     * Computes the voltage-scaled motor power for the given priority tier using the Asymmetric
     * Current-Safe Slew Law when slew limiting or battery droop clamping is active.
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param tier                    motor priority tier
     * @param requestedPower          target normalized power in {@code [-1.0, 1.0]}
     * @param previousAppliedPower    power applied on the previous tick
     * @param measuredWheelSpeedMPerS measured linear wheel speed in m/s (signed with motor positive direction)
     * @param dtSeconds               loop delta time in seconds
     * @param nominalMaxSlewPerSec    configured maximum acceleration slew rate (1/s), or {@code <= 0} for unlimited acceleration slew when \(V_{\text{batt}} \ge 10.6\text{ V}\)
     * @return budgeted normalized motor power in {@code [-1.0, 1.0]}
     */
    public double computeBudgetedPower(
            PriorityTier tier,
            double requestedPower,
            double previousAppliedPower,
            double measuredWheelSpeedMPerS,
            double dtSeconds,
            double nominalMaxSlewPerSec) {

        double clampedReq = Double.isFinite(requestedPower)
                ? MathUtil.clamp(requestedPower, -1.0, 1.0)
                : 0.0;
        double scaledTarget;

        if (tier == PriorityTier.CRITICAL_BALLISTICS) {
            scaledTarget = MathUtil.clamp(clampedReq * voltageCompensationScale, -1.0, 1.0);
        } else if (tier == PriorityTier.DRIVETRAIN) {
            double driveScale = drivetrainVoltageNormalizationEnabled
                    ? getDrivetrainNormalizedScale()
                    : drivetrainScale;
            scaledTarget = MathUtil.clamp(clampedReq * driveScale, -1.0, 1.0);
        } else {
            scaledTarget = MathUtil.clamp(clampedReq * auxiliaryScale, -1.0, 1.0);
        }

        // Immediate stop without slew delay when requested power is zero
        if (Math.abs(scaledTarget) < 1.0e-6) {
            return 0.0;
        }

        boolean slewLimitingActive = nominalMaxSlewPerSec > 0.0
                || (tier != PriorityTier.CRITICAL_BALLISTICS && currentBatteryVoltage < voltageClampThreshold);
        if (!slewLimitingActive) {
            return scaledTarget;
        }

        double effectiveAccelSlew = nominalMaxSlewPerSec;
        if (tier != PriorityTier.CRITICAL_BALLISTICS && currentBatteryVoltage < voltageClampThreshold) {
            effectiveAccelSlew = (nominalMaxSlewPerSec > 0.0)
                    ? Math.min(nominalMaxSlewPerSec, DROOP_MAX_SLEW_PER_SEC)
                    : DROOP_MAX_SLEW_PER_SEC;
        }

        return applyAsymmetricCurrentSafeSlew(
                scaledTarget,
                previousAppliedPower,
                measuredWheelSpeedMPerS,
                dtSeconds,
                effectiveAccelSlew);
    }

    /**
     * Computes voltage-normalized and current-safe slew-limited drivetrain motor power using the
     * bounded normalization scale {@link #getDrivetrainNormalizedScale()} and the Asymmetric
     * Current-Safe Slew Law.
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param requestedPower          target normalized power in {@code [-1.0, 1.0]}
     * @param prevAppliedPower        power applied on the previous tick
     * @param measuredWheelSpeedMPerS measured linear wheel speed in m/s (signed with motor positive direction)
     * @param dtSeconds               loop delta time in seconds
     * @param accelSlewPerSec         maximum forward/current-increasing acceleration slew rate (1/s), or {@code <= 0} for unlimited acceleration slew above {@link #VOLTAGE_CLAMP_THRESHOLD}
     * @return budgeted normalized drivetrain motor power in {@code [-1.0, 1.0]}
     */
    public double computeDrivetrainPower(
            double requestedPower,
            double prevAppliedPower,
            double measuredWheelSpeedMPerS,
            double dtSeconds,
            double accelSlewPerSec) {
        double uReq = Double.isFinite(requestedPower)
                ? MathUtil.clamp(requestedPower, -1.0, 1.0)
                : 0.0;
        double uTarget = MathUtil.clamp(uReq * getDrivetrainNormalizedScale(), -1.0, 1.0);
        double effectiveAccelSlew = accelSlewPerSec;
        if (currentBatteryVoltage < voltageClampThreshold) {
            effectiveAccelSlew = (accelSlewPerSec > 0.0)
                    ? Math.min(accelSlewPerSec, DROOP_MAX_SLEW_PER_SEC)
                    : DROOP_MAX_SLEW_PER_SEC;
        }
        return applyAsymmetricCurrentSafeSlew(
                uTarget,
                prevAppliedPower,
                measuredWheelSpeedMPerS,
                dtSeconds,
                effectiveAccelSlew);
    }

    private double applyAsymmetricCurrentSafeSlew(
            double uTarget,
            double prevAppliedPower,
            double measuredWheelSpeedMPerS,
            double dtSeconds,
            double effectiveAccelSlew) {
        if (Math.abs(uTarget) < 1.0e-6) {
            return 0.0;
        }
        if (!Double.isFinite(dtSeconds) || dtSeconds <= 0.0) {
            return MathUtil.clamp(uTarget, -1.0, 1.0);
        }

        double safePrev = Double.isFinite(prevAppliedPower)
                ? MathUtil.clamp(prevAppliedPower, -1.0, 1.0)
                : 0.0;
        boolean strictOppositeSign = (uTarget > 0.0 && safePrev < 0.0)
                || (uTarget < 0.0 && safePrev > 0.0);
        double safeWheelVel = Double.isFinite(measuredWheelSpeedMPerS) ? measuredWheelSpeedMPerS : 0.0;
        boolean wheelOpposesTarget = (uTarget > 0.0 && safeWheelVel < -1.0e-3)
                || (uTarget < 0.0 && safeWheelVel > 1.0e-3);

        // Case 2: Sign reversal / active reverse plugging (including braking ramp-down while wheel opposes target)
        if (strictOppositeSign || wheelOpposesTarget) {
            double omegaWheel = Math.abs(safeWheelVel) / DRIVE_WHEEL_RADIUS_METERS;
            double maxPlugU = Math.max(
                    MIN_REVERSE_PLUG_POWER_CAP,
                    (MAX_SAFE_PLUGGING_CURRENT_AMPS * DRIVE_MOTOR_ARMATURE_RESISTANCE_OHMS
                            - DRIVE_MOTOR_BACK_EMF_V_SEC_PER_RAD * omegaWheel)
                            / Math.max(currentBatteryVoltage, MIN_COMPENSATION_VOLTAGE));
            double cappedRevTarget = MathUtil.clamp(uTarget, -maxPlugU, maxPlugU);
            double revSlew = (currentBatteryVoltage < voltageClampThreshold)
                    ? DROOP_REVERSE_PLUG_SLEW_PER_SEC
                    : DEFAULT_REVERSE_PLUG_SLEW_PER_SEC;
            double maxStep = revSlew * dtSeconds;
            double baseline = strictOppositeSign ? 0.0 : safePrev;
            if (!strictOppositeSign && Math.abs(cappedRevTarget) <= Math.abs(baseline)) {
                return cappedRevTarget;
            }
            double delta = cappedRevTarget - baseline;
            if (Math.abs(delta) > maxStep) {
                return MathUtil.clamp(baseline + Math.copySign(maxStep, delta), -1.0, 1.0);
            }
            return cappedRevTarget;
        }

        // Case 1: Braking ramp-down with aligned wheel motion (zero slew delay)
        if (Math.abs(uTarget) <= Math.abs(safePrev)) {
            return uTarget;
        }

        // Case 3: Current-increasing acceleration
        if (effectiveAccelSlew > 0.0) {
            double maxStep = effectiveAccelSlew * dtSeconds;
            double delta = uTarget - safePrev;
            if (Math.abs(delta) > maxStep) {
                return MathUtil.clamp(safePrev + Math.copySign(maxStep, delta), -1.0, 1.0);
            }
        }
        return MathUtil.clamp(uTarget, -1.0, 1.0);
    }

    /**
     * Returns the current multiplicative scale factor for the specified tier.
     *
     * @param tier priority tier
     * @return scale factor
     */
    public double getTierScale(PriorityTier tier) {
        if (tier == PriorityTier.CRITICAL_BALLISTICS) {
            return voltageCompensationScale;
        } else if (tier == PriorityTier.DRIVETRAIN) {
            return drivetrainScale;
        }
        return auxiliaryScale;
    }

    public double getCurrentBatteryVoltage() {
        return currentBatteryVoltage;
    }

    public double getVoltageCompensationScale() {
        return voltageCompensationScale;
    }

    /**
     * Returns the bounded drivetrain voltage normalization scale above {@link #VOLTAGE_CLAMP_THRESHOLD}
     * ({@code clamp(12.0 / V_batt, 0.85, 1.15)}), falling back to {@link #getDrivetrainScale()}
     * during brownout droop or load shedding.
     *
     * @return normalized drivetrain scale factor
     */
    public double getDrivetrainNormalizedScale() {
        if (loadShedActive || currentBatteryVoltage < voltageClampThreshold) {
            return drivetrainScale;
        }
        return MathUtil.clamp(
                NOMINAL_VOLTAGE / currentBatteryVoltage,
                DRIVETRAIN_VOLTAGE_NORM_MIN,
                DRIVETRAIN_VOLTAGE_NORM_MAX);
    }

    /**
     * Enables or disables bounded drivetrain voltage normalization inside
     * {@link #computeBudgetedPower(PriorityTier, double, double, double, double, double)}.
     * Disabled by default for backwards compatibility.
     *
     * @param enabled {@code true} to apply {@link #getDrivetrainNormalizedScale()} for {@link PriorityTier#DRIVETRAIN}
     */
    public void setDrivetrainVoltageNormalizationEnabled(boolean enabled) {
        this.drivetrainVoltageNormalizationEnabled = enabled;
    }

    public boolean isDrivetrainVoltageNormalizationEnabled() {
        return drivetrainVoltageNormalizationEnabled;
    }

    public double getDrivetrainScale() {
        return drivetrainScale;
    }

    public double getAuxiliaryScale() {
        return auxiliaryScale;
    }

    public boolean isLoadShedActive() {
        return loadShedActive;
    }

    public boolean hasExternalServoPowerInjector() {
        return externalServoPowerInjector;
    }

    public void setExternalServoPowerInjector(boolean externalServoPowerInjector) {
        this.externalServoPowerInjector = externalServoPowerInjector;
    }
}
