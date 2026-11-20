package org.kodikas.ftclib.hardware;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import org.kodikas.ftclib.math.MathUtil;

/**
 * Zero-allocation {@link Servo} wrapper with configurable software endpoint clamps
 * (such as {@code [0.05, 0.95]} \(\pm 5\%\) gear-slip protection), range scaling,
 * direction reversal, and a {@code 0.001} write deduplication deadband.
 *
 * <p>Also records the monotonic timestamp ({@link System#nanoTime()}) of the most recent
 * physical servo position change so vision subsystems can enforce the {@code 120 ms}
 * camera pitch transit blankout window with zero heap allocations.</p>
 *
 * <p>Allocation guarantee: {@code 0 bytes/tick} inside {@link #setTargetPosition(double)}
 * and {@link #flush()}.</p>
 */
public final class CachedServo {

    /** Minimum normalized position change required to issue a Lynx servo write packet (2 us equivalent). */
    public static final double WRITE_DEADBAND = 0.001;

    /** Upper clamp bound on configurable normalized servo write deduplication deadband. */
    public static final double MAX_WRITE_DEADBAND = 0.10;

    /** Maximum software neutral-trim offset magnitude in normalized PWM units ([-0.25, +0.25]). */
    public static final double MAX_NEUTRAL_TRIM_OFFSET_PWM = 0.25;

    /** Default soft-start engagement slew rate in normalized PWM units per second. */
    public static final double DEFAULT_SOFT_START_SLEW_PER_SEC = 2.0;

    /** Fallback control step duration in seconds used when flushing soft-start without an explicit delta time. */
    public static final double DEFAULT_SOFT_START_DT_SEC = 0.020;

    private static final double NANOS_TO_SECONDS = 1.0e-9;

    private final Servo servo;
    private double minLimitNormalized;
    private double maxLimitNormalized;
    private boolean reversed;
    private double neutralTrimOffsetPwm = 0.0;
    private double writeDeadband = WRITE_DEADBAND;

    private double softStartSlewPerSec = DEFAULT_SOFT_START_SLEW_PER_SEC;
    private boolean softStartActive = false;
    private double softStartCurrentPosition = 0.50;

    private double targetPosition = 0.50;
    private boolean lastTargetWasScaled = false;
    private double lastClampedPosition = 0.50;
    private double lastWrittenPosition = Double.NaN;
    private long lastMoveTimestampNs = 0L;
    private long hardwareWriteCount = 0L;
    private long deadbandSkipCount = 0L;

    /**
     * Constructs a cached servo wrapper with full {@code [0.0, 1.0]} bounds and forward polarity.
     *
     * @param servo underlying FTC {@link Servo} (may be {@code null} in pure-JVM tests)
     */
    public CachedServo(Servo servo) {
        this(servo, 0.0, 1.0, false, 0.0);
    }

    /**
     * Constructs a cached servo wrapper with explicit software endpoint clamps and polarity.
     *
     * @param servo              underlying FTC {@link Servo} (may be {@code null} in pure-JVM tests)
     * @param minLimitNormalized lower software endpoint clamp in {@code [0.0, 1.0]} (e.g., {@code 0.05})
     * @param maxLimitNormalized upper software endpoint clamp in {@code [0.0, 1.0]} (e.g., {@code 0.95})
     * @param reversed           {@code true} to invert logical command {@code u -> 1.0 - u} before clamping
     */
    public CachedServo(
            Servo servo,
            double minLimitNormalized,
            double maxLimitNormalized,
            boolean reversed) {
        this(servo, minLimitNormalized, maxLimitNormalized, reversed, 0.0);
    }

    /**
     * Constructs a cached servo wrapper with explicit software endpoint clamps, polarity, and neutral trim offset.
     *
     * @param servo                underlying FTC {@link Servo} (may be {@code null} in pure-JVM tests)
     * @param minLimitNormalized   lower software endpoint clamp in {@code [0.0, 1.0]} (e.g., {@code 0.05})
     * @param maxLimitNormalized   upper software endpoint clamp in {@code [0.0, 1.0]} (e.g., {@code 0.95})
     * @param reversed             {@code true} to invert logical command {@code u -> 1.0 - u} before clamping
     * @param neutralTrimOffsetPwm software neutral-trim offset in normalized PWM units, clamped to {@code [-0.25, +0.25]}
     */
    public CachedServo(
            Servo servo,
            double minLimitNormalized,
            double maxLimitNormalized,
            boolean reversed,
            double neutralTrimOffsetPwm) {
        this.servo = servo;
        this.reversed = reversed;
        this.targetPosition = 0.50;
        this.lastTargetWasScaled = false;
        setEndpointLimits(minLimitNormalized, maxLimitNormalized);
        setNeutralTrimOffsetPwm(neutralTrimOffsetPwm);
        this.softStartCurrentPosition = this.lastClampedPosition;
    }

    /**
     * Configures the physical pulse-width range in microseconds (e.g., {@code 500-2500 us}) when
     * the underlying {@link Servo} implements {@link PwmControl}.
     *
     * @param minUs minimum pulse width in microseconds
     * @param maxUs maximum pulse width in microseconds
     */
    public void setPwmRangeUs(double minUs, double maxUs) {
        if (servo instanceof PwmControl && Double.isFinite(minUs) && Double.isFinite(maxUs) && maxUs > minUs) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(minUs, maxUs));
        }
    }

    private void recomputeClampedPosition() {
        double oriented = reversed ? (1.0 - targetPosition) : targetPosition;
        double basePosition = lastTargetWasScaled
                ? (minLimitNormalized + oriented * (maxLimitNormalized - minLimitNormalized))
                : oriented;
        this.lastClampedPosition = MathUtil.clamp(
                basePosition + this.neutralTrimOffsetPwm,
                minLimitNormalized,
                maxLimitNormalized);
    }

    /**
     * Updates the software neutral-trim offset in normalized PWM units (clamped to {@code [-0.25, +0.25]})
     * and immediately recomputes {@link #getLastClampedPosition()} from the current {@link #getTargetPosition()}.
     *
     * @param trimOffsetPwm desired neutral trim offset in normalized PWM units
     */
    public void setNeutralTrimOffsetPwm(double trimOffsetPwm) {
        if (!Double.isFinite(trimOffsetPwm)) {
            return;
        }
        this.neutralTrimOffsetPwm = MathUtil.clamp(
                trimOffsetPwm,
                -MAX_NEUTRAL_TRIM_OFFSET_PWM,
                MAX_NEUTRAL_TRIM_OFFSET_PWM);
        recomputeClampedPosition();
    }

    /**
     * Increments the software neutral-trim offset by {@code deltaTrimPwm} (clamped to {@code [-0.25, +0.25]}).
     *
     * @param deltaTrimPwm incremental neutral trim adjustment in normalized PWM units
     */
    public void adjustNeutralTrimOffsetPwm(double deltaTrimPwm) {
        if (!Double.isFinite(deltaTrimPwm)) {
            return;
        }
        setNeutralTrimOffsetPwm(this.neutralTrimOffsetPwm + deltaTrimPwm);
    }

    /**
     * Returns the active software neutral-trim offset in normalized PWM units.
     *
     * @return neutral trim offset in {@code [-0.25, +0.25]}
     */
    public double getNeutralTrimOffsetPwm() {
        return neutralTrimOffsetPwm;
    }

    /**
     * Updates the software endpoint clamp bounds in {@code [0.0, 1.0]}.
     *
     * @param minLimitNormalized lower clamp bound
     * @param maxLimitNormalized upper clamp bound
     */
    public void setEndpointLimits(double minLimitNormalized, double maxLimitNormalized) {
        double safeMin = MathUtil.clamp(minLimitNormalized, 0.0, 1.0);
        double safeMax = MathUtil.clamp(maxLimitNormalized, safeMin, 1.0);
        this.minLimitNormalized = safeMin;
        this.maxLimitNormalized = safeMax;
        recomputeClampedPosition();
    }

    /**
     * Queues a logical normalized servo setpoint in {@code [0.0, 1.0]}.
     *
     * <p>The command is reversed if {@link #isReversed()} is true, offset by
     * {@link #getNeutralTrimOffsetPwm()}, and strictly clamped to
     * {@code [minLimitNormalized, maxLimitNormalized]} before hardware comparison.</p>
     *
     * @param logicalPosition desired normalized position in {@code [0.0, 1.0]}
     */
    public void setTargetPosition(double logicalPosition) {
        if (!Double.isFinite(logicalPosition)) {
            return;
        }
        double clampedLogical = MathUtil.clamp(logicalPosition, 0.0, 1.0);
        this.targetPosition = clampedLogical;
        this.lastTargetWasScaled = false;
        recomputeClampedPosition();
    }

    /**
     * Maps a logical command in {@code [0.0, 1.0]} linearly across {@code [minLimitNormalized, maxLimitNormalized]},
     * applies {@link #getNeutralTrimOffsetPwm()}, and clamps to {@code [minLimitNormalized, maxLimitNormalized]}.
     *
     * @param unitFraction logical fraction in {@code [0.0, 1.0]}
     */
    public void setScaledPosition(double unitFraction) {
        if (!Double.isFinite(unitFraction)) {
            return;
        }
        double f = MathUtil.clamp(unitFraction, 0.0, 1.0);
        this.targetPosition = f;
        this.lastTargetWasScaled = true;
        recomputeClampedPosition();
    }

    /**
     * Begins a soft-start engagement slew ramp from an explicit initial normalized position toward
     * {@link #getLastClampedPosition()} at the specified slew rate.
     *
     * <p><b>3-Wire PWM Hardware Note</b>: Standard 3-wire PWM servos lack position feedback prior to
     * PWM energization; the very first hardware pulse commands the servo controller directly to the
     * initial written pulse width at hardware speed. Software slew shaping applies across control ticks
     * whenever an explicit starting estimate {@code initialPositionNormalized} differs from
     * {@link #getLastClampedPosition()}.</p>
     *
     * @param initialPositionNormalized starting normalized hardware-oriented position (clamped to endpoint limits)
     * @param slewRatePerSec            maximum normalized PWM travel per second (clamped to {@code >= 0.05})
     */
    public void beginSoftStart(double initialPositionNormalized, double slewRatePerSec) {
        double safeInit = Double.isFinite(initialPositionNormalized)
                ? initialPositionNormalized
                : lastClampedPosition;
        this.softStartCurrentPosition = MathUtil.clamp(safeInit, minLimitNormalized, maxLimitNormalized);
        double safeRate = Double.isFinite(slewRatePerSec)
                ? Math.max(0.05, slewRatePerSec)
                : DEFAULT_SOFT_START_SLEW_PER_SEC;
        this.softStartSlewPerSec = safeRate;
        this.softStartActive = Math.abs(this.lastClampedPosition - this.softStartCurrentPosition) > 1.0e-6;
    }

    /**
     * Begins a soft-start engagement slew ramp from an explicit assumed initial hardware-oriented
     * position toward {@link #getLastClampedPosition()} at {@link #DEFAULT_SOFT_START_SLEW_PER_SEC}.
     *
     * @param assumedInitialPositionNormalized estimated starting hardware-oriented position in {@code [0.0, 1.0]}
     */
    public void beginSoftStart(double assumedInitialPositionNormalized) {
        beginSoftStart(assumedInitialPositionNormalized, DEFAULT_SOFT_START_SLEW_PER_SEC);
    }

    /**
     * Anchors the soft-start state to {@link #getLastClampedPosition()} without snapping toward {@code 0.50}.
     *
     * <p>Note: Because 3-wire PWM servos provide no unpowered position readback, calling this 0-arg
     * overload writes {@link #getLastClampedPosition()} directly on the first {@link #flush()}.
     * Use {@link #beginSoftStart(double)} or {@link #beginSoftStart(double, double)} when slewing
     * from a distinct known/estimated starting position.</p>
     */
    public void beginSoftStart() {
        beginSoftStart(lastClampedPosition, DEFAULT_SOFT_START_SLEW_PER_SEC);
    }

    /**
     * Advances the active soft-start engagement ramp by {@code dtSeconds} toward {@link #getLastClampedPosition()}.
     * Automatically clears {@link #isSoftStartActive()} once within {@code 1e-6} of the target position.
     *
     * @param dtSeconds elapsed step time in seconds
     */
    public void stepSoftStart(double dtSeconds) {
        if (!softStartActive) {
            return;
        }
        double safeDt = (Double.isFinite(dtSeconds) && dtSeconds > 0.0)
                ? dtSeconds
                : DEFAULT_SOFT_START_DT_SEC;
        double maxDelta = softStartSlewPerSec * safeDt;
        double error = lastClampedPosition - softStartCurrentPosition;
        if (Math.abs(error) <= maxDelta || Math.abs(error) <= 1.0e-6) {
            softStartCurrentPosition = lastClampedPosition;
            softStartActive = false;
        } else {
            softStartCurrentPosition = MathUtil.clamp(
                    softStartCurrentPosition + Math.copySign(maxDelta, error),
                    minLimitNormalized,
                    maxLimitNormalized);
            if (Math.abs(lastClampedPosition - softStartCurrentPosition) <= 1.0e-6) {
                softStartCurrentPosition = lastClampedPosition;
                softStartActive = false;
            }
        }
    }

    /**
     * Immediately finishes any active soft-start ramp and snaps the soft-start state to {@link #getLastClampedPosition()}.
     */
    public void completeSoftStart() {
        softStartActive = false;
        softStartCurrentPosition = lastClampedPosition;
    }

    public boolean isSoftStartActive() {
        return softStartActive;
    }

    public double getSoftStartCurrentPosition() {
        return softStartCurrentPosition;
    }

    /**
     * Updates the normalized PWM write deduplication deadband, clamped to {@code [0.0, 0.10]} when finite.
     *
     * @param deadband minimum normalized position change required to issue a hardware servo write
     */
    public void setWriteDeadband(double deadband) {
        if (Double.isFinite(deadband)) {
            this.writeDeadband = MathUtil.clamp(deadband, 0.0, MAX_WRITE_DEADBAND);
        }
    }

    /**
     * Returns the active normalized PWM write deduplication deadband.
     *
     * @return write deduplication deadband in {@code [0.0, 0.10]}
     */
    public double getWriteDeadband() {
        return writeDeadband;
    }

    /**
     * Flushes the clamped servo position to hardware if the change from {@link #getLastWrittenPosition()}
     * is at least {@link #getWriteDeadband()} (defaults to {@link #WRITE_DEADBAND} = {@code 0.001}).
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @return {@code true} if a hardware write packet was issued; {@code false} if deduplicated
     */
    public boolean flush() {
        return flush(System.nanoTime(), DEFAULT_SOFT_START_DT_SEC);
    }

    /**
     * Flushes the clamped servo position to hardware using an explicit monotonic timestamp in nanoseconds.
     *
     * @param nowNs current monotonic timestamp in nanoseconds
     * @return {@code true} if a hardware write packet was issued; {@code false} if deduplicated
     */
    public boolean flush(long nowNs) {
        return flush(nowNs, DEFAULT_SOFT_START_DT_SEC);
    }

    /**
     * Flushes the clamped (or soft-start slewed) servo position to hardware using an explicit
     * monotonic timestamp in nanoseconds and loop delta time in seconds.
     *
     * @param nowNs     current monotonic timestamp in nanoseconds
     * @param dtSeconds elapsed step time in seconds for soft-start slew progression
     * @return {@code true} if a hardware write packet was issued; {@code false} if deduplicated
     */
    public boolean flush(long nowNs, double dtSeconds) {
        if (softStartActive) {
            stepSoftStart(dtSeconds);
        }
        double desiredWrite = softStartActive ? softStartCurrentPosition : lastClampedPosition;
        boolean firstWrite = Double.isNaN(lastWrittenPosition);
        if (firstWrite || Math.abs(desiredWrite - lastWrittenPosition) >= writeDeadband) {
            lastWrittenPosition = desiredWrite;
            lastMoveTimestampNs = nowNs;
            if (servo != null) {
                servo.setPosition(desiredWrite);
            }
            hardwareWriteCount++;
            return true;
        }

        deadbandSkipCount++;
        return false;
    }

    /**
     * Returns the elapsed time in seconds since the last physical servo write that exceeded the deadband.
     *
     * @param nowNs current monotonic timestamp in nanoseconds
     * @return elapsed time in seconds since last servo movement
     */
    public double getTimeSinceLastMoveSeconds(long nowNs) {
        if (lastMoveTimestampNs == 0L) {
            return Double.POSITIVE_INFINITY;
        }
        return Math.max(0.0, (nowNs - lastMoveTimestampNs) * NANOS_TO_SECONDS);
    }

    /**
     * Returns the elapsed time in seconds since the last physical servo write using {@link System#nanoTime()}.
     *
     * @return elapsed time in seconds since last servo movement
     */
    public double getTimeSinceLastMoveSeconds() {
        return getTimeSinceLastMoveSeconds(System.nanoTime());
    }

    public double getTargetPosition() {
        return targetPosition;
    }

    public double getLastClampedPosition() {
        return lastClampedPosition;
    }

    public double getLastWrittenPosition() {
        return lastWrittenPosition;
    }

    /**
     * Returns {@code true} once at least one physical hardware servo write has been flushed via {@link #flush()}.
     *
     * @return {@code true} if energized/flushed at least once; {@code false} if still unpowered
     */
    public boolean isFlushedOnce() {
        return !Double.isNaN(lastWrittenPosition);
    }

    public double getMinLimitNormalized() {
        return minLimitNormalized;
    }

    public double getMaxLimitNormalized() {
        return maxLimitNormalized;
    }

    public boolean isReversed() {
        return reversed;
    }

    public void setReversed(boolean reversed) {
        this.reversed = reversed;
        recomputeClampedPosition();
    }

    public long getHardwareWriteCount() {
        return hardwareWriteCount;
    }

    public long getDeadbandSkipCount() {
        return deadbandSkipCount;
    }

    public Servo getRawServo() {
        return servo;
    }
}
