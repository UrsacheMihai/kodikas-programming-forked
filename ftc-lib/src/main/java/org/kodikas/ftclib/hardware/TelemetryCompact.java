package org.kodikas.ftclib.hardware;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.kodikas.ftclib.math.Pose2d;

/**
 * FTC-legal {@code 10 Hz} ({@code 100 ms}) rate-throttled, zero-allocation Driver Station telemetry wrapper.
 *
 * <p>Configures the underlying FTC {@link Telemetry} transmission interval to {@code 100 ms}
 * via {@link Telemetry#setMsTransmissionInterval(int)} and gates packet assembly +
 * {@link Telemetry#update()} behind a monotonic {@code 100,000,000 ns} ({@code 100 ms})
 * gate driven by accumulated {@code dtSeconds} when {@code dtSeconds > 0} (with {@link System#nanoTime()}
 * fallback during {@code INIT}).</p>
 *
 * <p>All primitive formatting methods ({@link #addDouble}, {@link #addFloat}, {@link #addInt},
 * {@link #addPose2d}, {@link #addBoolean}) write directly into pre-allocated {@link StringBuilder}
 * slot buffers using fixed-point {@code char[]} digit conversion with {@code 0} {@code Double.valueOf},
 * {@code 0} {@code String.format}, and {@code 0} {@code Pose2d.toString()} heap allocations.</p>
 */
public final class TelemetryCompact {

    /** Default Driver Station transmission interval in milliseconds (10 Hz). */
    public static final int DEFAULT_TRANSMISSION_INTERVAL_MS = 100;

    /** Default monotonic gate interval in nanoseconds (100 ms = 100,000,000 ns). */
    public static final long DEFAULT_TRANSMISSION_INTERVAL_NS = 100_000_000L;

    /** Maximum pre-allocated zero-allocation telemetry formatting slots per frame. */
    public static final int MAX_PREALLOCATED_SLOTS = 32;

    private static final int INITIAL_SLOT_BUFFER_CAPACITY = 64;
    private static final int MAX_DECIMALS = 6;
    private static final long[] POW10 = new long[] {
        1L, 10L, 100L, 1_000L, 10_000L, 100_000L, 1_000_000L
    };
    private static final double RAD_TO_DEG = 180.0 / Math.PI;

    private final Telemetry telemetry;
    private final long transmissionIntervalNs;

    private final StringBuilder[] slotBuffers = new StringBuilder[MAX_PREALLOCATED_SLOTS];
    private final String[] slotCaptions = new String[MAX_PREALLOCATED_SLOTS];
    private final char[] scratchDigits = new char[24];
    private int activeSlotCount = 0;

    private long lastUpdateTimestampNs = 0L;
    private long virtualClockNs = 0L;
    private boolean virtualClockActive = false;
    private boolean clockAdvancedPendingBegin = false;
    private boolean windowOpenThisTick = false;
    private long transmittedPacketCount = 0L;
    private long skippedTickCount = 0L;

    /**
     * Constructs a 10 Hz (100 ms) throttled telemetry wrapper around the FTC SDK {@link Telemetry}.
     *
     * @param telemetry underlying FTC telemetry instance (may be {@code null} in pure-JVM tests)
     */
    public TelemetryCompact(Telemetry telemetry) {
        this(telemetry, DEFAULT_TRANSMISSION_INTERVAL_MS);
    }

    /**
     * Constructs a rate-throttled telemetry wrapper with a configurable interval in milliseconds.
     *
     * @param telemetry              underlying FTC telemetry instance (may be {@code null} in pure-JVM tests)
     * @param transmissionIntervalMs minimum transmission interval in milliseconds (clamped to {@code >= 50 ms})
     */
    public TelemetryCompact(Telemetry telemetry, int transmissionIntervalMs) {
        int safeMs = Math.max(50, transmissionIntervalMs);
        this.telemetry = telemetry;
        this.transmissionIntervalNs = safeMs * 1_000_000L;
        for (int i = 0; i < MAX_PREALLOCATED_SLOTS; i++) {
            this.slotBuffers[i] = new StringBuilder(INITIAL_SLOT_BUFFER_CAPACITY);
        }
        if (telemetry != null) {
            telemetry.setMsTransmissionInterval(safeMs);
        }
    }

    /**
     * Advances the deterministic virtual clock by {@code dtSeconds} for pure-JVM simulation and
     * accumulated-{@code dtSeconds} control ticks.
     *
     * @param dtSeconds elapsed step time in seconds
     */
    public void advanceClockSeconds(double dtSeconds) {
        if (Double.isFinite(dtSeconds) && dtSeconds > 0.0) {
            virtualClockActive = true;
            if (lastUpdateTimestampNs == 0L && virtualClockNs == 0L) {
                virtualClockNs = transmissionIntervalNs;
            }
            virtualClockNs += Math.max(1L, Math.round(dtSeconds * 1_000_000_000.0));
            clockAdvancedPendingBegin = true;
        }
    }

    /**
     * Switches this telemetry wrapper back to monotonic {@link System#nanoTime()} wall-clock gating.
     * If the deterministic virtual clock was previously active, resets the last update timestamp so
     * the first wall-clock tick opens immediately.
     */
    public void useWallClock() {
        if (virtualClockActive) {
            virtualClockActive = false;
            lastUpdateTimestampNs = 0L;
            clockAdvancedPendingBegin = false;
        }
    }

    /**
     * Alias for {@link #useWallClock()} invoked when transitioning from pre-start loops to active
     * wall-clock {@link System#nanoTime()} execution.
     */
    public void useWallClockOnFirstWallStep() {
        useWallClock();
    }

    /**
     * Resets the wall-clock throttle timestamp when transitioning from {@code INIT} to {@code START}
     * in wall-clock mode, without disturbing deterministic virtual-clock simulation packet counts.
     */
    public void resetWallClockWindow() {
        if (!virtualClockActive) {
            lastUpdateTimestampNs = 0L;
        }
    }

    /**
     * Returns whether the deterministic simulation virtual clock is currently active.
     *
     * @return {@code true} if virtual clock is active; {@code false} if using {@link System#nanoTime()}
     */
    public boolean isVirtualClockActive() {
        return virtualClockActive;
    }

    /**
     * Advances the {@code 10 Hz} gate by {@code dtSeconds} when {@code dtSeconds > 0} (unless already
     * advanced for this tick via {@link #advanceClockSeconds(double)}), falling back to
     * {@link System#nanoTime()} when {@code dtSeconds <= 0} (e.g., {@code INIT}), and returns whether
     * the transmission window is open.
     *
     * @param dtSeconds loop delta time in seconds
     * @return {@code true} if a telemetry transmission is due on this tick
     */
    public boolean beginTick(double dtSeconds) {
        if (Double.isFinite(dtSeconds) && dtSeconds > 0.0) {
            if (!clockAdvancedPendingBegin) {
                advanceClockSeconds(dtSeconds);
            }
            return beginTick();
        }
        return beginTick();
    }

    /**
     * Evaluates whether the {@code 100 ms} telemetry window is open on the current control tick
     * using the accumulated virtual clock if active, or {@link System#nanoTime()} otherwise.
     *
     * @return {@code true} if at least 100 ms have elapsed since the last telemetry transmission
     */
    public boolean beginTick() {
        clockAdvancedPendingBegin = false;
        return virtualClockActive ? beginTick(virtualClockNs) : beginTick(System.nanoTime());
    }

    /**
     * Evaluates whether the telemetry window is open for an explicit monotonic timestamp in nanoseconds.
     *
     * @param nowNs current monotonic timestamp in nanoseconds
     * @return {@code true} if a telemetry transmission is due on this tick
     */
    public boolean beginTick(long nowNs) {
        clockAdvancedPendingBegin = false;
        if (lastUpdateTimestampNs == 0L || (nowNs - lastUpdateTimestampNs) >= transmissionIntervalNs) {
            windowOpenThisTick = true;
            activeSlotCount = 0;
            lastUpdateTimestampNs = nowNs;
            return true;
        }
        windowOpenThisTick = false;
        skippedTickCount++;
        return false;
    }

    private StringBuilder acquireSlot(String caption) {
        int idx = activeSlotCount;
        if (idx < MAX_PREALLOCATED_SLOTS) {
            activeSlotCount = idx + 1;
            slotCaptions[idx] = caption;
            StringBuilder sb = slotBuffers[idx];
            sb.setLength(0);
            return sb;
        }
        StringBuilder fallback = slotBuffers[MAX_PREALLOCATED_SLOTS - 1];
        fallback.setLength(0);
        return fallback;
    }

    private void emitSlot(String caption, StringBuilder sb) {
        if (telemetry != null) {
            telemetry.addData(caption, sb);
        }
    }

    private void appendUnsignedLong(StringBuilder sb, long value) {
        if (value == 0L) {
            sb.append('0');
            return;
        }
        int pos = scratchDigits.length;
        long v = value;
        while (v > 0L && pos > 0) {
            long q = v / 10L;
            int digit = (int) (v - q * 10L);
            scratchDigits[--pos] = (char) ('0' + digit);
            v = q;
        }
        sb.append(scratchDigits, pos, scratchDigits.length - pos);
    }

    private void appendSignedLong(StringBuilder sb, long value) {
        if (value == Long.MIN_VALUE) {
            sb.append("-9223372036854775808");
            return;
        }
        if (value < 0L) {
            sb.append('-');
            appendUnsignedLong(sb, -value);
        } else {
            appendUnsignedLong(sb, value);
        }
    }

    private void appendFixedDouble(StringBuilder sb, double value, int decimals) {
        if (Double.isNaN(value)) {
            sb.append("NaN");
            return;
        }
        if (Double.isInfinite(value)) {
            sb.append(value < 0.0 ? "-Inf" : "Inf");
            return;
        }
        int safeDecimals = decimals < 0 ? 0 : (decimals > MAX_DECIMALS ? MAX_DECIMALS : decimals);
        long scale = POW10[safeDecimals];
        boolean neg = value < 0.0;
        double absVal = neg ? -value : value;
        if (absVal > (double) (Long.MAX_VALUE / scale - 1L)) {
            sb.append(neg ? "-OVR" : "OVR");
            return;
        }
        long scaled = Math.round(absVal * scale);
        if (neg && scaled > 0L) {
            sb.append('-');
        }
        long intPart = scaled / scale;
        long fracPart = scaled - intPart * scale;
        appendUnsignedLong(sb, intPart);
        if (safeDecimals > 0) {
            sb.append('.');
            long padCheck = scale / 10L;
            while (padCheck > 1L && fracPart < padCheck) {
                sb.append('0');
                padCheck /= 10L;
            }
            appendUnsignedLong(sb, fracPart);
        }
    }

    private static int parseSimpleDecimals(String format) {
        if (format != null && format.length() == 4
                && format.charAt(0) == '%'
                && format.charAt(1) == '.'
                && format.charAt(3) == 'f') {
            char c = format.charAt(2);
            if (c >= '0' && c <= '6') {
                return c - '0';
            }
        }
        return -1;
    }

    /**
     * Appends a string or pre-allocated object key-value pair if the current 100 ms window is open.
     * If {@code value} is a {@link Pose2d}, delegates to {@link #addPose2d(String, Pose2d)} to prevent
     * {@link Pose2d#toString()} allocations.
     *
     * @param caption metric label
     * @param value   metric value
     */
    public void addData(String caption, Object value) {
        if (!windowOpenThisTick) {
            return;
        }
        if (value instanceof Pose2d) {
            addPose2d(caption, (Pose2d) value);
            return;
        }
        if (telemetry != null) {
            telemetry.addData(caption, value);
        } else {
            StringBuilder sb = acquireSlot(caption);
            if (value instanceof CharSequence) {
                sb.append((CharSequence) value);
            } else if (value instanceof Enum<?>) {
                sb.append(((Enum<?>) value).name());
            } else if (value == null) {
                sb.append("null");
            }
        }
    }

    /**
     * Appends a zero-allocation fixed-point {@code double} metric rounded to {@code decimals} places.
     *
     * @param caption  metric label
     * @param value    floating-point value
     * @param decimals decimal places in {@code [0, 6]}
     */
    public void addDouble(String caption, double value, int decimals) {
        if (!windowOpenThisTick) {
            return;
        }
        StringBuilder sb = acquireSlot(caption);
        appendFixedDouble(sb, value, decimals);
        emitSlot(caption, sb);
    }

    /**
     * Appends a zero-allocation fixed-point {@code double} metric rounded to {@code decimals} places.
     *
     * @param caption  metric label
     * @param value    floating-point value
     * @param decimals decimal places in {@code [0, 6]}
     */
    public void addFloat(String caption, double value, int decimals) {
        addDouble(caption, value, decimals);
    }

    /**
     * Appends a zero-allocation fixed-point {@code float} metric rounded to {@code decimals} places.
     *
     * @param caption  metric label
     * @param value    floating-point value
     * @param decimals decimal places in {@code [0, 6]}
     */
    public void addFloat(String caption, float value, int decimals) {
        addDouble(caption, (double) value, decimals);
    }

    /**
     * Appends a zero-allocation formatted {@link Pose2d} ({@code x}, {@code y} in meters to 3 decimals,
     * {@code heading} in degrees to 1 decimal) without invoking {@link Pose2d#toString()}.
     *
     * @param caption metric label
     * @param pose    robot pose in field NWU coordinates
     */
    public void addPose2d(String caption, Pose2d pose) {
        if (!windowOpenThisTick) {
            return;
        }
        StringBuilder sb = acquireSlot(caption);
        if (pose == null) {
            sb.append("null");
        } else {
            sb.append('(');
            appendFixedDouble(sb, pose.x, 3);
            sb.append(", ");
            appendFixedDouble(sb, pose.y, 3);
            sb.append(", ");
            appendFixedDouble(sb, pose.heading * RAD_TO_DEG, 1);
            sb.append(" deg)");
        }
        emitSlot(caption, sb);
    }

    /**
     * Appends a formatted floating-point metric if the current 100 ms window is open.
     * Simple {@code "%.0f".."%.6f"} formats execute with zero boxing and zero {@code String.format}.
     *
     * @param caption metric label
     * @param format  printf format string (e.g., {@code "%.3f"})
     * @param value   numeric value
     */
    public void addNumber(String caption, String format, double value) {
        if (!windowOpenThisTick) {
            return;
        }
        int simpleDec = parseSimpleDecimals(format);
        if (simpleDec >= 0) {
            addDouble(caption, value, simpleDec);
            return;
        }
        if (telemetry != null) {
            telemetry.addData(caption, format, value);
        }
    }

    /**
     * Appends a zero-allocation signed 32-bit integer metric if the current 100 ms window is open.
     *
     * @param caption metric label
     * @param value   integer value
     */
    public void addInt(String caption, int value) {
        if (!windowOpenThisTick) {
            return;
        }
        StringBuilder sb = acquireSlot(caption);
        appendSignedLong(sb, value);
        emitSlot(caption, sb);
    }

    /**
     * Appends a zero-allocation boolean metric if the current 100 ms window is open.
     *
     * @param caption metric label
     * @param value   boolean value
     */
    public void addBoolean(String caption, boolean value) {
        if (!windowOpenThisTick) {
            return;
        }
        if (telemetry != null) {
            telemetry.addData(caption, value ? "true" : "false");
        } else {
            StringBuilder sb = acquireSlot(caption);
            sb.append(value ? "true" : "false");
        }
    }

    /**
     * Flushes the queued telemetry frame via {@link Telemetry#update()} if the current tick's
     * 100 ms transmission window was opened by {@link #beginTick()}.
     *
     * @return {@code true} if {@code telemetry.update()} was invoked; {@code false} if throttled
     */
    public boolean commitTick() {
        if (!windowOpenThisTick) {
            return false;
        }
        windowOpenThisTick = false;
        if (telemetry != null) {
            telemetry.update();
        }
        transmittedPacketCount++;
        return true;
    }

    /**
     * Returns the number of pre-allocated primitive slots formatted during the most recent open window.
     *
     * @return formatted slot count
     */
    public int getActiveSlotCount() {
        return activeSlotCount;
    }

    /**
     * Returns the pre-allocated {@link CharSequence} formatted into slot {@code index} during the
     * most recent open window.
     *
     * @param index slot index in {@code [0, getActiveSlotCount())}
     * @return pre-allocated formatted buffer
     */
    public CharSequence getSlotValue(int index) {
        return slotBuffers[index];
    }

    /**
     * Returns the caption recorded in slot {@code index} during the most recent open window.
     *
     * @param index slot index in {@code [0, getActiveSlotCount())}
     * @return slot caption
     */
    public String getSlotCaption(int index) {
        return slotCaptions[index];
    }

    public boolean isWindowOpenThisTick() {
        return windowOpenThisTick;
    }

    public long getTransmittedPacketCount() {
        return transmittedPacketCount;
    }

    public long getSkippedTickCount() {
        return skippedTickCount;
    }

    public long getTransmissionIntervalNs() {
        return transmissionIntervalNs;
    }
}
