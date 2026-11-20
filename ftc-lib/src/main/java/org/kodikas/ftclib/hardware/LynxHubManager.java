package org.kodikas.ftclib.hardware;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.List;
import java.util.Locale;
import java.util.Set;

/**
 * Centralized REV Control Hub and Expansion Hub bulk-cache manager.
 *
 * <p>Configures all discovered {@link LynxModule} instances to {@link LynxModule.BulkCachingMode#MANUAL}
 * at initialization and executes a smart asymmetric bulk-cache clearing policy on every loop tick:</p>
 * <ul>
 *   <li><b>Control Hub (Parent)</b>: Cleared on every tick ({@code 0 ms} internal bus overhead) and
 *       provides the zero-cost bulk battery voltage measurement \(V_{\text{batt}}\).</li>
 *   <li><b>Expansion Hub (RS-485 Child)</b>: Cleared <i>only</i> when a subsystem explicitly requests
 *       an Expansion Hub sensor read via {@link #markExpansionReadNeeded()}, skipping redundant
 *       RS-485 bulk read transactions on ticks where only motor writes are queued (saving {@code ~2.5-3.0 ms/tick}).</li>
 *   <li><b>External Servo Power Injector Awareness</b>: Tracks whether servos are powered via an
 *       independent external 6V/7.4V Servo Power Injector so servo load is excluded from the
 *       12V hub regulator brownout model.</li>
 * </ul>
 *
 * <p>Allocation guarantee: {@code 0 bytes/tick} inside {@link #clearBulkCaches()}.</p>
 */
public final class LynxHubManager {

    /** Nominal full battery voltage in volts used before the first hardware read. */
    public static final double DEFAULT_NOMINAL_VOLTAGE = 12.0;

    /** Default monotonic battery voltage ADC poll interval in nanoseconds (100 ms = 10 Hz). */
    public static final long DEFAULT_VOLTAGE_POLL_INTERVAL_NS = 100_000_000L;

    private static final int MAX_HUBS = 4;

    private final LynxModule[] allHubs = new LynxModule[MAX_HUBS];
    private final LynxModule[] expansionHubs = new LynxModule[MAX_HUBS];

    private LynxModule controlHub;
    private VoltageSensor primaryVoltageSensor;

    private int allHubCount = 0;
    private int expansionHubCount = 0;

    private boolean expansionReadNeeded = true;
    private boolean alwaysClearExpansionHub = false;
    private boolean hasExternalServoPowerInjector = true;

    private double latestBatteryVoltage = DEFAULT_NOMINAL_VOLTAGE;
    private long voltagePollIntervalNs = DEFAULT_VOLTAGE_POLL_INTERVAL_NS;
    private long lastVoltagePollNs = 0L;
    private long controlHubClearCount = 0L;
    private long expansionHubClearCount = 0L;
    private long expansionHubSkipCount = 0L;

    /**
     * Constructs a standalone hub manager for pure-JVM simulation or testing without a live {@link HardwareMap}.
     *
     * @param hasExternalServoPowerInjector {@code true} if servos are powered via an external Servo Power Injector
     */
    public LynxHubManager(boolean hasExternalServoPowerInjector) {
        this.hasExternalServoPowerInjector = hasExternalServoPowerInjector;
    }

    /**
     * Discovers all {@link LynxModule} and {@link VoltageSensor} instances from {@code hardwareMap}
     * and enforces {@link LynxModule.BulkCachingMode#MANUAL} on every hub.
     *
     * @param hardwareMap                   active FTC hardware map
     * @param hasExternalServoPowerInjector {@code true} if all servos are powered by an external Servo Power Injector
     */
    public LynxHubManager(HardwareMap hardwareMap, boolean hasExternalServoPowerInjector) {
        this.hasExternalServoPowerInjector = hasExternalServoPowerInjector;
        if (hardwareMap != null) {
            initFromHardwareMap(hardwareMap);
        }
    }

    private void initFromHardwareMap(HardwareMap hardwareMap) {
        List<LynxModule> modules = hardwareMap.getAll(LynxModule.class);
        for (int i = 0; i < modules.size() && allHubCount < MAX_HUBS; i++) {
            LynxModule module = modules.get(i);
            if (module == null) {
                continue;
            }
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            allHubs[allHubCount++] = module;
            if (module.isParent() && controlHub == null) {
                controlHub = module;
            } else {
                expansionHubs[expansionHubCount++] = module;
            }
        }
        if (controlHub == null && allHubCount > 0) {
            controlHub = allHubs[0];
            for (int i = 0; i < expansionHubCount; i++) {
                if (expansionHubs[i] == controlHub) {
                    for (int j = i; j < expansionHubCount - 1; j++) {
                        expansionHubs[j] = expansionHubs[j + 1];
                    }
                    expansionHubs[expansionHubCount - 1] = null;
                    expansionHubCount--;
                    break;
                }
            }
        }

        VoltageSensor preferredControlHubSensor = null;
        double preferredControlHubVoltage = Double.NaN;
        VoltageSensor fallbackPositiveSensor = null;
        double fallbackPositiveVoltage = Double.NaN;
        VoltageSensor firstNonNullSensor = null;

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            if (sensor == null) {
                continue;
            }
            if (firstNonNullSensor == null) {
                firstNonNullSensor = sensor;
            }
            boolean isControlHubNamed = isControlHubVoltageSensor(hardwareMap, sensor);
            double v = sensor.getVoltage();
            boolean validPositive = Double.isFinite(v) && v > 0.0;
            if (isControlHubNamed) {
                if (preferredControlHubSensor == null
                        || (validPositive && !Double.isFinite(preferredControlHubVoltage))) {
                    preferredControlHubSensor = sensor;
                    if (validPositive) {
                        preferredControlHubVoltage = v;
                    }
                }
                if (validPositive) {
                    break;
                }
            } else if (validPositive && fallbackPositiveSensor == null) {
                fallbackPositiveSensor = sensor;
                fallbackPositiveVoltage = v;
            }
        }

        if (preferredControlHubSensor != null && Double.isFinite(preferredControlHubVoltage)) {
            primaryVoltageSensor = preferredControlHubSensor;
            latestBatteryVoltage = preferredControlHubVoltage;
            lastVoltagePollNs = System.nanoTime();
        } else if (fallbackPositiveSensor != null) {
            primaryVoltageSensor = fallbackPositiveSensor;
            latestBatteryVoltage = fallbackPositiveVoltage;
            lastVoltagePollNs = System.nanoTime();
        } else if (preferredControlHubSensor != null) {
            primaryVoltageSensor = preferredControlHubSensor;
        } else {
            primaryVoltageSensor = firstNonNullSensor;
        }
    }

    private static boolean isControlHubVoltageSensor(HardwareMap hardwareMap, VoltageSensor sensor) {
        if (hardwareMap == null || sensor == null) {
            return false;
        }
        try {
            Set<String> names = hardwareMap.getNamesOf(sensor);
            if (names != null) {
                for (String name : names) {
                    if (name != null && name.toLowerCase(Locale.ROOT).contains("control hub")) {
                        return true;
                    }
                }
            }
        } catch (RuntimeException ignored) {
        }
        return false;
    }

    /**
     * Stage-1 scheduler callback: clears the Control Hub bulk cache every tick, polls battery
     * voltage \(V_{\text{batt}}\) at a throttled {@code 10 Hz} ({@code 100 ms}) rate, and clears
     * the RS-485 Expansion Hub cache only if {@link #markExpansionReadNeeded()} was requested.
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     */
    public void clearBulkCaches() {
        if (controlHub != null) {
            controlHub.clearBulkCache();
            controlHubClearCount++;
        }

        if (expansionReadNeeded || alwaysClearExpansionHub) {
            for (int i = 0; i < expansionHubCount; i++) {
                expansionHubs[i].clearBulkCache();
            }
            if (expansionHubCount > 0) {
                expansionHubClearCount++;
            }
            expansionReadNeeded = false;
        } else if (expansionHubCount > 0) {
            expansionHubSkipCount++;
        }

        if (primaryVoltageSensor != null) {
            long nowNs = System.nanoTime();
            if (lastVoltagePollNs == 0L || (nowNs - lastVoltagePollNs) >= voltagePollIntervalNs) {
                lastVoltagePollNs = nowNs;
                double v = primaryVoltageSensor.getVoltage();
                if (Double.isFinite(v) && v > 0.0) {
                    latestBatteryVoltage = v;
                }
            }
        }
    }

    /**
     * Forces an immediate battery voltage read on the next or current call, bypassing the 100 ms poll throttle.
     */
    public void forceVoltageRead() {
        lastVoltagePollNs = 0L;
        if (primaryVoltageSensor != null) {
            double v = primaryVoltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 0.0) {
                latestBatteryVoltage = v;
                lastVoltagePollNs = System.nanoTime();
            }
        }
    }

    /**
     * Configures the minimum interval in milliseconds between hardware battery voltage sensor reads.
     *
     * @param ms poll interval in milliseconds ({@code >= 0})
     */
    public void setVoltagePollIntervalMs(int ms) {
        this.voltagePollIntervalNs = Math.max(0L, (long) ms * 1_000_000L);
    }

    /**
     * Marks that an Expansion Hub sensor read is required on the upcoming bulk-cache clear.
     */
    public void markExpansionReadNeeded() {
        this.expansionReadNeeded = true;
    }

    /**
     * Configures whether the Expansion Hub bulk cache should be cleared unconditionally on every tick.
     *
     * @param alwaysClear {@code true} to clear every tick; {@code false} for on-demand RS-485 read skipping
     */
    public void setAlwaysClearExpansionHub(boolean alwaysClear) {
        this.alwaysClearExpansionHub = alwaysClear;
    }

    /**
     * Injects a simulated battery voltage reading (used in pure-JVM tests).
     *
     * @param simulatedVoltageVolts battery voltage in volts
     */
    public void setSimulatedBatteryVoltage(double simulatedVoltageVolts) {
        if (Double.isFinite(simulatedVoltageVolts) && simulatedVoltageVolts > 0.0) {
            this.latestBatteryVoltage = simulatedVoltageVolts;
        }
    }

    public double getLatestBatteryVoltage() {
        return latestBatteryVoltage;
    }

    public boolean hasExternalServoPowerInjector() {
        return hasExternalServoPowerInjector;
    }

    public void setHasExternalServoPowerInjector(boolean hasExternalServoPowerInjector) {
        this.hasExternalServoPowerInjector = hasExternalServoPowerInjector;
    }

    public int getAllHubCount() {
        return allHubCount;
    }

    public int getExpansionHubCount() {
        return expansionHubCount;
    }

    public long getControlHubClearCount() {
        return controlHubClearCount;
    }

    public long getExpansionHubClearCount() {
        return expansionHubClearCount;
    }

    public long getExpansionHubSkipCount() {
        return expansionHubSkipCount;
    }
}
