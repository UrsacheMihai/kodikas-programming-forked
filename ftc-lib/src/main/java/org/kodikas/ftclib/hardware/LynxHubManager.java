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

    /** Default monotonic battery voltage ADC poll interval in nanoseconds (20 ms = 50 Hz). */
    public static final long DEFAULT_VOLTAGE_POLL_INTERVAL_NS = 20_000_000L;

    /** Default exponential moving average (EMA) time constant in seconds for battery voltage smoothing. */
    public static final double DEFAULT_VOLTAGE_EMA_TAU_SEC = 0.04;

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
    private double latestRawBatteryVoltage = DEFAULT_NOMINAL_VOLTAGE;
    private double voltageEmaTauSec = DEFAULT_VOLTAGE_EMA_TAU_SEC;
    private boolean voltageFilterSeeded = false;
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
            latestRawBatteryVoltage = preferredControlHubVoltage;
            latestBatteryVoltage = preferredControlHubVoltage;
            voltageFilterSeeded = true;
            lastVoltagePollNs = System.nanoTime();
        } else if (fallbackPositiveSensor != null) {
            primaryVoltageSensor = fallbackPositiveSensor;
            latestRawBatteryVoltage = fallbackPositiveVoltage;
            latestBatteryVoltage = fallbackPositiveVoltage;
            voltageFilterSeeded = true;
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
     * voltage \(V_{\text{batt}}\) at a throttled {@code 50 Hz} ({@code 20 ms}) rate with EMA filtering,
     * and clears the RS-485 Expansion Hub cache only if {@link #markExpansionReadNeeded()} was requested.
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
                double dtSec = (lastVoltagePollNs == 0L)
                        ? 0.0
                        : Math.max(0.0, (nowNs - lastVoltagePollNs) * 1.0e-9);
                lastVoltagePollNs = nowNs;
                double v = primaryVoltageSensor.getVoltage();
                if (Double.isFinite(v) && v > 0.0) {
                    latestRawBatteryVoltage = v;
                    if (!voltageFilterSeeded || voltageEmaTauSec <= 1.0e-6 || dtSec <= 0.0) {
                        latestBatteryVoltage = v;
                        voltageFilterSeeded = true;
                    } else {
                        double alpha = 1.0 - Math.exp(-dtSec / voltageEmaTauSec);
                        latestBatteryVoltage += alpha * (v - latestBatteryVoltage);
                    }
                }
            }
        }
    }

    /**
     * Forces an immediate battery voltage read on the next or current call, bypassing the poll throttle
     * and re-seeding the voltage EMA filter.
     */
    public void forceVoltageRead() {
        lastVoltagePollNs = 0L;
        if (primaryVoltageSensor != null) {
            double v = primaryVoltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 0.0) {
                latestRawBatteryVoltage = v;
                latestBatteryVoltage = v;
                voltageFilterSeeded = true;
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
     * Injects a deterministic simulated battery voltage reading immediately (used in pure-JVM tests),
     * seeding the EMA filter directly to {@code simulatedVoltageVolts}.
     *
     * @param simulatedVoltageVolts battery voltage in volts
     */
    public void setSimulatedBatteryVoltage(double simulatedVoltageVolts) {
        if (Double.isFinite(simulatedVoltageVolts) && simulatedVoltageVolts > 0.0) {
            this.latestRawBatteryVoltage = simulatedVoltageVolts;
            this.latestBatteryVoltage = simulatedVoltageVolts;
            this.voltageFilterSeeded = true;
        }
    }

    /**
     * Steps the battery voltage EMA filter using a simulated raw ADC voltage sample and timestep
     * (used in pure-JVM tests). Applies {@code alpha = 1 - exp(-dtSeconds / tau)}, seeding immediately
     * on the first valid sample or when {@code dtSeconds <= 0} or {@code tau <= 1e-6}.
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param rawVoltageVolts raw simulated battery voltage in volts
     * @param dtSeconds       elapsed step time in seconds
     */
    public void stepSimulatedBatteryVoltage(double rawVoltageVolts, double dtSeconds) {
        if (!Double.isFinite(rawVoltageVolts) || rawVoltageVolts <= 0.0) {
            return;
        }
        this.latestRawBatteryVoltage = rawVoltageVolts;
        if (!voltageFilterSeeded
                || voltageEmaTauSec <= 1.0e-6
                || !Double.isFinite(dtSeconds)
                || dtSeconds <= 0.0) {
            this.latestBatteryVoltage = rawVoltageVolts;
            this.voltageFilterSeeded = true;
        } else {
            double alpha = 1.0 - Math.exp(-dtSeconds / voltageEmaTauSec);
            this.latestBatteryVoltage += alpha * (rawVoltageVolts - this.latestBatteryVoltage);
        }
    }

    /**
     * Sets the exponential moving average (EMA) time constant in seconds for battery voltage smoothing.
     * Values {@code <= 1e-6} disable smoothing so raw reads pass through unattenuated.
     *
     * @param tauSec EMA time constant in seconds ({@code >= 0})
     */
    public void setVoltageEmaTauSec(double tauSec) {
        if (Double.isFinite(tauSec)) {
            this.voltageEmaTauSec = Math.max(0.0, tauSec);
        }
    }

    public double getVoltageEmaTauSec() {
        return voltageEmaTauSec;
    }

    public double getLatestRawBatteryVoltage() {
        return latestRawBatteryVoltage;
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
