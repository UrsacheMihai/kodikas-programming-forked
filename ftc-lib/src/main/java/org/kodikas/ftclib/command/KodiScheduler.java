package org.kodikas.ftclib.command;

import java.util.function.DoubleConsumer;

/**
 * Zero-allocation, deterministic 4-stage command and subsystem loop orchestrator.
 *
 * <p>Uses fixed pre-allocated tables ({@code Subsystem[16]}, {@code Command[16]} default commands,
 * {@code Command[32]} active command slots, and {@code Trigger[32]} edge/hold detectors) and
 * 32-bit integer requirement bitmasks for \(O(1)\) conflict resolution.</p>
 *
 * <p>Every call to {@link #tick(double)} executes four deterministic stages:</p>
 * <ol>
 *   <li><b>Stage 1 (Bulk Cache Clear)</b>: Invokes the registered hardware bulk-cache hook.</li>
 *   <li><b>Stage 2 (Sensor Read)</b>: Calls {@link Subsystem#readSensors(double)} in registration order.</li>
 *   <li><b>Stage 3 (Control &amp; Compute)</b>: Polls all registered {@link Trigger}s, executes
 *       all active {@link Command}s, schedules default commands for unclaimed subsystems, and
 *       calls {@link Subsystem#compute(double)} in exact registration order.</li>
 *   <li><b>Stage 4 (Power Budget &amp; Actuator Write)</b>: Invokes the battery power-budget hook
 *       and calls {@link Subsystem#writeActuators()} in registration order.</li>
 * </ol>
 *
 * <p>Allocation guarantee: {@code 0 bytes/tick} inside {@link #tick(double)}, {@link #schedule(Command)},
 * and {@link #cancel(Command)}.</p>
 */
public final class KodiScheduler {

    /** Maximum number of registered subsystems. */
    public static final int MAX_SUBSYSTEMS = 16;

    /** Maximum number of concurrently active commands. */
    public static final int MAX_ACTIVE_COMMANDS = 32;

    /** Maximum number of registered boolean triggers. */
    public static final int MAX_TRIGGERS = 32;

    private final Subsystem[] subsystems = new Subsystem[MAX_SUBSYSTEMS];
    private final Command[] defaultCommands = new Command[MAX_SUBSYSTEMS];
    private final Command[] activeCommands = new Command[MAX_ACTIVE_COMMANDS];
    private final Command[] stage3bSnapshot = new Command[MAX_ACTIVE_COMMANDS];
    private final Trigger[] triggers = new Trigger[MAX_TRIGGERS];

    private int subsystemCount = 0;
    private int activeCommandCount = 0;
    private int triggerCount = 0;
    private int claimedMask = 0;
    private long tickCount = 0L;

    private Runnable bulkCacheHook;
    private DoubleConsumer powerBudgetHook;

    /** Constructs an empty pre-allocated scheduler. */
    public KodiScheduler() {
    }

    /**
     * Registers one or more subsystems in deterministic execution order.
     *
     * @param newSubsystems subsystems to register
     */
    public void registerSubsystems(Subsystem... newSubsystems) {
        if (newSubsystems == null) {
            return;
        }
        for (int i = 0; i < newSubsystems.length; i++) {
            registerSubsystem(newSubsystems[i]);
        }
    }

    /**
     * Registers a single subsystem in deterministic execution order.
     *
     * @param subsystem subsystem to register (must have {@code subsystemId()} in {@code [0, 15]})
     */
    public void registerSubsystem(Subsystem subsystem) {
        if (subsystem == null) {
            throw new IllegalArgumentException("Subsystem must not be null");
        }
        int id = subsystem.subsystemId();
        if (id < 0 || id >= MAX_SUBSYSTEMS) {
            throw new IllegalArgumentException("Subsystem ID must be in [0, " + (MAX_SUBSYSTEMS - 1) + "], got " + id);
        }
        for (int i = 0; i < subsystemCount; i++) {
            if (subsystems[i] == subsystem || subsystems[i].subsystemId() == id) {
                return;
            }
        }
        if (subsystemCount >= MAX_SUBSYSTEMS) {
            throw new IllegalStateException("Exceeded MAX_SUBSYSTEMS (" + MAX_SUBSYSTEMS + ")");
        }
        subsystems[subsystemCount++] = subsystem;
    }

    /**
     * Assigns a default command to a subsystem that is automatically scheduled whenever no other
     * active command claims that subsystem's requirement bit.
     *
     * @param subsystem      target subsystem
     * @param defaultCommand pre-allocated default command requiring {@code subsystem}
     */
    public void setDefaultCommand(Subsystem subsystem, Command defaultCommand) {
        if (subsystem == null) {
            throw new IllegalArgumentException("Subsystem must not be null");
        }
        registerSubsystem(subsystem);
        int id = subsystem.subsystemId();
        int bit = 1 << id;
        if (defaultCommand != null && (defaultCommand.requirementsMask() & bit) == 0) {
            throw new IllegalArgumentException("Default command must require its assigned subsystem (id=" + id + ")");
        }
        defaultCommands[id] = defaultCommand;
    }

    /**
     * Registers a pre-allocated {@link Trigger} to be polled during Stage 3 of every tick.
     *
     * @param trigger trigger to register
     * @return the registered trigger for fluent binding
     */
    public Trigger registerTrigger(Trigger trigger) {
        if (trigger == null) {
            throw new IllegalArgumentException("Trigger must not be null");
        }
        for (int i = 0; i < triggerCount; i++) {
            if (triggers[i] == trigger) {
                return trigger;
            }
        }
        if (triggerCount >= MAX_TRIGGERS) {
            throw new IllegalStateException("Exceeded MAX_TRIGGERS (" + MAX_TRIGGERS + ")");
        }
        triggers[triggerCount++] = trigger;
        return trigger;
    }

    /**
     * Sets the Stage-1 hardware bulk-cache clearing callback invoked at the start of every tick.
     *
     * @param bulkCacheHook zero-allocation callback (e.g., {@code hubManager::clearBulkCaches})
     */
    public void setBulkCacheHook(Runnable bulkCacheHook) {
        this.bulkCacheHook = bulkCacheHook;
    }

    /**
     * Sets the Stage-4 battery power-budget callback invoked prior to {@link Subsystem#writeActuators()}.
     *
     * @param powerBudgetHook zero-allocation callback receiving {@code dtSeconds}
     */
    public void setPowerBudgetHook(DoubleConsumer powerBudgetHook) {
        this.powerBudgetHook = powerBudgetHook;
    }

    /**
     * Schedules a command for execution, preempting any currently active commands whose
     * {@link Command#requirementsMask()} overlaps with {@code command.requirementsMask()}.
     *
     * <p>Allocation guarantee: {@code 0 bytes}.</p>
     *
     * @param command pre-allocated command to schedule
     */
    public void schedule(Command command) {
        if (command == null) {
            return;
        }

        int reqMask = command.requirementsMask();

        // Check if this exact command instance is already active and whether a slot is or will become available
        boolean hasFreeOrPreemptableSlot = false;
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
            Command existing = activeCommands[i];
            if (existing == command) {
                return;
            }
            if (existing == null || (existing.requirementsMask() & reqMask) != 0) {
                hasFreeOrPreemptableSlot = true;
            }
        }
        if (!hasFreeOrPreemptableSlot) {
            return;
        }

        // Preempt any active command with overlapping subsystem requirements
        if ((claimedMask & reqMask) != 0) {
            for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
                Command existing = activeCommands[i];
                if (existing != null && (existing.requirementsMask() & reqMask) != 0) {
                    activeCommands[i] = null;
                    activeCommandCount--;
                    claimedMask &= ~existing.requirementsMask();
                    existing.end(true);
                }
            }
        }

        // Find first free slot
        int freeSlot = -1;
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
            if (activeCommands[i] == null) {
                freeSlot = i;
                break;
            }
        }
        if (freeSlot < 0) {
            return;
        }

        activeCommands[freeSlot] = command;
        activeCommandCount++;
        claimedMask |= reqMask;
        command.init();
    }

    /**
     * Cancels a scheduled command if it is currently active, invoking {@code command.end(true)}.
     *
     * <p>Allocation guarantee: {@code 0 bytes}.</p>
     *
     * @param command command instance to cancel
     */
    public void cancel(Command command) {
        cancelInternal(command, true);
    }

    private void cancelInternal(Command command, boolean interrupted) {
        if (command == null) {
            return;
        }
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
            if (activeCommands[i] == command) {
                activeCommands[i] = null;
                activeCommandCount--;
                claimedMask &= ~command.requirementsMask();
                command.end(interrupted);
                return;
            }
        }
    }

    /**
     * Cancels all currently active commands in-place, invoking {@code end(true)} on each.
     */
    public void cancelAll() {
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
            Command existing = activeCommands[i];
            if (existing != null) {
                activeCommands[i] = null;
                activeCommandCount--;
                claimedMask &= ~existing.requirementsMask();
                existing.end(true);
            }
        }
        activeCommandCount = 0;
        claimedMask = 0;
    }

    /**
     * Checks whether the specified command instance is currently scheduled.
     *
     * @param command command to query
     * @return {@code true} if active
     */
    public boolean isScheduled(Command command) {
        if (command == null) {
            return false;
        }
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
            if (activeCommands[i] == command) {
                return true;
            }
        }
        return false;
    }

    /**
     * Executes one complete 4-stage control loop tick with zero heap allocations:
     * <ol>
     *   <li>Bulk-cache clear hook</li>
     *   <li>{@link Subsystem#readSensors(double)} across all registered subsystems</li>
     *   <li>{@link Trigger#poll(double, KodiScheduler)}, active {@link Command#execute(double)},
     *       default command scheduling, and {@link Subsystem#compute(double)}</li>
     *   <li>Power-budget update hook and {@link Subsystem#writeActuators()}</li>
     * </ol>
     *
     * <p>Allocation guarantee: {@code 0 bytes/tick}.</p>
     *
     * @param dtSeconds elapsed time since previous tick in seconds
     */
    public void tick(double dtSeconds) {
        // Stage 1: Clear hardware bulk caches
        if (bulkCacheHook != null) {
            bulkCacheHook.run();
        }

        // Stage 2: Read sensors in deterministic registration order
        for (int i = 0; i < subsystemCount; i++) {
            subsystems[i].readSensors(dtSeconds);
        }

        // Stage 3a: Poll all registered edge/hold triggers
        for (int i = 0; i < triggerCount; i++) {
            triggers[i].poll(dtSeconds, this);
        }

        // Stage 3b: Snapshot and execute all active commands deterministically without slot-index bias
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
            stage3bSnapshot[i] = activeCommands[i];
        }
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
            Command cmd = stage3bSnapshot[i];
            stage3bSnapshot[i] = null;
            if (cmd == null || activeCommands[i] != cmd) {
                continue;
            }
            cmd.execute(dtSeconds);
            if (activeCommands[i] == cmd && cmd.isFinished()) {
                activeCommands[i] = null;
                activeCommandCount--;
                claimedMask &= ~cmd.requirementsMask();
                cmd.end(false);
            }
        }

        // Stage 3c: Schedule and run default commands for any unclaimed subsystems
        for (int i = 0; i < subsystemCount; i++) {
            int id = subsystems[i].subsystemId();
            int bit = 1 << id;
            Command defCmd = defaultCommands[id];
            if (defCmd != null && (claimedMask & bit) == 0) {
                schedule(defCmd);
                if (isScheduled(defCmd)) {
                    defCmd.execute(dtSeconds);
                    if (isScheduled(defCmd) && defCmd.isFinished()) {
                        cancelInternal(defCmd, false);
                    }
                }
            }
        }

        // Stage 3d: Run subsystem compute laws in deterministic registration order
        for (int i = 0; i < subsystemCount; i++) {
            subsystems[i].compute(dtSeconds);
        }

        // Stage 4: Update power budgeter and flush actuator commands
        if (powerBudgetHook != null) {
            powerBudgetHook.accept(dtSeconds);
        }
        for (int i = 0; i < subsystemCount; i++) {
            subsystems[i].writeActuators();
        }

        tickCount++;
    }

    /** Resets all active commands, triggers, and registrations. */
    public void reset() {
        cancelAll();
        for (int i = 0; i < triggerCount; i++) {
            triggers[i].reset();
            triggers[i] = null;
        }
        for (int i = 0; i < MAX_SUBSYSTEMS; i++) {
            subsystems[i] = null;
            defaultCommands[i] = null;
        }
        subsystemCount = 0;
        triggerCount = 0;
        tickCount = 0L;
    }

    public int getSubsystemCount() {
        return subsystemCount;
    }

    public int getActiveCommandCount() {
        return activeCommandCount;
    }

    public int getTriggerCount() {
        return triggerCount;
    }

    public int getClaimedMask() {
        return claimedMask;
    }

    public long getTickCount() {
        return tickCount;
    }
}
