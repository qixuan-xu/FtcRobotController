package org.firstinspires.ftc.teamcode.routine;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.function.Supplier;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * Everything a routine file is allowed to use: the drivetrain, odometry, and the named actions
 * registered in {@link RoutineActions}.
 *
 * <p>An action is a <i>factory</i> ({@code () -> new SomeCommand(...)}), not a command object,
 * because the same action name may appear several times in one routine and every occurrence needs
 * its own fresh command.
 */
public final class RoutineContext {
    private final DriveSubsystem drive;
    private final Odometry odometry;
    private final Map<String, Supplier<Command>> actions = new LinkedHashMap<>();
    private final List<Subsystem> subsystems = new ArrayList<>();

    public RoutineContext(DriveSubsystem drive, Odometry odometry) {
        this.drive = Objects.requireNonNull(drive, "drive cannot be null");
        this.odometry = Objects.requireNonNull(odometry, "odometry cannot be null");
    }

    /**
     * Makes {@code name} usable as an {@code "action"} step in routine files.
     *
     * @param name    the exact name the editor writes into the JSON (case-sensitive)
     * @param factory creates a new command each time the step runs
     */
    public RoutineContext addAction(String name, Supplier<Command> factory) {
        if (name == null || name.trim().isEmpty()) {
            throw new IllegalArgumentException("action name cannot be blank");
        }
        Objects.requireNonNull(factory, "action factory cannot be null");
        if (actions.containsKey(name)) {
            throw new IllegalArgumentException("action registered twice: " + name);
        }
        actions.put(name, factory);
        return this;
    }

    /** Registers a mechanism so the routine's scheduler calls its {@code periodic()} every loop. */
    public RoutineContext addSubsystem(Subsystem subsystem) {
        subsystems.add(Objects.requireNonNull(subsystem, "subsystem cannot be null"));
        return this;
    }

    public DriveSubsystem getDrive() {
        return drive;
    }

    public Odometry getOdometry() {
        return odometry;
    }

    /** @return the factory for {@code name}, or null if no such action was registered. */
    Supplier<Command> getAction(String name) {
        return actions.get(name);
    }

    public Set<String> getActionNames() {
        return Collections.unmodifiableSet(actions.keySet());
    }

    public List<Subsystem> getSubsystems() {
        return Collections.unmodifiableList(subsystems);
    }
}
