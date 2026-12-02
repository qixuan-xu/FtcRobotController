package org.firstinspires.ftc.teamcode.command;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * Runs a list of commands one after another. Finishes when the last command finishes.
 * Itself a {@link Command}, so it can be scheduled or nested inside other groups.
 */
public class SequentialCommandGroup implements Command {
    private final List<Command> commands = new ArrayList<>();
    private int index = -1;
    private boolean finished = false;
    private boolean initialized = false;

    public SequentialCommandGroup(Command... commands) {
        addCommands(commands);
    }

    /** Fluent way to append more commands. */
    public SequentialCommandGroup addCommands(Command... toAdd) {
        if (initialized) {
            throw new IllegalStateException("cannot add commands after the group is initialized");
        }
        Objects.requireNonNull(toAdd, "commands cannot be null");
        for (Command command : Arrays.asList(toAdd)) {
            commands.add(Objects.requireNonNull(command, "sequential command cannot be null"));
        }
        return this;
    }

    @Override
    public void initialize() {
        initialized = true;
        index = -1;
        finished = false;
        advance();
    }

    private void advance() {
        index++;
        if (index >= commands.size()) {
            finished = true;
            return;
        }
        commands.get(index).initialize();
    }

    @Override
    public void execute() {
        if (finished || index < 0 || index >= commands.size()) {
            return;
        }
        Command current = commands.get(index);
        current.execute();
        if (current.isFinished()) {
            current.end(false);
            advance();
        }
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    /**
     * @return index of the command running now (0-based); -1 before {@code initialize()};
     *         equal to the number of commands once the group has finished.
     */
    public int getCurrentIndex() {
        return index;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted && !finished && index >= 0 && index < commands.size()) {
            commands.get(index).end(true);
        }
    }

    @Override
    public Set<Subsystem> getRequirements() {
        Set<Subsystem> requirements = new HashSet<>();
        for (Command command : commands) {
            requirements.addAll(command.getRequirements());
        }
        return requirements;
    }
}
