package org.firstinspires.ftc.teamcode.command;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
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

    public SequentialCommandGroup(Command... commands) {
        this.commands.addAll(Arrays.asList(commands));
    }

    /** Fluent way to append more commands. */
    public SequentialCommandGroup addCommands(Command... toAdd) {
        commands.addAll(Arrays.asList(toAdd));
        return this;
    }

    @Override
    public void initialize() {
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
