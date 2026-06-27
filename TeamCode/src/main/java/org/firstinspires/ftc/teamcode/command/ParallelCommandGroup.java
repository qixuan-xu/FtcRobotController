package org.firstinspires.ftc.teamcode.command;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * Runs all commands simultaneously. Finishes when EVERY command has finished.
 * Itself a {@link Command}, so it can be scheduled or nested inside other groups.
 */
public class ParallelCommandGroup implements Command {
    private final List<Command> commands = new ArrayList<>();
    private boolean[] done;
    private boolean finished = false;

    public ParallelCommandGroup(Command... commands) {
        this.commands.addAll(Arrays.asList(commands));
    }

    /** Fluent way to append more commands. */
    public ParallelCommandGroup addCommands(Command... toAdd) {
        commands.addAll(Arrays.asList(toAdd));
        return this;
    }

    @Override
    public void initialize() {
        done = new boolean[commands.size()];
        finished = commands.isEmpty();
        for (Command command : commands) {
            command.initialize();
        }
    }

    @Override
    public void execute() {
        if (finished) {
            return;
        }
        boolean allDone = true;
        for (int i = 0; i < commands.size(); i++) {
            if (done[i]) {
                continue;
            }
            Command command = commands.get(i);
            command.execute();
            if (command.isFinished()) {
                command.end(false);
                done[i] = true;
            } else {
                allDone = false;
            }
        }
        if (allDone) {
            finished = true;
        }
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        if (!interrupted || done == null) {
            return;
        }
        for (int i = 0; i < commands.size(); i++) {
            if (!done[i]) {
                commands.get(i).end(true);
            }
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
