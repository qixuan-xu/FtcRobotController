package org.firstinspires.ftc.teamcode.command;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * Runs all commands simultaneously and finishes as soon as ANY one finishes; the rest
 * are interrupted. Handy for "do X until Y happens", e.g. pairing a drive command with a
 * {@link WaitCommand} to enforce a timeout.
 */
public class ParallelRaceGroup implements Command {
    private final List<Command> commands = new ArrayList<>();
    private boolean finished = false;

    public ParallelRaceGroup(Command... commands) {
        this.commands.addAll(Arrays.asList(commands));
    }

    /** Fluent way to append more commands. */
    public ParallelRaceGroup addCommands(Command... toAdd) {
        commands.addAll(Arrays.asList(toAdd));
        return this;
    }

    @Override
    public void initialize() {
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
        for (Command command : commands) {
            command.execute();
            if (command.isFinished()) {
                finished = true;
            }
        }
        if (finished) {
            endAll(false);
        }
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted) {
            endAll(true);
        }
    }

    private void endAll(boolean interrupted) {
        for (Command command : commands) {
            command.end(interrupted || !command.isFinished());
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
