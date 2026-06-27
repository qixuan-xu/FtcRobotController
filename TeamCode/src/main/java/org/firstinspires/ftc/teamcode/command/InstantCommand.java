package org.firstinspires.ftc.teamcode.command;

/**
 * Runs a single action once and finishes immediately. Great for one-off steps inside a
 * group, e.g. {@code new InstantCommand(() -> claw.open())}.
 */
public class InstantCommand implements Command {
    private final Runnable action;

    public InstantCommand(Runnable action) {
        this.action = action;
    }

    @Override
    public void initialize() {
        if (action != null) {
            action.run();
        }
    }

    @Override
    public void execute() {
        // Nothing; the work happened in initialize().
    }

    @Override
    public boolean isFinished() {
        return true;
    }

    @Override
    public void end(boolean interrupted) {
        // Nothing to clean up.
    }
}
