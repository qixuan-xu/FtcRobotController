package org.firstinspires.ftc.teamcode.command;

/**
 * Does nothing for a fixed duration, then finishes. Useful as a pause inside a
 * {@link SequentialCommandGroup} or as a timeout inside a {@link ParallelRaceGroup}.
 */
public class WaitCommand implements Command {
    private final long durationMs;
    private long startTime;
    private boolean finished = false;

    /** @param seconds how long to wait. */
    public WaitCommand(double seconds) {
        this.durationMs = (long) (seconds * 1000);
    }

    @Override
    public void initialize() {
        startTime = System.currentTimeMillis();
        finished = false;
    }

    @Override
    public void execute() {
        if (System.currentTimeMillis() - startTime >= durationMs) {
            finished = true;
        }
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        // Nothing to clean up.
    }
}
