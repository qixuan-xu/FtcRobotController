package org.firstinspires.ftc.teamcode.command;

import java.util.Collections;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

public class CommandSchedulerSafetyTest {

    @Test
    public void commandCanScheduleAnotherCommandFromExecute() {
        CommandScheduler scheduler = new CommandScheduler();
        RecordingCommand child = new RecordingCommand(null, 1);
        RecordingCommand parent = new RecordingCommand(null, Integer.MAX_VALUE) {
            @Override
            public void execute() {
                super.execute();
                scheduler.schedule(child);
            }
        };

        scheduler.schedule(parent);
        scheduler.run();

        assertTrue(scheduler.isScheduled(parent));
        assertTrue(scheduler.isScheduled(child));
        assertEquals(1, child.initializeCount);
    }

    @Test
    public void conflictingScheduleFromExecuteInterruptsOldOwnerAfterIteration() {
        CommandScheduler scheduler = new CommandScheduler();
        Subsystem drive = new Subsystem() { };
        RecordingCommand replacement = new RecordingCommand(drive, Integer.MAX_VALUE);
        RecordingCommand original = new RecordingCommand(drive, Integer.MAX_VALUE) {
            @Override
            public void execute() {
                super.execute();
                scheduler.schedule(replacement);
            }
        };

        scheduler.schedule(original);
        scheduler.run();

        assertFalse(scheduler.isScheduled(original));
        assertTrue(scheduler.isScheduled(replacement));
        assertEquals(1, original.endCount);
        assertTrue(original.lastInterrupted);
    }

    @Test
    public void commandCanCancelItselfFromExecute() {
        CommandScheduler scheduler = new CommandScheduler();
        RecordingCommand[] holder = new RecordingCommand[1];
        holder[0] = new RecordingCommand(null, Integer.MAX_VALUE) {
            @Override
            public void execute() {
                super.execute();
                scheduler.cancel(holder[0]);
            }
        };

        scheduler.schedule(holder[0]);
        scheduler.run();

        assertFalse(scheduler.isScheduled(holder[0]));
        assertEquals(1, holder[0].endCount);
        assertTrue(holder[0].lastInterrupted);
    }

    @Test
    public void selfCancelWinsOverNaturalFinish() {
        CommandScheduler scheduler = new CommandScheduler();
        RecordingCommand[] holder = new RecordingCommand[1];
        holder[0] = new RecordingCommand(null, 1) {
            @Override
            public void execute() {
                super.execute();
                scheduler.cancel(holder[0]);
            }
        };

        scheduler.schedule(holder[0]);
        scheduler.run();

        assertEquals(1, holder[0].endCount);
        assertTrue(holder[0].lastInterrupted);
    }

    @Test
    public void queuedCancelPreventsLaterCommandFromExecutingAgain() {
        CommandScheduler scheduler = new CommandScheduler();
        RecordingCommand later = new RecordingCommand(null, Integer.MAX_VALUE);
        RecordingCommand first = new RecordingCommand(null, Integer.MAX_VALUE) {
            @Override
            public void execute() {
                super.execute();
                scheduler.cancel(later);
            }
        };

        scheduler.schedule(first);
        scheduler.schedule(later);
        scheduler.run();

        assertEquals(0, later.executeCount);
        assertTrue(later.lastInterrupted);
    }

    @Test
    public void commandCanScheduleFollowUpFromEnd() {
        CommandScheduler scheduler = new CommandScheduler();
        RecordingCommand followUp = new RecordingCommand(null, Integer.MAX_VALUE);
        RecordingCommand first = new RecordingCommand(null, 1) {
            @Override
            public void end(boolean interrupted) {
                super.end(interrupted);
                scheduler.schedule(followUp);
            }
        };

        scheduler.schedule(first);
        scheduler.run();

        assertFalse(scheduler.isScheduled(first));
        assertTrue(scheduler.isScheduled(followUp));
        assertEquals(1, first.endCount);
        assertFalse(first.lastInterrupted);
    }

    @Test
    public void cancelAllDoesNotAllowEndCallbacksToRestartCommands() {
        CommandScheduler scheduler = new CommandScheduler();
        RecordingCommand followUp = new RecordingCommand(null, Integer.MAX_VALUE);
        RecordingCommand running = new RecordingCommand(null, Integer.MAX_VALUE) {
            @Override
            public void end(boolean interrupted) {
                super.end(interrupted);
                scheduler.schedule(followUp);
            }
        };

        scheduler.schedule(running);
        scheduler.cancelAll();

        assertFalse(scheduler.isAnyRunning());
        assertEquals(0, followUp.initializeCount);
    }

    @Test
    public void parallelGroupsRejectSharedRequirements() {
        Subsystem drive = new Subsystem() { };
        RecordingCommand first = new RecordingCommand(drive, 1);
        RecordingCommand second = new RecordingCommand(drive, 1);

        assertSharedRequirementRejected(() -> new ParallelCommandGroup(first, second));
        assertSharedRequirementRejected(() -> new ParallelRaceGroup(first, second));
    }

    @Test
    public void parallelGroupsRejectConflictsAddedLater() {
        Subsystem drive = new Subsystem() { };
        RecordingCommand first = new RecordingCommand(drive, 1);
        RecordingCommand second = new RecordingCommand(drive, 1);

        ParallelCommandGroup all = new ParallelCommandGroup(first);
        assertSharedRequirementRejected(() -> all.addCommands(second));

        ParallelRaceGroup race = new ParallelRaceGroup(first);
        assertSharedRequirementRejected(() -> race.addCommands(second));
    }

    @Test
    public void commandGroupsFreezeAfterInitialization() {
        RecordingCommand command = new RecordingCommand(null, 1);
        assertFrozenAfterInitialize(new SequentialCommandGroup(command));
        assertFrozenAfterInitialize(new ParallelCommandGroup(command));
        assertFrozenAfterInitialize(new ParallelRaceGroup(command));
    }

    @Test
    public void defaultCommandMustOwnItsSubsystem() {
        CommandScheduler scheduler = new CommandScheduler();
        Subsystem drive = new Subsystem() { };

        try {
            scheduler.setDefaultCommand(drive, new RecordingCommand(null, 1));
            fail("expected a missing-requirement error");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("must require"));
        }
    }

    private static void assertSharedRequirementRejected(Runnable action) {
        try {
            action.run();
            fail("expected a shared-requirement error");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("share subsystem requirement"));
        }
    }

    private static void assertFrozenAfterInitialize(Command original) {
        original.initialize();
        try {
            if (original instanceof SequentialCommandGroup) {
                ((SequentialCommandGroup) original).addCommands(new RecordingCommand(null, 1));
            } else if (original instanceof ParallelCommandGroup) {
                ((ParallelCommandGroup) original).addCommands(new RecordingCommand(null, 1));
            } else {
                ((ParallelRaceGroup) original).addCommands(new RecordingCommand(null, 1));
            }
            fail("expected initialized group to be frozen");
        } catch (IllegalStateException expected) {
            assertTrue(expected.getMessage().contains("after the group is initialized"));
        }
    }

    private static class RecordingCommand implements Command {
        private final Subsystem requirement;
        private final int finishAfter;
        int initializeCount;
        int executeCount;
        int endCount;
        boolean lastInterrupted;

        RecordingCommand(Subsystem requirement, int finishAfter) {
            this.requirement = requirement;
            this.finishAfter = finishAfter;
        }

        @Override
        public void initialize() {
            initializeCount++;
            executeCount = 0;
        }

        @Override
        public void execute() {
            executeCount++;
        }

        @Override
        public boolean isFinished() {
            return executeCount >= finishAfter;
        }

        @Override
        public void end(boolean interrupted) {
            endCount++;
            lastInterrupted = interrupted;
        }

        @Override
        public Set<Subsystem> getRequirements() {
            return requirement == null
                    ? Collections.emptySet()
                    : Collections.singleton(requirement);
        }
    }
}
