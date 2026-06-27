package org.firstinspires.ftc.teamcode.command;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;

import org.firstinspires.ftc.teamcode.input.GamepadEx;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * Multi-subsystem command scheduler (WPILib / FTCLib style).
 *
 * <p>Runs any number of commands concurrently. Each command declares the subsystems it
 * {@link Command#getRequirements() requires}; the scheduler guarantees a subsystem is owned by
 * at most one command at a time. Scheduling a command that requires a busy subsystem interrupts
 * whatever was using it. Commands with disjoint requirements run side by side — that's what lets
 * a drive command and a mechanism command run at the same time.
 *
 * <p>Each {@link #run()}:
 * <ol>
 *   <li>calls {@code periodic()} on every registered subsystem,</li>
 *   <li>executes every scheduled command and removes the finished ones,</li>
 *   <li>schedules the default command of any subsystem that is currently idle.</li>
 * </ol>
 *
 * <p>Typical usage:
 * <pre>
 *   CommandScheduler scheduler = new CommandScheduler();
 *   scheduler.setDefaultCommand(drive, new DefaultDriveCommand(drive, gamepad1));
 *   while (opModeIsActive()) {
 *       if (gamepad1.a) scheduler.schedule(new SomeActionCommand(...));
 *       scheduler.run();
 *   }
 * </pre>
 */
public class CommandScheduler {
    private final List<Command> scheduled = new ArrayList<>();
    private final Set<Subsystem> registered = new LinkedHashSet<>();
    private final Map<Subsystem, Command> defaultCommands = new LinkedHashMap<>();
    private final List<Binding> bindings = new ArrayList<>();
    private final Set<GamepadEx> bindingGamepads = new LinkedHashSet<>();

    private enum BindType { PRESSED, HELD }

    private static final class Binding {
        final GamepadEx gamepad;
        final GamepadEx.Button button;
        final BindType type;
        final Command command;

        Binding(GamepadEx gamepad, GamepadEx.Button button, BindType type, Command command) {
            this.gamepad = gamepad;
            this.button = button;
            this.type = type;
            this.command = command;
        }
    }

    /** Registers subsystems so their {@code periodic()} runs every loop. */
    public void register(Subsystem... subsystems) {
        for (Subsystem subsystem : subsystems) {
            if (subsystem != null) {
                registered.add(subsystem);
            }
        }
    }

    /**
     * Sets the command that runs whenever {@code subsystem} is otherwise idle (e.g. joystick
     * driving for the drivetrain). Also registers the subsystem.
     */
    public void setDefaultCommand(Subsystem subsystem, Command command) {
        Objects.requireNonNull(subsystem, "subsystem cannot be null");
        Objects.requireNonNull(command, "command cannot be null");
        registered.add(subsystem);
        defaultCommands.put(subsystem, command);
    }

    /**
     * Schedules a command. Any running command sharing a required subsystem is interrupted
     * ({@code end(true)}). The new command's {@code initialize()} runs immediately.
     *
     * @param command the command to schedule (cannot be null)
     */
    public void schedule(Command command) {
        Objects.requireNonNull(command, "command cannot be null");
        if (scheduled.contains(command)) {
            return; // already running
        }

        Set<Subsystem> requirements = command.getRequirements();
        if (!requirements.isEmpty()) {
            for (Iterator<Command> it = scheduled.iterator(); it.hasNext(); ) {
                Command running = it.next();
                if (!Collections.disjoint(running.getRequirements(), requirements)) {
                    running.end(true);
                    it.remove();
                }
            }
        }

        command.initialize();
        scheduled.add(command);
    }

    /**
     * Schedules {@code command} once each time {@code button} is pressed (rising edge).
     * The scheduler polls the gamepad for you each {@link #run()}.
     */
    public void whenPressed(GamepadEx gamepad, GamepadEx.Button button, Command command) {
        addBinding(gamepad, button, BindType.PRESSED, command);
    }

    /**
     * Schedules {@code command} while {@code button} is held: scheduled on press, cancelled on
     * release. Good for "run this mechanism as long as I hold the trigger".
     */
    public void whileHeld(GamepadEx gamepad, GamepadEx.Button button, Command command) {
        addBinding(gamepad, button, BindType.HELD, command);
    }

    private void addBinding(GamepadEx gamepad, GamepadEx.Button button, BindType type, Command command) {
        Objects.requireNonNull(gamepad, "gamepad cannot be null");
        Objects.requireNonNull(command, "command cannot be null");
        bindings.add(new Binding(gamepad, button, type, command));
        bindingGamepads.add(gamepad);
    }

    /**
     * Processes one loop iteration. Call this every OpMode loop.
     */
    public void run() {
        // 0. Poll bound gamepads and fire button bindings.
        for (GamepadEx gamepad : bindingGamepads) {
            gamepad.readButtons();
        }
        for (Binding binding : bindings) {
            switch (binding.type) {
                case PRESSED:
                    if (binding.gamepad.wasJustPressed(binding.button)) {
                        schedule(binding.command);
                    }
                    break;
                case HELD:
                    if (binding.gamepad.wasJustPressed(binding.button)) {
                        schedule(binding.command);
                    } else if (binding.gamepad.wasJustReleased(binding.button)) {
                        cancel(binding.command);
                    }
                    break;
                default:
                    break;
            }
        }

        // 1. Subsystem periodic work.
        for (Subsystem subsystem : registered) {
            subsystem.periodic();
        }

        // 2. Run scheduled commands; remove the finished ones.
        for (Iterator<Command> it = scheduled.iterator(); it.hasNext(); ) {
            Command command = it.next();
            command.execute();
            if (command.isFinished()) {
                command.end(false);
                it.remove();
            }
        }

        // 3. Fill idle subsystems with their default command.
        for (Subsystem subsystem : registered) {
            Command defaultCommand = defaultCommands.get(subsystem);
            if (defaultCommand != null && !isSubsystemBusy(subsystem)
                    && !scheduled.contains(defaultCommand)) {
                schedule(defaultCommand);
            }
        }
    }

    private boolean isSubsystemBusy(Subsystem subsystem) {
        for (Command command : scheduled) {
            if (command.getRequirements().contains(subsystem)) {
                return true;
            }
        }
        return false;
    }

    /** Cancels a specific command if scheduled, calling {@code end(true)}. */
    public void cancel(Command command) {
        if (scheduled.remove(command)) {
            command.end(true);
        }
    }

    /** Cancels every scheduled command (default commands will resume next {@link #run()}). */
    public void cancelAll() {
        for (Command command : scheduled) {
            command.end(true);
        }
        scheduled.clear();
    }

    /** @return true if the given command is currently scheduled. */
    public boolean isScheduled(Command command) {
        return scheduled.contains(command);
    }

    /** @return true if any command is scheduled. */
    public boolean isAnyRunning() {
        return !scheduled.isEmpty();
    }
}
