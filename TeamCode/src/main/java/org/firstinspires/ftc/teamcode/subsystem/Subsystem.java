package org.firstinspires.ftc.teamcode.subsystem;

/**
 * A robot subsystem — a self-contained piece of hardware (the drivetrain, an arm, an intake…)
 * that commands act on.
 *
 * <p>The {@link org.firstinspires.ftc.teamcode.command.CommandScheduler} treats subsystems as
 * the unit of exclusive ownership: only one command may "require" a given subsystem at a time.
 * Scheduling a new command that requires a busy subsystem interrupts the old one. This is what
 * lets the drivetrain and a mechanism run their own commands concurrently without fighting.
 *
 * <p>{@link #periodic()} is called once per scheduler loop regardless of which command (if any)
 * owns the subsystem — use it for continuous control (e.g. holding a PID setpoint) or telemetry.
 *
 * <p>When the 2026-27 game is revealed, each new mechanism becomes a {@code Subsystem}
 * (see {@code subsystem/ExampleSubsystem.java} for the template).
 */
public interface Subsystem {

    /** Called once every {@code CommandScheduler.run()}. Default no-op. */
    default void periodic() {
    }
}
