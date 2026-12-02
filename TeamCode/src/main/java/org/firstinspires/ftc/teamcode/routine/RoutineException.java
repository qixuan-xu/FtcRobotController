package org.firstinspires.ftc.teamcode.routine;

/**
 * A routine JSON file could not be turned into commands. The message is written for the drive
 * team (it is shown on the Driver Station during INIT), so it says which step is wrong and why.
 */
public class RoutineException extends Exception {
    public RoutineException(String message) {
        super(message);
    }

    public RoutineException(String message, Throwable cause) {
        super(message, cause);
    }
}
