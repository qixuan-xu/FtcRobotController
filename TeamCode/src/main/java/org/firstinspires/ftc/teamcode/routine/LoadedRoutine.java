package org.firstinspires.ftc.teamcode.routine;

import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.command.SequentialCommandGroup;

/**
 * A routine file turned into a ready-to-schedule command, plus what the OpMode needs to show it.
 *
 * <p>The command is single-use: build a new {@code LoadedRoutine} for every run.
 */
public final class LoadedRoutine {
    /** Display name (the JSON {@code name}, or the file name if missing). */
    public final String name;

    /** Start pose in the project frame: inches, +X forward, +Y right, heading degrees CCW. */
    public final double startX;
    public final double startY;
    public final double startHeadingDeg;

    /** The whole routine: one child per top-level step, run in order. */
    public final SequentialCommandGroup command;

    /** One readable line per top-level step, e.g. "走到 (24, 0) 朝向 0°，超时 3s". */
    public final List<String> stepDescriptions;

    /** Start point followed by every "moveTo" target in order, as {x, y}, for drawing. */
    public final List<double[]> waypoints;

    LoadedRoutine(String name, double startX, double startY, double startHeadingDeg,
                  SequentialCommandGroup command, List<String> stepDescriptions,
                  List<double[]> waypoints) {
        this.name = name;
        this.startX = startX;
        this.startY = startY;
        this.startHeadingDeg = startHeadingDeg;
        this.command = command;
        this.stepDescriptions = Collections.unmodifiableList(stepDescriptions);
        this.waypoints = Collections.unmodifiableList(waypoints);
    }

    /** @return description of the top-level step running now, or "" before start / after the end. */
    public String currentStepDescription() {
        int index = command.getCurrentIndex();
        if (index < 0 || index >= stepDescriptions.size()) {
            return "";
        }
        return (index + 1) + ". " + stepDescriptions.get(index);
    }
}
