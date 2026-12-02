package org.firstinspires.ftc.teamcode.routine;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.FileInputStream;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.CommandScheduler;
import org.firstinspires.ftc.teamcode.command.InstantCommand;
import org.firstinspires.ftc.teamcode.control.TeleOpController;
import org.firstinspires.ftc.teamcode.sensor.Encoder;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.junit.Test;

public class RoutineLoaderTest {
    private static final double EPSILON = 1e-9;

    private final DriveSubsystem drive = new DriveSubsystem(new TeleOpController(0.0, 1.0));
    private final Odometry odometry = new Odometry(
            new Encoder(() -> 0, 1.0), new Encoder(() -> 0, 1.0), new Encoder(() -> 0, 1.0));
    private final RoutineContext context = new RoutineContext(drive, odometry);

    @Test
    public void shippedExampleFileLoads() throws Exception {
        String json;
        // Local unit tests run with the TeamCode module as the working directory.
        try (InputStream in = new FileInputStream("src/main/assets/routines/example_square.json")) {
            json = RoutineFiles.readUtf8(in);
        }

        LoadedRoutine routine = RoutineLoader.load(json, "example_square.json", context);

        assertEquals("示例：走方形", routine.name);
        assertEquals(0.0, routine.startX, EPSILON);
        assertEquals(7, routine.stepDescriptions.size());
        assertEquals("走到 (24, 0) 朝向 0°，超时 3s", routine.stepDescriptions.get(0));
        assertEquals("等待 0.3s", routine.stepDescriptions.get(1));
        assertEquals(5, routine.waypoints.size()); // start + four corners of the square
        assertTrue(routine.command.getRequirements().contains(drive));
    }

    @Test
    public void startPoseAndNameFallBackToDefaults() throws Exception {
        LoadedRoutine routine = load("{\"steps\":[{\"type\":\"wait\",\"seconds\":1}]}");

        assertEquals("test.json", routine.name);
        assertEquals(0.0, routine.startX, EPSILON);
        assertEquals(0.0, routine.startY, EPSILON);
        assertEquals(0.0, routine.startHeadingDeg, EPSILON);
    }

    @Test
    public void missingOrNullHeadingKeepsCurrentHeading() throws Exception {
        LoadedRoutine routine = load(routine(
                "{\"type\":\"moveTo\",\"x\":1,\"y\":2}",
                "{\"type\":\"moveTo\",\"x\":3,\"y\":4,\"heading\":null,\"timeout\":0}"));

        assertEquals("走到 (1, 2) 朝向不变，不限时", routine.stepDescriptions.get(0));
        assertEquals("走到 (3, 4) 朝向不变，不限时", routine.stepDescriptions.get(1));
    }

    @Test
    public void numericHeadingsAreNormalizedAndNeverMeanKeepHeading() throws Exception {
        // -999 is MoveToPositionCommand's internal "keep heading" marker; as a number it is 81°.
        LoadedRoutine routine = load(routine(
                "{\"type\":\"moveTo\",\"x\":0,\"y\":0,\"heading\":-999}",
                "{\"type\":\"moveTo\",\"x\":0,\"y\":0,\"heading\":270}"));

        assertEquals("走到 (0, 0) 朝向 81°，不限时", routine.stepDescriptions.get(0));
        assertEquals("走到 (0, 0) 朝向 -90°，不限时", routine.stepDescriptions.get(1));
    }

    @Test
    public void unknownActionNamesTheStepAndListsRegisteredActions() {
        context.addAction("clawOpen", () -> new InstantCommand(null));

        String message = loadError(routine(
                "{\"type\":\"wait\",\"seconds\":0}",
                "{\"type\":\"action\",\"name\":\"clawClose\"}"));

        assertTrue(message, message.contains("第 2 步"));
        assertTrue(message, message.contains("clawClose"));
        assertTrue(message, message.contains("clawOpen"));
    }

    @Test
    public void everyActionOccurrenceGetsItsOwnCommand() throws Exception {
        List<Command> created = new ArrayList<>();
        context.addAction("beep", () -> {
            Command command = new InstantCommand(null);
            created.add(command);
            return command;
        });

        load(routine("{\"type\":\"action\",\"name\":\"beep\"}",
                "{\"type\":\"action\",\"name\":\"beep\"}"));

        assertEquals(2, created.size());
        assertNotSame(created.get(0), created.get(1));
    }

    @Test
    public void parallelGroupCannotDriveToTwoPlacesAtOnce() {
        String message = loadError(routine(
                "{\"type\":\"wait\",\"seconds\":0}",
                "{\"type\":\"parallel\",\"mode\":\"all\",\"steps\":["
                        + "{\"type\":\"moveTo\",\"x\":1,\"y\":0},"
                        + "{\"type\":\"moveTo\",\"x\":2,\"y\":0}]}"));

        assertTrue(message, message.contains("第 2 步"));
        assertTrue(message, message.contains("同一个机构"));
    }

    @Test
    public void raceGroupWithTimeoutBuilds() throws Exception {
        LoadedRoutine routine = load(routine(
                "{\"type\":\"parallel\",\"mode\":\"race\",\"steps\":["
                        + "{\"type\":\"moveTo\",\"x\":48,\"y\":0,\"heading\":0},"
                        + "{\"type\":\"wait\",\"seconds\":2}]}"));

        assertTrue(routine.stepDescriptions.get(0).startsWith("同时执行，任一完成就停"));
        assertEquals(2, routine.waypoints.size());
    }

    @Test
    public void nestedErrorsSayWhichChildIsWrong() {
        String message = loadError(routine(
                "{\"type\":\"parallel\",\"steps\":[{\"type\":\"wait\"}]}"));

        assertTrue(message, message.contains("第 1 步里的第 1 个"));
        assertTrue(message, message.contains("seconds"));
    }

    @Test
    public void badFilesAreRejectedWithReadableMessages() {
        assertTrue(loadError("not json").contains("不是合法的 JSON"));
        assertTrue(loadError("{}").contains("缺少 steps"));
        assertTrue(loadError("{\"steps\":[]}").contains("一个步骤都没有"));
        assertTrue(loadError("{\"version\":2,\"steps\":[]}").contains("v2"));
        assertTrue(loadError("{\"format\":\"other\",\"steps\":[]}").contains("不是路线文件"));
        assertTrue(loadError(routine("{\"type\":\"jump\"}")).contains("jump"));
        assertTrue(loadError(routine("{\"type\":\"wait\",\"seconds\":-1}")).contains("负数"));
        assertTrue(loadError(routine("{\"type\":\"moveTo\",\"x\":\"far\",\"y\":0}"))
                .contains("x 必须是数字"));
        assertTrue(loadError(routine("{\"type\":\"parallel\",\"mode\":\"any\",\"steps\":[]}"))
                .contains("all 或 race"));
    }

    @Test
    public void passPointIsDescribedAndAllowedBeforeAnotherMove() throws Exception {
        LoadedRoutine routine = load(routine(
                "{\"type\":\"moveTo\",\"x\":24,\"y\":0,\"heading\":0,\"timeout\":2,\"pass\":true}",
                "{\"type\":\"moveTo\",\"x\":24,\"y\":24,\"heading\":0,\"timeout\":2}"));

        assertEquals("途经 (24, 0) 朝向 0°，超时 2s，不停车", routine.stepDescriptions.get(0));
        assertTrue(routine.stepDescriptions.get(1).startsWith("走到"));
    }

    @Test
    public void passPointMustBeFollowedByAMove() {
        String pass = "{\"type\":\"moveTo\",\"x\":24,\"y\":0,\"pass\":true}";

        String atEnd = loadError(routine("{\"type\":\"wait\",\"seconds\":0}", pass));
        assertTrue(atEnd, atEnd.contains("第 2 步") && atEnd.contains("紧跟一个“走到”"));

        String beforeWait = loadError(routine(pass, "{\"type\":\"wait\",\"seconds\":1}",
                "{\"type\":\"moveTo\",\"x\":0,\"y\":0}"));
        assertTrue(beforeWait, beforeWait.contains("第 1 步"));
    }

    @Test
    public void passPointIsNotAllowedInsideAParallelGroup() {
        String message = loadError(routine(
                "{\"type\":\"parallel\",\"mode\":\"race\",\"steps\":["
                        + "{\"type\":\"moveTo\",\"x\":24,\"y\":0,\"pass\":true},"
                        + "{\"type\":\"wait\",\"seconds\":2}]}",
                "{\"type\":\"moveTo\",\"x\":0,\"y\":0}"));

        assertTrue(message, message.contains("第 1 步里的第 1 个"));
        assertTrue(message, message.contains("同时执行"));
    }

    @Test
    public void builtRoutineRunsToTheEndInTheScheduler() throws Exception {
        int[] fired = {0};
        context.addAction("count", () -> new InstantCommand(() -> fired[0]++));
        LoadedRoutine routine = load(routine(
                "{\"type\":\"action\",\"name\":\"count\"}",
                "{\"type\":\"wait\",\"seconds\":0}",
                "{\"type\":\"action\",\"name\":\"count\"}"));
        CommandScheduler scheduler = new CommandScheduler();

        scheduler.schedule(routine.command);
        assertEquals("1. 动作 count", routine.currentStepDescription());
        for (int i = 0; i < 10 && scheduler.isScheduled(routine.command); i++) {
            scheduler.run();
        }

        assertFalse(scheduler.isScheduled(routine.command));
        assertEquals(2, fired[0]);
        assertEquals("", routine.currentStepDescription());
    }

    @Test
    public void numbersAreFormattedForTheDriverStation() {
        assertEquals("24", RoutineLoader.fmt(24.0));
        assertEquals("-3", RoutineLoader.fmt(-3.0));
        assertEquals("0.25", RoutineLoader.fmt(0.25));
        assertEquals("0.5", RoutineLoader.fmt(0.5));
        assertEquals("2", RoutineLoader.fmt(2.001));
    }

    private LoadedRoutine load(String json) throws RoutineException {
        return RoutineLoader.load(json, "test.json", context);
    }

    private String loadError(String json) {
        try {
            load(json);
        } catch (RoutineException expected) {
            return expected.getMessage();
        }
        fail("expected the routine to be rejected: " + json);
        return null;
    }

    private static String routine(String... steps) {
        return "{\"format\":\"ftc-routine\",\"version\":1,\"steps\":["
                + String.join(",", steps) + "]}";
    }
}
