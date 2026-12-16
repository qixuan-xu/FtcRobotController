package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

import org.firstinspires.ftc.teamcode.command.CommandScheduler;
import org.firstinspires.ftc.teamcode.input.GamepadEx;
import org.firstinspires.ftc.teamcode.routine.LoadedRoutine;
import org.firstinspires.ftc.teamcode.routine.RoutineActions;
import org.firstinspires.ftc.teamcode.routine.RoutineContext;
import org.firstinspires.ftc.teamcode.routine.RoutineException;
import org.firstinspires.ftc.teamcode.routine.RoutineFiles;
import org.firstinspires.ftc.teamcode.routine.RoutineLoader;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.sensor.RobotIMU;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.utils.DashboardField;

/**
 * 跑路线编辑器做出来的 JSON 路线（不用写 Java）。
 *
 * <p>用法：INIT 之后，在驱动站上用 gamepad1 的 <b>dpad ↑↓</b> 选路线，下面会列出这条路线的每一步；
 * 文件有错会直接显示哪一步错了。选好按 ▶。上次选的路线会被记住（直到 Robot Controller 重启）。
 *
 * <p>路线文件放在 {@code TeamCode/src/main/assets/routines/}（随部署一起装上），或者临时
 * {@code adb push xxx.json /sdcard/FIRST/routines/}（不用重新编译）。见 {@link RoutineFiles}。
 *
 * <p>想让某条路线在驱动站里单独占一个名字（比赛时不用选），写一个三行的子类：
 * <pre>
 *   &#64;Autonomous(name = "Red Left", group = "Auto")
 *   public class RedLeftAuto extends RoutineAuto {
 *       public RedLeftAuto() { super("red_left.json"); }
 *   }
 * </pre>
 */
@Autonomous(name = "Routine Auto（选路线）", group = "Auto")
public class RoutineAuto extends LinearOpMode {
    /** Remembered between runs so the drive team selects once per event. */
    private static String lastSelectedFile;

    private final String fixedFileName;

    public RoutineAuto() {
        this(null);
    }

    /** @param fixedFileName always run this file (no selection), e.g. "red_left.json" */
    protected RoutineAuto(String fixedFileName) {
        this.fixedFileName = fixedFileName;
    }

    /** The file chosen in INIT: its text, and either a parsed preview or the reason it failed. */
    private static final class Selection {
        RoutineFiles.Entry entry;
        String json;
        LoadedRoutine preview;
        String error;
    }

    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        Odometry odometry = new Odometry(hardwareMap);
        RobotIMU imu = new RobotIMU(hardwareMap);
        odometry.setIMU(imu);

        RoutineContext context = new RoutineContext(drive, odometry);
        RoutineActions.register(context, hardwareMap);

        DashboardField field = new DashboardField();
        GamepadEx pad = new GamepadEx(gamepad1);
        List<RoutineFiles.Entry> entries = RoutineFiles.list(hardwareMap.appContext);

        String wanted = fixedFileName != null ? fixedFileName : lastSelectedFile;
        int selected = indexOf(entries, wanted);
        if (selected < 0 && fixedFileName == null && !entries.isEmpty()) {
            selected = 0;
        }

        // ---------- INIT: choose a routine and check it ----------
        Selection selection = null;
        int loadedIndex = Integer.MIN_VALUE;
        while (opModeInInit()) {
            pad.readButtons();
            if (fixedFileName == null && !entries.isEmpty()) {
                if (pad.wasJustPressed(GamepadEx.Button.DPAD_DOWN)) {
                    selected = (selected + 1) % entries.size();
                } else if (pad.wasJustPressed(GamepadEx.Button.DPAD_UP)) {
                    selected = (selected - 1 + entries.size()) % entries.size();
                }
            }
            if (selected != loadedIndex) {
                selection = prepare(entries, selected, context);
                loadedIndex = selected;
                if (selection.entry != null && fixedFileName == null) {
                    lastSelectedFile = selection.entry.fileName;
                }
            }

            showInit(entries, selected, selection);
            if (selection.preview != null) {
                LoadedRoutine p = selection.preview;
                field.drawRoute(p.startX, p.startY, Math.toRadians(p.startHeadingDeg), p.waypoints);
            }
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) {
            return;
        }

        // ---------- START: build a fresh copy (commands are single-use) ----------
        LoadedRoutine routine = null;
        String startError = selection == null ? "没有选中路线" : selection.error;
        if (startError == null) {
            try {
                routine = RoutineLoader.load(selection.json, selection.entry.fileName, context);
            } catch (RoutineException e) {
                startError = e.getMessage();
            }
        }
        if (routine == null) {
            while (opModeIsActive()) {
                telemetry.addLine("⚠ 没有运行任何路线：" + startError);
                telemetry.update();
                sleep(50);
            }
            return;
        }

        imu.reset();
        odometry.setPosition(routine.startX, routine.startY,
                Math.toRadians(routine.startHeadingDeg));

        CommandScheduler scheduler = new CommandScheduler();
        scheduler.register(odometry);
        for (Subsystem subsystem : context.getSubsystems()) {
            scheduler.register(subsystem);
        }
        scheduler.schedule(routine.command);

        ElapsedTime timer = new ElapsedTime();
        double finishedAt = -1;
        // Keep the scheduler running after the routine ends so mechanisms keep holding position
        // (their periodic() PID) until the match period is over.
        while (opModeIsActive()) {
            scheduler.run();
            boolean running = scheduler.isScheduled(routine.command);
            if (!running && finishedAt < 0) {
                finishedAt = timer.seconds();
                drive.stop();
            }

            field.drawRoute(odometry.getX(), odometry.getY(), odometry.getHeading(),
                    routine.waypoints);
            telemetry.addData("路线", routine.name);
            if (running) {
                telemetry.addData("用时", "%.1f s", timer.seconds());
            } else {
                telemetry.addData("结果", "%s，%.1f s", routine.command.getResult(), finishedAt);
            }
            telemetry.addData("位置", "x %.1f  y %.1f  朝向 %.1f°",
                    odometry.getX(), odometry.getY(), odometry.getHeadingDegrees());
            // 步骤说明长短不一，放在最后一行，换行也顶不到别的内容
            telemetry.addData("正在执行", running ? routine.currentStepDescription() : "--");
            telemetry.update();
        }

        scheduler.cancelAll();
        drive.stop();
    }

    private Selection prepare(List<RoutineFiles.Entry> entries, int index, RoutineContext context) {
        Selection selection = new Selection();
        if (index < 0 || index >= entries.size()) {
            selection.error = fixedFileName != null
                    ? "找不到路线文件 " + fixedFileName
                    : "没有找到任何路线文件";
            return selection;
        }
        selection.entry = entries.get(index);
        try {
            selection.json = RoutineFiles.read(hardwareMap.appContext, selection.entry);
            selection.preview = RoutineLoader.load(selection.json, selection.entry.fileName,
                    context);
        } catch (RoutineException e) {
            selection.error = e.getMessage();
        } catch (Exception e) {
            selection.error = "读文件失败：" + e;
        }
        return selection;
    }

    private void showInit(List<RoutineFiles.Entry> entries, int selected, Selection selection) {
        if (entries.isEmpty()) {
            telemetry.addLine("没有找到路线文件。");
            telemetry.addLine("把编辑器导出的 .json 放进 TeamCode/src/main/assets/routines/ 再部署，");
            telemetry.addLine("或者 adb push 到 " + RoutineFiles.robotDirectory() + "/");
            return;
        }

        if (fixedFileName == null) {
            telemetry.addLine("dpad ↑↓ 选路线，选好按 ▶");
            for (int i = 0; i < entries.size(); i++) {
                telemetry.addLine((i == selected ? "▶ " : "    ") + entries.get(i).fileName);
            }
            telemetry.addLine("");
        }

        if (selection == null) {
            return;
        }
        if (selection.entry != null) {
            telemetry.addData("来源", selection.entry.sourceLabel());
        }
        if (selection.error != null) {
            telemetry.addLine("⚠ 这条路线有错，不能运行：");
            telemetry.addLine(selection.error);
            return;
        }

        LoadedRoutine p = selection.preview;
        telemetry.addData("名称", p.name);
        telemetry.addData("起点", "(%s, %s) 朝向 %s°",
                fmt(p.startX), fmt(p.startY), fmt(p.startHeadingDeg));
        telemetry.addLine("把机器人摆到起点、朝向对准后再按 ▶");
        for (int i = 0; i < p.stepDescriptions.size(); i++) {
            telemetry.addLine((i + 1) + ". " + p.stepDescriptions.get(i));
        }
    }

    private static int indexOf(List<RoutineFiles.Entry> entries, String fileName) {
        if (fileName == null) {
            return -1;
        }
        for (int i = 0; i < entries.size(); i++) {
            if (entries.get(i).fileName.equals(fileName)) {
                return i;
            }
        }
        return -1;
    }

    private static String fmt(double value) {
        return value == Math.rint(value) ? String.valueOf((long) value)
                : String.format(java.util.Locale.US, "%.1f", value);
    }
}
