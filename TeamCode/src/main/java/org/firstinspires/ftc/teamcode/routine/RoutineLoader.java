package org.firstinspires.ftc.teamcode.routine;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.MoveToPositionCommand;
import org.firstinspires.ftc.teamcode.command.ParallelCommandGroup;
import org.firstinspires.ftc.teamcode.command.ParallelRaceGroup;
import org.firstinspires.ftc.teamcode.command.SequentialCommandGroup;
import org.firstinspires.ftc.teamcode.command.WaitCommand;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

/**
 * Turns a routine JSON file (made with {@code tools/route-editor/index.html}) into commands.
 *
 * <p>File format, version 1. Units: inches and degrees; frame: +X forward, +Y right, heading
 * counter-clockwise (the same frame as {@link org.firstinspires.ftc.teamcode.sensor.Odometry}).
 * <pre>
 * {
 *   "format": "ftc-routine", "version": 1,
 *   "name": "Red left",
 *   "start": { "x": -63, "y": 0, "heading": 0 },
 *   "steps": [
 *     { "type": "moveTo", "x": 0, "y": 24, "pass": true },                   // pass-through point...
 *     { "type": "moveTo", "x": -24, "y": 0, "heading": 90, "timeout": 3 },  // ...then a moveTo; heading null = keep
 *     { "type": "wait", "seconds": 0.5 },
 *     { "type": "action", "name": "clawOpen" },                              // see RoutineActions
 *     { "type": "parallel", "mode": "all",  "steps": [ ... ] },              // all must finish
 *     { "type": "parallel", "mode": "race", "steps": [ ... ] }               // first one wins
 *   ]
 * }
 * </pre>
 * Unknown keys (the editor's {@code id}, {@code note}…) are ignored. {@code timeout} is seconds;
 * missing or 0 means no timeout.
 *
 * <p>{@code "pass": true} makes a top-level moveTo a pass-through point (full speed, hand over to
 * the next step within {@code Constants.PASS_RADIUS}, motors keep running). Because the motors
 * keep running, the next top-level step must be another moveTo; a pass point at the end of the
 * route, before a wait/action, or inside a parallel group is rejected. Older robot code that does
 * not know {@code pass} simply stops at the point, so the format stays version 1.
 */
public final class RoutineLoader {
    public static final String FORMAT = "ftc-routine";
    public static final int VERSION = 1;

    private static final double KEEP_HEADING = MoveToPositionCommand.KEEP_HEADING;

    private RoutineLoader() {
    }

    /**
     * @param json       the file contents
     * @param sourceName file name, used as the routine name if the JSON has none
     * @param context    drive, odometry and the registered actions
     * @throws RoutineException with a message that says which step is wrong
     */
    public static LoadedRoutine load(String json, String sourceName, RoutineContext context)
            throws RoutineException {
        JSONObject root;
        try {
            root = new JSONObject(json);
        } catch (JSONException e) {
            throw new RoutineException("不是合法的 JSON 文件：" + e.getMessage(), e);
        }

        String format = root.optString("format", FORMAT);
        if (!FORMAT.equals(format)) {
            throw new RoutineException("不是路线文件（format 应为 \"" + FORMAT + "\"，实际是 \""
                    + format + "\"）");
        }
        int version = root.optInt("version", VERSION);
        if (version > VERSION) {
            throw new RoutineException("路线文件是 v" + version + " 格式，程序只认识到 v" + VERSION
                    + "：请更新机器人代码，或用同版本的编辑器重新导出");
        }

        String name = root.optString("name", "").trim();
        if (name.isEmpty()) {
            name = sourceName;
        }

        double startX = 0.0;
        double startY = 0.0;
        double startHeading = 0.0;
        JSONObject start = root.optJSONObject("start");
        if (start != null) {
            startX = optNumber(start, "x", 0.0, "起点");
            startY = optNumber(start, "y", 0.0, "起点");
            startHeading = optNumber(start, "heading", 0.0, "起点");
        }

        JSONArray steps = root.optJSONArray("steps");
        if (steps == null) {
            throw new RoutineException("缺少 steps（步骤列表）");
        }
        if (steps.length() == 0) {
            throw new RoutineException("路线里一个步骤都没有");
        }

        Builder builder = new Builder(context);
        builder.waypoints.add(new double[]{startX, startY});
        List<String> descriptions = new ArrayList<>();
        SequentialCommandGroup sequence =
                new SequentialCommandGroup(SequentialCommandGroup.TimeoutPolicy.CONTINUE);
        for (int i = 0; i < steps.length(); i++) {
            String path = "第 " + (i + 1) + " 步";
            JSONObject step = steps.optJSONObject(i);
            if (step == null) {
                throw new RoutineException(path + "不是一个对象");
            }
            if (isPassPoint(step)) {
                JSONObject next = steps.optJSONObject(i + 1);
                if (next == null || !"moveTo".equals(next.optString("type", ""))) {
                    throw new RoutineException(path + "：途经点（不停车）后面必须紧跟一个“走到”，"
                            + "否则机器人会一直开下去。把它改成普通的停车点，或在后面加一个“走到”");
                }
            }
            Built built = builder.build(step, path);
            sequence.addCommands(built.command);
            descriptions.add(built.description);
        }

        return new LoadedRoutine(name, startX, startY, startHeading, sequence, descriptions,
                builder.waypoints);
    }

    /** A step's command and its one-line description. */
    private static final class Built {
        final Command command;
        final String description;

        Built(Command command, String description) {
            this.command = command;
            this.description = description;
        }
    }

    private static final class Builder {
        private final RoutineContext context;
        final List<double[]> waypoints = new ArrayList<>();

        Builder(RoutineContext context) {
            this.context = context;
        }

        Built build(JSONObject step, String path) throws RoutineException {
            String type = step.optString("type", "");
            switch (type) {
                case "moveTo":
                    return moveTo(step, path);
                case "wait":
                    return waitStep(step, path);
                case "action":
                    return action(step, path);
                case "parallel":
                    return parallel(step, path);
                default:
                    throw new RoutineException(path + "：不认识的步骤类型 \"" + type
                            + "\"（只支持 moveTo / wait / action / parallel）");
            }
        }

        private Built moveTo(JSONObject step, String path) throws RoutineException {
            double x = requireNumber(step, "x", path);
            double y = requireNumber(step, "y", path);
            boolean keepHeading = !step.has("heading") || step.isNull("heading");
            // Normalize so no numeric heading (e.g. -999 = 81°) can collide with KEEP_HEADING.
            double heading = keepHeading ? KEEP_HEADING
                    : MathUtils.normalizeAngle(requireNumber(step, "heading", path));
            double timeout = optNumber(step, "timeout", 0.0, path);
            if (timeout < 0.0) {
                throw new RoutineException(path + "：timeout 不能是负数");
            }
            boolean pass = isPassPoint(step);
            waypoints.add(new double[]{x, y});

            MoveToPositionCommand command = new MoveToPositionCommand(context.getDrive(),
                    context.getOdometry(), x, y, heading, Math.round(timeout * 1000.0));
            if (pass) {
                command.passThrough(Constants.PASS_RADIUS);
            }
            String description = (pass ? "途经 (" : "走到 (") + fmt(x) + ", " + fmt(y) + ")"
                    + (keepHeading ? " 朝向不变" : " 朝向 " + fmt(heading) + "°")
                    + (timeout > 0.0 ? "，超时 " + fmt(timeout) + "s" : "，不限时")
                    + (pass ? "，不停车" : "");
            return new Built(command, description);
        }

        private Built waitStep(JSONObject step, String path) throws RoutineException {
            double seconds = requireNumber(step, "seconds", path);
            if (seconds < 0.0) {
                throw new RoutineException(path + "：等待时间不能是负数");
            }
            return new Built(new WaitCommand(seconds), "等待 " + fmt(seconds) + "s");
        }

        private Built action(JSONObject step, String path) throws RoutineException {
            String name = step.optString("name", "").trim();
            if (name.isEmpty()) {
                throw new RoutineException(path + "：动作没有填名字");
            }
            Supplier<Command> factory = context.getAction(name);
            if (factory == null) {
                throw new RoutineException(path + "：程序里没有叫 \"" + name + "\" 的动作。"
                        + "已登记的动作：" + (context.getActionNames().isEmpty()
                        ? "（还没有，去 RoutineActions.java 里登记）"
                        : join(", ", context.getActionNames())));
            }
            Command command;
            try {
                command = factory.get();
            } catch (RuntimeException e) {
                throw new RoutineException(path + "：创建动作 \"" + name + "\" 时出错：" + e, e);
            }
            if (command == null) {
                throw new RoutineException(path + "：动作 \"" + name + "\" 的工厂返回了 null");
            }
            return new Built(command, "动作 " + name);
        }

        private Built parallel(JSONObject step, String path) throws RoutineException {
            String mode = step.optString("mode", "all");
            if (!mode.equals("all") && !mode.equals("race")) {
                throw new RoutineException(path + "：并行组的 mode 只能是 all 或 race，实际是 \""
                        + mode + "\"");
            }
            JSONArray children = step.optJSONArray("steps");
            if (children == null || children.length() == 0) {
                throw new RoutineException(path + "：并行组是空的");
            }

            List<Command> commands = new ArrayList<>();
            List<String> descriptions = new ArrayList<>();
            for (int i = 0; i < children.length(); i++) {
                String childPath = path + "里的第 " + (i + 1) + " 个";
                JSONObject child = children.optJSONObject(i);
                if (child == null) {
                    throw new RoutineException(childPath + "不是一个对象");
                }
                if (isPassPoint(child)) {
                    throw new RoutineException(childPath + "：途经点（不停车）不能放在“同时执行”组里");
                }
                Built built = build(child, childPath);
                commands.add(built.command);
                descriptions.add(built.description);
            }

            Command group;
            try {
                Command[] array = commands.toArray(new Command[0]);
                group = mode.equals("race") ? new ParallelRaceGroup(array)
                        : new ParallelCommandGroup(array);
            } catch (IllegalArgumentException e) {
                throw new RoutineException(path + "：并行组里有两个步骤要用同一个机构"
                        + "（比如两个“走到”都要用底盘），它们不能同时执行", e);
            }
            String label = mode.equals("race") ? "同时执行，任一完成就停" : "同时执行，全部完成才继续";
            return new Built(group, label + "：[" + join("；", descriptions) + "]");
        }
    }

    private static boolean isPassPoint(JSONObject step) {
        return "moveTo".equals(step.optString("type", "")) && step.optBoolean("pass", false);
    }

    private static double requireNumber(JSONObject object, String key, String path)
            throws RoutineException {
        if (!object.has(key) || object.isNull(key)) {
            throw new RoutineException(path + "：缺少 " + key);
        }
        return number(object, key, path);
    }

    private static double optNumber(JSONObject object, String key, double fallback, String path)
            throws RoutineException {
        if (!object.has(key) || object.isNull(key)) {
            return fallback;
        }
        return number(object, key, path);
    }

    private static double number(JSONObject object, String key, String path)
            throws RoutineException {
        double value;
        try {
            value = object.getDouble(key);
        } catch (JSONException e) {
            throw new RoutineException(path + "：" + key + " 必须是数字", e);
        }
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            throw new RoutineException(path + "：" + key + " 必须是有限的数字");
        }
        return value;
    }

    /** 24.0 → "24", 0.25 → "0.25". */
    static String fmt(double value) {
        if (value == Math.rint(value) && Math.abs(value) < 1e9) {
            return String.valueOf((long) value);
        }
        return String.format(Locale.US, "%.2f", value).replaceAll("\\.?0+$", "");
    }

    /** String.join is API 26+, but the Control Hub runs Android 7 (API 25). */
    private static String join(String separator, Iterable<String> parts) {
        StringBuilder builder = new StringBuilder();
        for (String part : parts) {
            if (builder.length() > 0) {
                builder.append(separator);
            }
            builder.append(part);
        }
        return builder.toString();
    }
}
