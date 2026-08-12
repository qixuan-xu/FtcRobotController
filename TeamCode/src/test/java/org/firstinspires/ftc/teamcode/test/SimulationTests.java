package org.firstinspires.ftc.teamcode.test;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import org.firstinspires.ftc.teamcode.control.PID;
import org.firstinspires.ftc.teamcode.hardware.DriveMath;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

/**
 * 无界面（headless）机器人模拟测试，按分类组织。
 *
 * <p>用真实的 {@link DriveMath}（麦轮解算 + 坐标旋转）和 {@link PID} 跑各种驾驶场景，
 * 断言机器人按预期运动。纯 Java、确定性（固定 dt，不依赖真实时间），能进编译。
 *
 * <p>由 Gradle/JUnit 自动调用；也可直接用 main() 按分类运行：
 * <ul>
 *   <li>{@code java ... SimulationTests}        → 跑全部分类</li>
 *   <li>{@code java ... SimulationTests 走到点}  → 只跑某一个分类</li>
 * </ul>
 *
 * <p>分类：麦轮解算 / 场地相对 / 运动模拟 / 走到点。
 */
public class SimulationTests {

    private static final double EPS = 1e-6;
    private static final double SPEED = 30.0;      // 满功率约 30 inch/s（仿真用）
    private static final double TURN_RATE = 3.0;   // 满转向约 3 rad/s（仿真用）

    public static void main(String[] args) {
        CASES.clear();
        register();
        String only = args.length > 0 ? args[0] : null;

        Map<String, int[]> tally = new LinkedHashMap<>(); // 分类 -> [通过, 失败]
        int pass = 0, fail = 0;
        for (Case c : CASES) {
            if (only != null && !c.category.equals(only)) {
                continue;
            }
            tally.putIfAbsent(c.category, new int[2]);
            try {
                c.check.run();
                tally.get(c.category)[0]++;
                pass++;
                System.out.println("[PASS][" + c.category + "] " + c.name);
            } catch (AssertionError e) {
                tally.get(c.category)[1]++;
                fail++;
                System.out.println("[FAIL][" + c.category + "] " + c.name + "  ->  " + e.getMessage());
            }
        }

        if (only != null && tally.isEmpty()) {
            System.out.println("没有分类: " + only + "。可用分类: " + categories());
            return;
        }

        System.out.println("\n== 分类汇总 ==");
        for (Map.Entry<String, int[]> e : tally.entrySet()) {
            int[] t = e.getValue();
            System.out.println(e.getKey() + ": " + t[0] + "/" + (t[0] + t[1]));
        }
        System.out.println((fail == 0 ? "全部通过 ✅" : "有失败 ❌") + "  (" + pass + "/" + (pass + fail) + ")");
        if (fail > 0) {
            throw new AssertionError(fail + " simulation test(s) failed");
        }
    }

    // ---- 各分类的测试 ----

    private static void register() {
        // 分类 1：麦轮解算（DriveMath.mecanum 的轮功率组合）
        test("麦轮解算", "前进 → 四轮同号正转", () -> {
            double[] w = DriveMath.mecanum(0.5, 0.0, 0.0);
            for (double p : w) {
                assertTrue(p > 0.0, "前进时每个轮子都应正功率, 实际 " + p);
            }
        });
        test("麦轮解算", "横移 → 对角线轮子反号", () -> {
            double[] w = DriveMath.mecanum(0.0, 0.5, 0.0); // [FL, FR, RL, RR]
            assertTrue(w[0] > 0 && w[3] > 0, "横移: FL、RR 应同向");
            assertTrue(w[1] < 0 && w[2] < 0, "横移: FR、RL 应反向");
        });
        test("麦轮解算", "原地转 → 左右两侧反号", () -> {
            double[] w = DriveMath.mecanum(0.0, 0.0, 0.5);
            assertTrue(w[0] < 0 && w[2] < 0, "CCW 转向: 左侧(FL,RL)应后退");
            assertTrue(w[1] > 0 && w[3] > 0, "CCW 转向: 右侧(FR,RR)应前进");
        });
        test("麦轮解算", "归一化 → 任何输入都不超 ±1", () -> {
            double[] w = DriveMath.mecanum(1.0, 1.0, 1.0); // 原始 FL=3，需归一化
            double max = 0;
            for (double p : w) {
                assertTrue(Math.abs(p) <= 1.0 + EPS, "轮功率超界: " + p);
                max = Math.max(max, Math.abs(p));
            }
            assertClose(1.0, max, "最大轮功率应恰好被缩放到 1.0");
        });

        // 分类 2：场地相对（DriveMath.rotateToRobotFrame）
        test("场地相对", "航向 0° → 输入不变", () -> {
            double[] r = DriveMath.rotateToRobotFrame(1.0, 0.0, 0.0);
            assertClose(1.0, r[0], "0° 时 forward 不变");
            assertClose(0.0, r[1], "0° 时 strafe 不变");
        });
        test("场地相对", "航向 90° → 场地前进变成机器人横移", () -> {
            double[] r = DriveMath.rotateToRobotFrame(1.0, 0.0, Math.toRadians(90));
            assertClose(0.0, r[0], "转 90° 后机器人 forward 应≈0");
            assertClose(1.0, r[1], "转 90° 后应变成机器人向右 strafe");
        });
        test("场地相对", "旋转保持向量模长", () -> {
            double[] r = DriveMath.rotateToRobotFrame(0.6, -0.8, Math.toRadians(37));
            double mag = Math.hypot(r[0], r[1]);
            assertClose(1.0, mag, "旋转不改变速度大小, 实际模长 " + mag);
        });

        // 分类 3：运动模拟（机器人在场地上怎么动）
        test("运动模拟", "前进 → 沿车头方向 (+X)", () -> {
            Sim s = new Sim();
            driveRobot(s, 1.0, 0.0, 0.0, 1.0);
            assertTrue(s.x > 5.0, "前进 1 秒 x 应明显增大, 实际 " + s.x);
            assertTrue(Math.abs(s.y) < 0.5, "前进不应侧移, 实际 y=" + s.y);
        });
        test("运动模拟", "横移 → 侧向移动 (+Y)", () -> {
            Sim s = new Sim();
            driveRobot(s, 0.0, 1.0, 0.0, 1.0);
            assertTrue(s.y > 5.0, "横移 1 秒 y 应明显增大, 实际 " + s.y);
            assertTrue(Math.abs(s.x) < 0.5, "横移不应前后移, 实际 x=" + s.x);
        });
        test("运动模拟", "转向 → 航向改变", () -> {
            Sim s = new Sim();
            driveRobot(s, 0.0, 0.0, 0.5, 0.5);
            assertTrue(Math.abs(s.h) > 0.1, "转向应改变 heading, 实际 " + s.h);
        });
        test("运动模拟", "机器人坐标: 转头后前进改变场地方向", () -> {
            Sim s = new Sim();
            s.h = Math.toRadians(90); // 逆时针 90°，车头朝场地 -Y
            driveRobot(s, 1.0, 0.0, 0.0, 1.0);
            assertTrue(s.y < -5.0 && Math.abs(s.x) < 0.5, "机器人坐标前进应沿车头(-Y), 实际 x=" + s.x + " y=" + s.y);
        });
        test("运动模拟", "场地坐标: 转头后前进仍朝场地前方 (+X)", () -> {
            Sim s = new Sim();
            s.h = Math.toRadians(90);
            driveField(s, 1.0, 0.0, 0.0, 1.0);
            assertTrue(s.x > 5.0, "场地坐标前进应始终朝场地 +X, 实际 x=" + s.x);
        });

        // 分类 4：走到点（PID + 坐标旋转闭环收敛，等价于 MoveToPosition 的逻辑）
        test("走到点", "原点 → (20, 0)", () -> {
            double[] p = driveToPoint(20, 0, 0);
            assertReached(p, 20, 0);
        });
        test("走到点", "斜向 → (15, 15)", () -> {
            double[] p = driveToPoint(15, 15, 0);
            assertReached(p, 15, 15);
        });
        test("走到点", "车头先转 90° 仍能到 (20, 0)", () -> {
            double[] p = driveToPoint(20, 0, Math.toRadians(90));
            assertReached(p, 20, 0); // 证明回路里的场地→机器人坐标旋转是对的
        });
    }

    // ---- 仿真核心 ----

    /** 简单运动学模型：+X 前、+Y 右、heading 逆时针为正（与 Odometry 约定一致）。 */
    private static final class Sim {
        double x, y, h;
    }

    /** 机器人坐标系驱动：forward 沿车头、strafe 向右。 */
    private static void driveRobot(Sim s, double forward, double strafe, double turn, double seconds) {
        double dt = 0.02;
        for (double t = 0; t < seconds; t += dt) {
            s.h += turn * TURN_RATE * dt;
            double vx = forward * Math.cos(s.h) + strafe * Math.sin(s.h);
            double vy = -forward * Math.sin(s.h) + strafe * Math.cos(s.h);
            s.x += vx * SPEED * dt;
            s.y += vy * SPEED * dt;
        }
    }

    /** 场地坐标系驱动：forward 始终朝场地 +X，strafe 始终朝 +Y。 */
    private static void driveField(Sim s, double fFwd, double fStrafe, double turn, double seconds) {
        double dt = 0.02;
        for (double t = 0; t < seconds; t += dt) {
            s.h += turn * TURN_RATE * dt;
            s.x += fFwd * SPEED * dt;
            s.y += fStrafe * SPEED * dt;
        }
    }

    /**
     * 闭环走到目标点：PID 算场地速度 → 旋转到机器人坐标（同 MoveToPositionCommand）→ 驱动仿真。
     * @return 收敛后的 [x, y]
     */
    private static double[] driveToPoint(double tx, double ty, double startHeading) {
        Sim s = new Sim();
        s.h = startHeading;
        // 仿真用纯 P：这个运动学模型里"指令=速度"，真车 Constants 里的 D 项会和速度指令打架。
        // 真机器人有惯性，D 才起阻尼作用——那部分只能上车调（用真实 new PID()）。
        PID pidX = new PID(Constants.DRIVE_KP, 0.0, 0.0);
        PID pidY = new PID(Constants.DRIVE_KP, 0.0, 0.0);
        double dt = 0.02;
        for (int i = 0; i < 1500; i++) {
            double vx = MathUtils.clamp(pidX.update(tx, s.x, dt), -1.0, 1.0); // 场地速度
            double vy = MathUtils.clamp(pidY.update(ty, s.y, dt), -1.0, 1.0);
            // 场地 → 机器人坐标（与 MoveToPositionCommand 一致）
            double c = Math.cos(s.h), sn = Math.sin(s.h);
            double forward = vx * c - vy * sn;
            double strafe = vx * sn + vy * c;
            driveRobot(s, forward, strafe, 0.0, dt);
            if (Math.hypot(tx - s.x, ty - s.y) < 0.25) {
                break;
            }
        }
        return new double[]{s.x, s.y};
    }

    // ---- 断言 + 迷你分类框架 ----

    private static void assertReached(double[] p, double tx, double ty) {
        double err = Math.hypot(tx - p[0], ty - p[1]);
        assertTrue(err < 0.5, "应收敛到 (" + tx + "," + ty + "), 实际 (" + round(p[0]) + "," + round(p[1]) + "), 误差 " + round(err));
    }

    private static double round(double v) {
        return Math.round(v * 100.0) / 100.0;
    }

    private static void assertTrue(boolean cond, String msg) {
        if (!cond) {
            throw new AssertionError(msg);
        }
    }

    private static void assertClose(double expected, double actual, String msg) {
        if (Math.abs(expected - actual) > 1e-6) {
            throw new AssertionError(msg + " (期望 " + expected + ", 实际 " + actual + ")");
        }
    }

    @FunctionalInterface
    private interface Check {
        void run();
    }

    private static final class Case {
        final String category;
        final String name;
        final Check check;

        Case(String category, String name, Check check) {
            this.category = category;
            this.name = name;
            this.check = check;
        }
    }

    private static final List<Case> CASES = new ArrayList<>();

    private static void test(String category, String name, Check check) {
        CASES.add(new Case(category, name, check));
    }

    private static Set<String> categories() {
        Set<String> cats = new LinkedHashSet<>();
        for (Case c : CASES) {
            cats.add(c.category);
        }
        return cats;
    }
}
