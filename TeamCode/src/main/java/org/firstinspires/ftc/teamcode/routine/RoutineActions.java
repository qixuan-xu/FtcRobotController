package org.firstinspires.ftc.teamcode.routine;

import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * ★ 新赛季在这里登记机构动作 ★
 *
 * <p>路线编辑器里的“动作”步骤只写一个名字（比如 {@code "clawOpen"}）。机器人跑路线时，按这个名字
 * 在这里找到对应的命令。名字<b>区分大小写</b>，要和编辑器里写的一字不差；写错了会在 INIT 时就在
 * 驱动站上报错，不会等到比赛中途才发现。
 *
 * <p>加一个机构动作的套路：
 * <pre>
 *   ArmSubsystem arm = new ArmSubsystem(hardwareMap);
 *   context.addSubsystem(arm);                                     // 让它每圈 periodic()
 *   context.addAction("armHigh", () -> new ArmToCommand(arm, Constants.ARM_HIGH));
 *   context.addAction("clawOpen", () -> new InstantCommand(claw::open));
 * </pre>
 * 注意第二个参数是 {@code () -> new ...}：每次用到这个动作都要造一条<b>新</b>命令，
 * 因为同一个动作可能在一条路线里出现好几次。
 *
 * <p>记得把同样的名字加进编辑器的“动作名单”，编辑时就能直接从下拉里选。
 */
public final class RoutineActions {
    private RoutineActions() {
    }

    public static void register(RoutineContext context, HardwareMap hardwareMap) {
        // 还没有机构。赛季公布后照上面的例子往这里加。
    }
}
