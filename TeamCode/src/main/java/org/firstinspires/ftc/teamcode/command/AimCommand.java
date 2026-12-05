package org.firstinspires.ftc.teamcode.command;

import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * 自动瞄准命令 (AimCommand)。
 *
 * <p>功能：控制底盘自适应旋转对准目标 AprilTag。
 * 支持两种模式：
 * <ul>
 *   <li><b>TeleOp 辅助模式</b>：手动控制前后和横移（摇杆），转向由 AimingSubsystem 自动控制对准目标。</li>
 *   <li><b>自动对准模式</b>：底盘原地旋转直到航向对准目标 (isAligned = true)。</li>
 * </ul>
 */
public class AimCommand implements Command {
    private final DriveSubsystem drive;
    private final AimingSubsystem aiming;
    private final Gamepad gamepad; // 为 null 时表示纯自动对准
    private final boolean finishWhenAligned;
    private final int[] targetTagIds; // 指定要瞄准的 Tag ID，为 null 时保持子系统当前设置

    /**
     * 自动对准命令（对准完成后自动结束，使用 AimingSubsystem 当前的目标 Tag）。
     */
    public AimCommand(DriveSubsystem drive, AimingSubsystem aiming) {
        this(drive, aiming, null, true, (int[]) null);
    }

    /**
     * 指定特定的 AprilTag ID 进行自动对准（对准后自动结束）。
     */
    public AimCommand(DriveSubsystem drive, AimingSubsystem aiming, int targetTagId) {
        this(drive, aiming, null, true, targetTagId);
    }

    /**
     * TeleOp 驾驶员按住辅助对准命令（使用 AimingSubsystem 当前的目标 Tag）。
     */
    public AimCommand(DriveSubsystem drive, AimingSubsystem aiming, Gamepad gamepad, boolean finishWhenAligned) {
        this(drive, aiming, gamepad, finishWhenAligned, (int[]) null);
    }

    /**
     * TeleOp 驾驶员按住辅助对准指定 Tag 命令。
     */
    public AimCommand(DriveSubsystem drive, AimingSubsystem aiming, Gamepad gamepad, boolean finishWhenAligned, int... targetTagIds) {
        this.drive = drive;
        this.aiming = aiming;
        this.gamepad = gamepad;
        this.finishWhenAligned = finishWhenAligned;
        this.targetTagIds = targetTagIds;
    }

    @Override
    public void initialize() {
        if (targetTagIds != null && targetTagIds.length > 0) {
            aiming.setTargetTagIds(targetTagIds);
        }
        aiming.resetPid();
    }

    @Override
    public void execute() {
        // 如果传入了手柄，允许驾驶员在自动瞄准转向的同时控制前后和平移
        double forward = gamepad != null ? -gamepad.left_stick_y : 0.0;
        double strafe = gamepad != null ? gamepad.left_stick_x : 0.0;

        // 获取 AimingSubsystem 的 PID 转向计算结果
        double turnPower = aiming.getTurnPower();

        if (gamepad != null) {
            drive.drive(forward, strafe, turnPower);
        } else {
            drive.driveRaw(forward, strafe, turnPower);
        }
    }

    @Override
    public boolean isFinished() {
        return finishWhenAligned && aiming.isAligned();
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return new HashSet<>(Arrays.asList(drive, aiming));
    }
}
