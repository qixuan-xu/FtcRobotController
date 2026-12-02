package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.control.TeleOpController;
import org.firstinspires.ftc.teamcode.input.GamepadEx;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.sensor.RobotIMU;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;

/**
 * 标定：横移补偿 {@code STRAFE_MULTIPLIER}。
 *
 * <p>用同样的功率、同样的时间，先往前开一次（A），再往右横移一次（B），用里程计量两次走了多远。
 * 麦轮横移一般比前进慢，屏幕上会给出建议值：
 * <pre>新的 STRAFE_MULTIPLIER = 当前值 × 前进距离 ÷ 横移距离</pre>
 * 把建议值填进 Constants（或在 Dashboard 上改），再按一次 B：横移距离应该和前进距离差不多。
 *
 * <p>先做完“死轮标定”（Calib: Odometry），否则量出来的距离不可信。机器人前方和右侧各要约 30 英寸空地。
 */
@TeleOp(name = "Calib: Strafe", group = "Calibration")
public class StrafeCalibration extends LinearOpMode {
    private static final double TEST_POWER = 0.4;
    private static final double TEST_SECONDS = 1.25;
    /** Time to let the robot brake to a stop before measuring (both tests get the same). */
    private static final double SETTLE_SECONDS = 0.5;

    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        Odometry odometry = new Odometry(hardwareMap);
        RobotIMU imu = new RobotIMU(hardwareMap);
        odometry.setIMU(imu);
        GamepadEx pad = new GamepadEx(gamepad1);

        double forwardInches = Double.NaN;
        double strafeInches = Double.NaN;

        telemetry.addLine("A = 往前开测距离，B = 往右横移测距离。前方和右侧各留约 30 英寸空地。");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            pad.readButtons();
            if (pad.wasJustPressed(GamepadEx.Button.A)) {
                forwardInches = measure(drive, odometry, TEST_POWER, 0.0);
            } else if (pad.wasJustPressed(GamepadEx.Button.B)) {
                strafeInches = measure(drive, odometry, 0.0, TEST_POWER);
            }

            double current = TeleOpController.strafeMultiplier();
            double suggested = suggestMultiplier(current, forwardInches, strafeInches);
            telemetry.addLine("A = 往前开，B = 往右横移（各 " + TEST_SECONDS + " 秒，功率 " + TEST_POWER + "）");
            telemetry.addData("前进距离", Double.isNaN(forwardInches) ? "还没测" : String.format("%.1f in", forwardInches));
            telemetry.addData("横移距离", Double.isNaN(strafeInches) ? "还没测" : String.format("%.1f in", strafeInches));
            telemetry.addData("当前 STRAFE_MULTIPLIER", "%.3f", current);
            if (!Double.isNaN(suggested)) {
                telemetry.addData("建议 STRAFE_MULTIPLIER", "%.3f", suggested);
                telemetry.addLine("填进 Constants（或在 Dashboard 改）后再按一次 B，两个距离应该差不多。");
            }
            telemetry.update();
        }
        drive.stop();
    }

    /** Drives with the given raw command for TEST_SECONDS, brakes, and returns the distance moved. */
    private double measure(DriveSubsystem drive, Odometry odometry, double forward, double strafe) {
        odometry.resetPosition();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < TEST_SECONDS) {
            odometry.updatePosition();
            drive.driveRaw(forward, strafe, 0.0);
            telemetry.addLine("正在测量……");
            telemetry.update();
        }
        drive.stop();
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SETTLE_SECONDS) {
            odometry.updatePosition();
        }
        // Total displacement, so a small heading drift during the test doesn't matter.
        return Math.hypot(odometry.getX(), odometry.getY());
    }

    /**
     * The strafe test already ran with the current multiplier applied, so scale it by how far short
     * (or long) it fell compared with driving forward.
     *
     * @return the new multiplier, or NaN until both distances are known
     */
    static double suggestMultiplier(double current, double forwardInches, double strafeInches) {
        if (!(forwardInches > 0.0) || !(strafeInches > 0.0)) {
            return Double.NaN;
        }
        return current * forwardInches / strafeInches;
    }
}
