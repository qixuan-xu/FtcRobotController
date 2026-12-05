package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.sensor.Encoder;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.DashboardField;

/**
 * 标定：里程计死轮方向 / 几何。
 *
 * <p>手推机器人，对照 telemetry 上的原始 pod 读数和融合后的位姿：
 * <ul>
 *   <li><b>向前推</b> → left / right 两个读数都应增大（不对就翻 {@code ODO_LEFT/RIGHT_REVERSED}）。</li>
 *   <li><b>向右平移</b> → back 读数应增大（不对就翻 {@code ODO_BACK_REVERSED}）。</li>
 *   <li>推固定距离核对 X/Y（不准就修 {@code THREE_POD_TICKS_PER_REVOLUTION}/{@code THREE_POD_WHEEL_DIAMETER}）。</li>
 *   <li>原地转一整圈核对 heading（不准就修 {@code TRACK_WIDTH}）；原地转圈时 x/y 跟着漂，修 {@code LATERAL_OFFSET}。</li>
 * </ul>
 * 按 A 重置位姿到 (0,0,0)。
 */
@TeleOp(name = "Calib: Odometry", group = "Calibration")
public class OdometryTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        if (!Odometry.hasThreePods(hardwareMap)) {
            calibrateTwoPods();
            return;
        }

        Encoder left = makePod(Constants.ODO_LEFT_NAME, Constants.ODO_LEFT_REVERSED);
        Encoder right = makePod(Constants.ODO_RIGHT_NAME, Constants.ODO_RIGHT_REVERSED);
        Encoder back = makePod(Constants.ODO_BACK_NAME, Constants.ODO_BACK_REVERSED);
        Odometry odometry = new Odometry(left, right, back);
        DashboardField field = new DashboardField();

        telemetry.addLine("手推机器人观察读数。A=重置位姿。开 Dashboard 看位姿: http://192.168.43.1:8080/dash");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) {
                odometry.resetPosition();
            }
            odometry.updatePosition();
            field.draw(odometry); // live pose on the dashboard field

            telemetry.addData("pod left/right/back (in)", "%.2f / %.2f / %.2f",
                    left.getInches(), right.getInches(), back.getInches());
            telemetry.addData("pose", "x %.2f  y %.2f  h %.1f",
                    odometry.getX(), odometry.getY(), odometry.getHeadingDegrees());
            telemetry.addLine("前进: left/right 增大 | 右移: back 增大");
            telemetry.update();
        }
    }

    private void calibrateTwoPods() {
        Odometry odometry = new Odometry(hardwareMap);
        DashboardField field = new DashboardField();
        telemetry.addLine("两轮 + IMU。手推机器人观察读数，按 A 重置位姿。");
        telemetry.update();

        waitForStart();
        odometry.resetPosition();
        while (opModeIsActive()) {
            if (gamepad1.a) {
                odometry.resetPosition();
            }
            odometry.updatePosition();
            field.draw(odometry);
            telemetry.addData("pod forward/strafe (in)", "%.2f / %.2f",
                    odometry.getForwardPodInches(), odometry.getStrafePodInches());
            telemetry.addData("pose", "x %.2f  y %.2f  h %.1f",
                    odometry.getX(), odometry.getY(), odometry.getHeadingDegrees());
            telemetry.update();
        }
    }

    private Encoder makePod(String name, boolean reversed) {
        Encoder encoder = new Encoder(hardwareMap.get(DcMotor.class, name), Constants.threePodInchesPerTick());
        encoder.setReversed(reversed);
        return encoder;
    }
}
