package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.teamcode.vision.CalibrationFrameCapture;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;

/**
 * 镜头标定拍照。摄像头设置（分辨率、曝光）和比赛时完全一样，标出来才对得上。
 *
 * <p>步骤：
 * <ol>
 *   <li>打印棋盘格（tools/camera-calibration/calibrate_camera.py board 生成），贴在硬板上，必须平。</li>
 *   <li>运行这个 OpMode，Dashboard 里看画面。拿着板子在摄像头前换位置、换角度，每次停稳按 A 拍一张。
 *       要覆盖整个画面：四个角、边缘、中间都要有；远近都要有；板子要有倾斜（左右、上下各转 20–40°）。</li>
 *   <li>"能用" 攒到 20–30 张就够了。</li>
 *   <li>电脑上：{@code python3 tools/camera-calibration/calibrate_camera.py}（会自动 adb pull 再算）。</li>
 * </ol>
 * 板子要拿稳：手一抖照片就糊，角点不准。按 B 删掉所有照片重来。
 */
@TeleOp(name = "Calib: Camera Capture", group = "Calibration")
public class CameraCalibrationCapture extends LinearOpMode {
    @Override
    public void runOpMode() {
        CalibrationFrameCapture capture =
                new CalibrationFrameCapture(Constants.CALIB_BOARD_COLS, Constants.CALIB_BOARD_ROWS);
        try (AprilTagVision vision = new AprilTagVision(hardwareMap, AprilTagVision.DEFAULT_WEBCAM_NAME,
                AprilTagGameDatabase.getCurrentGameTagLibrary(), capture)) {
            boolean lastA = false;
            boolean lastB = false;
            String clearNote = "";
            while (opModeInInit() || opModeIsActive()) {
                vision.getDetections(); // 顺带把曝光设上

                boolean a = gamepad1.a;
                if (a && !lastA && !capture.isBusy()) {
                    capture.request();
                }
                lastA = a;

                boolean b = gamepad1.b;
                if (b && !lastB) {
                    clearNote = "已删除 " + capture.clearSaved() + " 张旧照片";
                }
                lastB = b;

                telemetry.addLine("A = 拍一张    B = 删掉所有照片重来");
                telemetry.addData("分辨率", vision.getResolutionStatus());
                telemetry.addData("曝光", vision.getExposureStatus());
                telemetry.addData("棋盘格", "%d x %d 内角点", Constants.CALIB_BOARD_COLS, Constants.CALIB_BOARD_ROWS);
                telemetry.addData("已拍 / 能用", "%d / %d（能用的攒到 20–30 张）",
                        capture.getSavedCount(), capture.getUsableCount());
                telemetry.addData("上一张", capture.isBusy() ? "正在存…" : capture.getLastResult());
                telemetry.addData("保存到", CalibrationFrameCapture.DIR.getPath());
                if (!clearNote.isEmpty()) {
                    telemetry.addLine(clearNote);
                }
                telemetry.update();
                sleep(20);
            }
        }
    }
}
