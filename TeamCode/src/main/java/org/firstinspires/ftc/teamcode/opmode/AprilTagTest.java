package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.utils.TelemetryPadding;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/** 在 Driver Station 上查看 AprilTag 识别结果。 */
@TeleOp(name = "Test: AprilTag", group = "Calibration")
public class AprilTagTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        try (AprilTagVision vision = new AprilTagVision(hardwareMap)) {
            TelemetryPadding padding = new TelemetryPadding();
            while (opModeInInit() || opModeIsActive()) {
                List<AprilTagDetection> detections = vision.getDetections();
                telemetry.addData("Camera", vision.getCameraState());
                telemetry.addData("分辨率", vision.getResolutionStatus());
                telemetry.addData("支持的分辨率", vision.getSupportedResolutions());
                telemetry.addData("帧率", "实际 %.1f / 摄像头上限 %s", vision.getFps(), vision.getModeMaxFps());
                telemetry.addData("曝光", vision.getExposureStatus());
                telemetry.addData("镜头标定", vision.getLensStatus());
                telemetry.addData("Targets", detections.size());

                int lines = 0; // 标签列表在最下面，行数忽多忽少，末尾补齐
                for (AprilTagDetection detection : detections) {
                    if (detection instanceof AprilTagSingleDetection) {
                        AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                        String name = tag.metadata == null ? "Unlisted tag" : tag.metadata.name;
                        telemetry.addData("Tag " + tag.id, name);
                        lines++;
                    } else if (detection instanceof AprilTagClusterDetection) {
                        AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                        telemetry.addData("Cluster " + cluster.metadata.shortName, "%s (%d%%)",
                                cluster.metadata.name, cluster.percentClusterFound);
                        lines++;
                    }

                    AprilTagPoseFtc pose = detection.ftcPose;
                    if (pose != null) {
                        telemetry.addData("距离/偏角/yaw", "%.1f in / %.1f° / %.1f°",
                                pose.range, pose.bearing, pose.yaw);
                        lines++;
                    }
                }

                padding.pad(telemetry, lines);
                telemetry.update();
                sleep(50);
            }
        }
    }
}
