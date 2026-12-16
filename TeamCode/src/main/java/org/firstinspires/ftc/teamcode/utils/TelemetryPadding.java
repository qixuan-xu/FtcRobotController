package org.firstinspires.ftc.teamcode.utils;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * 让屏幕高度不忽高忽低。行数会变的内容（命令诊断、AprilTag 列表）放在屏幕最下面，
 * 再用它补空行到出现过的最多行数，翻到下面看的时候就不会被顶上顶下。
 */
public final class TelemetryPadding {
    private int maxLines;

    /** @param used 这一圈会变的那部分实际写了几行 */
    public void pad(Telemetry telemetry, int used) {
        maxLines = Math.max(maxLines, used);
        for (int i = used; i < maxLines; i++) {
            telemetry.addLine(" ");
        }
    }
}
