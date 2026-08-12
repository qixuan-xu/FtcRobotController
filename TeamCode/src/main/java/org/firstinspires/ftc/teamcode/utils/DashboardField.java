package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import org.firstinspires.ftc.teamcode.sensor.Odometry;

/**
 * Draws the robot pose on the FTC Dashboard field overlay (and graphs x/y/heading).
 *
 * <p>Open the dashboard at {@code http://192.168.43.1:8080/dash} while connected to the robot's
 * Wi-Fi. The field uses inches with the same convention as {@link Odometry}: +X forward, +Y right.
 * This is the single most useful tool for tuning odometry and, later, autonomous paths.
 *
 * <pre>
 *   DashboardField field = new DashboardField();
 *   // each loop:
 *   odometry.updatePosition();
 *   field.draw(odometry);
 * </pre>
 */
public class DashboardField {
    private final FtcDashboard dashboard = FtcDashboard.getInstance();

    /** Draws the current pose from odometry. */
    public void draw(Odometry odometry) {
        draw(odometry.getX(), odometry.getY(), odometry.getHeading());
    }

    /**
     * Draws an arbitrary pose plus a target marker.
     * @param x robot X (inches)
     * @param y robot Y (inches)
     * @param headingRad robot heading (radians)
     */
    public void draw(double x, double y, double headingRad) {
        TelemetryPacket packet = new TelemetryPacket();
        Canvas canvas = packet.fieldOverlay();
        drawRobot(canvas, x, y, headingRad);

        packet.put("x (in)", x);
        packet.put("y (in)", y);
        packet.put("heading (deg)", Math.toDegrees(headingRad));

        dashboard.sendTelemetryPacket(packet);
    }

    /** Draws pose and a target point (e.g. a MoveToPosition goal) for comparison. */
    public void draw(double x, double y, double headingRad, double targetX, double targetY) {
        TelemetryPacket packet = new TelemetryPacket();
        Canvas canvas = packet.fieldOverlay();
        canvas.setStroke("#4CAF50");
        canvas.strokeCircle(targetX, targetY, 1.0);
        drawRobot(canvas, x, y, headingRad);

        packet.put("x (in)", x);
        packet.put("y (in)", y);
        packet.put("heading (deg)", Math.toDegrees(headingRad));

        dashboard.sendTelemetryPacket(packet);
    }

    private void drawRobot(Canvas canvas, double x, double y, double headingRad) {
        double radius = Math.max(1.0, Math.abs(Constants.ROBOT_RADIUS));
        canvas.setStroke("#3F51B5");
        canvas.strokeCircle(x, y, radius);
        // Heading indicator line.
        double noseX = x + radius * Math.cos(headingRad);
        // In our +Y-right coordinate frame, a positive (CCW) heading points toward -Y.
        double noseY = y - radius * Math.sin(headingRad);
        canvas.strokeLine(x, y, noseX, noseY);
    }
}
