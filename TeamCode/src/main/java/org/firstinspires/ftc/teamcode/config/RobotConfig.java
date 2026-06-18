package config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Unified live-tuning page for robot hardware and geometry.
 *
 * <p>Open FTC Dashboard while the Robot Controller is running and select
 * {@code RobotConfig} under the Config tab. Length values use inches and angles use degrees.
 */
@Config
public final class RobotConfig {
    private RobotConfig() {
    }

    // Drive motor configuration names (restart the OpMode after changing a name).
    public static String FL_NAME = "FL";
    public static String FR_NAME = "FR";
    public static String RL_NAME = "RL";
    public static String RR_NAME = "RR";

    // Motor direction can be changed while the OpMode is running.
    public static boolean FL_REVERSED = true;
    public static boolean FR_REVERSED = false;
    public static boolean RL_REVERSED = true;
    public static boolean RR_REVERSED = false;

    // Drivetrain and odometry geometry.
    public static double DRIVE_WHEEL_DIAMETER_INCHES = 3.77953;
    public static double ODOMETRY_TRACK_WIDTH_INCHES = 14.2;
    public static double ODOMETRY_LATERAL_OFFSET_INCHES = -6.5;

    // Camera position measured from the robot center.
    // X: forward, Y: left, Z: upward.
    public static double CAMERA_X_OFFSET_INCHES = 0.0;
    public static double CAMERA_Y_OFFSET_INCHES = 0.0;
    public static double CAMERA_Z_OFFSET_INCHES = 0.0;
    public static double CAMERA_YAW_DEGREES = 0.0;
    public static double CAMERA_PITCH_DEGREES = 0.0;
    public static double CAMERA_ROLL_DEGREES = 0.0;

    // Minimum delay between camera processing passes; 0 means every available frame.
    public static long CAMERA_FRAME_INTERVAL_MS = 0;
}
