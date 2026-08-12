package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.geometry.Pose;

/** Explicit conversions between the project frame (+Y right) and Pedro's frame (+Y left). */
public final class PoseCoordinates {
    private PoseCoordinates() { }

    public static Pose toPedro(double projectX, double projectY, double headingRad) {
        return new Pose(projectX, -projectY, headingRad);
    }

    /** @return {@code [projectX, projectY, headingRad]}. */
    public static double[] fromPedro(Pose pose) {
        if (pose == null) {
            throw new IllegalArgumentException("pose cannot be null");
        }
        return new double[]{pose.getX(), -pose.getY(), pose.getHeading()};
    }
}
