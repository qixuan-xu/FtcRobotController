package org.firstinspires.ftc.teamcode.utils;

/**
 * 用里程计位姿算出"球门在哪个方向"，给 {@code AimingSubsystem.setPreAimBearingSource} 当预瞄用。
 *
 * <p>坐标系和 {@code Odometry} 一致：单位英寸，航向 0 时 +X 朝前、+Y 朝右，航向逆时针为正。
 * 返回的偏角<b>向左为正</b>，和 AprilTag 的 bearing 一致：球门在机构正前方返回 0，在左边返回正数。
 *
 * <p>用法（舵机转塔，转塔相对车头向左转了 {@code turretYawDeg} 度）：
 * <pre>
 * aiming.setPreAimBearingSource(() -&gt; GoalBearing.bearingDegrees(
 *         odo.getX(), odo.getY(), odo.getHeading(), GOAL_X, GOAL_Y, turretYawDeg()));
 * </pre>
 * 摄像头跟着车头不动的话，{@code mechanismYawDeg} 传 0。转塔角度不知道时，让 supplier 返回
 * {@link Double#NaN}，预瞄就不会启用。
 */
public final class GoalBearing {
    private GoalBearing() { }

    /**
     * @param x               机器人 X（英寸）
     * @param y               机器人 Y（英寸，向右为正）
     * @param headingRad      机器人航向（弧度，逆时针为正）
     * @param goalX           球门 X（英寸）
     * @param goalY           球门 Y（英寸，向右为正）
     * @param mechanismYawDeg 摄像头 / 转塔相对车头向左转了多少度（0 = 正对车头前方）
     * @return 球门相对摄像头朝向的偏角，(-180, 180]，向左为正；机器人正好压在球门上或输入含 NaN 时返回 NaN
     */
    public static double bearingDegrees(double x, double y, double headingRad,
                                        double goalX, double goalY, double mechanismYawDeg) {
        double dx = goalX - x;
        double dy = goalY - y;
        if (dx == 0.0 && dy == 0.0) {
            return Double.NaN;
        }
        // 车头朝向 (cos h, -sin h)，车右侧 (sin h, cos h)，见 Odometry.updatePosition。
        double forward = dx * Math.cos(headingRad) - dy * Math.sin(headingRad);
        double right = dx * Math.sin(headingRad) + dy * Math.cos(headingRad);
        double chassisBearing = Math.toDegrees(Math.atan2(-right, forward));
        return MathUtils.normalizeAngle(chassisBearing - mechanismYawDeg);
    }

    /**
     * 出球口和摄像头不在一个点时，对准后标签在摄像头画面里该有的偏角（度，向左为正）。
     *
     * <p>摄像头和出球口一起转、两条线平行，出球口在摄像头左边 d 时，标签要出现在摄像头中心线<b>左边</b>
     * 距离 d 的地方，球才会打在标签上：{@code range × sin(偏角) = d}。所以出球口在左边返回正数，在右边返回负数，
     * 距离越近要偏得越多。
     *
     * @param exitLeftOfCameraInches 出球口在摄像头左边多远（英寸），在右边就是负数
     * @param rangeInches            摄像头到目标的距离（AprilTag 的 range）
     * @return 该有的偏角（度）；距离无效时返回 0，距离比偏移还近时按 ±90° 封顶
     */
    public static double exitOffsetDegrees(double exitLeftOfCameraInches, double rangeInches) {
        if (!(rangeInches > 0.0) || Double.isNaN(exitLeftOfCameraInches)) {
            return 0.0;
        }
        double ratio = MathUtils.clamp(exitLeftOfCameraInches / rangeInches, -1.0, 1.0);
        return Math.toDegrees(Math.asin(ratio));
    }

    /**
     * {@link #bearingDegrees} 的反过来：摄像头看到了目标（偏角 + 距离），推算它在场地坐标系里的位置。
     * 用来"学习球门位置"，省得拿卷尺量。距离是摄像头到标签的距离，摄像头离车体中心的偏移忽略不计。
     *
     * @param mechanismYawDeg 摄像头 / 转塔相对车头向左转了多少度
     * @param bearingDeg      摄像头看到的偏角（向左为正）
     * @param rangeInches     摄像头到标签的距离（英寸）
     * @return {x, y}（英寸，项目坐标系，+Y 朝右）
     */
    public static double[] targetPosition(double x, double y, double headingRad,
                                          double mechanismYawDeg, double bearingDeg, double rangeInches) {
        // 车头朝向 (cos h, -sin h)；再向左（逆时针）转 yaw + bearing 就是目标方向。
        double direction = headingRad + Math.toRadians(mechanismYawDeg + bearingDeg);
        return new double[]{
                x + rangeInches * Math.cos(direction),
                y - rangeInches * Math.sin(direction)
        };
    }
}
