package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Bitmap;
import android.graphics.ImageFormat;
import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCharacteristics;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseRaw;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import org.firstinspires.ftc.teamcode.utils.Constants;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

/**
 * 摄像头的 AprilTag 识别接口。建议在 OpMode 的 INIT 阶段创建，结束时调用 close()。
 * ftcPose 是目标相对摄像头的位姿，距离单位为英寸，角度单位为度。
 */
public final class AprilTagVision implements AutoCloseable {
    public static final String DEFAULT_WEBCAM_NAME = "Webcam 1";

    private final AprilTagProcessor processor;
    private final VisionPortal portal;
    private final String supportedResolutions;
    private final String resolutionStatus;
    private final String lensStatus;
    private final LensDistortion distortion; // null = 不校正

    // 上次成功设到摄像头上的曝光参数；和 Constants 不一样时（刚开流、Dashboard 改了）就重设。
    private boolean appliedManual;
    private int appliedExposureMs = -1;
    private int appliedGain = -1;
    private long nextExposureRetryNs;
    private String exposureStatus = "等摄像头开流";
    private float appliedDecimation = Float.NaN;
    private final String modeMaxFps;
    // 给 Dashboard 缩小画面用的线程：缩放不放在识别线程上，免得拖慢识别
    private final ExecutorService streamExecutor = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "DashCameraScale");
        t.setDaemon(true);
        return t;
    });

    public AprilTagVision(HardwareMap hardwareMap) {
        this(hardwareMap, DEFAULT_WEBCAM_NAME);
    }

    public AprilTagVision(HardwareMap hardwareMap, String webcamName) {
        this(hardwareMap, webcamName, AprilTagGameDatabase.getCurrentGameTagLibrary());
    }

    /** 使用自定义标签库，例如为自印标签登记 ID 和实际尺寸以读取 ftcPose。 */
    public AprilTagVision(HardwareMap hardwareMap, String webcamName, AprilTagLibrary tagLibrary) {
        this(hardwareMap, webcamName, tagLibrary, new VisionProcessor[0]);
    }

    /** 再多挂几个处理器（比如标定拍照用的 {@link CalibrationFrameCapture}），摄像头设置和平时完全一样。 */
    public AprilTagVision(HardwareMap hardwareMap, String webcamName, AprilTagLibrary tagLibrary,
                          VisionProcessor... extraProcessors) {
        WebcamName webcam = hardwareMap.get(WebcamName.class, webcamName);

        boolean mjpeg = Constants.CAMERA_MJPEG;
        List<Size> supported = readSupportedSizes(webcam, mjpeg);
        supportedResolutions = supported == null ? "未知（读不到摄像头信息）" : joinSizes(supported);

        Size wanted = new Size(Constants.CAMERA_WIDTH, Constants.CAMERA_HEIGHT);
        Size resolution;
        if (wanted.getWidth() <= 0 || wanted.getHeight() <= 0) {
            resolution = null;
            resolutionStatus = "640x480（默认）";
        } else if (supported != null && !supported.contains(wanted)) {
            // 请求不支持的分辨率会在开流时直接抛异常，这里先挡住，退回默认
            resolution = null;
            resolutionStatus = "⚠ 不支持 " + wanted + "，已退回 640x480";
        } else {
            resolution = wanted;
            resolutionStatus = wanted + (mjpeg ? " MJPEG" : " YUY2");
        }
        Size actual = resolution != null ? resolution : new Size(640, 480);

        AprilTagProcessor.Builder tagBuilder = new AprilTagProcessor.Builder()
                .setTagLibrary(tagLibrary)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES);
        boolean calibrated = applyLensIntrinsics(tagBuilder, actual);
        distortion = calibrated && Constants.CAMERA_UNDISTORT ? new LensDistortion(
                Constants.CAMERA_K1, Constants.CAMERA_K2, Constants.CAMERA_P1, Constants.CAMERA_P2, Constants.CAMERA_K3)
                : null;
        lensStatus = lensStatusText(calibrated, actual)
                + (distortion == null || distortion.isIdentity() ? "，畸变不校正" : "，畸变校正 ✓");
        processor = tagBuilder.build();

        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(webcam)
                .addProcessor(processor)
                .enableLiveView(false)   // Control Hub 没屏幕，LiveView 白白占 CPU；DS 的 Camera Stream 不受影响
                .setStreamFormat(mjpeg ? VisionPortal.StreamFormat.MJPEG : VisionPortal.StreamFormat.YUY2);
        for (VisionProcessor extra : extraProcessors) {
            builder.addProcessor(extra);
        }
        if (resolution != null) {
            builder.setCameraResolution(resolution);
        }
        portal = builder.build();
        modeMaxFps = readMaxFps(webcam, mjpeg, actual);

        // 电脑浏览器打开 http://192.168.43.1:8080/dash 就能看到实时画面（带标签识别框）
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null && Constants.CAMERA_DASHBOARD_FPS > 0) {
            dashboard.startCameraStream(scaledStream(), Constants.CAMERA_DASHBOARD_FPS);
        }
    }

    /**
     * 瞄准单张标签用的标签库：把 BIOBUZZ 的 30–45 登记成单张标签（边长 3.25 英寸），
     * 否则它们会被当成 4 个标签组，按 ID 找不到。瞄准篮子口（标签组）就直接用游戏标签库，别用这个。
     */
    public static AprilTagLibrary individualTagLibrary(AprilTagLibrary gameTags) {
        AprilTagLibrary.Builder library = new AprilTagLibrary.Builder().addTags(gameTags);
        for (int id = 30; id <= 45; id++) {
            library.addTag(id, "Tag " + id, 3.25, DistanceUnit.INCH);
        }

        // SDK 示例标签组的两张标签边长都是 3 英寸。
        return library.addTag(581, "Tag 581", 3.0, DistanceUnit.INCH)
                .addTag(582, "Tag 582", 3.0, DistanceUnit.INCH)
                .build();
    }

    /** 摄像头在当前传输格式下支持的分辨率，给 telemetry 看。 */
    public String getSupportedResolutions() {
        return supportedResolutions;
    }

    /** 镜头标定（焦距 / 中心点）用的是哪套，没标定时 AprilTag 的距离和角度只是估计。 */
    public String getLensStatus() {
        return lensStatus;
    }

    /**
     * 把 Constants 里标定出来的焦距 / 中心点交给 AprilTag。标定是在 CAMERA_CALIB_WIDTH x HEIGHT 下做的，
     * 现在分辨率宽高比一样就按比例缩放（同一个传感器整幅缩放），不一样就不用（会是错的）。
     *
     * @return 用上了标定
     */
    private static boolean applyLensIntrinsics(AprilTagProcessor.Builder builder, Size actual) {
        if (!calibrationMatches(actual)) {
            return false;
        }
        double scale = actual.getWidth() / (double) Constants.CAMERA_CALIB_WIDTH;
        builder.setLensIntrinsics(Constants.CAMERA_FX * scale, Constants.CAMERA_FY * scale,
                Constants.CAMERA_CX * scale, Constants.CAMERA_CY * scale);
        return true;
    }

    private static boolean calibrationMatches(Size actual) {
        int calibW = Constants.CAMERA_CALIB_WIDTH;
        int calibH = Constants.CAMERA_CALIB_HEIGHT;
        return Constants.CAMERA_FX > 0 && Constants.CAMERA_FY > 0 && calibW > 0 && calibH > 0
                && (long) actual.getWidth() * calibH == (long) actual.getHeight() * calibW;
    }

    private static String lensStatusText(boolean calibrated, Size actual) {
        int calibW = Constants.CAMERA_CALIB_WIDTH;
        int calibH = Constants.CAMERA_CALIB_HEIGHT;
        if (!(Constants.CAMERA_FX > 0 && Constants.CAMERA_FY > 0)) {
            return "⚠ 没标定（距离 / 角度不准）";
        }
        if (!calibrated) {
            return String.format("⚠ 标定是 %dx%d，现在 %s 宽高比不同，没用", calibW, calibH, actual);
        }
        double scale = actual.getWidth() / (double) calibW;
        return String.format("✓ fx=%.1f fy=%.1f cx=%.1f cy=%.1f（%dx%d 标定%s）",
                Constants.CAMERA_FX * scale, Constants.CAMERA_FY * scale,
                Constants.CAMERA_CX * scale, Constants.CAMERA_CY * scale, calibW, calibH,
                scale == 1.0 ? "" : String.format("，缩放 %.2f", scale));
    }

    /**
     * 按镜头畸变把位置改回来（方向 + 远近），换一个新的 detection 返回，下游拿到的 ftcPose 就是校正后的。
     * ftcPose 的算法和 SDK 一样：x = raw.x，y = raw.z，z = -raw.y，range = hypot(x, y)，bearing = atan2(-x, y)。
     * 标签朝向（yaw/pitch/roll、raw.R）不改。
     */
    private AprilTagDetection undistort(AprilTagDetection d) {
        if (d.rawPose == null || d.ftcPose == null) {
            return d;
        }
        double[] p = distortion.correctPosition(d.rawPose.x, d.rawPose.y, d.rawPose.z);
        AprilTagPoseRaw raw = new AprilTagPoseRaw(p[0], p[1], p[2], d.rawPose.R);
        double x = p[0];
        double y = p[2];
        double z = -p[1];
        AprilTagPoseFtc ftc = new AprilTagPoseFtc(x, y, z, d.ftcPose.yaw, d.ftcPose.pitch, d.ftcPose.roll,
                Math.hypot(x, y), Math.toDegrees(Math.atan2(-x, y)), Math.toDegrees(Math.atan2(z, y)));
        if (d instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection s = (AprilTagSingleDetection) d;
            return new AprilTagSingleDetection(s.id, s.hamming, s.decisionMargin, s.center, s.corners, s.metadata,
                    ftc, raw, s.robotPose, s.frameAcquisitionNanoTime, s.distanceUnit);
        }
        if (d instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            return new AprilTagClusterDetection(c.percentClusterFound, c.metadata, c.distanceUnit,
                    ftc, raw, c.robotPose, c.frameAcquisitionNanoTime);
        }
        return d;
    }

    /** 实际用的分辨率（或者为什么退回了默认）。 */
    public String getResolutionStatus() {
        return resolutionStatus;
    }

    private static List<Size> readSupportedSizes(WebcamName webcam, boolean mjpeg) {
        try {
            CameraCharacteristics characteristics = webcam.getCameraCharacteristics();
            if (characteristics == null) {
                return null;
            }
            org.firstinspires.ftc.robotcore.external.android.util.Size[] sizes =
                    characteristics.getSizes(mjpeg ? ImageFormat.JPEG : ImageFormat.YUY2);
            if (sizes == null) {
                return null;
            }
            List<Size> result = new ArrayList<>();
            for (org.firstinspires.ftc.robotcore.external.android.util.Size s : sizes) {
                result.add(new Size(s.getWidth(), s.getHeight()));
            }
            return result;
        } catch (RuntimeException e) {
            return null;
        }
    }

    private static String joinSizes(List<Size> sizes) {
        StringBuilder sb = new StringBuilder();
        for (Size s : sizes) {
            if (sb.length() > 0) {
                sb.append(", ");
            }
            sb.append(s.getWidth()).append('x').append(s.getHeight());
        }
        return sb.length() == 0 ? "（空）" : sb.toString();
    }

    public VisionPortal.CameraState getCameraState() {
        return portal.getCameraState();
    }

    /**
     * 返回最近处理的一帧中的单张标签和标签组。摄像头未在串流时返回空列表。
     * 相机帧率和 OpMode 循环频率不同，连续调用可能读到同一帧。
     */
    public List<AprilTagDetection> getDetections() {
        if (getCameraState() != VisionPortal.CameraState.STREAMING) {
            return Collections.emptyList();
        }
        applyExposureIfChanged();
        applyDecimationIfChanged();
        List<AprilTagDetection> raw = processor.getDetections();
        if (distortion == null || distortion.isIdentity()) {
            return Collections.unmodifiableList(raw);
        }
        List<AprilTagDetection> corrected = new ArrayList<>(raw.size());
        for (AprilTagDetection d : raw) {
            corrected.add(undistort(d));
        }
        return Collections.unmodifiableList(corrected);
    }

    /**
     * 按 ID 查询单张标签。没有找到时返回 null。
     * 未登记尺寸的标签也能返回 ID，此时 ftcPose 为 null。
     */
    public AprilTagSingleDetection findTag(int id) {
        for (AprilTagDetection detection : getDetections()) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                if (tag.id == id) {
                    return tag;
                }
            }
        }
        return null;
    }

    /** 按名称或简称查询标签组，使用标签库中的大小写。没有找到时返回 null。 */
    public AprilTagClusterDetection findCluster(String name) {
        if (name == null) {
            return null;
        }
        for (AprilTagDetection detection : getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (name.equals(cluster.metadata.name) || name.equals(cluster.metadata.shortName)) {
                    return cluster;
                }
            }
        }
        return null;
    }

    /**
     * 按 Constants 设置曝光和增益（防拖影）。只能在串流后设，所以放在读结果时顺带检查；
     * 参数没变就什么都不做。设失败就过 0.5 秒再试（UVC 调用慢，别每圈都试）。
     */
    private void applyExposureIfChanged() {
        boolean manual = Constants.CAMERA_MANUAL_EXPOSURE;
        int exposureMs = Constants.CAMERA_EXPOSURE_MS;
        int gain = Constants.CAMERA_GAIN;
        if (manual == appliedManual && (!manual || (exposureMs == appliedExposureMs && gain == appliedGain))) {
            return;
        }
        long now = System.nanoTime();
        if (now < nextExposureRetryNs) {
            return;
        }
        nextExposureRetryNs = now + 500_000_000L;

        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        if (exposure == null) {
            exposureStatus = "⚠ 摄像头不支持曝光控制";
            return;
        }
        if (!manual) {
            if (exposure.setMode(ExposureControl.Mode.Auto)) {
                appliedManual = false;
                appliedExposureMs = -1;
                appliedGain = -1;
                exposureStatus = "自动曝光";
            } else {
                exposureStatus = "⚠ 切回自动曝光失败，重试中";
            }
            return;
        }

        if (exposure.getMode() != ExposureControl.Mode.Manual && !exposure.setMode(ExposureControl.Mode.Manual)) {
            exposureStatus = "⚠ 切手动曝光失败，重试中";
            return;
        }
        // AE 优先：打开时摄像头为了曝光够会自己降帧率，手动曝光时要关掉
        if (exposure.getAePriority()) {
            exposure.setAePriority(false);
        }
        long minMs = exposure.getMinExposure(TimeUnit.MILLISECONDS);
        long maxMs = exposure.getMaxExposure(TimeUnit.MILLISECONDS);
        long ms = Math.max(minMs, Math.min(maxMs, exposureMs));
        if (!exposure.setExposure(ms, TimeUnit.MILLISECONDS)) {
            exposureStatus = "⚠ 设曝光失败，重试中";
            return;
        }

        String gainText = "不支持";
        GainControl gainControl = portal.getCameraControl(GainControl.class);
        if (gainControl != null) {
            int g = Math.max(gainControl.getMinGain(), Math.min(gainControl.getMaxGain(), gain));
            if (!gainControl.setGain(g)) {
                exposureStatus = "⚠ 设增益失败，重试中";
                return;
            }
            gainText = String.valueOf(gainControl.getGain());
        }

        appliedManual = true;
        appliedExposureMs = exposureMs;
        appliedGain = gain;
        exposureStatus = String.format("手动 %dms（读回 %dms，范围 %d–%d）/ 增益 %s / AE优先 %s",
                ms, exposure.getExposure(TimeUnit.MILLISECONDS), minMs, maxMs, gainText,
                exposure.getAePriority() ? "开⚠" : "关");
    }

    private void applyDecimationIfChanged() {
        float decimation = (float) Constants.CAMERA_APRILTAG_DECIMATION;
        if (decimation >= 1.0f && decimation != appliedDecimation) {
            processor.setDecimation(decimation);
            appliedDecimation = decimation;
        }
    }

    /** 曝光现在的状态（手动是否设上了、读回来的值），给 telemetry 看。 */
    public String getExposureStatus() {
        return exposureStatus;
    }

    /** 实际处理帧率（每秒处理完多少帧）。 */
    public float getFps() {
        return portal.getFps();
    }

    /** 摄像头自己说这个分辨率 / 格式下最多多少帧。 */
    public String getModeMaxFps() {
        return modeMaxFps;
    }

    private static String readMaxFps(WebcamName webcam, boolean mjpeg, Size size) {
        try {
            CameraCharacteristics characteristics = webcam.getCameraCharacteristics();
            if (characteristics == null) {
                return "未知";
            }
            int fps = characteristics.getMaxFramesPerSecond(mjpeg ? ImageFormat.JPEG : ImageFormat.YUY2,
                    new org.firstinspires.ftc.robotcore.external.android.util.Size(size.getWidth(), size.getHeight()));
            return fps > 0 ? fps + " FPS" : "未知";
        } catch (RuntimeException e) {
            return "未知";
        }
    }

    /**
     * Dashboard 用的画面：原图（1280x800）缩到 CAMERA_DASHBOARD_WIDTH 再发。
     * 全尺寸发出去，Control Hub 压 JPEG 很费 CPU（识别帧率会掉），手机浏览器也可能显示不出来。
     */
    private CameraStreamSource scaledStream() {
        return continuation -> portal.getFrameBitmap(Continuation.create(streamExecutor, (Consumer<Bitmap>) frame -> {
            Bitmap out = frame;
            int width = Constants.CAMERA_DASHBOARD_WIDTH;
            if (frame != null && width > 0 && frame.getWidth() > width) {
                int height = Math.max(1, Math.round(frame.getHeight() * (float) width / frame.getWidth()));
                out = Bitmap.createScaledBitmap(frame, width, height, true);
            }
            final Bitmap result = out;
            continuation.dispatch(consumer -> consumer.accept(result));
        }));
    }

    @Override
    public void close() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) {
            dashboard.stopCameraStream();
        }
        portal.close();
        streamExecutor.shutdownNow();
    }
}
