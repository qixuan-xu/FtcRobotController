package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;
import android.os.Environment;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Size;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

import java.io.File;

/**
 * 镜头标定拍照：要一张就把下一帧原图（没画识别框）存成 PNG，顺便检查里面能不能找到棋盘格。
 * 存在 {@code /sdcard/FIRST/calib/}，电脑上用 tools/camera-calibration/calibrate_camera.py 拉下来算。
 */
public final class CalibrationFrameCapture implements VisionProcessor {
    public static final File DIR = new File(Environment.getExternalStorageDirectory(), "FIRST/calib");

    private final int boardCols;
    private final int boardRows;

    private volatile boolean requested;
    private volatile int saved;
    private volatile int usable;
    private volatile String lastResult = "还没拍";
    private int frameWidth;
    private int frameHeight;

    /** @param boardCols 棋盘格横向内角点数（格子数 - 1）  @param boardRows 纵向内角点数 */
    public CalibrationFrameCapture(int boardCols, int boardRows) {
        this.boardCols = boardCols;
        this.boardRows = boardRows;
        // 接着上次的编号拍，别覆盖之前存的
        File[] files = DIR.listFiles();
        if (files != null) {
            for (File f : files) {
                String name = f.getName();
                if (name.startsWith("calib_") && name.endsWith(".png") && name.length() >= 9) {
                    try {
                        saved = Math.max(saved, Integer.parseInt(name.substring(6, 9)));
                        if (!name.contains("_noboard")) {
                            usable++;
                        }
                    } catch (NumberFormatException ignored) {
                        // 不是我们存的
                    }
                }
            }
        }
    }

    /** 拍下一帧。上一张还没存完就忽略。 */
    public void request() {
        requested = true;
    }

    public boolean isBusy() {
        return requested;
    }

    public int getSavedCount() {
        return saved;
    }

    public int getUsableCount() {
        return usable;
    }

    public String getLastResult() {
        return lastResult;
    }

    public String getFrameSize() {
        return frameWidth + "x" + frameHeight;
    }

    /** 删掉上一轮拍的照片，从头开始。 */
    public int clearSaved() {
        saved = 0;
        usable = 0;
        lastResult = "还没拍";
        int n = 0;
        File[] files = DIR.listFiles();
        if (files != null) {
            for (File f : files) {
                if (f.getName().endsWith(".png") && f.delete()) {
                    n++;
                }
            }
        }
        return n;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        frameWidth = width;
        frameHeight = height;
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (!requested) {
            return null;
        }
        try {
            Mat gray = new Mat();
            Imgproc.cvtColor(frame, gray, Imgproc.COLOR_RGBA2GRAY);

            MatOfPoint2f corners = new MatOfPoint2f();
            boolean found = Calib3d.findChessboardCorners(gray, new Size(boardCols, boardRows), corners,
                    Calib3d.CALIB_CB_ADAPTIVE_THRESH | Calib3d.CALIB_CB_NORMALIZE_IMAGE | Calib3d.CALIB_CB_FAST_CHECK);

            if (!DIR.isDirectory() && !DIR.mkdirs()) {
                lastResult = "⚠ 建不了文件夹 " + DIR;
                return null;
            }
            int index = saved + 1;
            File file = new File(DIR, String.format("calib_%03d%s.png", index, found ? "" : "_noboard"));
            if (Imgcodecs.imwrite(file.getAbsolutePath(), gray)) {
                saved = index;
                if (found) {
                    usable++;
                }
                lastResult = String.format("#%d %s", index, found ? "✓ 找到棋盘" : "✗ 没找到棋盘（这张不算）");
            } else {
                lastResult = "⚠ 保存失败 " + file.getName();
            }
            gray.release();
            corners.release();
        } finally {
            requested = false;
        }
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        // 不画东西
    }
}
