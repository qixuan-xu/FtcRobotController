package org.firstinspires.ftc.teamcode.utils;

import android.os.Environment;

import org.firstinspires.ftc.teamcode.subsystem.TurretSpeedTable;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;

/**
 * 转塔转速表存在机器人上：{@code /sdcard/FIRST/turret_speed_table.csv}。
 * "Test: Turret Speed Table" 测完自动写这个文件，别的程序启动时读它，所以不用手抄一堆数。
 * 重新部署代码不会删掉它。没有文件时用代码里的默认表 {@code TURRET_SPEED_TABLE_DEFAULT}；
 * 想回到线性系数（{@code TURRET_DEG_PER_SEC_PER_OFFSET}）就把 {@code TURRET_USE_SPEED_TABLE} 设成 false。
 *
 * <p>拿到电脑上看：{@code adb pull /sdcard/FIRST/turret_speed_table.csv}
 */
public final class TurretSpeedFile {
    public static final String FILE_NAME = "turret_speed_table.csv";

    /** 上次 {@link #loadIfEnabled()} 读到的表是哪来的，给屏幕显示用。 */
    private static String lastSource = "还没读";

    private TurretSpeedFile() { }

    public static File file() {
        return new File(Environment.getExternalStorageDirectory(), "FIRST/" + FILE_NAME);
    }

    /**
     * @return 要用的转速表：优先机器人上的文件，没有就用代码里的默认表；关了或两个都没有返回 null（就用线性系数）。
     */
    public static TurretSpeedTable loadIfEnabled() {
        if (!Constants.TURRET_USE_SPEED_TABLE) {
            lastSource = "关了（TURRET_USE_SPEED_TABLE），用线性系数";
            return null;
        }
        TurretSpeedTable table = load();
        if (table != null) {
            lastSource = "机器人上的文件 " + FILE_NAME;
            return table;
        }
        table = TurretSpeedTable.parse(Constants.TURRET_SPEED_TABLE_DEFAULT);
        lastSource = table != null ? "代码里的默认表（机器人上没有文件）" : "没有，用线性系数 TURRET_DEG_PER_SEC_PER_OFFSET";
        return table;
    }

    /** @return 上次读到的表是哪来的（机器人文件 / 代码默认 / 线性系数）。 */
    public static String lastSource() {
        return lastSource;
    }

    /** @return 读到的转速表；没有文件或读不了时返回 null。 */
    public static TurretSpeedTable load() {
        File file = file();
        if (!file.isFile()) {
            return null;
        }
        try (InputStream in = new FileInputStream(file)) {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            byte[] buffer = new byte[1024];
            int read;
            while ((read = in.read(buffer)) > 0) {
                bytes.write(buffer, 0, read);
            }
            return TurretSpeedTable.parse(new String(bytes.toByteArray(), StandardCharsets.UTF_8));
        } catch (IOException | RuntimeException error) {
            return null;
        }
    }

    public static void save(TurretSpeedTable table) throws IOException {
        File file = file();
        File dir = file.getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("建不了文件夹 " + dir);
        }
        try (OutputStream out = new FileOutputStream(file)) {
            out.write(table.format().getBytes(StandardCharsets.UTF_8));
        }
    }
}
