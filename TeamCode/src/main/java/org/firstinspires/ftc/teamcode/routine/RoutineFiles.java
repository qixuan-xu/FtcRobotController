package org.firstinspires.ftc.teamcode.routine;

import android.content.Context;
import android.os.Environment;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Finds routine JSON files. Two places are searched:
 * <ol>
 *   <li><b>Robot storage</b> {@code /sdcard/FIRST/routines/} — copy a file there with
 *       {@code adb push my_route.json /sdcard/FIRST/routines/} to try it without rebuilding.</li>
 *   <li><b>Inside the app</b> {@code TeamCode/src/main/assets/routines/} — the normal place: files
 *       there are committed to git and installed with every deploy.</li>
 * </ol>
 * If both places have a file with the same name, the robot-storage copy wins (and the OpMode says
 * so on the Driver Station), so delete it after testing or it will keep overriding.
 */
public final class RoutineFiles {
    public static final String ASSET_DIR = "routines";

    private RoutineFiles() {
    }

    /** One routine file and where it came from. */
    public static final class Entry {
        public final String fileName;
        /** Non-null when the file is on robot storage. */
        final File file;

        Entry(String fileName, File file) {
            this.fileName = fileName;
            this.file = file;
        }

        public boolean isOnRobotStorage() {
            return file != null;
        }

        /** "机器人存储" or "APK", for telemetry. */
        public String sourceLabel() {
            return file != null ? "机器人存储（覆盖 APK 里的同名文件）" : "APK";
        }
    }

    /** {@code /sdcard/FIRST/routines}. */
    public static File robotDirectory() {
        return new File(Environment.getExternalStorageDirectory(), "FIRST/" + ASSET_DIR);
    }

    /** @return every *.json routine, sorted by file name. Never null. */
    public static List<Entry> list(Context context) {
        Map<String, Entry> byName = new TreeMap<>();

        if (context != null) {
            try {
                String[] names = context.getAssets().list(ASSET_DIR);
                if (names != null) {
                    for (String name : names) {
                        if (isRoutineFile(name)) {
                            byName.put(name, new Entry(name, null));
                        }
                    }
                }
            } catch (IOException ignored) {
                // No assets/routines folder: fine, robot storage may still have files.
            }
        }

        File[] files = robotDirectory().listFiles();
        if (files != null) {
            for (File file : files) {
                if (file.isFile() && isRoutineFile(file.getName())) {
                    byName.put(file.getName(), new Entry(file.getName(), file));
                }
            }
        }

        return Collections.unmodifiableList(new ArrayList<>(byName.values()));
    }

    public static String read(Context context, Entry entry) throws IOException {
        InputStream in = entry.file != null
                ? new FileInputStream(entry.file)
                : context.getAssets().open(ASSET_DIR + "/" + entry.fileName);
        try {
            return readUtf8(in);
        } finally {
            in.close();
        }
    }

    /** java.nio.file.Files is API 26+; the Control Hub is API 25, so read the stream by hand. */
    static String readUtf8(InputStream in) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        byte[] buffer = new byte[4096];
        int read;
        while ((read = in.read(buffer)) != -1) {
            out.write(buffer, 0, read);
        }
        return new String(out.toByteArray(), StandardCharsets.UTF_8);
    }

    private static boolean isRoutineFile(String name) {
        return name.toLowerCase(Locale.ROOT).endsWith(".json") && !name.startsWith(".");
    }
}
