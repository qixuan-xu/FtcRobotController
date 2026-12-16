package org.firstinspires.ftc.teamcode.utils;

import java.util.Map;
import java.util.Objects;
import java.util.function.LongSupplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.command.Command;

/** Measures start-to-start period and work before telemetry transmission, in milliseconds. */
public final class LoopDiagnostics {
    private final LongSupplier clock;
    private boolean started;
    private long start;
    private double periodMs;

    public LoopDiagnostics() {
        this(System::nanoTime);
    }

    public LoopDiagnostics(LongSupplier clock) {
        this.clock = Objects.requireNonNull(clock, "clock");
    }

    public void begin() {
        long now = clock.getAsLong();
        periodMs = started ? (now - start) / 1_000_000.0 : 0.0;
        start = now;
        started = true;
    }

    public double getPeriodMs() {
        return periodMs;
    }

    public double getWorkMs() {
        return started ? (clock.getAsLong() - start) / 1_000_000.0 : 0.0;
    }

    public void addTo(Telemetry telemetry) {
        telemetry.addData("loop period (ms)", periodMs);
        telemetry.addData("loop work before telemetry (ms)", getWorkMs());
    }

    /** @return 写了几行（给 {@link TelemetryPadding} 用） */
    public static int addCommand(Telemetry telemetry, String prefix, Command command) {
        Map<String, Object> values = command.getDiagnostics();
        for (Map.Entry<String, Object> entry : values.entrySet()) {
            Object value = entry.getValue();
            // 小数只留两位：位数忽多忽少会让长行时而换行
            telemetry.addData(prefix + entry.getKey(),
                    value instanceof Double ? String.format("%.2f", (Double) value) : value);
        }
        return values.size();
    }
}
