package control;

import com.qualcomm.robotcore.hardware.HardwareMap;

import hardware.DriveHardware;
import hardware.DriveMath;
import input.InputProcessor;
import utils.Constants;

public class TeleOpController {

    private final InputProcessor processor;
    private final DriveHardware driveHardware;

    public TeleOpController() {
        this(null, Constants.DEADZONE, Constants.CURVE_POWER);
    }

    /** Creates a controller connected to FL, FR, RL and RR in the FTC HardwareMap. */
    public TeleOpController(HardwareMap hardwareMap) {
        this(new DriveHardware(hardwareMap), Constants.DEADZONE, Constants.CURVE_POWER);
    }

    /** Allows a preconfigured drivetrain (including custom motor names) to be connected. */
    public TeleOpController(DriveHardware driveHardware) {
        this(driveHardware, Constants.DEADZONE, Constants.CURVE_POWER);
    }

    // 保留旧的构造函数，供模拟器和纯逻辑测试使用。
    public TeleOpController(double deadzone, double curvePower) {
        this(null, deadzone, curvePower);
    }

    public TeleOpController(DriveHardware driveHardware, double deadzone, double curvePower) {
        this.processor = new InputProcessor(deadzone, curvePower);
        this.driveHardware = driveHardware;
    }

    public double[] update(double forwardInput, double strafeInput, double turnInput) {
        double forward = processor.process(forwardInput);
        double strafe = processor.process(strafeInput);
        double turn = processor.process(turnInput);

        double[] powers = DriveMath.mecanum(forward, strafe, turn);
        if (driveHardware != null) {
            driveHardware.setPowers(powers);
        }
        return powers;
    }

    public void stop() {
        if (driveHardware != null) {
            driveHardware.stop();
        }
    }
}
