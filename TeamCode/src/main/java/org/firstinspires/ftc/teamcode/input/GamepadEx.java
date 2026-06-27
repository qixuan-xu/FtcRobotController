package org.firstinspires.ftc.teamcode.input;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Edge-detecting gamepad wrapper.
 *
 * <p>The raw {@link Gamepad} only tells you whether a button is currently held — read in a loop,
 * {@code gamepad.a} is {@code true} on every iteration the button is down, so naive code fires
 * dozens of times per press. {@code GamepadEx} snapshots button state each loop so you can ask
 * for the <i>transition</i>:
 * <ul>
 *   <li>{@link #wasJustPressed(Button)} — rising edge (the loop it went down)</li>
 *   <li>{@link #wasJustReleased(Button)} — falling edge (the loop it came up)</li>
 *   <li>{@link #isDown(Button)} — current level</li>
 * </ul>
 *
 * <p>Call {@link #readButtons()} exactly once per loop. If you register button bindings on the
 * {@code CommandScheduler}, the scheduler calls {@code readButtons()} for you — don't also call
 * it yourself, or edges will be missed.
 */
public class GamepadEx {

    public enum Button {
        A, B, X, Y,
        DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT,
        LEFT_BUMPER, RIGHT_BUMPER,
        OPTIONS, START, BACK
    }

    private final Gamepad gamepad;
    private final boolean[] current = new boolean[Button.values().length];
    private final boolean[] previous = new boolean[Button.values().length];

    public GamepadEx(Gamepad gamepad) {
        this.gamepad = gamepad;
    }

    /** Snapshots all button states. Call once per loop. */
    public void readButtons() {
        for (Button button : Button.values()) {
            int i = button.ordinal();
            previous[i] = current[i];
            current[i] = read(button);
        }
    }

    public boolean isDown(Button button) {
        return current[button.ordinal()];
    }

    public boolean wasJustPressed(Button button) {
        int i = button.ordinal();
        return current[i] && !previous[i];
    }

    public boolean wasJustReleased(Button button) {
        int i = button.ordinal();
        return !current[i] && previous[i];
    }

    public double leftStickX() {
        return gamepad.left_stick_x;
    }

    public double leftStickY() {
        return gamepad.left_stick_y;
    }

    public double rightStickX() {
        return gamepad.right_stick_x;
    }

    public double rightStickY() {
        return gamepad.right_stick_y;
    }

    /** @return the underlying raw gamepad (for axes/triggers not wrapped here). */
    public Gamepad raw() {
        return gamepad;
    }

    private boolean read(Button button) {
        switch (button) {
            case A: return gamepad.a;
            case B: return gamepad.b;
            case X: return gamepad.x;
            case Y: return gamepad.y;
            case DPAD_UP: return gamepad.dpad_up;
            case DPAD_DOWN: return gamepad.dpad_down;
            case DPAD_LEFT: return gamepad.dpad_left;
            case DPAD_RIGHT: return gamepad.dpad_right;
            case LEFT_BUMPER: return gamepad.left_bumper;
            case RIGHT_BUMPER: return gamepad.right_bumper;
            case OPTIONS: return gamepad.options;
            case START: return gamepad.start;
            case BACK: return gamepad.back;
            default: return false;
        }
    }
}
