package org.firstinspires.ftc.teamcode.input;

/**
 * A latching boolean that flips each time it's "pressed".
 *
 * <p>For mode switches driven by a button: feed it the rising edge and it flips once per press.
 * <pre>
 *   Toggle slowMode = new Toggle();
 *   // each loop:
 *   boolean slow = slowMode.update(driver.wasJustPressed(Button.RIGHT_BUMPER));
 *   double scale = slow ? 0.4 : 1.0;
 * </pre>
 * Edge detection is essential here — feeding the raw level would flip it every loop the button
 * is held.
 */
public class Toggle {
    private boolean state;

    public Toggle() {
        this(false);
    }

    public Toggle(boolean initial) {
        this.state = initial;
    }

    /**
     * Flips the state if {@code pressedEdge} is true.
     * @param pressedEdge typically {@code gamepad.wasJustPressed(button)}
     * @return the new state
     */
    public boolean update(boolean pressedEdge) {
        if (pressedEdge) {
            state = !state;
        }
        return state;
    }

    public boolean get() {
        return state;
    }

    public void set(boolean state) {
        this.state = state;
    }
}
