package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;

public class GamepadWrapper {

    private final Gamepad gamepad;

    public enum TriggerType {
        ON_PRESS,
        WHILE_HELD,
        ON_RELEASE
    }

    public enum GamepadButton {
        A(gp -> gp.a),
        B(gp -> gp.b),
        X(gp -> gp.x),
        Y(gp -> gp.y),
        CROSS(gp -> gp.a),
        CIRCLE(gp -> gp.b),
        SQUARE(gp -> gp.x),
        TRIANGLE(gp -> gp.y),
        LEFT_BUMPER(gp -> gp.left_bumper),
        RIGHT_BUMPER(gp -> gp.right_bumper),
        LEFT_STICK_BUTTON(gp -> gp.left_stick_button),
        RIGHT_STICK_BUTTON(gp -> gp.right_stick_button),
        START(gp -> gp.start),
        BACK(gp -> gp.back),
        GUIDE(gp -> gp.guide),
        OPTIONS(gp -> gp.options),
        SHARE(gp -> gp.share),
        TOUCHPAD(gp -> gp.touchpad),
        PS(gp -> gp.ps),
        DPAD_UP(gp -> gp.dpad_up),
        DPAD_DOWN(gp -> gp.dpad_down),
        DPAD_LEFT(gp -> gp.dpad_left),
        DPAD_RIGHT(gp -> gp.dpad_right);

        private final ButtonReader reader;

        GamepadButton(ButtonReader reader) {
            this.reader = reader;
        }

        boolean read(Gamepad gamepad) {
            return reader.read(gamepad);
        }
    }

    @FunctionalInterface
    private interface ButtonReader {
        boolean read(Gamepad gamepad);
    }

    private static class ButtonBinding {
        GamepadButton button;
        Runnable action;
        TriggerType triggerType;

        ButtonBinding(GamepadButton button, Runnable action, TriggerType triggerType) {
            this.button = button;
            this.action = action;
            this.triggerType = triggerType;
        }
    }

    private final List<ButtonBinding> bindings = new ArrayList<>();
    private final EnumMap<GamepadButton, Boolean> previousStates = new EnumMap<>(GamepadButton.class);

    public GamepadWrapper(Gamepad gamepad) {
        this.gamepad = gamepad;
        for (GamepadButton button : GamepadButton.values()) {
            previousStates.put(button, button.read(gamepad));
        }
    }

    public void addButton(GamepadButton button, Runnable action, TriggerType triggerType) {
        bindings.add(new ButtonBinding(button, action, triggerType));
    }

    public void update() {
        for (GamepadButton button : GamepadButton.values()) {
            boolean current = button.read(gamepad);
            boolean previous = Boolean.TRUE.equals(previousStates.get(button));
            for (ButtonBinding binding : bindings) {
                if (binding.button != button) continue;
                switch (binding.triggerType) {
                    case ON_PRESS:
                        if (current && !previous) binding.action.run();
                        break;
                    case WHILE_HELD:
                        if (current) binding.action.run();
                        break;
                    case ON_RELEASE:
                        if (!current && previous) binding.action.run();
                        break;
                }
            }
            previousStates.put(button, current);
        }
    }
}
