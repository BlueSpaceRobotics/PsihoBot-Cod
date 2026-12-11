package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.gamepad.PanelsGamepad;
import com.qualcomm.robotcore.hardware.Gamepad;

public class Pads {
    public static Gamepad first(Gamepad driverHubGamepad) {
        Gamepad base = DriveConfig.USE_PANELS_GAMEPAD
                ? PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(driverHubGamepad)
                : driverHubGamepad;
        return withKeyboard(base);
    }

    public static Gamepad second(Gamepad driverHubGamepad) {
        if (!DriveConfig.USE_PANELS_GAMEPAD) return driverHubGamepad;
        return PanelsGamepad.INSTANCE.getSecondManager().asCombinedFTCGamepad(driverHubGamepad);
    }

    private static float axis(int negativeKey, int positiveKey, float fallback) {
        float value = (KeyboardServer.has(positiveKey) ? 1f : 0f) - (KeyboardServer.has(negativeKey) ? 1f : 0f);
        return value != 0f ? value : fallback;
    }

    private static Gamepad withKeyboard(Gamepad base) {
        if (!DriveConfig.USE_KEYBOARD) return base;
        KeyboardServer.start(DriveConfig.KEYBOARD_PORT);
        if (!KeyboardServer.isActive()) return base;

        Gamepad pad = new Gamepad();
        pad.copy(base);
        pad.left_stick_y = axis(KeyboardServer.W, KeyboardServer.S, base.left_stick_y);
        pad.left_stick_x = axis(KeyboardServer.A, KeyboardServer.D, base.left_stick_x);
        pad.right_stick_x = axis(KeyboardServer.SPIN_LEFT, KeyboardServer.SPIN_RIGHT, base.right_stick_x);
        pad.left_bumper = base.left_bumper || KeyboardServer.has(KeyboardServer.DRIFT_LEFT);
        pad.right_bumper = base.right_bumper || KeyboardServer.has(KeyboardServer.DRIFT_RIGHT);
        pad.right_trigger = KeyboardServer.has(KeyboardServer.SLOW) ? 1f : base.right_trigger;
        pad.options = base.options || KeyboardServer.has(KeyboardServer.RESET);
        return pad;
    }
}
