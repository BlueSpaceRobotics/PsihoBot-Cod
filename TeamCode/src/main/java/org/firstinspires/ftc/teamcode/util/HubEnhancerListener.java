package org.firstinspires.ftc.teamcode.util;

import android.content.Context;

import com.qualcomm.robotcore.eventloop.opmode.AnnotatedOpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;


/**
 * Before every OpMode's init, adds a {@link HubEnhancer} to the hardwareMap for each hub
 * (under the hub's config name) and removes them again after the OpMode stops.
 * Lets any OpMode do: hardwareMap.getAll(HubEnhancer.class)
 */
public class HubEnhancerListener {
    private static final OpModeNotifications opModeNotifications = new OpModeNotifications();

    // Intentionally unregistered. Byebye wraps its own hubs without global map injection.
    public static void setupOpModeListenerOnStartRobot(Context context, AnnotatedOpModeManager manager) {
        HubEnhancerUtils.getOpModeManager().registerListener(opModeNotifications);
    }

    static class OpModeNotifications implements OpModeManagerNotifier.Notifications {
        @Override
        public void onOpModePreInit(OpMode opMode) {
            if(!(opMode instanceof OpModeManagerImpl.DefaultOpMode)) {
                HubEnhancerUtils.hotswapHardwareMap();
            }
        }

        @Override
        public void onOpModePreStart(OpMode opMode) {

        }

        @Override
        public void onOpModePostStop(OpMode opMode) {
            if(!(opMode instanceof OpModeManagerImpl.DefaultOpMode)) {
                HubEnhancerUtils.deswapHardwareMap();
            }
        }
    }
}
