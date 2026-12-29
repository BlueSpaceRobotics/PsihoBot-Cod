package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.hardware.lynx.LynxCommExceptionHandler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxNackException;
import com.qualcomm.hardware.lynx.commands.core.LynxI2cConfigureChannelCommand;
import com.qualcomm.hardware.lynx.commands.standard.LynxSetModuleLEDColorCommand;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.LynxConstants;
import android.content.Context;
import com.qualcomm.robotcore.eventloop.opmode.AnnotatedOpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.utils.Util;

import java.util.HashMap;
import java.util.Map;

public class HubEnhancer extends LynxCommExceptionHandler implements HardwareDevice {

    private LynxModule hub;
    HubEnhancer(LynxModule hub) {
        this.hub = hub;
    }

    public void setBulkCachingMode(LynxModule.BulkCachingMode mode) {
        hub.setBulkCachingMode(mode);
    }

    public void clearBulkCache() {
        hub.clearBulkCache();
    }

    public LynxModule getStandardModule() {
        return hub;
    }

    public enum I2cBusSpeed {
        STANDARD_100K,
        FAST_400K,
        FASTPLUS_1M,
        HIGH_3_4M
    }

    public void setLedColor(int red, int green, int blue) {
        byte r = (byte) (Util.clamp(red, 0, 255));
        byte g = (byte) (Util.clamp(green, 0, 255));
        byte b = (byte) (Util.clamp(blue, 0, 255));
        LynxSetModuleLEDColorCommand colorCommand = new LynxSetModuleLEDColorCommand(hub, r, g, b);
        try {
            colorCommand.send();
        } catch (InterruptedException | LynxNackException e) {
            handleException(e);
        }
    }

    public void setAllI2cBusSpeeds(I2cBusSpeed speed) {
        for(int i=0;i<LynxConstants.NUMBER_OF_I2C_BUSSES;i++) {
            setI2cBusSpeed(i, speed);
        }
    }

    public void setI2cBusSpeed(int bus, I2cBusSpeed speed) {
        LynxI2cConfigureChannelCommand.SpeedCode speedCode = LynxI2cConfigureChannelCommand.SpeedCode.STANDARD_100K;
        switch (speed) {
            case STANDARD_100K:
                speedCode = LynxI2cConfigureChannelCommand.SpeedCode.STANDARD_100K;
                break;
            case FAST_400K:
                speedCode = LynxI2cConfigureChannelCommand.SpeedCode.FAST_400K;
                break;
            case FASTPLUS_1M:
                speedCode = LynxI2cConfigureChannelCommand.SpeedCode.FASTPLUS_1M;
                break;
            case HIGH_3_4M:
                speedCode = LynxI2cConfigureChannelCommand.SpeedCode.HIGH_3_4M;
                break;
        }
        LynxI2cConfigureChannelCommand command = new LynxI2cConfigureChannelCommand(hub, bus, speedCode);
        try {
            command.send();
        } catch (LynxNackException | InterruptedException e) {
            handleException(e);
        }
    }

    @Override
    public Manufacturer getManufacturer() {
        return hub.getManufacturer();
    }

    @Override
    public String getDeviceName() {
        return hub.getDeviceName();
    }

    @Override
    public String getConnectionInfo() {
        return hub.getConnectionInfo();
    }

    @Override
    public int getVersion() {
        return hub.getVersion();
    }

    @Override
    public void resetDeviceConfigurationForOpMode() {
        hub.resetDeviceConfigurationForOpMode();
    }

    @Override
    public void close() {
        hub.close();
    }
}

class HubEnhancerListener {
    private static final OpModeNotifications opModeNotifications = new OpModeNotifications();

    @OpModeRegistrar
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

class HubEnhancerUtils {
    static OpModeManagerImpl getOpModeManager() {
        return OpModeManagerImpl.getOpModeManagerOfActivity(AppUtil.getInstance().getRootActivity());
    }

    static HardwareMap getHardwareMap() {
        return getOpModeManager().getHardwareMap();
    }

    static void hotswapHardwareMap() {
        HardwareMap map = getHardwareMap();
        addExpansionHubExForEachLynxModule(map);
    }

    static void deswapHardwareMap() {
        HardwareMap map = getHardwareMap();
        removeExpansionHubExForEachLynxModule(map);
    }

    private static void addExpansionHubExForEachLynxModule(HardwareMap map) {
        HashMap<String, HubEnhancer> enhancedLynxModulesToInject = new HashMap<>();
        for (LynxModule module : map.getAll(LynxModule.class)) {
            if (!hwMapContainsEnhancedModule(module)) {
                enhancedLynxModulesToInject.put(getHwMapName(module), new HubEnhancer(module));
            }
        }
        for (Map.Entry<String, HubEnhancer> entry : enhancedLynxModulesToInject.entrySet()) {
            map.put(entry.getKey(), entry.getValue());
        }
    }

    private static void removeExpansionHubExForEachLynxModule(HardwareMap map) {
        HashMap<String, HubEnhancer> enhancedLynxModulesToRemove = new HashMap<>();
        for (HubEnhancer module : map.getAll(HubEnhancer.class)) {
            enhancedLynxModulesToRemove.put(getHwMapName(module), module);
        }
        if (!enhancedLynxModulesToRemove.isEmpty()) {
            for (Map.Entry<String, HubEnhancer> entry : enhancedLynxModulesToRemove.entrySet()) {
                map.remove(entry.getKey(), entry.getValue());
            }
        }
    }

    static String getHwMapName(HardwareDevice device) {
        return getHardwareMap().getNamesOf(device).iterator().next();
    }

    private static boolean hwMapContainsEnhancedModule(LynxModule module) {
        for(HubEnhancer enhancedModule : getHardwareMap().getAll(HubEnhancer.class)) {
            if(module.getModuleAddress() == enhancedModule.getStandardModule().getModuleAddress()) {
                return true;
            }
        }
        return false;
    }
}
