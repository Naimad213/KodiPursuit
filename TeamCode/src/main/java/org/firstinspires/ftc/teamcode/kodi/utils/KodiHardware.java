package org.firstinspires.ftc.teamcode.kodi.utils;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

/**
 * Hardware lookup that reports problems in plain words instead of throwing from deep inside init. {@code safeGet} finds
 * a device by configuration name and appends a readable message (what it was for, what name, what type) to a list
 * instead of throwing; {@code setAllBulkCaching} puts every Lynx hub into one bulk-caching mode.
 */
public final class KodiHardware {
    private KodiHardware() {
    }

    public static <T> T safeGet(HardwareMap hw, Class<? extends T> type, String name,
                                String what, List<String> errors) {
        if (hw == null) {
            errors.add("HardwareMap is null (pass the OpMode's hardwareMap)");
            return null;
        }
        if (name == null || name.trim().isEmpty()) {
            errors.add("No configuration name given for the " + what);
            return null;
        }
        try {
            return hw.get(type, name);
        } catch (RuntimeException e) {
            errors.add("Could not find the " + what + " named '" + name + "' ("
                    + type.getSimpleName() + ") in the robot configuration. Check the spelling and "
                    + "that it is set up on the Driver Station.");
            return null;
        }
    }

    public static void setAllBulkCaching(HardwareMap hw, LynxModule.BulkCachingMode mode, List<String> errors) {
        if (hw == null) return;
        try {
            for (LynxModule hub : hw.getAll(LynxModule.class)) hub.setBulkCachingMode(mode);
        } catch (RuntimeException e) {
            if (errors != null) errors.add("Could not set hub bulk caching to " + mode + ": " + e.getMessage());
        }
    }
}
