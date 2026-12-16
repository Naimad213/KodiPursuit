package org.firstinspires.ftc.teamcode.kodi.utils;

import java.lang.reflect.Method;

/**
 * Reads how many bytes the calling thread has allocated so tests can prove a loop allocates nothing. It reaches
 * {@code java.lang.management.ManagementFactory} and the HotSpot-only {@code com.sun.management.ThreadMXBean} only
 * through reflection, because Android Studio compiles unit tests against android.jar, which has neither class;
 * {@link #supported()} is false where that API is missing and the allocation tests skip themselves.
 */
public final class Allocations {
    private Allocations() {
    }

    private static final Object BEAN;
    private static final Method BYTES;

    static {
        Object bean = null;
        Method bytes = null;
        try {
            Class<?> type = Class.forName("com.sun.management.ThreadMXBean");
            Object candidate = Class.forName("java.lang.management.ManagementFactory").getMethod("getThreadMXBean").invoke(null);
            if (type.isInstance(candidate) && (Boolean) type.getMethod("isThreadAllocatedMemorySupported").invoke(candidate)) {
                bytes = type.getMethod("getThreadAllocatedBytes", long.class);
                bean = candidate;
            }
        } catch (ReflectiveOperationException | RuntimeException | LinkageError e) {
            bean = null;
            bytes = null;
        }
        BEAN = bean;
        BYTES = bytes;
    }

    public static boolean supported() {
        return BEAN != null;
    }

    public static long currentThreadBytes() {
        try {
            return (Long) BYTES.invoke(BEAN, Thread.currentThread().getId());
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException(e);
        }
    }
}
