package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.utils.Allocations;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

/**
 * Checks the 100 ms telemetry window on a virtual clock, the fixed-point formatting (rounding, sign, NaN,
 * infinity, overflow), the primitive pose line, hand-off to the real Telemetry, and zero allocation per frame.
 */
public class TelemetryCompactTest {
    private final List<String> calls = new ArrayList<>();

    private Telemetry fakeTelemetry() {
        return (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(), new Class<?>[]{Telemetry.class},
                (proxy, method, args) -> {
                    calls.add(method.getName() + (args == null ? "" : ":" + args[0]));
                    if (method.getName().equals("update")) return Boolean.TRUE;
                    return method.getReturnType() == boolean.class ? (Object) Boolean.FALSE : null;
                });
    }

    private static String value(TelemetryCompact t, int slot) {
        return t.getSlotValue(slot).toString();
    }

    @Test
    public void theWindowOpensEveryHundredMilliseconds() {
        TelemetryCompact t = new TelemetryCompact(null);
        long base = 5_000_000_000L;
        assertTrue(t.beginTick(base));
        assertFalse(t.beginTick(base + 50_000_000L));
        assertFalse(t.beginTick(base + 99_000_000L));
        assertTrue(t.beginTick(base + 100_000_000L));
        assertEquals(2, t.getSkippedTickCount());
    }

    @Test
    public void aHundredHertzLoopSendsAboutTenFramesPerSecond() {
        TelemetryCompact t = new TelemetryCompact(null);
        for (int i = 0; i < 101; i++) {
            t.advanceClockSeconds(0.01);
            if (t.beginTick()) t.commitTick();
        }
        assertEquals(11, t.getTransmittedPacketCount());
        assertEquals(90, t.getSkippedTickCount());
        assertTrue(t.isVirtualClockActive());
    }

    @Test
    public void theIntervalNeverGoesBelowFiftyMilliseconds() {
        assertEquals(50_000_000L, new TelemetryCompact(null, 5).getTransmissionIntervalNs());
        assertEquals(100_000_000L, new TelemetryCompact(null).getTransmissionIntervalNs());
        assertEquals(250_000_000L, new TelemetryCompact(null, 250).getTransmissionIntervalNs());
    }

    @Test
    public void numbersAreRoundedAndSignedLikePrintf() {
        TelemetryCompact t = new TelemetryCompact(null);
        assertTrue(t.beginTick(1L));
        t.addDouble("a", 1.5, 3);
        t.addDouble("b", -12.34, 3);
        t.addDouble("c", 0.05, 3);
        t.addDouble("d", -0.0004, 3);
        t.addDouble("e", 0.125, 2);
        t.addDouble("f", 7.0, 0);
        t.addDouble("g", 1.0, 9);
        t.addDouble("h", 2.6, -1);
        assertEquals("1.500", value(t, 0));
        assertEquals("-12.340", value(t, 1));
        assertEquals("0.050", value(t, 2));
        assertEquals("0.000", value(t, 3));
        assertEquals("0.13", value(t, 4));
        assertEquals("7", value(t, 5));
        assertEquals("1.000000", value(t, 6));
        assertEquals("3", value(t, 7));
        assertEquals("a", t.getSlotCaption(0));
        assertEquals(8, t.getActiveSlotCount());
    }

    @Test
    public void badNumbersPrintAsWordsInsteadOfThrowing() {
        TelemetryCompact t = new TelemetryCompact(null);
        assertTrue(t.beginTick(1L));
        t.addDouble("nan", Double.NaN, 2);
        t.addDouble("inf", Double.POSITIVE_INFINITY, 2);
        t.addDouble("ninf", Double.NEGATIVE_INFINITY, 2);
        t.addDouble("big", 1e300, 2);
        t.addDouble("nbig", -1e300, 2);
        assertEquals("NaN", value(t, 0));
        assertEquals("Inf", value(t, 1));
        assertEquals("-Inf", value(t, 2));
        assertEquals("OVR", value(t, 3));
        assertEquals("-OVR", value(t, 4));
    }

    @Test
    public void integersAndPosesFormatWithoutStrings() {
        TelemetryCompact t = new TelemetryCompact(null);
        assertTrue(t.beginTick(1L));
        t.addInt("min", Integer.MIN_VALUE);
        t.addInt("zero", 0);
        t.addPose("pose", 120.54, -30.0, 90.0);
        assertEquals("-2147483648", value(t, 0));
        assertEquals("0", value(t, 1));
        assertEquals("(120.5, -30.0, 90.0 deg)", value(t, 2));
    }

    @Test
    public void nothingIsRecordedWhileTheWindowIsClosed() {
        TelemetryCompact t = new TelemetryCompact(null);
        assertTrue(t.beginTick(1L));
        t.addInt("first", 1);
        assertTrue(t.commitTick());
        assertFalse(t.commitTick());
        assertFalse(t.beginTick(2L));
        t.addInt("ignored", 2);
        assertFalse(t.isWindowOpenThisTick());
        assertFalse(t.commitTick());
        assertEquals(1, t.getTransmittedPacketCount());
    }

    @Test
    public void framesGoToTheRealTelemetryOnlyWhenTheWindowIsOpen() {
        Telemetry fake = fakeTelemetry();
        TelemetryCompact t = new TelemetryCompact(fake);
        assertEquals("setMsTransmissionInterval:100", calls.get(0));

        assertTrue(t.beginTick(1L));
        t.addInt("count", 3);
        t.addBoolean("ok", true);
        t.addNumber("v", "%.1f", 2.25);
        t.addNumber("w", "%5.1f", 2.25);
        t.addData("text", "hello");
        assertTrue(t.commitTick());
        assertFalse(t.beginTick(2L));
        t.addInt("dropped", 4);
        assertFalse(t.commitTick());

        assertEquals("[setMsTransmissionInterval:100, addData:count, addData:ok, addData:v, addData:w, addData:text, update]",
                calls.toString());
        assertEquals(1, t.getTransmittedPacketCount());
    }

    @Test
    public void switchingBackToTheWallClockOpensTheNextWindowAtOnce() {
        TelemetryCompact t = new TelemetryCompact(null);
        t.advanceClockSeconds(0.01);
        assertTrue(t.beginTick());
        t.useWallClock();
        assertFalse(t.isVirtualClockActive());
        assertTrue(t.beginTick());
    }

    @Test
    public void moreThanThirtyTwoLinesDoNotThrow() {
        TelemetryCompact t = new TelemetryCompact(null);
        assertTrue(t.beginTick(1L));
        for (int i = 0; i < 40; i++) t.addInt("line" + i, i);
        assertEquals(TelemetryCompact.MAX_PREALLOCATED_SLOTS, t.getActiveSlotCount());
    }

    @Test
    public void aFrameDoesNotAllocate() {
        assumeTrue(Allocations.supported());

        TelemetryCompact t = new TelemetryCompact(null);
        for (int i = 0; i < 20_000; i++) frame(t, i);

        long before = Allocations.currentThreadBytes();
        for (int i = 0; i < 20_000; i++) frame(t, i);
        long grown = Allocations.currentThreadBytes() - before;
        assertTrue("allocated " + grown + " bytes over 20000 frames", grown < 20_000);
    }

    private static void frame(TelemetryCompact t, int i) {
        t.advanceClockSeconds(0.1);
        if (!t.beginTick()) return;
        t.addDouble("speed", i * 0.37, 2);
        t.addInt("count", i);
        t.addPose("pose", i * 1.5, -i * 0.5, i % 360);
        t.addBoolean("ok", true);
        t.commitTick();
    }

    @Test
    public void tinyNumbersPrintWithoutExponentOrNegativeZero() {
        TelemetryCompact t = new TelemetryCompact(null);
        assertTrue(t.beginTick(1L));
        t.addDouble("belowLastDigit", -1e-7, 6);
        t.addDouble("lastDigit", -1e-6, 6);
        t.addData("small", Double.valueOf(1.2e-8));
        t.addData("negative", Double.valueOf(-1e-6));
        assertEquals("0.000000", value(t, 0));
        assertEquals("-0.000001", value(t, 1));
        assertEquals("0.000", value(t, 2));
        assertEquals("0.000", value(t, 3));
    }

    @Test
    public void boxedDoublesReachTheRealTelemetryAsPlainDecimals() {
        List<String> values = new ArrayList<>();
        Telemetry recording = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class}, (proxy, method, args) -> {
                    if (method.getName().equals("addData")) values.add(String.valueOf(args[1]));
                    if (method.getName().equals("update")) return Boolean.TRUE;
                    return method.getReturnType() == boolean.class ? (Object) Boolean.FALSE : null;
                });
        TelemetryCompact t = new TelemetryCompact(recording);
        assertTrue(t.beginTick(1L));
        t.addData("small", Double.valueOf(1.2e-8));
        t.addData("negative", Double.valueOf(-1e-6));
        assertEquals("[0.000, 0.000]", values.toString());
    }
}
