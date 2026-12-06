package org.firstinspires.ftc.teamcode.command;

import java.util.function.BooleanSupplier;

/**
 * Watches a boolean condition and schedules commands on its edges: {@link #onRising} when it turns true,
 * {@link #onFalling} when it turns false, {@link #whileHeld} scheduled on the rising edge and cancelled on
 * the falling edge. Register it with {@link Scheduler#registerTrigger} and it is polled once per tick before
 * the commands run. A trigger starts "false", so a condition already true at its first poll counts as a rising
 * edge. Bindings are stored in a fixed table (at most {@value #MAX_BINDINGS}) so polling never allocates, and a
 * condition that throws is treated as false and reported through {@link Scheduler#getLastError()}.
 */
public final class Trigger {
    public static final int MAX_BINDINGS = 8;

    private static final int RISING = 0;
    private static final int FALLING = 1;
    private static final int HELD = 2;

    private final BooleanSupplier condition;
    private final int[] kinds = new int[MAX_BINDINGS];
    private final Command[] commands = new Command[MAX_BINDINGS];
    private int count;
    private boolean previous;

    public Trigger(BooleanSupplier condition) {
        this.condition = condition;
    }

    public Trigger onRising(Command c) {
        return bind(RISING, c);
    }

    public Trigger onFalling(Command c) {
        return bind(FALLING, c);
    }

    public Trigger whileHeld(Command c) {
        return bind(HELD, c);
    }

    private Trigger bind(int kind, Command c) {
        if (c == null) return this;
        if (count >= MAX_BINDINGS) throw new IllegalStateException("A trigger holds at most " + MAX_BINDINGS + " bindings");
        kinds[count] = kind;
        commands[count] = c;
        count++;
        return this;
    }

    void poll(Scheduler scheduler) {
        boolean now;
        try {
            now = condition.getAsBoolean();
        } catch (RuntimeException ex) {
            scheduler.recordError(ex);
            now = false;
        }
        if (now == previous) return;
        previous = now;
        for (int i = 0; i < count; i++) {
            int kind = kinds[i];
            if (now) {
                if (kind == RISING || kind == HELD) scheduler.schedule(commands[i]);
            } else if (kind == FALLING) {
                scheduler.schedule(commands[i]);
            } else if (kind == HELD) {
                scheduler.cancel(commands[i]);
            }
        }
    }

    void reset() {
        previous = false;
    }
}
