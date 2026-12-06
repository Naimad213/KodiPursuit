package org.firstinspires.ftc.teamcode.command;

import java.util.Arrays;
import java.util.function.BooleanSupplier;

/**
 * Building blocks for {@link Command}s (runOnce, run, waitSeconds, waitUntil, sequence, parallel, race,
 * deadline, until, timeout, conditional, repeat, requiring). Import it statically for a compact style.
 * Every combinator owns the union of its children's requirements and allocates only when it is built,
 * never while the {@link Scheduler} is ticking.
 */
public final class Commands {
    private Commands() {
    }

    public static Command runOnce(Runnable r) {
        return dt -> {
            r.run();
            return true;
        };
    }

    public static Command run(Runnable r) {
        return dt -> {
            r.run();
            return false;
        };
    }

    public static Command waitSeconds(double seconds) {
        return new Command() {
            private double elapsed;

            @Override
            public void start() {
                elapsed = 0;
            }

            @Override
            public boolean run(double dt) {
                elapsed += dt;
                return elapsed >= seconds;
            }
        };
    }

    public static Command waitUntil(BooleanSupplier condition) {
        return dt -> condition.getAsBoolean();
    }

    public static Command waitForever() {
        return dt -> false;
    }

    public static Command requiring(Command c, Subsystem... subsystems) {
        int mask = c.requirementsMask();
        for (Subsystem s : subsystems) mask |= s.requirementMask();
        final int owned = mask;
        return new Command() {
            @Override
            public void start() {
                c.start();
            }

            @Override
            public boolean run(double dt) {
                return c.run(dt);
            }

            @Override
            public void cancel() {
                c.cancel();
            }

            @Override
            public int requirementsMask() {
                return owned;
            }
        };
    }

    public static Command sequence(Command... commands) {
        final int owned = maskOf(commands);
        return new Command() {
            private int index;
            private boolean started;

            @Override
            public void start() {
                index = 0;
                started = false;
            }

            @Override
            public boolean run(double dt) {
                double d = dt;
                while (index < commands.length) {
                    if (!started) {
                        commands[index].start();
                        started = true;
                    }
                    if (!commands[index].run(d)) return false;
                    index++;
                    started = false;
                    d = 0;
                }
                return true;
            }

            @Override
            public void cancel() {
                if (started && index < commands.length) commands[index].cancel();
            }

            @Override
            public int requirementsMask() {
                return owned;
            }
        };
    }

    public static Command parallel(Command... commands) {
        final int owned = maskOf(commands);
        final boolean[] done = new boolean[commands.length];
        return new Command() {
            @Override
            public void start() {
                Arrays.fill(done, false);
                for (Command c : commands) c.start();
            }

            @Override
            public boolean run(double dt) {
                boolean all = true;
                for (int i = 0; i < commands.length; i++) {
                    if (done[i]) continue;
                    if (commands[i].run(dt)) done[i] = true; else all = false;
                }
                return all;
            }

            @Override
            public void cancel() {
                for (int i = 0; i < commands.length; i++) if (!done[i]) commands[i].cancel();
            }

            @Override
            public int requirementsMask() {
                return owned;
            }
        };
    }

    public static Command race(Command... commands) {
        final int owned = maskOf(commands);
        return new Command() {
            private boolean finished;

            @Override
            public void start() {
                finished = false;
                for (Command c : commands) c.start();
            }

            @Override
            public boolean run(double dt) {
                if (commands.length == 0) return true;
                int winner = -1;
                for (int i = 0; i < commands.length && winner < 0; i++) {
                    if (commands[i].run(dt)) winner = i;
                }
                if (winner < 0) return false;
                for (int i = 0; i < commands.length; i++) if (i != winner) commands[i].cancel();
                finished = true;
                return true;
            }

            @Override
            public void cancel() {
                if (!finished) for (Command c : commands) c.cancel();
            }

            @Override
            public int requirementsMask() {
                return owned;
            }
        };
    }

    public static Command deadline(Command main, Command... others) {
        final int owned = main.requirementsMask() | maskOf(others);
        final boolean[] done = new boolean[others.length];
        return new Command() {
            private boolean finished;

            @Override
            public void start() {
                Arrays.fill(done, false);
                finished = false;
                main.start();
                for (Command c : others) c.start();
            }

            @Override
            public boolean run(double dt) {
                for (int i = 0; i < others.length; i++) {
                    if (!done[i] && others[i].run(dt)) done[i] = true;
                }
                if (!main.run(dt)) return false;
                for (int i = 0; i < others.length; i++) if (!done[i]) others[i].cancel();
                finished = true;
                return true;
            }

            @Override
            public void cancel() {
                if (finished) return;
                main.cancel();
                for (int i = 0; i < others.length; i++) if (!done[i]) others[i].cancel();
            }

            @Override
            public int requirementsMask() {
                return owned;
            }
        };
    }

    public static Command until(Command c, BooleanSupplier stopWhen) {
        return race(c, waitUntil(stopWhen));
    }

    public static Command timeout(Command c, double seconds) {
        return race(c, waitSeconds(seconds));
    }

    public static Command conditional(BooleanSupplier condition, Command ifTrue, Command ifFalse) {
        final int owned = ifTrue.requirementsMask() | ifFalse.requirementsMask();
        return new Command() {
            private Command chosen = ifFalse;
            private boolean finished;

            @Override
            public void start() {
                chosen = condition.getAsBoolean() ? ifTrue : ifFalse;
                finished = false;
                chosen.start();
            }

            @Override
            public boolean run(double dt) {
                finished = chosen.run(dt);
                return finished;
            }

            @Override
            public void cancel() {
                if (!finished) chosen.cancel();
            }

            @Override
            public int requirementsMask() {
                return owned;
            }
        };
    }

    public static Command repeat(int times, Command c) {
        return new Command() {
            private int count;
            private boolean started;

            @Override
            public void start() {
                count = 0;
                started = false;
            }

            @Override
            public boolean run(double dt) {
                if (count >= times) return true;
                if (!started) {
                    c.start();
                    started = true;
                }
                if (!c.run(dt)) return false;
                started = false;
                return ++count >= times;
            }

            @Override
            public void cancel() {
                if (started) c.cancel();
            }

            @Override
            public int requirementsMask() {
                return c.requirementsMask();
            }
        };
    }

    private static int maskOf(Command[] commands) {
        int mask = 0;
        for (Command c : commands) mask |= c.requirementsMask();
        return mask;
    }
}
