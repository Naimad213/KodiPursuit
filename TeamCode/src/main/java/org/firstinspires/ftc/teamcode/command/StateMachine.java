package org.firstinspires.ftc.teamcode.command;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;

/**
 * A small state machine whose states are {@link Command}s. It is a {@link Command} itself, so it runs on the
 * {@link Scheduler} or inside any combinator, and it owns the union of its states' requirements. Each state runs
 * its command; at most one transition happens per loop, and transitions are checked in the order they were
 * added. {@link #whenDone} moves on when the state's command finishes, {@link #when} on a condition, and
 * entering a {@link #terminal} state finishes the whole machine.
 */
public final class StateMachine<S> implements Command {
    private static final class Transition<S> {
        final S from, to;
        final BooleanSupplier condition;

        Transition(S from, BooleanSupplier condition, S to) {
            this.from = from;
            this.condition = condition;
            this.to = to;
        }
    }

    private final S initial;
    private final Map<S, Command> states = new HashMap<>();
    private final List<Transition<S>> transitions = new ArrayList<>();
    private final Set<S> terminal = new HashSet<>();
    private S current;
    private boolean stateDone;
    private int requirements;

    public StateMachine(S initial) {
        this.initial = initial;
        this.current = initial;
    }

    public StateMachine<S> state(S s, Command c) {
        states.put(s, c);
        requirements |= c.requirementsMask();
        return this;
    }

    public StateMachine<S> state(S s, Runnable r) {
        return state(s, Commands.run(r));
    }

    public StateMachine<S> when(S from, BooleanSupplier condition, S to) {
        transitions.add(new Transition<>(from, condition, to));
        return this;
    }

    public StateMachine<S> whenDone(S from, S to) {
        transitions.add(new Transition<>(from, null, to));
        return this;
    }

    public StateMachine<S> terminal(S s) {
        terminal.add(s);
        return this;
    }

    public S getState() {
        return current;
    }

    @Override
    public void start() {
        current = initial;
        enter(current);
    }

    private void enter(S s) {
        stateDone = false;
        Command c = states.get(s);
        if (c != null && !terminal.contains(s)) c.start();
    }

    @Override
    public boolean run(double dt) {
        if (terminal.contains(current)) return true;

        Command c = states.get(current);
        if (c != null && !stateDone) stateDone = c.run(dt);

        for (int i = 0; i < transitions.size(); i++) {
            Transition<S> t = transitions.get(i);
            if (!t.from.equals(current)) continue;
            boolean fire = t.condition == null ? stateDone : t.condition.getAsBoolean();
            if (!fire) continue;
            if (c != null && !stateDone) c.cancel();
            current = t.to;
            enter(current);
            break;
        }
        return terminal.contains(current);
    }

    @Override
    public void cancel() {
        Command c = states.get(current);
        if (c != null && !stateDone && !terminal.contains(current)) c.cancel();
    }

    @Override
    public int requirementsMask() {
        return requirements;
    }
}
