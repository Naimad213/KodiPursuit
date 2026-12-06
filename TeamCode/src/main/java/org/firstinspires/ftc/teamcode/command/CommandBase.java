package org.firstinspires.ftc.teamcode.command;

/**
 * Class-style command for people who prefer a lifecycle to a lambda: override {@link #init()},
 * {@link #execute(double)}, {@link #isFinished()} and {@link #end(boolean)}. It adapts to {@link Command}, so
 * it runs on the {@link Scheduler} and inside every combinator. Pass the subsystems it owns to the
 * constructor; {@code end(false)} runs when it finishes by itself and {@code end(true)} when it is interrupted.
 */
public abstract class CommandBase implements Command {
    private final int requirements;

    protected CommandBase(Subsystem... required) {
        int mask = 0;
        for (Subsystem s : required) mask |= s.requirementMask();
        this.requirements = mask;
    }

    public void init() {
    }

    public void execute(double dt) {
    }

    public boolean isFinished() {
        return false;
    }

    public void end(boolean interrupted) {
    }

    @Override
    public final void start() {
        init();
    }

    @Override
    public final boolean run(double dt) {
        execute(dt);
        if (!isFinished()) return false;
        end(false);
        return true;
    }

    @Override
    public final void cancel() {
        end(true);
    }

    @Override
    public final int requirementsMask() {
        return requirements;
    }
}
