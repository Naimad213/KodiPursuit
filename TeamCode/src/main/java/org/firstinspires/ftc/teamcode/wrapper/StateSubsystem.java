package org.firstinspires.ftc.teamcode.wrapper;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.command.Priority;
import org.firstinspires.ftc.teamcode.command.Scheduler;
import org.firstinspires.ftc.teamcode.command.Subsystem;
import org.firstinspires.ftc.teamcode.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.hardware.PowerBudgeter;
import org.firstinspires.ftc.teamcode.util.KodiHardware;

import java.util.List;

/**
 * The beginner way to write a mechanism: extend this, pick a {@link Priority}, create motors with {@link #motor},
 * keep the mechanism in an enum of states, and put an {@code if / else if} on that state in {@link #update()}. There
 * are no ids, commands or lifecycle methods to learn. {@code update()} runs once per loop from the scheduler, and
 * afterwards every motor made by {@code motor(...)} is written through its {@link CachedMotor} (write caching plus
 * battery budgeting), so the beginner never calls a write method. A wrong motor name is added to the robot's problem
 * list instead of crashing. The priority decides the order the scheduler updates subsystems (most important first,
 * ties keep the order they were listed) and the {@link PowerBudgeter} tier of its motors (CRITICAL never shed, HIGH
 * treated like the drivetrain, NORMAL and LOW shed first when the battery sags). With plain states nothing competes
 * for a mechanism, so priority means update order and battery shedding only. {@link #register} (called by
 * {@code KodiRobot.add}) sorts by priority and gives each subsystem its scheduler id.
 */
public abstract class StateSubsystem implements Subsystem {
    private static final int MAX_MOTORS = 8;
    private static final double DEFAULT_DT = 0.01;

    private final Priority priority;
    private final HardwareMap hardwareMap;
    private final PowerBudgeter budgeter;
    private final List<String> problems;
    private final CachedMotor[] motors = new CachedMotor[MAX_MOTORS];
    private int motorCount;
    private int id = -1;
    private double lastDt = DEFAULT_DT;

    protected StateSubsystem(Priority priority, KodiRobot robot) {
        this(priority, robot.hardwareMap(), robot.budgeter(), robot.subsystemProblems());
    }

    protected StateSubsystem(Priority priority, HardwareMap hardwareMap, PowerBudgeter budgeter,
                             List<String> problems) {
        this.priority = priority != null ? priority : Priority.NORMAL;
        this.hardwareMap = hardwareMap;
        this.budgeter = budgeter != null ? budgeter : new PowerBudgeter();
        this.problems = problems;
    }

    protected abstract void update();

    protected final CachedMotor motor(String configurationName) {
        return motor(configurationName, false);
    }

    protected final CachedMotor motor(String configurationName, boolean reversed) {
        DcMotorEx raw = KodiHardware.safeGet(hardwareMap, DcMotorEx.class, configurationName,
                getClass().getSimpleName() + " motor", problems);
        CachedMotor m = new CachedMotor(raw, tier(), budgeter);
        m.configure(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD,
                DcMotor.RunMode.RUN_WITHOUT_ENCODER, DcMotor.ZeroPowerBehavior.BRAKE);
        if (motorCount >= MAX_MOTORS) {
            problems.add(getClass().getSimpleName() + " has more than " + MAX_MOTORS + " motors; the extra one is not written");
        } else {
            motors[motorCount++] = m;
        }
        return m;
    }

    private PowerBudgeter.PriorityTier tier() {
        switch (priority) {
            case CRITICAL:
                return PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS;
            case HIGH:
                return PowerBudgeter.PriorityTier.DRIVETRAIN;
            default:
                return PowerBudgeter.PriorityTier.AUXILIARY;
        }
    }

    public final Priority priority() {
        return priority;
    }

    @Override
    public final int subsystemId() {
        return id;
    }

    @Override
    public final void compute(double dtSeconds) {
        lastDt = dtSeconds > 0 ? dtSeconds : DEFAULT_DT;
        update();
    }

    @Override
    public final void writeActuators() {
        for (int i = 0; i < motorCount; i++) motors[i].flush(lastDt);
    }

    public static void register(Scheduler scheduler, StateSubsystem... subsystems) {
        int n = subsystems.length;
        StateSubsystem[] sorted = subsystems.clone();
        for (int i = 1; i < n; i++) {
            StateSubsystem s = sorted[i];
            int j = i - 1;
            while (j >= 0 && sorted[j].priority.ordinal() > s.priority.ordinal()) {
                sorted[j + 1] = sorted[j];
                j--;
            }
            sorted[j + 1] = s;
        }
        int next = scheduler.getSubsystemCount();
        for (StateSubsystem s : sorted) {
            if (s.id >= 0) continue;
            s.id = next++;
            scheduler.registerSubsystem(s);
        }
    }
}
