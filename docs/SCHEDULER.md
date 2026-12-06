# The scheduler

One `Scheduler` runs every subsystem and command of your OpMode from a single loop: no extra threads, no
allocation while it ticks. The path follower keeps its own background thread; the scheduler is for everything
else.

![One tick: four stages](scheduler.svg)

## One tick

`robot.update()` (or `scheduler.update()`, or `scheduler.tick(dt)` if you measure `dt` yourself) runs:

1. **Bulk-cache hook**, if you set one with `setBulkCacheHook(...)`. `KodiRobot` leaves it unset because its
   odometry thread already clears the hub caches; use it with a hand-built `LynxHubManager`
   (`setBulkCacheHook(hubManager::clearBulkCaches)`).
2. **`readSensors(dt)`** on every subsystem, in registration order.
3. **Decide.** Triggers are polled (a trigger's commands start immediately), every active command runs once, any
   subsystem that no command owns gets its default command, then **`compute(dt)`** on every subsystem.
4. **Power-budget hook**, if set with `setPowerBudgetHook(...)`, then **`writeActuators()`** on every subsystem.

Registration order is the execution order, so it is deterministic. A command scheduled from inside another command
starts at once (`start()` runs immediately) but first runs on the next tick.

## Requirements

Every subsystem has a unique `subsystemId()` from 0 to 15, which is one bit of a 32-bit mask. A command's
`requirementsMask()` is the OR of the subsystems it owns:

| Build it with | It owns |
|---|---|
| a plain lambda, `runOnce`, `waitSeconds`, `follower.asCommand()` | nothing |
| `Commands.requiring(cmd, intake, lift)` | those subsystems (plus whatever `cmd` already owns) |
| `new CommandBase(intake) { ... }` | the subsystems passed to `super(...)` |
| `sequence`, `parallel`, `race`, `deadline`, `conditional`, `repeat`, `timeout`, `until`, `StateMachine` | the union of their parts |

`schedule(cmd)` cancels every running command whose mask overlaps `cmd`'s and then starts `cmd`. A command with an
empty mask never conflicts. Because a `sequence` owns everything its steps own, scheduling a command that needs one
of those subsystems cancels the **whole** sequence; keep long routines free of subsystems and put the mechanisms in
their own commands or triggers, as `AutoRoutine` does.

## Default commands

`setDefaultCommand(subsystem, command)` registers the subsystem and the command, which must own that subsystem. In
stage 3, whenever no command owns the subsystem, the default command is scheduled and run, and it returns the moment
the subsystem is free again. A default command that finishes is simply started again on the next tick.

## Triggers

```java
scheduler.registerTrigger(new Trigger(condition)
        .onRising(cmdA)         // condition became true
        .onFalling(cmdB)        // condition became false
        .whileHeld(cmdC));      // scheduled on true, cancelled on false
```

A trigger starts "false", so a condition that is already true on its first poll fires `onRising`. A trigger holds at
most 8 bindings; a condition that throws counts as false and the exception is recorded.

## Limits and errors

| | |
|---|---|
| `MAX_SUBSYSTEMS` | 16 (ids 0 to 15). Two subsystems with the same id throw `IllegalArgumentException` when registered. |
| `MAX_ACTIVE_COMMANDS` | 32. A command that does not fit is dropped and reported in `getLastError()`. |
| `MAX_TRIGGERS` | 32 (registering more throws). |

Nothing thrown by a command, trigger, hook or subsystem during a tick escapes: it is stored in `getLastError()`,
counted in `getErrorCount()`, a throwing command is cancelled, and everything else keeps running.

## The beginner path: states and priority

A beginner never touches ids, masks or commands. A `StateSubsystem` (in `wrapper/`) has an enum of states and one
`update()` with `if`s; `KodiRobot.add(a, b, c)` (`StateSubsystem.register`) sorts the batch by `Priority` (CRITICAL,
HIGH, NORMAL, LOW; ties keep the order given), hands out ids 0, 1, 2 ... in that order, and registers them. Because
the stages run subsystems in registration order, the most important one is read, computed and written first. The
priority also picks the battery tier of the motors it creates (CRITICAL never shed, HIGH like the drivetrain, NORMAL
and LOW shed first). Plain states have no mutual exclusion to arbitrate, so priority means update order and battery
shedding; the requirement masks above stay for Level 2, where commands compete for a mechanism. Mixing styles is
fine as long as no explicit id collides with one `add` handed out (it throws a readable error).

## Cheat sheet

| | |
|---|---|
| `schedule(cmd)` / `cancel(cmd)` / `cancelAll()` | Start, stop one, stop everything (each cancelled command gets `cancel()`) |
| `isScheduled(cmd)` / `isIdle()` | Is it running / is nothing running (default commands count) |
| `registerSubsystem(s)` / `registerSubsystems(...)` | Add subsystems in execution order |
| `setDefaultCommand(s, cmd)` | Run `cmd` whenever nobody owns `s` |
| `registerTrigger(t)` | Poll `t` every tick |
| `tick(dt)` / `update()` | One tick with your `dt` / with a measured one |
| `reset()` | Forget everything (commands, triggers, subsystems, counters) |
| `getTickCount()`, `getActiveCommandCount()`, `getClaimedMask()` | Introspection for telemetry and tests |

`robot.shutdown()` cancels every command and ticks once more, so each subsystem writes its stopped state before the
motors are released.
