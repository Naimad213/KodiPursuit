# The scheduler

One `Scheduler` runs every subsystem of your OpMode from a single loop: no extra threads, no allocation while it
ticks. The path follower keeps its own background thread; the scheduler is for everything else (intake, lift, claw).

## One tick

`robot.update()` (or `scheduler.update()`, or `scheduler.tick(dt)` if you measure `dt` yourself) runs four stages:

1. **Bulk-cache hook**, if you set one with `setBulkCacheHook(...)`. `KodiRobot` leaves it unset because its
   odometry thread already clears the hub caches; use it with a hand-built `LynxHubManager`
   (`setBulkCacheHook(hubManager::clearBulkCaches)`).
2. **`readSensors(dt)`** on every subsystem.
3. **`compute(dt)`** on every subsystem: turn your state into a power.
4. **Power-budget hook**, if set with `setPowerBudgetHook(...)`, then **`writeActuators()`** on every subsystem.

## Priority is the id

Every subsystem has a unique `subsystemId()` from 0 to 15. The scheduler keeps subsystems sorted by id and runs each
stage from id 0 upwards, so **the lowest id is the most important**: it reads first, computes first and writes first.
The order does not depend on the order you register them in. Two subsystems with the same id throw a readable
`IllegalArgumentException` when registered; registering the same object twice is ignored. A motor's battery tier
(`CRITICAL_BALLISTICS`, `DRIVETRAIN`, `AUXILIARY`, chosen in `robot.motor(name, tier)`) decides who loses power first when
the battery sags.

## When something throws

Nothing thrown while ticking escapes. A subsystem or hook that throws is recorded: `getLastError()` holds the last
one, `getErrorCount()` counts them, and every other subsystem keeps running that tick.

## Cheat sheet

| | |
|---|---|
| `registerSubsystem(s)` / `registerSubsystems(...)` | Add subsystems (also `robot.add(...)`) |
| `tick(dt)` / `update()` | One tick with your `dt` / with a measured one |
| `setBulkCacheHook(r)` / `setPowerBudgetHook(c)` | Stage 1 and stage 4 hooks |
| `reset()` | Forget every subsystem and counter |
| `getTickCount()`, `getSubsystemCount()`, `getLastError()`, `getErrorCount()` | Introspection for telemetry and tests |

`robot.shutdown()` ticks once more, so set your mechanisms to off just before it and each subsystem writes that state
before the motors are released (`MyRobot.shutdown()` does this).
