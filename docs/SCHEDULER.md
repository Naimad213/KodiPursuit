# The scheduler

One scheduler runs every subsystem of your OpMode from a single loop: no extra threads, no allocation while it
ticks. You never touch it directly: `robot.add(...)` registers your `KodiSubsystem`s and `robot.update()` ticks it (at
most once every 5 ms). The path follower runs from its own timer; the scheduler is for everything else (intake, lift,
claw). This page explains what happens inside, which is also what the JVM tests check.

## One tick

`robot.update()` runs four stages:

1. **Bulk-cache hook**, unused by `KodiRobot` because its odometry timer already clears the hub caches.
2. **`readSensors(dt)`** on every subsystem.
3. **`compute(dt)`** on every subsystem: turn your state into a power.
4. **Power-budget hook**, then **`writeActuators()`** on every subsystem.

## Priority is the id

Every subsystem has a unique `subsystemId()` from 0 to 15. The scheduler keeps subsystems sorted by id and runs each
stage from id 0 upwards, so **the lowest id is the most important**: it reads first, computes first and writes first.
The order does not depend on the order you register them in. Two subsystems with the same id throw a readable
`IllegalArgumentException` when registered; registering the same object twice is ignored. A motor's battery tier
(`CRITICAL`, `DRIVETRAIN`, `AUXILIARY`, chosen in `robot.motor(name, reversed, tier)`) decides who loses power first when
the battery sags.

## When something throws

Nothing thrown while ticking escapes. A subsystem or hook that throws is recorded: `getLastError()` holds the last
one, `getErrorCount()` counts them, and every other subsystem keeps running that tick.

## What you call

| | |
|---|---|
| `robot.add(subsystem...)` | Register your subsystems (they extend `KodiSubsystem`) |
| `robot.update()` | One tick with a measured `dt` (skipped if less than 5 ms passed since the last one) |

`robot.shutdown()` ticks once more, so set your mechanisms to off just before it and each subsystem writes that state
before the motors are released (`MyRobot.shutdown()` does this).
