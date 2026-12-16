# How the method chain works

The README's section "How `goTo` and the pursuit work" is the full guide; this page is the short version.

```java
follower.goTo(600, 0).goTo(600, 600, 90).execute();
```

![Lookahead](lookahead.svg)

## Three phases

1. **Queue.** Each `goTo(...)` adds a waypoint to a list and returns the *same* follower object. That is the
   whole trick behind chaining: `a.goTo(1).goTo(2)` is just `a.goTo(1); a.goTo(2);` written on one line.
   Points with a non-finite x or y are ignored.
2. **Start.** `execute()` takes the list (and empties it, so the next chain starts clean) and starts the
   path from a timer. It returns right away.
3. **Follow.** About 100 times a second the timer reads the pose, picks a follow point, turns the error
   into motor power, and checks whether the waypoint was reached.

## What happens each 10 ms

- **Follow point F.** The robot R is projected onto the segment from the previous waypoint A to the
  target B, giving P. F is `targetR + targetT * d` further along the segment, where `d` is how far R is from
  the line. Far from the line, the lookahead is longer, which pulls the robot back faster. Within `targetR`
  of B (or if F would pass B) the follower aims at B itself.
- **Speed.** Each axis (X, Y, rotation) has its own profile: speed ramps up at `*A` per second to `*V`, and
  inside `*Br` of the goal it follows an arctan curve down to zero. `Br` is in mm for X/Y and degrees for rotation.
- **Waypoint reached.** A waypoint **with an angle**, and the **last** one, count as reached when the robot is within
  `toleranceXY` mm and `toleranceR` degrees. Any other waypoint counts when the robot is within `targetR`.

## Rules worth knowing

| Call | Blocks? | Notes |
|---|---|---|
| `goTo(x, y)` | no | Pass-through waypoint, heading target unchanged |
| `goTo(x, y, deg)` | no | Precision stop that also turns to `deg` |
| `execute()` | no | Ignored while a path is running (the points you queued are dropped) |
| `busy()` / `finished()` | no | `busy()` is true while a path runs, `finished()` is its opposite |
| `nearTarget(r)` | no | True when the robot is about to stop within `r` mm of the last waypoint |
| `status()` | no | `FINISHED`, `TIMED_OUT`, `LOCALIZATION_LOST`, `KILLED`, ... |
| `kill()` | briefly | Stops the path and the robot now |
| `shutdown()` | briefly | `kill()` plus stops the odometry thread; call at the end of the OpMode |

A path ends early (and the motors stop) on a per-waypoint timeout, lost localization, or `kill()`.
