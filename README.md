# KodiPursuit

A pure-pursuit path follower for FTC robots, built to be easy to read and quick to tune. You describe your
hardware once, run **one** tuner OpMode, and drive. It works with a mecanum drivetrain and either a
**goBILDA Pinpoint** or **two dead wheels + the Control Hub IMU**. It also runs your mechanisms alongside the
path (subsystems, one scheduler, plain `switch` and `if` for the steps), so an autonomous is one readable file. Built on FTC SDK 12.

> **Units everywhere: millimetres and degrees.** Heading is counter-clockwise positive, 0 to 360.
> At heading 0: **+X is the robot's right, +Y is forward.** The robot starts an OpMode at (0, 0) facing 0.

Follow the steps in order. Each one ends with how to tell it worked.

1. [Install](#step-1-install)
2. [Name your hardware](#step-2-name-your-hardware)
3. [Describe your robot](#step-3-describe-your-robot): [Pinpoint](#option-a-gobilda-pinpoint) or [two wheels + IMU](#option-b-two-dead-wheels--control-hub-imu)
4. [Run the tuner](#step-4-run-the-tuner)
5. [Save your numbers](#step-5-save-your-numbers)
6. [Drive your first path](#step-6-drive-your-first-path)
7. [Try the sample auto](#step-7-try-the-sample-auto)
8. [Write your first subsystem](#step-8-write-your-first-subsystem-states-and-priority)
9. [Telemetry](#step-9-telemetry-at-10-hz)
10. [Predicted stop point and the Kalman filter](#predicted-stop-point) · [Troubleshooting](#troubleshooting) · [Upgrading](#upgrading)

---

## Step 1: Install

Add the library from JitPack in your `build.dependencies.gradle`. FTC Dashboard must also be a dependency (it is
in the stock FTC project); the tuning values show up there.

```groovy
dependencies {
    implementation 'com.github.Naimad213:KodiPursuit:1.0.3'
}
```

**Worked when:** the project syncs and `import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;` resolves.

## Step 2: Name your hardware

Open the Robot Configuration on the Driver Station and give every device a name. The names below are only
examples; whatever you choose here is what you type in Step 3.

| Device | Example name | Notes |
|---|---|---|
| 4 drive motors | `frontLeft`, `frontRight`, `backLeft`, `backRight` | |
| goBILDA Pinpoint (Option A) | `pinpoint` | I2C device "goBILDA Pinpoint Odometry Computer" |
| Vertical (forward) dead wheel (Option B) | `verticalEncoder` | Configured as a **motor** on the port the pod's encoder cable is plugged into |
| Horizontal (strafe) dead wheel (Option B) | `horizontalEncoder` | Same: a motor entry on its encoder port |
| Control Hub IMU (Option B) | `imu` | The default; change it with `.imuName("...")` |
| Intake motor (Step 7, optional) | `intake` | A motor |

**Worked when:** the Driver Station shows the configuration as active with no red devices.

## Step 3: Describe your robot

Everything about your robot goes into one `KodiRobot.Builder`. Pick the option that matches your localization.
If a name is wrong, `build()` does **not** crash: every problem is listed on telemetry and the follower does
nothing until you fix them. (`.strict()` makes it throw one exception that lists them all, if you prefer.)

### Option A: goBILDA Pinpoint

```java
KodiRobot robot = new KodiRobot.Builder(hardwareMap, telemetry)
        .mecanum("frontLeft", "frontRight", "backLeft", "backRight")
        .reverseMotors(false, false, false, false)   // filled in by tuner test 1
        .pinpoint("pinpoint", -84, -168)             // pod offsets in mm, see below
        .build();
```

The two numbers are where the pods sit relative to the point the robot turns around, exactly as in the goBILDA
Pinpoint documentation: the **X (forward) pod's sideways offset, left is positive**, and the **Y (strafe) pod's
forward offset, forward is positive**. Measure them in millimetres from the centre of the robot.

The Pinpoint's own axes are X forward / Y left. KodiPursuit uses X right / Y forward. If the localization check
(tuner test 2) says the axes are swapped, add `.pinpointForwardIsX(true)` and it converts position **and** velocity.
Other pods or encoder directions: `.pinpoint(name, xMm, yMm, pods, xDirection, yDirection)`.

### Option B: two dead wheels + Control Hub IMU

```java
KodiRobot robot = new KodiRobot.Builder(hardwareMap, telemetry)
        .mecanum("frontLeft", "frontRight", "backLeft", "backRight")
        .reverseMotors(false, false, false, false)   // filled in by tuner test 1
        .twoWheel("verticalEncoder", "horizontalEncoder",
                RevHubOrientationOnRobot.LogoFacingDirection.UP,        // which way the hub's logo faces
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)    // which way its USB ports face
        .encoderDirections(false, false)             // flip one if it counts backwards (tuner test 2)
        .podOffsets(0, -120)                         // pod offsets in mm, see below
        .build();
```

- **Hub orientation** is how the Control Hub is mounted on your robot. The IMU gives the heading; the pods give
  distance. If the heading goes the wrong way during the localization check, the orientation is wrong.
- **Encoder directions:** the vertical pod must count up when the robot drives forward, the horizontal pod when it
  strafes right.
- **Pod offsets** are the **forward pod's sideways offset (positive = right of centre)** and the **strafe pod's
  forward offset (positive = in front of centre)**, in millimetres. Leave them at 0 only if both pods sit exactly on
  the centre of rotation; otherwise turning in place makes the pose drift.
- **Ticks per mm:** `KodiConfig.TICKS_PER_MM` starts at **0** (the robot reports it and will not localize until you set it).
  goBILDA 4-bar pod with a 32 mm wheel: 19.894; swingarm pod: 13.263. For another wheel use
  `ticksPerRev / (pi * wheelDiameterMm)`.
- The IMU is read through the SDK and zeroed when the robot is built, so the heading starts at 0.

**Worked when:** `robot.isOk()` is true, or the Driver Station lists exactly what is wrong in plain words.

## Step 4: Run the tuner

The tuner is one OpMode with a menu, and the whole toolkit is one class, `KodiTuner`. Copy
[`TunerTemplate`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates/TunerTemplate.java) into your
TeamCode and delete `@Disabled`; it takes your robot from `MyRobot.describe(...)`, so the names you set in Step 3
are used here too (`MyRobot` has one `switch` to choose Pinpoint or two wheels + IMU):

```java
@TeleOp(name = "Kodi Tuner", group = "Kodi")
public class TunerTemplate extends KodiTuner {
    @Override
    protected KodiRobot.Builder setup(HardwareMap hardwareMap, Telemetry telemetry) {
        return MyRobot.describe(hardwareMap, telemetry);
    }
}
```

Controls: **D-pad up/down** chooses a test, **A** starts it, **BACK** returns to the menu. Go from the top down:

| Test | What you do | What it settles |
|---|---|---|
| 1. Motor directions | Hold Y / B / X / A for each wheel | Which motors need `.reverseMotors(...)`. Every wheel must spin forward. |
| 2. Localization check | Push the robot forward, right and turn it by hand, press A after each | Whether X, Y and heading go the right way. It names the fix: `.pinpointForwardIsX(true)`, `.encoderDirections(...)` or the hub orientation. |
| 3. Forward speed | Watch it drive 1000 mm and back | `vV` (max power), `vA` (acceleration), `vBr` (brake distance, mm) |
| 4. Strafe speed | Same, sideways | `hV`, `hA`, `hBr` |
| 5. Heading | Watch it turn 90 degrees each way | `rV`, `rA`, `rBr` (brake distance in degrees) |
| 6. Square + heading | Watch a 600 mm square ending turned 90 degrees | Lookahead `targetR`, `targetT`, then the tolerances |
| 7. Glide calibration | Needs about 1.5 m free; it drives, cuts the power and measures the coast | `glideDecelFwd`, `glideDecelStrafe` (only if you use the [predicted stop point](#predicted-stop-point)) |
| 8. Self-check | Robot still; no movement | Battery, odometry alive, motor write caching, follower, subsystem order and rest-state sanity |
| 9. Kalman velocity | Push or drive the robot and watch raw against filtered speed | `kalmanQ`, `kalmanR` (see [the Kalman filter](#the-kalman-velocity-filter)) |

Every result is printed on the Driver Station telemetry, not in a log. Edit numbers **live** in FTC Dashboard under `KodiConfig` and run the same test again. After each run the tuner
tells you what to change, for example "Overshot by 120 mm: raise vBr or lower vV".

**Worked when:** test 8 shows every line passing.

## Step 5: Save your numbers

**Every value starts at 0 on purpose.** Gearing, wheels and pulleys differ on every robot, so the library ships no
numbers that could push your drivetrain harder than it should go. Until `vV`, `hV`, `rV`, `targetR`, `targetT`,
`toleranceXY` and `toleranceR` are above 0 the follower refuses to drive: the path ends at once with the status
`NOT_TUNED`, the wheels stay still, and the Driver Station says which values are missing. Set them in FTC Dashboard
(`KodiConfig`) while you tune. Safe first values, to be raised one at a time: max powers (`vV hV rV`) 0.2, accelerations
(`vA hA rA`) 0.5, brake distances 300 mm (30 degrees for `rBr`), `targetR` 250, `targetT` 2, tolerances 30 mm and
3 degrees. For a typical mid-size robot the tuned numbers end up around 0.7 / 1.0 / 300 for forward and strafe and
0.3 / 0.5 / 30 for rotation, but yours will differ.

Dashboard edits are lost when the app restarts. Copy the final values into your code once, at the top of your OpMode:

```java
KodiConfig.setPursuitConstants(
        0.7, 1.0, 300,     // hV, hA, hBr   strafe:  max power, acceleration, brake distance (mm)
        0.7, 1.0, 300,     // vV, vA, vBr   forward
        0.3, 0.5, 30);     // rV, rA, rBr   rotation (brake distance in degrees)
KodiConfig.setTolerance(30, 3, 350, 1.5);   // toleranceXY (mm), toleranceR (deg), targetR (mm), targetT
```

| Name | Meaning |
|---|---|
| `vV` `hV` `rV` | Largest power on each axis (forward, strafe, rotation) |
| `vA` `hA` `rA` | How quickly the power may build up |
| `vBr` `hBr` `rBr` | Distance (mm, degrees for `rBr`) before the target where it starts braking along an arctan curve |
| `targetR` | Lookahead radius in mm: how far ahead on the path the robot aims |
| `targetT` | How much that lookahead grows with sideways error (keep it above 1.5) |
| `toleranceXY` `toleranceR` | How close counts as arrived at a precision waypoint (mm, degrees) |
| `timeoutSec` | A waypoint that takes longer than this stops the path (0 = never) |
| `kalmanQ` `kalmanR` `glideDecelFwd` `glideDecelStrafe` | Only for the [predicted stop point](#predicted-stop-point) |

## Step 6: Drive your first path

```java
robot.follower()
        .goTo(600, 0)            // queue: go to x = 600 mm, y = 0, keep the heading
        .goTo(600, 600, 90)      // queue: then to (600, 600) and finish facing 90 degrees
        .execute();              // start; returns immediately, the robot drives on a background thread

while (opModeIsActive() && !robot.follower().finished()) {
    if (robot.telemetry().beginTick()) {     // at most 10 times a second
        robot.printTelemetry();
        robot.telemetry().commitTick();
    }
    sleep(10);
}
robot.shutdown();                // always last: stops the motors and the odometry thread
```

`goTo` only **queues** a point and returns the same follower, which is why calls chain; nothing moves until
`execute()`. A waypoint without an angle is "pass through" (it only has to get close); one with an angle, and the
last one, is a precision stop. The full explanation, with a picture of the lookahead, is in
[docs/CHAINING.md](docs/CHAINING.md). `robot.follower().status()` says why a path ended (`FINISHED`, `TIMED_OUT`,
`LOCALIZATION_LOST`, `KILLED`, `NOT_TUNED`).

**Worked when:** the robot drives the L and stops within the tolerance.

## Step 7: Try the sample auto

Driving is only half of an autonomous. The follower runs on its own thread; your mechanisms (intake, lift, claw)
run on your OpMode thread, one `update()` per loop. The repo has a complete working example, written with a plain
`switch`, so you can watch it move before you write anything. Everything that is only setup lives in a separate class,
so the OpMode shows just the steps:

| File (in `templates/`) | What it is |
|---|---|
| `MyRobot` | **All the setup in one place**: one `switch` picks Pinpoint or two wheels + IMU, then your hardware names, motor directions and offsets (`describe`), the subsystems, init screen, 10 Hz telemetry, `near()`, `shutdown()` |
| `SampleIntakeSubsystem` | A one-motor intake with three states: `OFF`, `IN`, `OUT` |
| `AutoTemplate` | The auto: a `switch (step)`, one `case` per step (works for both robots) |
| `TunerTemplate` | The tuner, reusing the names from `MyRobot` |

Copy `MyRobot`, `SampleIntakeSubsystem` and `AutoTemplate` into your TeamCode, delete `@Disabled`, set
`LOCALIZATION` in `MyRobot` to `PINPOINT` or `TWO_WHEEL` and edit `describe(...)` (names, directions, offsets: Steps 2
and 3). The auto itself is this, and **it is the part you edit**:

```java
MyRobot bot = new MyRobot(hardwareMap, telemetry);                  // all the setup
ElapsedTime timer = new ElapsedTime();

while (!isStarted() && !isStopRequested()) { bot.initLoop(); sleep(20); }   // shows problems while you wait

Step step = Step.GO_TO_PICKUP;
bot.follower.goTo(600, 600, 90).execute();                          // start driving; returns at once

while (opModeIsActive() && step != Step.DONE) {
    bot.update();                                                   // run the robot, print at 10 Hz

    switch (step) {
        case GO_TO_PICKUP:
            if (bot.near(600, 600, 150)) bot.intake.setState(SampleIntakeSubsystem.State.IN);   // still gliding in
            if (bot.follower.finished()) { timer.reset(); step = Step.WAIT_FOR_PIECE; }
            break;

        case WAIT_FOR_PIECE:
            if (timer.seconds() > 1.5) {
                bot.intake.setState(SampleIntakeSubsystem.State.OFF);
                bot.follower.goTo(0, 1200, 0).execute();
                step = Step.GO_TO_SCORE;
            }
            break;

        case GO_TO_SCORE:
            if (bot.follower.finished()) { bot.intake.setState(SampleIntakeSubsystem.State.OUT); timer.reset(); step = Step.RELEASE; }
            break;

        case RELEASE:
            if (timer.seconds() > 0.8) { bot.intake.setState(SampleIntakeSubsystem.State.OFF); step = Step.DONE; }
            break;

        case DONE:
            break;
    }
    sleep(5);
}
bot.shutdown();                                                     // mechanisms off, then everything stops
```

Each `case` is one step: it says what to do while the step lasts and changes `step` when it is done. To change the
auto, change the numbers or add a step (a new name in the `Step` enum and a new `case`). `bot.near(x, y, radius)` is
true once the robot is *about to stop* near a point (it uses the [predicted stop point](#predicted-stop-point)), so a
mechanism can start before the robot arrives.

What you should see: the robot drives to (600, 600) and turns to face 90 degrees; the intake starts while it is still
gliding in; 1.5 s later the robot drives to (0, 1200), and the intake spits out for 0.8 s. **Until the pursuit values
are set above 0 it does not drive at all** and the Driver Station shows `NOT TUNED: set ... above 0`: see
[Step 5](#step-5-save-your-numbers).

**Worked when:** the intake starts before the robot has fully stopped at the pickup and is stopped again at the end.

## Step 8: Write your first subsystem (states and priority)

A subsystem owns one mechanism. You write **one enum of states** and the ifs that turn a state into a power. This is
the whole intake from the sample:

```java
public final class SampleIntakeSubsystem implements Subsystem {
    public static final int SUBSYSTEM_ID = 0;       // the priority: 0 runs first, ids must all be different (0 to 15)

    public enum State { OFF, IN, OUT }

    private final CachedMotor motor;
    private State state = State.OFF;
    private double lastDt = 0.01;

    public SampleIntakeSubsystem(KodiRobot robot) {
        this(robot.motor("intake", PowerBudgeter.PriorityTier.AUXILIARY));   // the name in your Robot Configuration
    }

    @Override public int subsystemId() { return SUBSYSTEM_ID; }

    public void setState(State newState) { state = newState; }

    @Override
    public void compute(double dtSeconds) {         // runs every loop: state -> power
        if (dtSeconds > 0) lastDt = dtSeconds;
        if (state == State.IN) {
            motor.setTargetPower(1.0);
        } else if (state == State.OUT) {
            motor.setTargetPower(-0.8);
        } else {
            motor.setTargetPower(0);
        }
    }

    @Override public void writeActuators() { motor.flush(lastDt); }       // sends it (skips repeats, scales on low battery)
}
```

From the OpMode you only call `intake.setState(State.IN)`. A wrong name in `robot.motor("...", ...)` is listed on the
Driver Station instead of crashing. To make a lift, copy the file, rename the states (`DOWN`, `UP`, `HOLD`), change
the name and the powers. Then add it in your `MyRobot` class:

```java
intake = new SampleIntakeSubsystem(robot);
lift = new LiftSubsystem(robot);
robot.add(lift, intake);
```

### Priority

The **id is the priority**: every loop the scheduler reads, computes and writes subsystems from id 0 upwards, so
give the mechanism your robot cannot do without (a shooter, a lift) the lowest id. The motor's tier in `robot.motor(...)`
decides who loses power first when the battery sags:

| Tier | Use it for | What it does |
|---|---|---|
| `CRITICAL_BALLISTICS` | A shooter or anything that must stay at a steady speed | Voltage-compensated, never shed |
| `DRIVETRAIN` | Important mechanisms | Scaled down smoothly when the battery sags, not shed |
| `AUXILIARY` | Intakes and conveyors | Shed first (below 9.6 V), restored at 10.2 V |

Each loop runs four stages in a fixed order, the same for every subsystem: `readSensors`, then `compute`, then the
power-budget step, then `writeActuators`. A beginner only needs `compute` (state to power) and `writeActuators` (one
line). Add `readSensors` when you have a sensor to read. Nothing is allocated during a loop, and a subsystem that
throws is recorded in `scheduler.getLastError()` while the rest keep running. See [docs/SCHEDULER.md](docs/SCHEDULER.md).

## Step 9: Telemetry at 10 Hz

Driver Station telemetry is slow and allocates, so the library sends it at most 10 times a second. `robot.telemetry()`
is a `TelemetryCompact`. Every loop you ask it `beginTick()`; it answers `true` about once every 100 ms, and only then
do you add lines and call `commitTick()`, which sends one frame.

```java
TelemetryCompact t = robot.telemetry();
if (t.beginTick()) {                         // true about every 100 ms, false on the loops in between
    robot.printTelemetry();                  // pose, follower status, battery, "NOT TUNED"
    t.addInt("Pieces", 3);
    t.addDouble("Speed (mm/s)", robot.speed(), 0);          // value, number of decimals
    t.addPose("Predicted stop", robot.predictedPose().x, robot.predictedPose().y, robot.predictedPose().theta);
    t.addBoolean("Ready", true);
    t.addData("Intake", intake.getState());  // any object (this one builds a string)
    t.commitTick();                          // sends the frame
}
```

How it works, in words:

- **The window.** `beginTick()` compares the clock with the last time a frame was sent and returns `true` only when
  at least 100 ms have passed (the interval can be changed but never below 50 ms). On a 100 Hz loop that is about one
  loop in ten. On the other nine loops nothing is formatted and nothing is sent.
- **Numbers print like `printf`.** `addDouble("x", 1.5, 3)` shows `1.500`; `-0.0004` with 3 decimals shows `0.000`.
  A bad number shows as a word instead of throwing: `NaN`, `Inf`, `-Inf`, or `OVR` for one too large to print.
  Poses print as `(120.5, -30.0, 90.0 deg)` (millimetres and degrees).
- **No garbage.** The lines are written into 32 buffers made once at the start, so a frame creates no new objects
  (that is why `addData` with an object is the one call that does allocate). A 33rd line is ignored, not an error.
- **`robot.printTelemetry()` goes through the same window.** Call it between `beginTick()` and `commitTick()` as above.
  If you would rather use ordinary `telemetry.addData(...)` calls, finish the loop with `robot.flushTelemetry()`
  instead of `telemetry.update()`: it sends the frame when the window is open and clears the lines when it is not.
- **During init** use the same gate with `sleep(20)` between loops, as `robot.initLoop()` does.
- **Counting.** `getTransmittedPacketCount()` and `getSkippedTickCount()` tell you how many frames went out and how
  many loops were skipped; the tests use a virtual clock (`advanceClockSeconds`) so they need no robot.

## Predicted stop point

Every localization (Pinpoint and two-wheel) also gives you a **filtered velocity** and a **predicted stop point**:
where the robot will coast to if the power were cut now. It is for autos: start a mechanism a little early so it is
ready exactly when the robot arrives. `bot.near(...)` in the sample auto uses it.

`robot.motion()` is one consistent snapshot (pose, raw and filtered velocity in mm/s, predicted stop);
`robot.predictedPose()` and `robot.speed()` are shortcuts. Forward and sideways deceleration differ, so there are
live settings in Dashboard (`KodiConfig`): `kalmanQ`, `kalmanR` (the [Kalman filter](#the-kalman-velocity-filter)), `glideDecelFwd`
(about 2000 mm/s^2) and `glideDecelStrafe` (about 3000 mm/s^2); at 0 the predicted stop point is simply the current pose.
Tuner test 7 tells you the deceleration values for your robot. The follower itself does not use the prediction, so
tuning it never changes how paths are driven.

### The Kalman velocity filter

Raw velocity is noisy, and a noisy velocity makes the predicted stop jump around. `KF` (`math/KF`) is a one-value
Kalman filter, and one runs on each of x and y velocity. Two numbers set it: **`kalmanQ`** (process noise: how fast the
real velocity can change, so higher means it follows quicker) and **`kalmanR`** (measurement noise: how much you distrust
the sensor, so higher means smoother). Only their ratio really matters. Both start at 0, and **the filter acts only when
both are above 0**; otherwise the raw velocity is used. Good first values are Q 0.1 and R 1; raise Q if the filtered speed
lags behind real pushes, raise R if it is still jumpy. Tuner test 9 prints raw and filtered speed side by side so you can
see the effect live. It filters velocity only, never the pose, so paths are driven exactly as before.

## What it protects you from

- Wrong hardware name, null telemetry, missing localization: collected into one readable list instead of a crash.
- `brakeDist = 0` or NaN from Dashboard, NaN poses, vertical path segments: handled (see the unit tests).
- A stuck robot: the per-waypoint timeout stops it; `follower.status()` says why.
- A dead odometry thread or a lost Pinpoint: the follower stops the motors.
- Redundant hub writes and battery droop: motors go through `CachedMotor` + `PowerBudgeter`.
- A mechanism left spinning: `robot.shutdown()` ticks the scheduler once more so each
  subsystem writes its current state (`MyRobot.shutdown()` sets your mechanisms to off first).

## Troubleshooting

| You see | Likely cause | Fix |
|---|---|---|
| "Could not find the ... named 'x'" on telemetry | The name does not match the Robot Configuration | Fix the spelling or the configuration |
| A wheel spins backwards in test 1 | Motor direction | `.reverseMotors(...)` |
| Pose X and Y swapped, or forward is X | Pinpoint axes | `.pinpointForwardIsX(true)` |
| Heading goes the wrong way (two wheels) | Control Hub orientation | Fix the logo / USB directions in `.twoWheel(...)` |
| Distance counts backwards | Encoder direction | `.encoderDirections(...)` |
| Pose drifts while turning in place | Pod offsets | Measure them and set `.pinpoint(...)` / `.podOffsets(...)` |
| Overshoots the target | Brake distance too short | Raise `vBr` / `hBr` / `rBr`, or lower `vV` |
| Cuts corners too much | Lookahead too long | Lower `targetR` |
| `NOT TUNED: set ...` and the robot will not move | Pursuit values are still 0 | Set the listed values above 0 in Dashboard (`KodiConfig`), see Step 5 |
| "TICKS_PER_MM is 0" (two wheels) | The encoder scale was never set | Set `KodiConfig.TICKS_PER_MM` for your wheels (Step 3, Option B) |
| Path ends `TIMED_OUT` | A waypoint took longer than `timeoutSec`, or the tolerance is too tight | Raise `timeoutSec` or `toleranceXY` |
| `Subsystem id N is already used by ...` | Two subsystems share an id | Give each its own id from 0 to 15 (lower runs first) |
| Predicted stop jumps around | Raw velocity is noisy | Set `kalmanQ` and `kalmanR` above 0 (try 0.1 and 1), tuner test 9 |

## Upgrading

- **From the centimetre version:** every length moved to millimetres. Multiply your old `targetR`, `hBr`, `vBr`,
  `toleranceXY` and every `goTo(x, y)` coordinate by 10. `TICKS_TO_CM_GOBILDA` is now `TICKS_PER_MM` (19.894 for
  the goBILDA 4-bar pod). `execute()` now clears the queued points, so the next chain starts fresh.
- **The command system is gone.** `Command`, `Commands`, `CommandBase`, `StateMachine`, `Trigger`, `KodiPursuit.asCommand()`,
  scheduler lanes and default commands were removed: a mechanism is a `Subsystem` with states, and an autonomous is a
  `switch` over steps. `Scheduler` now only runs subsystems (`registerSubsystem`, `tick(dt)` / `update()`), sorted by id.
- **`velocityFilter` became the Kalman filter** (`kalmanQ`, `kalmanR`; both 0 = no filtering). `MotionMath.lowPass` is gone.
- **One tuner class.** `TunerTests`, `TunerTest`, `PathMetrics`, `TuningAdvice`, `GlideAdvice` and `LocalizationDiagnosis` now live inside
  `KodiTuner` (`KodiTuner.PathMetrics` and so on).
- **Pursuit values and `TICKS_PER_MM` now default to 0** and an untuned follower ends in `NOT_TUNED` instead of
  driving. Copy your tuned numbers into your OpMode (Step 5) or the Dashboard.
- **Templates:** `MyRobot` (one `switch` for Pinpoint or two wheels + IMU), `AutoTemplate`, `TunerTemplate` and
  `SampleIntakeSubsystem` replace the Pinpoint/TwoWheel-specific templates and `examples/`.

## Developing

See `CLAUDE.md` for the commands and architecture. The original FTC SDK readme is kept in
[doc/FTC_SDK_README.md](doc/FTC_SDK_README.md).
