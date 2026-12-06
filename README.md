# KodiPursuit

A pure-pursuit path follower for FTC robots, built to be easy to read and quick to tune. You describe your
hardware once, run **one** tuner OpMode, and drive. It works with a mecanum drivetrain and either a
**goBILDA Pinpoint** or **two dead wheels + the Control Hub IMU**. It also runs your mechanisms alongside the
path (subsystems and one scheduler; plain `if`s for beginners, commands and triggers when you want them), so an autonomous is one readable file. Built on FTC SDK 12.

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
8. [Write your first subsystem](#step-8-write-your-first-subsystem-states-only): states and priority
9. [Telemetry](#step-9-telemetry-at-10-hz)
10. [Level 2: commands and triggers](#level-2-commands-requirements-and-triggers) · [Predicted stop point](#predicted-stop-point) · [Troubleshooting](#troubleshooting) · [Upgrading](#upgrading)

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

The tuner is one OpMode with a menu. Copy the template that matches your robot into your TeamCode, delete
`@Disabled`, put your names in, and run it.

Pinpoint ([`PinpointTunerTemplate`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates/PinpointTunerTemplate.java)):

```java
@TeleOp(name = "Kodi Tuner (Pinpoint)", group = "Kodi")
public class MyTuner extends KodiTuner {
    @Override
    protected KodiRobot.Builder setup(HardwareMap hardwareMap, Telemetry telemetry) {
        return new KodiRobot.Builder(hardwareMap, telemetry)
                .mecanum("frontLeft", "frontRight", "backLeft", "backRight")
                .reverseMotors(false, false, false, false)
                .pinpoint("pinpoint", -84, -168);
    }
}
```

Two wheels + IMU ([`TwoWheelTunerTemplate`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates/TwoWheelTunerTemplate.java)):

```java
@TeleOp(name = "Kodi Tuner (2-wheel + IMU)", group = "Kodi")
public class MyTuner extends KodiTuner {
    @Override
    protected KodiRobot.Builder setup(HardwareMap hardwareMap, Telemetry telemetry) {
        return new KodiRobot.Builder(hardwareMap, telemetry)
                .mecanum("frontLeft", "frontRight", "backLeft", "backRight")
                .reverseMotors(false, false, false, false)
                .twoWheel("verticalEncoder", "horizontalEncoder",
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)
                .encoderDirections(false, false)
                .podOffsets(0, -120);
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
| 8. Self-check | Robot still; no movement | Battery, odometry alive, motor write caching, follower, scheduler and rest-state sanity |

Edit numbers **live** in FTC Dashboard under `KodiConfig` and run the same test again. After each run the tuner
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
| `velocityFilter` `glideDecelFwd` `glideDecelStrafe` | Only for the [predicted stop point](#predicted-stop-point) |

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
run on your OpMode thread, one `update()` per loop. The repo has a complete working example, written with plain
`if`s and nothing else, so you can watch it move before you write anything. Everything that is only setup lives in
a separate class, so the OpMode shows just the steps:

| File (in `templates/`) | What it is |
|---|---|
| `MyRobotPinpoint` / `MyRobotTwoWheel` | **All the setup in one place**: your hardware names, motor directions and offsets (`describe`), the subsystems, init telemetry, the 10 Hz telemetry, `near()`, `shutdown()` |
| `SampleIntakeSubsystem` | A one-motor intake with three states: `OFF`, `IN`, `OUT` |
| `PinpointAutoTemplate` / `TwoWheelAutoTemplate` | The auto: a `step` variable and one `if` per step |
| `PinpointTunerTemplate` / `TwoWheelTunerTemplate` | The tuner, reusing the names from `MyRobot...` |

Copy the `MyRobot` class for your robot, `SampleIntakeSubsystem` and the matching auto into your TeamCode, delete
`@Disabled`, and edit `describe(...)` in `MyRobot...` (names, directions, offsets: Steps 2 and 3). The auto itself is
this, and **it is the part you edit**:

```java
MyRobotPinpoint bot = new MyRobotPinpoint(hardwareMap, telemetry);   // all the setup
ElapsedTime timer = new ElapsedTime();

while (!isStarted() && !isStopRequested()) { bot.initLoop(); sleep(20); }   // shows problems while you wait

int step = GO_TO_PICKUP;
bot.follower.goTo(600, 600, 90).execute();                  // start driving; returns at once

while (opModeIsActive() && step != DONE) {
    bot.update();                                           // run the robot, print at 10 Hz

    if (step == GO_TO_PICKUP) {
        if (bot.near(600, 600, 150)) bot.intake.setState(SampleIntakeSubsystem.State.IN);   // still gliding in
        if (bot.follower.finished()) { timer.reset(); step = WAIT_FOR_PIECE; }
    } else if (step == WAIT_FOR_PIECE) {
        if (timer.seconds() > 1.5) {
            bot.intake.setState(SampleIntakeSubsystem.State.OFF);
            bot.follower.goTo(0, 1200, 0).execute();
            step = GO_TO_SCORE;
        }
    } else if (step == GO_TO_SCORE) {
        if (bot.follower.finished()) { bot.intake.setState(SampleIntakeSubsystem.State.OUT); timer.reset(); step = RELEASE; }
    } else if (step == RELEASE) {
        if (timer.seconds() > 0.8) { bot.intake.setState(SampleIntakeSubsystem.State.OFF); step = DONE; }
    }
    sleep(5);
}
bot.shutdown();
```

Each `if` reads "when this is true, do that and go to the next step". To change the auto, change the numbers or add
a step (a new constant, a new `else if`). `bot.near(x, y, radius)` is true once the robot is *about to stop* near a
point (it uses the [predicted stop point](#predicted-stop-point)), so a mechanism can start before the robot arrives.

What you should see: the robot drives to (600, 600) and turns to face 90 degrees; the intake starts while it is still
gliding in; 1.5 s later the robot drives to (0, 1200), and the intake spits out for 0.8 s. **Until the pursuit values
are set above 0 it does not drive at all** and the Driver Station shows `NOT TUNED: set ... above 0`: see
[Step 5](#step-5-save-your-numbers).

**Worked when:** the intake starts before the robot has fully stopped at the pickup and is stopped again at the end.

## Step 8: Write your first subsystem (states only)

A subsystem owns one mechanism. You write **one enum of states** and **one `update()` method** with `if`s; there are
no ids, commands or lifecycles to learn. This is the whole intake from the sample:

```java
public final class SampleIntakeSubsystem extends StateSubsystem {
    public enum State { OFF, IN, OUT }

    private final CachedMotor motor;
    private State state = State.OFF;

    public SampleIntakeSubsystem(KodiRobot robot) {
        super(Priority.NORMAL, robot);          // how important is this mechanism? (see below)
        motor = motor("intake");                // the name in your Robot Configuration
    }

    public void setState(State newState) { state = newState; }

    @Override
    protected void update() {                   // runs every loop
        if (state == State.IN) {
            motor.setTargetPower(1.0);
        } else if (state == State.OUT) {
            motor.setTargetPower(-0.8);
        } else {
            motor.setTargetPower(0);
        }
    }
}
```

From the OpMode you only call `intake.setState(State.IN)`. Writing to the motor is done for you after `update()`
(skipped when nothing changed, scaled when the battery sags). A wrong name in `motor("...")` is listed on the Driver
Station instead of crashing. To make a lift, copy the file, rename the states (`DOWN`, `UP`, `HOLD`), change the
name and the powers. Then add it in your `MyRobot` class, **most important first**:

```java
intake = new SampleIntakeSubsystem(robot);
lift = new LiftSubsystem(robot);
robot.add(lift, intake);
```

### Priority

Every subsystem declares how important it is in `super(Priority.X, robot)`:

| Priority | Use it for | What it does |
|---|---|---|
| `CRITICAL` | The mechanism the robot cannot do without (a shooter) | Updated first; its motors are never shed when the battery sags |
| `HIGH` | Important mechanisms | Updated early; treated like the drivetrain by the battery budget |
| `NORMAL` | Most mechanisms | Updated after the important ones; shed when the battery is low |
| `LOW` | Nice to have | Updated last; shed first |

Subsystems with the same priority keep the order you list them in `robot.add(...)`. With plain states nothing
competes for a mechanism, so priority means **who is updated first and who loses power first** when the battery
drops. (Two commands fighting over one mechanism is a Level 2 topic.)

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
- **During init** use the same gate with `sleep(20)` between loops, as `MyRobot...initLoop()` does.
- **Counting.** `getTransmittedPacketCount()` and `getSkippedTickCount()` tell you how many frames went out and how
  many loops were skipped; the tests use a virtual clock (`advanceClockSeconds`) so they need no robot.

## Level 2: commands, requirements and triggers

When the `if` chain gets long, or two things must never use one mechanism at once, move up to the scheduler's full
toolkit. Nothing above changes; this is extra. `templates/advanced/` has a complete example: `AdvancedIntakeSubsystem`
(a beam-break piece counter and commands), `AdvancedAutoRoutine` (the same auto as commands and triggers) and
`AdvancedAutoTemplate` (the OpMode).

A Level 2 subsystem implements `Subsystem` directly, with a unique id (0 to 15) and three phases the scheduler calls
every loop, in this order:

```java
public final class Lift implements Subsystem {
    private final CachedMotor motor;                 // write caching + battery budgeting
    private double targetPower, lastDt = 0.01;

    public Lift(DcMotorEx raw, PowerBudgeter budgeter) {
        motor = new CachedMotor(raw, PowerBudgeter.PriorityTier.AUXILIARY, budgeter);
    }

    @Override public int subsystemId() { return 1; }         // unique per robot, 0 to 15

    @Override public void readSensors(double dt) { /* read encoders and sensors */ }
    @Override public void compute(double dt)     { lastDt = dt; motor.setTargetPower(targetPower); }
    @Override public void writeActuators()       { motor.flush(lastDt); }

    public void setPower(double p) { targetPower = p; }
}
```

Register it, and give it a **default command** so it is never left running unattended:

```java
scheduler.registerSubsystem(lift);                       // or setDefaultCommand(...), which registers it too
scheduler.setDefaultCommand(lift, Commands.requiring(Commands.run(() -> lift.setPower(0)), lift));
```

### Commands

A command is a lambda that runs a little each loop and returns `true` when it is done:

```java
Command raise = dt -> { lift.setPower(1); return lift.atTop(); };
```

Build bigger ones with `Commands` (import it statically):

| | |
|---|---|
| `runOnce(r)` / `run(r)` | Do something once / every loop |
| `waitSeconds(s)` / `waitUntil(cond)` / `waitForever()` | Wait |
| `sequence(a, b, c)` | One after another |
| `parallel(a, b)` | Together; done when **all** are done |
| `race(a, b)` | Together; done when the **first** is done, cancels the rest |
| `deadline(main, others...)` | Together; done when `main` is done, cancels the rest |
| `until(c, cond)` / `timeout(c, seconds)` | Give up on `c` when `cond` is true / after a time |
| `conditional(cond, a, b)` / `repeat(n, c)` | Choose when it starts / run n times |
| `requiring(c, subsystems...)` | Say which subsystems `c` owns |
| `new StateMachine<>(...)` | States are commands; move on `whenDone` or a condition |

Prefer a class with a lifecycle? Extend `CommandBase` and override `init()`, `execute(dt)`, `isFinished()` and
`end(interrupted)`; pass the subsystems it owns to `super(lift)`. `AdvancedIntakeSubsystem.intakeFor` is an example.

### Who owns what

A command that owns a subsystem (through `requiring(...)` or `CommandBase`) **cancels any running command that
owns the same subsystem** when it is scheduled, so two commands never fight over one motor. A `sequence` or
`parallel` owns everything its parts own, for the whole time it runs. Commands with no subsystem just run alongside
everything else.

### Triggers

A trigger watches a condition and schedules commands on its edges:

```java
scheduler.registerTrigger(new Trigger(() -> robot.speed() < 50)           // robot has nearly stopped
        .onRising(runOnce(() -> lift.setPower(1)))                        // once, when it becomes true
        .whileHeld(Commands.requiring(Commands.run(() -> lift.setPower(0.1)), lift)));   // scheduled on true, cancelled on false
```

`onRising`, `onFalling` and `whileHeld` are the three bindings. A trigger starts out "false", so a condition that
is already true on its first poll counts as a rising edge.

### The loop

```java
while (opModeIsActive() && scheduler.isScheduled(auto)) {
    robot.update();          // = scheduler.update(): one tick, dt measured for you
}
```

Each tick runs four stages in a fixed order (see [docs/SCHEDULER.md](docs/SCHEDULER.md)): the bulk-cache hook,
every `readSensors`, then triggers / commands / default commands / every `compute`, then the power-budget hook and
every `writeActuators`. Nothing is allocated during a tick. A command, trigger or subsystem that throws is
recorded in `scheduler.getLastError()` and counted in `getErrorCount()`; a throwing command is cancelled and the
rest keep running.

> With a default command registered the scheduler is never empty, so `scheduler.isIdle()` is never true. Wait on
> your own routine with `scheduler.isScheduled(routine)` as above.

## Step 9: Telemetry at 10 Hz

Driver Station telemetry is slow and allocates, so send it at most 10 times a second. `robot.telemetry()` is a
`TelemetryCompact`: it opens a 100 ms window, formats numbers without creating strings, and sends one frame.

```java
TelemetryCompact t = robot.telemetry();
if (t.beginTick()) {                         // true about every 100 ms
    robot.printTelemetry();                  // pose, follower status, battery, setup problems
    t.addInt("Pieces", intake.getPieceCount());
    t.addDouble("Speed (mm/s)", robot.speed(), 0);
    t.addPose("Predicted stop", robot.predictedPose().x, robot.predictedPose().y, robot.predictedPose().theta);
    t.commitTick();                          // sends the frame
}
```

If you build lines the ordinary way with `telemetry.addData(...)` every loop, end the loop with
`robot.flushTelemetry()` instead of `telemetry.update()`: it sends at most 10 frames a second and drops the rest.

## Predicted stop point

Every localization (Pinpoint and two-wheel) also gives you a **filtered velocity** and a **predicted stop point**:
where the robot will coast to if the power were cut now. It is for autos: start a mechanism a little early so it is
ready exactly when the robot arrives. `bot.near(...)` in the sample auto uses it (and `AdvancedAutoRoutine` uses it in two triggers).

`robot.motion()` is one consistent snapshot (pose, raw and filtered velocity in mm/s, predicted stop);
`robot.predictedPose()` and `robot.speed()` are shortcuts. Forward and sideways deceleration differ, so there are
three live settings in Dashboard (`KodiConfig`): `velocityFilter` (0 or 1 = no filtering, 0.8 is a good start), `glideDecelFwd` (about 2000 mm/s^2)
and `glideDecelStrafe` (about 3000 mm/s^2); at 0 the predicted stop point is simply the current pose. Tuner test 7 tells you the values for your robot. The follower itself does
not use the prediction, so tuning it never changes how paths are driven.

## What it protects you from

- Wrong hardware name, null telemetry, missing localization: collected into one readable list instead of a crash.
- `brakeDist = 0` or NaN from Dashboard, NaN poses, vertical path segments: handled (see the unit tests).
- A stuck robot: the per-waypoint timeout stops it; `follower.status()` says why.
- A dead odometry thread or a lost Pinpoint: the follower stops the motors.
- Redundant hub writes and battery droop: motors go through `CachedMotor` + `PowerBudgeter`.
- A mechanism left spinning: `robot.shutdown()` cancels every command and ticks the scheduler once more so each
  subsystem writes its stopped state.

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
| `Subsystem id N is already used by ...` | Two subsystems share an id (a Level 2 subsystem uses an id that `robot.add` also handed out) | Give each its own id from 0 to 15, or use only one style |
| `A default command must require its subsystem` | The default command does not own it | Wrap it: `Commands.requiring(cmd, subsystem)` |
| `scheduler.isIdle()` never becomes true | A default command is always scheduled | Wait with `scheduler.isScheduled(yourRoutine)` |
| `Scheduler is full (32 active commands)` in `getLastError()` | More than 32 commands at once | Merge them with `parallel(...)` or cancel finished ones |
| My direct `intake.requestState(...)` call keeps being undone | The default command idles an unowned subsystem | Control it through commands, or leave out the default command |

## Upgrading

- **From the centimetre version:** every length moved to millimetres. Multiply your old `targetR`, `hBr`, `vBr`,
  `toleranceXY` and every `goTo(x, y)` coordinate by 10. `TICKS_TO_CM_GOBILDA` is now `TICKS_PER_MM` (19.894 for
  the goBILDA 4-bar pod). `execute()` now clears the queued points, so the next chain starts fresh.
- **Scheduler lanes were replaced by subsystem requirements.** `scheduler.run("intake", cmd)` and `cancelLane`
  are gone: give the command a subsystem (`Commands.requiring(cmd, intake)`) and scheduling it replaces whatever
  owns that subsystem. `scheduler.run(cmd)` is now `scheduler.schedule(cmd)`, `update(dt)` is `tick(dt)`, and
  `activeCount()` is `getActiveCommandCount()`. A command now starts the moment it is scheduled, and one scheduled
  from inside another command first runs on the next tick.
- **Pursuit values and `TICKS_PER_MM` now default to 0** and an untuned follower ends in `NOT_TUNED` instead of
  driving. Copy your tuned numbers into your OpMode (Step 5) or the Dashboard.
- **The beginner path is states and `if`s.** `SampleIntakeSubsystem` is now a `StateSubsystem` with `OFF / IN / OUT`
  and no sensor; the old beam-break + commands version is `templates/advanced/AdvancedIntakeSubsystem`, and the
  command/trigger auto is `templates/advanced/AdvancedAutoTemplate`. Autos build the robot through
  `MyRobotPinpoint` / `MyRobotTwoWheel`.
- **`examples/` became `templates/`** (`PinpointTunerTemplate`, `TwoWheelTunerTemplate`, `PinpointAutoTemplate`,
  `TwoWheelAutoTemplate`, `SampleIntakeSubsystem`).

## Developing

See `CLAUDE.md` for the commands and architecture. The original FTC SDK readme is kept in
[doc/FTC_SDK_README.md](doc/FTC_SDK_README.md).
