# KodiPursuit

A pure-pursuit path follower for FTC robots, built to be easy to read and quick to tune. You describe your
hardware once, run **one** tuner OpMode, and drive. It works with a mecanum drivetrain and either a
**goBILDA Pinpoint** or **two dead wheels + the Control Hub IMU**. It also runs your mechanisms alongside the
path (subsystems, one scheduler, plain `switch` and `if` for the steps), so an autonomous is one readable file. 

> **Units everywhere: millimetres and degrees.** Heading is counter-clockwise positive, 0 to 360.
> At heading 0: **+X is the robot's right, +Y is forward.** The robot starts an OpMode at (0, 0) facing 0.

Follow the steps in order. Each one ends with how to tell it worked.

1. [Install](#step-1-install)
2. [Name your hardware](#step-2-name-your-hardware)
3. [Describe your robot](#step-3-describe-your-robot): [Pinpoint](#option-a-gobilda-pinpoint) or [two wheels + IMU](#option-b-two-dead-wheels--control-hub-imu)
4. [Run the tuner](#step-4-run-the-tuner)
5. [Save your numbers](#-5-save-your-numbers)
6. [Drive your first path](#-6-drive-your-first-path), then [how `goTo` and the pursuit work](#how-goto-and-the-pursuit-work)
7. [Try the sample auto](#step-7-try-the-sample-auto)
8. [Write your first subsystem](#step-8-write-your-first-subsystem-and-its-priority)
9. [Telemetry](#step-9-telemetry-at-10-hz)
10. [Predicted stop point and the Kalman filter](#predicted-stop-point) · [Troubleshooting](#troubleshooting) · [Upgrading](#upgrading)

---

## Step 1: Install

Add KodiPursuit (from JitPack) and [KodiVisualizer](https://github.com/Naimad213/KodiVisualiser) (from GitHub Pages) in your `build.dependencies.gradle` so you can edit tuning values live and watch your robot on the field:

```groovy
repositories {
    maven { url 'https://jitpack.io' }
    maven { url 'https://naimad213.github.io/KodiVisualiser/maven' }
}
dependencies {
    implementation 'com.github.Naimad213:KodiPursuit:2.1.0'
    implementation 'io.github.naimad213:kodivisualizer:2.0.0'
}
```

Copy the five starter files (`MyRobot`, `RobotConfig`, `Intake`, `AutoTemplate`, `TunerTemplate`) from `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates/` in this repository into your own `TeamCode` package, and remove `@Disabled` from the OpModes.

**Worked when:** the project syncs and `import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;` resolves.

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
| Intake motor (Steps 7 and 8, optional) | `intake` | A motor |

**Worked when:** the Driver Station shows the configuration as active with no red devices.

## Step 3: Describe your robot

Copy [`MyRobot`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates/MyRobot.java) into your TeamCode (and
[`RobotConfig`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates/RobotConfig.java) and
[`Intake`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates/Intake.java) next to it, Step 8). Everything
about your robot is declared once, at the top of `MyRobot`, as plain constants objects, so your
autonomous and your tuner never repeat it:

```java
public static DriveConstants driveConstants = new DriveConstants()
        .frontLeft("frontLeft", false)          // configuration name, reversed?  (reversals come from tuner test 1)
        .frontRight("frontRight", true)
        .backLeft("backLeft", false)
        .backRight("backRight", true);

public static PinpointConstants pinpointConstants = new PinpointConstants()
        .hardwareMapName("pinpoint")
        .forwardPodX(-84)                       // pod offsets in mm, see below
        .strafePodY(-168);

public static TwoWheelConstants twoWheelConstants = new TwoWheelConstants()
        .verticalEncoder("verticalEncoder")
        .horizontalEncoder("horizontalEncoder")
        .hubOrientation(RevHubOrientationOnRobot.LogoFacingDirection.UP,        // which way the hub's logo faces
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)            // which way its USB ports face
        .encoderDirections(false, false)        // flip one if it counts backwards (tuner test 2)
        .podOffsets(0, -120);                   // pod offsets in mm, see below

public static KodiRobot.Builder builder(HardwareMap hardwareMap, Telemetry telemetry) {
    return new KodiRobot.Builder(hardwareMap, telemetry)
            .drive(driveConstants)
            .localizer(pinpointConstants);      // or .localizer(twoWheelConstants)
}
```

That last line is the **only** choice you make between a Pinpoint and two dead wheels: the library works out in the
background how to read the robot's position from whichever constants object you hand it. If a name is wrong,
`build()` does **not** crash: every problem is listed on telemetry and the follower does nothing until you fix them.
(`.strict()` on the builder makes it throw one exception that lists them all, if you prefer.) The older long form
(`.mecanum(...)`, `.reverseMotors(...)`, `.pinpoint(...)`, `.twoWheel(...)`) still works and does the same.

### Option A: goBILDA Pinpoint

`forwardPodX` (sideways offset of the forward pod, positive = left) and `strafePodY` (forward/back offset of the strafe pod, positive = forward) are where the pods sit relative to the point the robot turns around, exactly as in the
goBILDA Pinpoint documentation (the two numbers its `setOffsets` takes): measure them in millimetres from the centre of
the robot. The device name defaults to `pinpoint`, the pods to the goBILDA 4-bar pod and both encoder directions to
forward; change them with `.hardwareMapName(...)`, `.encoderResolution(...)`, `.forwardEncoderDirection(...)` and
`.strafeEncoderDirection(...)`.

The Pinpoint's own axes are X forward / Y left, while KodiPursuit uses X right / Y forward, so `forwardIsX` defaults to
`true` and converts position **and** velocity. If you mounted the Pinpoint rotated 90 degrees (+X pointing right) and tuner
test 2 says the axes are swapped, set `.forwardIsX(false)` on the constants.

### Option B: two dead wheels + Control Hub IMU

- **Hub orientation** is how the Control Hub is mounted on your robot. The IMU gives the heading; the pods give
  distance. If the heading goes the wrong way during the localization check, the orientation is wrong. It has no safe
  default, so leaving it out is reported as a problem.
- **Encoder directions:** the vertical pod must count up when the robot drives forward, the horizontal pod when it
  strafes right.
- **Pod offsets** are the **forward pod's sideways offset (positive = right of centre)** and the **strafe pod's
  forward offset (positive = in front of centre)**, in millimetres. Leave them at 0 only if both pods sit exactly on
  the centre of rotation; otherwise turning in place makes the pose drift.
- **Ticks per mm:** `KodiConfig.TICKS_PER_MM` starts at **0** (the robot reports it and will not localize until you set it).
  goBILDA 4-bar pod with a 32 mm wheel: 19.894. For another wheel use
  `ticksPerRev / (pi * wheelDiameterMm)`.
- The IMU is read through the SDK (name it with `.imuName("...")`, default `imu`) and zeroed when the robot is built,
  so the heading starts at 0.

**Worked when:** `robot.isOk()` is true, or the Driver Station lists exactly what is wrong in plain words.

## Step 4: Run the tuner

The tuner is one OpMode with a menu, and the whole toolkit is one class, `KodiTuner`. Copy
[`TunerTemplate`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates/TunerTemplate.java) into your
TeamCode and delete `@Disabled`; it takes your robot from `MyRobot.builder(...)`, so the names you set in Step 3
are used here too:

```java
@TeleOp(name = "Kodi Tuner", group = "Kodi")
public class TunerTemplate extends KodiTuner {
    @Override
    protected KodiRobot.Builder setup(HardwareMap hardwareMap, Telemetry telemetry) {
        return MyRobot.builder(hardwareMap, telemetry);
    }
}
```

Controls: **D-pad up/down** chooses a test, **A** starts it, **BACK** returns to the menu. **START is the emergency
stop** and works in every test and in the menu: it kills the path, sets every motor to 0 and ends the OpMode with the
message `KodiTuner EMERGENCY STOP` (press it with a finger always near it for the drive tests; on the Driver Station
START + A also binds a gamepad, so bind your gamepads during init, before pressing play). Go from the top down:

| Test | What you do | What it settles |
|---|---|---|
| 1. Motor directions | Hold Y / B / X / A for each wheel (with no button held the sticks drive the robot) | Which motors need `reversed = true` in `DriveConstants`. Every wheel must spin forward. |
| 2. Localization check | Push the robot forward, right and turn it by hand, press A after each | Whether X, Y and heading go the right way. It names the fix: `.forwardIsX(true)`, `.encoderDirections(...)` or the hub orientation. |
| 3. Forward speed | Watch it drive 1000 mm and back | `vV` (max power), `vA` (acceleration), `vBr` (brake distance, mm) |
| 4. Strafe speed | Same, sideways | `hV`, `hA`, `hBr` |
| 5. Heading | Watch it turn 90 degrees each way | `rV`, `rA`, `rBr` (brake distance in degrees) |
| 6. Square + heading | Watch a 600 mm square ending turned 90 degrees | Lookahead `targetR`, `targetT`, then the tolerances |
| 7. Glide calibration | Needs about 1.5 m free; it drives, cuts the power and measures the coast | `glideDecelFwd`, `glideDecelStrafe` (only if you use the [predicted stop point](#predicted-stop-point)) |
| 8. Self-check | Robot still; no movement | Battery, odometry alive, motor write caching, follower, subsystem order and rest-state sanity |
| 9. Kalman velocity | Push or drive the robot and watch raw against filtered speed | `kalmanQ`, `kalmanR` (see [the Kalman filter](#the-kalman-velocity-filter)) |

Every result is printed on the Driver Station telemetry, not in a log. Edit numbers **live** in KodiVisualizer under `KodiConfig` and run the same test again. After each run the tuner
tells you what to change, for example "Overshot by 120 mm: raise vBr or lower vV".

**Worked when:** test 8 shows every line passing.

## Step 5: Save your numbers

**Every value starts at 0 on purpose.** Gearing, wheels and pulleys differ on every robot, so the library ships no
numbers that could push your drivetrain harder than it should go. Until `vV`, `hV`, `rV`, their accelerations `vA`, `hA`, `rA`, `targetR`, `targetT`,
`toleranceXY` and `toleranceR` are above 0 the follower refuses to drive: the path ends at once with the status
`NOT_TUNED`, the wheels stay still, and the Driver Station says which values are missing. Set them in KodiVisualizer
(`KodiConfig`) while you tune. Safe first values, to be raised one at a time: max powers (`vV hV rV`) 0.2, accelerations
(`vA hA rA`) 0.5, brake distances 300 mm (30 degrees for `rBr`), `targetR` 250, `targetT` 2, tolerances 30 mm and
3 degrees. For a typical mid-size robot the tuned numbers end up around 0.7 / 1.0 / 300 for forward and strafe and
0.3 / 0.5 / 30 for rotation, but yours will differ.

KodiVisualizer edits are lost when the app restarts. Copy the final values into your code once, at the top of your OpMode:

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
public class AutoTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        MyRobot bot = new MyRobot(hardwareMap, telemetry);
        KodiConfig.setPursuitConstants(
                0.7, 1.0, 300, // YOUR VALUES
                0.7, 1.0, 300,
                0.3, 0.5, 30);
        KodiConfig.setTolerance(30, 3, 350, 1.5);
        
        waitForStart();
        // start; returns immediately, the robot drives from a timer

        bot.follower
                .goTo(600, 0)            // queue: go to x = 600 mm, y = 0, keep the heading
                .goTo(600, 600, 90)      // queue: then to (600, 600) and finish facing 90 degrees
                .execute();
        while (opModeIsActive() && bot.follower.busy()) {
            bot.update();                // run the robot and print telemetry at 10 Hz; no sleep() or idle() needed
        }
        bot.shutdown();// always last: stops the motors and the odometry timer
    }
                 
}
```

`goTo` only **queues** a point and returns the same follower, which is why calls chain; nothing moves until
`execute()`. `busy()` is true while the path runs. The next section explains every call in detail.

**Worked when:** the robot drives the L and stops within the tolerance.

## How `goTo` and the pursuit work

A path has three phases, and each call belongs to exactly one of them.

1. **Queue.** `goTo(...)` adds a waypoint to a list and returns the *same* follower, so
   `follower.goTo(1, 2).goTo(3, 4)` is just `follower.goTo(1, 2); follower.goTo(3, 4);` on one line. Nothing moves yet.
   A waypoint with a non-finite x or y (NaN or infinity) is ignored.
2. **Start.** `execute()` takes the whole list, **empties it** (so the next chain starts clean) and starts the run. It
   returns at once. If a path is already running, `execute()` does nothing and the points you queued are dropped:
   wait for `finished()` first, or call `kill()`.
3. **Follow.** Every 10 ms a timer reads the robot's position, picks a point ahead on the path, turns the error into
   motor power and checks whether the waypoint was reached. Your OpMode keeps running meanwhile.

### The two kinds of waypoint

| Call | Kind | The robot counts it as reached when | Heading |
|---|---|---|---|
| `goTo(x, y)` | **pass-through** | it is within `targetR` mm | keeps the current target |
| `goTo(x, y, degrees)` | **precision stop** | it is within `toleranceXY` mm **and** `toleranceR` degrees | turns to `degrees` |
| the last `goTo` of a path | **precision stop**, always | within `toleranceXY` and `toleranceR` | the last angle given |

Pass-through points are for shaping the route without stopping; precision stops are where the robot slows down and
settles. Angles are degrees, counter-clockwise positive, and positions are millimetres from where the robot started.

### What the robot does every 10 ms

```
                       B  (target)
                      /
         lookahead F *      <- the point it actually steers toward
                    /
        P  ........*        <- the closest point on the line A to B
           .      /
           .    /
    R  (robot) /                  d = how far R is from the line
        \    /
         \  /
          A  (previous waypoint)
```

- **Follow point F.** The robot R is projected onto the segment from the previous waypoint A to the target B,
  giving P. F lies `targetR + targetT * d` further along the segment, where `d` is the distance from R to the line. Far
  from the line the lookahead is longer, which pulls the robot back faster. Within `targetR` of B (or when F would
  pass B) it steers at B itself.
- **Speed.** Forward, strafe and rotation each have their own profile: power ramps up at `*A` per second to at most
  `*V`, and inside the brake distance `*Br` (mm, degrees for rotation) it follows an arctan curve down to zero.
- **Safety.** The path ends and the motors stop on a per-waypoint `timeoutSec`, if the localization is lost or
  unhealthy, on `kill()`, or at once as `NOT_TUNED` when a value that must be above 0 is still 0 (Step 5).

### Asking the follower what it is doing

| Call | Answers | Blocks? |
|---|---|---|
| `busy()` | Is a path running right now? | no |
| `finished()` | The opposite of `busy()`: nothing is running (done, stopped, timed out, or never started) | no |
| `nearTarget(radiusMm)` | Is the robot **about to stop** within `radiusMm` of the path's **last** waypoint? | no |
| `status()` | `IDLE`, `RUNNING`, `FINISHED`, `TIMED_OUT`, `LOCALIZATION_LOST`, `KILLED` or `NOT_TUNED` | no |
| `waypointIndex()` | Which waypoint it is chasing (-1 before the first run) | no |
| `kill()` | Stops the path and the robot now | briefly |
| `shutdown()` | `kill()` plus stops the odometry timer; `robot.shutdown()` calls it for you | briefly |

`nearTarget` looks at the [predicted stop point](#predicted-stop-point) (where the robot would coast to if the power
were cut now) rather than at where the robot is this instant, so it turns true a little *before* arrival. That is
what lets a mechanism start early. It is false before any path was started, and with the glide settings at 0 it simply
means "currently within the radius". `robot.near(x, y, r)` (or `bot.near` in the template) is the same idea for any
point you name, not only the end of the path. A typical use:

```java
bot.follower.goTo(400, 0).goTo(900, 500, 90).execute();

while (opModeIsActive() && bot.follower.busy()) {
    bot.update();
    if (bot.follower.nearTarget(200)) bot.intake.collect();     // start the intake while still gliding in
}
// here status() tells you why it ended: FINISHED is the good one
```

## Step 7: Try the sample auto

Driving is only half of an autonomous. The follower runs from its own timer; your mechanisms (intake, lift, claw)
run from your OpMode loop, one `update()` per loop. The repo has a complete working example, written with a plain
`switch`, so you can watch it move before you write anything. Everything that is only setup lives in separate classes,
so the OpMode shows just the steps:

| File (in `templates/`) | What it is |
|---|---|
| `MyRobot` | **All the setup in one place**: the constants objects (Step 3), the subsystems, init screen, 10 Hz telemetry, `near()`, `shutdown()` |
| `RobotConfig` | The names, directions and powers of your mechanisms (Step 8) |
| `Intake` | A one-motor intake: `collect()`, `eject()`, `stop()` |
| `AutoTemplate` | The auto: a `switch (step)`, one `case` per step (works for both robots) |
| `TunerTemplate` | The tuner, reusing the names from `MyRobot` |

Copy those five files into your TeamCode, delete `@Disabled`, and edit the constants in `MyRobot` (Steps 2 and 3).
The auto itself is this, and **it is the part you edit**:

```java
 public enum Step{
        GO_TO_PICKUP,
        WAIT_FOR_PIECE,
        GO_TO_SCORE,
        RELEASE,
        DONE
         
    }
MyRobot bot = new MyRobot(hardwareMap, telemetry);                  // all the setup
KodiConfig.setPursuitConstants(
                0.7, 1.0, 300, // YOUR VALUES
                0.7, 1.0, 300,
                0.3, 0.5, 30);
        KodiConfig.setTolerance(30, 3, 350, 1.5);
ElapsedTime timer = new ElapsedTime();

while (opModeInInit()) {
    bot.initLoop();                                                 // shows problems while you wait
}

Step step = Step.GO_TO_PICKUP;
if (opModeIsActive()) bot.follower.goTo(600, 600, 90).execute();    // start driving; returns at once

while (opModeIsActive() && step != Step.DONE) {
    bot.update();                                                   // run the robot, print at 10 Hz

    switch (step) {
        case GO_TO_PICKUP:
            if (bot.near(600, 600, 150)) bot.intake.collect();      // still gliding in
            if (bot.follower.finished()) { timer.reset(); step = Step.WAIT_FOR_PIECE; }
            break;

        case WAIT_FOR_PIECE:
            if (timer.seconds() > 1.5) {
                bot.intake.stop();
                bot.follower.goTo(0, 1200, 0).execute();
                step = Step.GO_TO_SCORE;
            }
            break;

        case GO_TO_SCORE:
            if (bot.follower.finished()) { bot.intake.eject(); timer.reset(); step = Step.RELEASE; }
            break;

        case RELEASE:
            if (timer.seconds() > 0.8) { bot.intake.stop(); step = Step.DONE; }
            break;

        case DONE:
            break;
    }
}
bot.shutdown();                                                     // mechanisms off, then everything stops
```

Each `case` is one step: it says what to do while the step lasts and changes `step` when it is done. To change the
auto, change the numbers or add a step (a new name in the `Step` enum and a new `case`). **Waiting is a timer**
(`ElapsedTime`), never `sleep()`: a sleeping OpMode cannot keep the robot, the telemetry or the stop button going.
`bot.near(x, y, radius)` is true once the robot is *about to stop* near a point (it uses the
[predicted stop point](#predicted-stop-point)), so a mechanism can start before the robot arrives.

What you should see: the robot drives to (600, 600) and turns to face 90 degrees; the intake starts while it is still
gliding in; 1.5 s later the robot drives to (0, 1200), and the intake spits out for 0.8 s. **Until the pursuit values
are set above 0 it does not drive at all** and the Driver Station shows `NOT TUNED: set ... above 0`: see
[Step 5](#step-5-save-your-numbers).

**Worked when:** the intake starts before the robot has fully stopped at the pickup and is stopped again at the end.

## Step 8: Write your first subsystem and its priority

A subsystem owns one mechanism. The practical way to write one is three small pieces: the **names and numbers** in
`RobotConfig`, the **mechanism** in its own class with plain action methods (`collect()`, `eject()`, `stop()`), and one
line in `MyRobot` that adds it. No states, lifecycles or commands to learn first.

`RobotConfig.java` holds every value you may want to change, so no subsystem has a name or a number buried in it:

```java
public final class RobotConfig {
    public static final class HardwareNames {
        public static final String INTAKE = "intake";          // the name in your Robot Configuration
    }

    @Config                                                    // KodiVisualizer lists these
    public static final class IntakeConstants {
        public static final boolean REVERSED = false;          // read once when the robot starts
        public static double COLLECT_POWER = 1.0;              // editable while the OpMode runs
        public static double EJECT_POWER = -0.8;
    }
}
```

`Intake.java` is the whole mechanism:

```java
public final class Intake extends KodiSubsystem {
    public static final int SUBSYSTEM_ID = 0;       // the priority: 0 runs first, ids must all be different (0 to 15)

    private final KodiMotor motor;
    private double power = 0.0;
    private double lastDt = 0.01;

    public Intake(KodiRobot robot) {
        this(robot.motor(RobotConfig.HardwareNames.INTAKE, RobotConfig.IntakeConstants.REVERSED, MotorTier.AUXILIARY));
    }

    public Intake(KodiMotor motor) { this.motor = motor; }

    @Override public int subsystemId() { return SUBSYSTEM_ID; }

    public void collect() { setPower(RobotConfig.IntakeConstants.COLLECT_POWER); }
    public void eject()   { setPower(RobotConfig.IntakeConstants.EJECT_POWER); }
    public void stop()    { setPower(0.0); }
    public void setPower(double newPower) { power = Math.max(-1.0, Math.min(1.0, newPower)); }
    public double getPower() { return power; }

    public void addTelemetry(Telemetry telemetry) { telemetry.addData("Intake power", "%.2f", power); }

    @Override
    public void compute(double dtSeconds) {         // runs every loop: hand the power to the motor
        if (dtSeconds > 0) lastDt = dtSeconds;
        motor.setPower(power);
    }

    @Override public void writeActuators() { motor.flush(lastDt); }   // sends it (skips repeats, scales on low battery)
}
```

From the OpMode you only call `intake.collect()`, `intake.eject()` or `intake.stop()`. The `KodiMotor` skips a hub write
when the power did not really change, and scales it when the battery sags. A wrong name in `RobotConfig` is listed on the
Driver Station instead of crashing. To make a lift, copy the file, rename it, and change the names and powers. Then add
it in your `MyRobot` class:

```java
intake = new Intake(robot);
lift = new Lift(robot);
robot.add(lift, intake);
```

Because the powers are `public static` and not `final` and carry `@Config`, you can change them from
KodiVisualizer while the OpMode runs; the new power is used the next time `collect()` or `eject()` is called.

To test a mechanism on a laptop with no robot, build it with `new Intake(KodiMotor.detached())` and call `compute(dt)`
and `writeActuators()` yourself (see `IntakeTest`).

### Priority

The **id is the priority**: every loop the scheduler reads, computes and writes subsystems from id 0 upwards, so
give the mechanism your robot cannot do without (a shooter, a lift) the lowest id. The motor's tier in
`robot.motor(name, reversed, tier)` decides who loses power first when the battery sags:

| `MotorTier` | Use it for | What it does |
|---|---|---|
| `CRITICAL` | A shooter or anything that must stay at a steady speed | Voltage-compensated, never shed |
| `DRIVETRAIN` | Important mechanisms | Scaled down smoothly when the battery sags, not shed |
| `AUXILIARY` (default) | Intakes and conveyors | Shed first (below 9.6 V), restored at 10.2 V |

Each loop runs four stages in a fixed order, the same for every subsystem: `readSensors`, then `compute`, then the
power-budget step, then `writeActuators`. A beginner only needs `compute` (decide the power) and `writeActuators` (one
line). Add `readSensors` when you have a sensor to read. Nothing is allocated during a loop, and a subsystem that
throws is recorded while the rest keep running.

## Step 9: Telemetry at 10 Hz

Driver Station telemetry is slow and allocates, so the library sends it at most 10 times a second. Every loop you
ask the robot `telemetryDue()`; it answers `true` about once every 100 ms, and only then do you add lines and call
`sendTelemetry()`, which sends one frame (`MyRobot.update()` in the templates already does exactly this).

```java
if (robot.telemetryDue()) {                  // true about every 100 ms, false on the loops in between
    robot.printTelemetry();                  // pose, follower status, battery, "NOT TUNED"
    robot.addInt("Pieces", 3);
    robot.addDouble("Speed (mm/s)", robot.speed(), 0);          // value, number of decimals
    robot.addPose("Predicted stop", robot.predictedPose().x, robot.predictedPose().y, robot.predictedPose().theta);
    robot.addBoolean("Ready", true);
    robot.addData("Intake", intake.getPower());   // any object (this one builds a string)
    robot.sendTelemetry();                   // sends the frame
}
```

How it works:

- **The window.** `telemetryDue()` compares the clock with the last time a frame was sent and returns `true` only when
  at least 100 ms have passed (the interval can be changed but never below 50 ms). On a 100 Hz loop that is about one
  loop in ten. On the other nine loops nothing is formatted and nothing is sent.
- **Numbers print like `printf`.** `addDouble("x", 1.5, 3)` shows `1.500`; `-0.0004` with 3 decimals shows `0.000`.
  A bad number shows as a word instead of throwing: `NaN`, `Inf`, `-Inf`, or `OVR` for one too large to print.
  Poses print as `(120.5, -30.0, 90.0 deg)` (millimetres and degrees).
- **No garbage.** The lines are written into 32 buffers made once at the start, so a frame creates no new objects
  (that is why `addData` with an object is the one call that does allocate). A 33rd line is ignored, not an error.
- **`robot.printTelemetry()` goes through the same window.** Call it between `telemetryDue()` and `sendTelemetry()` as above.
  If you would rather use ordinary `telemetry.addData(...)` calls, finish the loop with `robot.flushTelemetry()`
  instead of `telemetry.update()`: it sends the frame when the window is open and clears the lines when it is not.
- **During init** `robot.initLoop()` uses the same gate and returns at once between frames, so the init loop is just `while (opModeInInit())`.
- **Tested without a robot.** The gate counts frames sent and loops skipped, and its tests use a virtual clock.

## Predicted stop point

Every localization (Pinpoint and two-wheel) also gives you a **filtered velocity** and a **predicted stop point**:
where the robot will coast to if the power were cut now. It is for autos: start a mechanism a little early so it is
ready exactly when the robot arrives. `bot.near(...)` in the sample auto uses it.

`robot.motion()` is one consistent snapshot (pose, raw and filtered velocity in mm/s, predicted stop);
`robot.predictedPose()` and `robot.speed()` are shortcuts. Forward and sideways deceleration differ, so there are
live settings in KodiVisualizer (`KodiConfig`): `kalmanQ`, `kalmanR` (the [Kalman filter](#the-kalman-velocity-filter)), `glideDecelFwd`
(about 2000 mm/s^2) and `glideDecelStrafe` (about 3000 mm/s^2); at 0 the predicted stop point is simply the current pose.
Tuner test 7 tells you the deceleration values for your robot. The follower itself does not use the prediction, so
tuning it never changes how paths are driven.

### The Kalman velocity filter

Raw velocity is noisy, and a noisy velocity makes the predicted stop jump around. `KF` is a one-value
Kalman filter, and one runs on each of x and y velocity. Two numbers set it: **`kalmanQ`** (process noise: how fast the
real velocity can change, so higher means it follows quicker) and **`kalmanR`** (measurement noise: how much you distrust
the sensor, so higher means smoother). Only their ratio really matters. Both start at 0, and **the filter acts only when
both are above 0**; otherwise the raw velocity is used. Good first values are Q 0.1 and R 1; raise Q if the filtered speed
lags behind real pushes, raise R if it is still jumpy. Tuner test 9 prints raw and filtered speed side by side so you can
see the effect live. It filters velocity only, never the pose, so paths are driven exactly as before.

## KodiVisualizer (optional)

If you add [KodiVisualizer](https://github.com/Naimad213/KodiVisualiser) to your robot app, KodiPursuit feeds it by
itself: `robot.update()` sends the robot's pose from the start (millimetres and degrees), its raw and filtered speed and
the path status about 40 times a second, and lets the app edit your `@Config` values.
It shows `KodiConfig` and `RobotConfig` in its Config tab. Tell it where the robot starts on the field with one optional
line in the builder, `.startPose(xMm, yMm, headingDegrees)`. Without the visualiser installed nothing happens.

## What it protects you from

- Wrong hardware name, null telemetry, missing localization: collected into one readable list instead of a crash.
- `brakeDist = 0` or NaN from KodiVisualizer, NaN poses, vertical path segments: handled (see the unit tests).
- A stuck robot: the per-waypoint timeout stops it; `follower.status()` says why.
- A dead odometry thread or a lost Pinpoint: the follower stops the motors.
- Redundant hub writes and battery droop: motors go through `CachedMotor` + `PowerBudgeter`.
- A mechanism left spinning: `robot.shutdown()` ticks the scheduler once more so each
  subsystem writes its current state (`MyRobot.shutdown()` sets your mechanisms to off first), then forces every motor
  to 0.
- Stop pressed on the Driver Station, a lost connection or an exception that skipped `shutdown()`: the robot asks the
  SDK to tell it when the OpMode ends and then stops the path, zeroes every motor, stops the odometry timer and gives
  the hubs back to the SDK, so no timer is left driving or polling dead hardware. `shutdown()` is safe to call twice.
- A path that fails in an unexpected way (even an `Error` thrown by the hardware): the path ends, the motors are told
  to stop, `busy()` turns false and the message is kept (`getLastError`).
- A tuner test going wrong: START is the emergency stop (`robot.emergencyStop()` does the same from your own code).
- An untuned robot: the steps of the sample auto wait and the Driver Station says which values are missing, instead of
  the auto running through its steps without moving.

## Troubleshooting

| You see | Likely cause | Fix |
|---|---|---|
| "Could not find the ... named 'x'" on telemetry | The name does not match the Robot Configuration | Fix the spelling or the configuration |
| A wheel spins backwards in test 1 | Motor direction | Set that wheel's `reversed` to `true` in `DriveConstants` |
| Pose X and Y swapped, or forward is X | Pinpoint axes | `.forwardIsX(true)` (default) or `.forwardIsX(false)` on `PinpointConstants` |
| Heading goes the wrong way (two wheels) | Control Hub orientation | Fix the logo / USB directions in `.hubOrientation(...)` |
| Distance counts backwards | Encoder direction | `.encoderDirections(...)` on the `TwoWheelConstants` |
| Pose drifts while turning in place | Pod offsets | Measure them and set `.forwardPodX(...)` / `.strafePodY(...)` / `.podOffsets(...)` |
| Overshoots the target | Brake distance too short | Raise `vBr` / `hBr` / `rBr`, or lower `vV` |
| Cuts corners too much | Lookahead too long | Lower `targetR` |
| `NOT TUNED: set ...` and the robot will not move | Pursuit values are still 0 | Set the listed values above 0 in KodiVisualizer (`KodiConfig`), see Step 5 |
| "TICKS_PER_MM is 0" (two wheels) | The encoder scale was never set | Set `KodiConfig.TICKS_PER_MM` for your wheels (Step 3, Option B) |
| Path ends `TIMED_OUT` | A waypoint took longer than `timeoutSec`, or the tolerance is too tight | Raise `timeoutSec` or `toleranceXY` |
| `Subsystem id N is already used by ...` | Two subsystems share an id | Give each its own id from 0 to 15 (lower runs first) |
| The tuner ended with `KodiTuner EMERGENCY STOP` | START was pressed (or START + A while binding a gamepad) | Bind gamepads during init, then re-run the OpMode |
| Predicted stop jumps around | Raw velocity is noisy | Set `kalmanQ` and `kalmanR` above 0 (try 0.1 and 1), tuner test 9 |

## Upgrading

- **From the centimetre version:** every length moved to millimetres. Multiply your old `targetR`, `hBr`, `vBr`,
  `toleranceXY` and every `goTo(x, y)` coordinate by 10. `TICKS_TO_CM_GOBILDA` is now `TICKS_PER_MM` (19.894 for
  the goBILDA 4-bar pod). `execute()` now clears the queued points, so the next chain starts fresh.
- **`velocityFilter` became the Kalman filter** (`kalmanQ`, `kalmanR`; both 0 = no filtering). `MotionMath.lowPass` is gone.
- **Pursuit values and `TICKS_PER_MM` now default to 0** and an untuned follower ends in `NOT_TUNED` instead of
  driving. Copy your tuned numbers into your OpMode (Step 5) or KodiVisualizer.
- **Templates:** `MyRobot` (the constants), `RobotConfig`, `Intake`, `AutoTemplate` and `TunerTemplate` replace the
  Pinpoint/TwoWheel-specific templates, `SampleIntakeSubsystem` and `examples/`.
- **Constants objects:** declare `DriveConstants` and `PinpointConstants` / `TwoWheelConstants` once and pass them to
  `.drive(...)` and `.localizer(...)`; the long builder form still works.
- **No more `sleep()`.** The follower and the odometry run from timers (`ScheduledExecutorService`), `robot.update()` and
  `robot.initLoop()` pace themselves, and your OpMode loops need no `idle()` (the SDK's `opModeIsActive()` already yields once per loop). Tuner self-check waits are timers too.
- **New:** KodiVisualizer is fed automatically when it is installed, `RobotConfig` powers are editable at run time, `follower.busy()` and `follower.nearTarget(radiusMm)`, an emergency stop in the tuner (START), and
  `robot.emergencyStop()`. The robot now also shuts itself down when the SDK reports that the OpMode ended.


## Dev

```bash
./gradlew :TeamCode:assembleDebug                      # compile the library
./gradlew :TeamCode:testDebugUnitTest                  # all JVM unit tests (no robot needed)
./gradlew :TeamCode:testDebugUnitTest --tests '*PursuitControllerTest'    # one class
```

### Tests

The JVM tests need no robot and run with the Gradle command above. What they cover, in plain words:

- `PursuitControllerTest` drives a simulated mecanum robot through whole paths (squares, a final heading, timeouts,
  glitches, sign conventions) with a fake clock; use it to check any change to the controller.
- `KodiPathingTest` runs the real follower timer against a fake drive and a fake position: an `Error` thrown by the
  drive, `kill()` while driving, `execute()` called twice, `shutdown()` called twice, and the timer thread ending by
  itself once a path is over.
- `KodiRobotSafetyTest` checks `emergencyStop()` and `shutdown()` without hardware.
- `SchedulerTest`, `TelemetryCompactTest`, `IntakeTest` and `KFTest` run the scheduler, the 10 Hz telemetry gate, the
  sample intake and the Kalman filter, including checks that nothing is allocated while they run (these skip
  themselves on a JVM that cannot measure allocation).
- `MyRobotConstantsTest` checks that the constants in `templates/MyRobot` are filled in, and that the builder reports
  incomplete constants (a missing drive motor name, a missing Control Hub orientation) as readable problems on a safe
  robot instead of throwing.
- The maths, the tuning advice and the localization diagnosis each have their own small test class.

The classes that talk to real hardware (the odometry timer, the drive, the IMU) are only checked on the robot, with
tuner test 8 (self-check). The examples you copy are in `templates/`. The original FTC SDK readme is kept in
[doc/FTC_SDK_README.md](doc/FTC_SDK_README.md).

## Acknowledgments & Credits

* **Pure Pursuit Foundation:** Inspired by and adapted from the Pure Pursuit architecture developed by **Soiu Cristian-Ionuț** ([@xKristee29](https://github.com/xKristee29)) in [KodiFTC2025-2026](https://github.com/xKristee29/KodiFTC2025-2026).
- **Pedro Pathing** inspired the tuning style (one OpMode with a menu of tests that tells you what to change) and the
  idea of declaring your drivetrain and localizer once as plain constants objects. No Pedro code is used.
- **goBILDA** for the Pinpoint odometry computer; the library uses the driver that ships with the FTC SDK.
- The write-cached motors, battery power budgeting, hub management, telemetry gate, scheduler and Kalman filter come
  from UrsacheMihai from FTC TEAM KODIKAS ROBOTICS #24032.
