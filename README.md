<div align="center">

![KodiPursuit by Kodikas Robotics #24032](docs/banner.svg)

<br/>

[![JitPack](https://img.shields.io/badge/KodiPursuit-2.3.1-D94194?style=for-the-badge&logo=gradle&logoColor=white)](https://jitpack.io/#Naimad213/KodiPursuit)
[![KodiVisualizer](https://img.shields.io/badge/KodiVisualizer-2.1.1-B3FA3C?style=for-the-badge&labelColor=18151d)](https://github.com/Naimad213/KodiVisualiser)
[![FTC SDK](https://img.shields.io/badge/FTC_SDK-12.0.0-26212b?style=for-the-badge)](https://github.com/FIRST-Tech-Challenge/FtcRobotController)
[![Java](https://img.shields.io/badge/Java-8-26212b?style=for-the-badge)](https://adoptium.net/)
[![License](https://img.shields.io/badge/License-Apache_2.0-26212b?style=for-the-badge)](LICENSE)

**Pure-pursuit pathing, mechanisms, and 10-test on-robot tuning for FTC.**

Describe hardware once. Run one tuner OpMode. Drive.

<table>
  <tr>
    <td align="center" width="50%">
      <h3>100 Hz Timer Loop</h3>
      <sub>Zero <code>sleep()</code>. Zero hot-path GC. Telemetry opt-in so Control Hub loop latency stays flat.</sub>
    </td>
    <td align="center" width="50%">
      <h3>Pinpoint or 2 Dead Wheels</h3>
      <sub>Switch localizers with one line in <code>MyRobot</code>. Live tuning &amp; field view in <a href="https://github.com/Naimad213/KodiVisualiser">KodiVisualizer</a>.</sub>
    </td>
  </tr>
</table>

[Install](#step-1-install) · [Setup](#step-3-describe-your-robot) · [Tuner](#step-4-run-the-tuner) · [Constants](#step-5-save-your-numbers) · [Pathing](#how-goto-and-kodipursuit-work) · [TeleOp](#teleop) · [Troubleshooting](#troubleshooting) · [Contact](#contact)

</div>

---

> **Units everywhere: millimetres and degrees.** Heading is counter-clockwise positive, 0 to 360.
> At heading 0: **+X is the robot's right, +Y is forward.** The robot starts an OpMode at `(0, 0)` facing `0`.

Follow the steps in order. Each one ends with how to tell it worked.

1. [Install](#step-1-install)
2. [Name your hardware](#step-2-name-your-hardware)
3. [Describe your robot](#step-3-describe-your-robot): [Pinpoint](#option-a-gobilda-pinpoint) or [two wheels + IMU](#option-b-two-dead-wheels--control-hub-imu)
4. [Run the tuner](#step-4-run-the-tuner)
5. [Save your numbers](#step-5-save-your-numbers)
6. [Drive your first path](#step-6-drive-your-first-path), then [how `goTo` and KodiPursuit work](#how-goto-and-kodipursuit-work) and [choosing coordinates and tolerances](#choosing-coordinates-and-tolerances)
7. [Try the sample auto](#step-7-try-the-sample-auto) and the [sample TeleOp](#teleop)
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
    implementation 'com.github.Naimad213:KodiPursuit:2.3.1'
    implementation 'io.github.naimad213:kodivisualizer:2.1.1'
}
```

Copy the six starter files (`MyRobot`, `RobotConfig`, `Intake`, `AutoTemplate`, `TeleOpTemplate`, `TunerTemplate`) from `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/templates/` in this repository into your own `TeamCode` package, and remove `@Disabled` from the OpModes.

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
| Intake motor (Steps 7 and 8, optional) | `intake` | - |

**Worked when:** the Driver Station shows the configuration as active.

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
    setConstants();
    return new KodiRobot.Builder(hardwareMap, telemetry)
            .drive(driveConstants)
            .localizer(pinpointConstants);      // or .localizer(twoWheelConstants)
}
```

That last line is the **only** choice you make between a Pinpoint and two dead wheels: the library works out in the
background how to read the robot's position from whichever constants object you hand it. If a name is wrong,
`build()` does **not** crash: every problem is listed on telemetry and KodiPursuit does nothing until you fix them.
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
| 1. Motor directions | Hold Y / B / X / A for each wheel (with no button held the sticks drive the robot); telemetry shows each drive motor's power and current in amps | Which motors need `reversed = true` in `DriveConstants`. Every wheel must spin forward. |
| 2. Localization check | Push the robot forward, right and turn it by hand, press A after each | Whether X, Y and heading go the right way. It names the fix: `.forwardIsX(false)`, `.encoderDirections(...)` or the hub orientation. |
| 3. Forward speed | The first A fixes a 1000 mm line from where the robot is, going the way the robot faced at Init; each A drives to the end of that line farther from the robot | `vV` (max power), `vA` (acceleration), `vBr` (brake distance, mm) |
| 4. Strafe speed | Same, with a line going to the right of that direction | `hV`, `hA`, `hBr` |
| 5. Heading | A turns 90 degrees in place: left the first time, right the next, and so on | `rV`, `rA`, `rBr` (brake distance in degrees) |
| 6. Square + heading | The first A saves the spot. Each A drives to it at heading 0, drives a 600 mm square (forward first, then right), turns to 90 degrees and turns back to 0, so the robot ends where it began | Lookahead `targetR`, `targetT`, then the tolerances; also warns if the 90 degree turn overshoots |
| 7. Glide calibration | Needs about 1.5 m free; each A drives, cuts the power and measures the coast, in the order forward, backward, right, left, so the robot comes back near where it was | `glideDecelFwd`, `glideDecelStrafe` (only if you use the [predicted stop point](#predicted-stop-point)) |
| 8. Self-check | Robot still; no movement | Battery, odometry alive, motor write caching, KodiPursuit, subsystem order and rest-state sanity |
| 9. Kalman velocity | Push or drive the robot and watch raw against filtered speed | `kalmanQ`, `kalmanR` (see [the Kalman filter](#the-kalman-velocity-filter)) |
| 10. Tolerance check | A hops 400 mm forward and turns 45 degrees, the next A returns; the robot is measured once it has come to rest | `toleranceXY`, `toleranceR` |

Every result is printed on the Driver Station telemetry. Edit numbers **live** in KodiVisualizer under `KodiConfig` and run the same test again. After each run the tuner
tells you what to change, for example "Overshot by 120 mm: raise vBr or lower vV".

**Running a test again.** Just press **A** again inside the same test. You do not need to press BACK or carry the robot
back by hand:

- Tests 3 and 4 keep the line from the first A, so the runs alternate between its two ends. The robot drives at
  heading 0 and turns back to it first if it is more than 5 degrees off.
- Test 6 keeps the spot from the first A, and every run drives the same square from it.
- Test 10 alternates between the hop out and the return. A new start is taken only after a return that ended
  `FINISHED`; after a failed return the old start is kept.

Pressing BACK makes tests 3, 4, 6 and 10 forget these places, so the next first A takes new ones. If a run ends because
localization was lost and it does not come back, the tuner says so: press BACK, press STOP and restart the OpMode.

Tests 3 to 6 and 10 also show
**Final error**: how far from the target position and heading the last run ended, next to the current tolerances.

**Worked when:** test 8 shows every line passing.

## Step 5: Save your numbers

**Every value starts at 0 on purpose.** Gearing, wheels and pulleys differ on every robot, so the library ships no
numbers that could push your drivetrain harder than it should go. Until `vV`, `hV`, `rV`, their accelerations `vA`, `hA`, `rA`, `targetR`, `targetT`,
`toleranceXY` and `toleranceR` are above 0 KodiPursuit refuses to drive: the path ends at once with the status
`NOT_TUNED`, the wheels stay still, and the Driver Station says which values are missing. Set them in KodiVisualizer
(`KodiConfig`) while you tune. Safe first values, to be raised one at a time: max powers (`vV hV rV`) 0.2, accelerations
(`vA hA rA`) 0.5, brake distances 300 mm (30 degrees for `rBr`), `targetR` 250, `targetT` 2, tolerances 30 mm and
3 degrees. For a typical mid-size robot the tuned numbers end up around 0.7 / 1.0 / 300 for forward and strafe and
0.3 / 0.5 / 30 for rotation, but yours will differ.

KodiVisualizer edits are lost when the app restarts. Type the final values once into `setConstants()` in your copy of
`MyRobot` (`KodiConfig.applyPursuitConstants` and `KodiConfig.applyTolerance` live inside the library, so you never copy their implementation). `builder(...)` calls `setConstants()`, so your autonomous, TeleOp and tuner all get them:

```java
public static void setConstants() {
    KodiConfig.applyPursuitConstants(
            0.7, 1.0, 300,     // hV, hA, hBr   strafe:  max power, acceleration, brake distance (mm)
            0.7, 1.0, 300,     // vV, vA, vBr   forward
            0.3, 0.5, 30);     // rV, rA, rBr   rotation (brake distance in degrees)
    KodiConfig.applyTolerance(30, 3, 350, 1.5);   // toleranceXY (mm), toleranceR (deg), targetR (mm), targetT
}
```

The file ships with zeros here. **A zero is ignored** and leaves whatever `KodiConfig` already has. **A config number is
applied every time the robot is built** (every init) and overwrites a live KodiVisualizer edit, so copy the edits you
like back into `setConstants()`.

### Optional: keep every constant in one `PursuitConstants` class

If you prefer keeping every pursuit, tolerance, timeout, Kalman filter, glide, and two-wheel scale number in one dedicated file, create `PursuitConstants.java` in your `TeamCode` package and call `PursuitConstants.apply()` inside `MyRobot.setConstants()`:

```java
package org.firstinspires.ftc.teamcode;

import com.kodivisualizer.Config;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;

@Config
public final class PursuitConstants {

    private PursuitConstants() {}

    // 1. Strafe / Horizontal axis (X: +right)
    public static double hV  = 0.80;   // Max strafe power [0..1]
    public static double hA  = 0.80;   // Strafe acceleration ramp (power/s)
    public static double hBr = 200.0;  // Strafe arctan brake distance (mm)

    // 2. Forward / Vertical axis (Y: +forward)
    public static double vV  = 0.76;   // Max forward power [0..1]
    public static double vA  = 0.76;   // Forward acceleration ramp (power/s)
    public static double vBr = 320.0;  // Forward arctan brake distance (mm)

    // 3. Rotation / Heading axis (Theta: +CCW)
    public static double rV  = 1.00;   // Max turn power [0..1]
    public static double rA  = 1.00;   // Turn acceleration ramp (power/s)
    public static double rBr = 190.0;  // Turn arctan brake distance (deg)

    // 4. Tolerances & Pure Pursuit Lookahead
    public static double toleranceXY = 35.0;  // Arrival distance threshold (mm)
    public static double toleranceR  = 5.0;   // Arrival heading threshold (deg)
    public static double targetR     = 250.0; // Base lookahead & pass-through radius (mm)
    public static double targetT     = 1.8;   // Cross-track lookahead gain (keep >= 1.5)

    // 5. Safety Timeout
    public static double timeoutSec  = 6.0;   // Per-waypoint timeout in seconds (0 = disabled)

    // 6. Kalman Velocity Filter (active only when BOTH > 0)
    public static double kalmanQ = 0.10;      // Process noise (higher = reacts faster)
    public static double kalmanR = 1.00;      // Measurement noise (higher = smoother)

    // 7. Glide / Coast Prediction (for bot.near(...) early mechanism triggers)
    public static double glideDecelFwd    = 2000.0; // Forward coast deceleration (mm/s^2; 0 = off)
    public static double glideDecelStrafe = 3000.0; // Strafe coast deceleration (mm/s^2; 0 = off)

    // 8. Two-Wheel Odometry Scale (leave 0 if using goBILDA Pinpoint)
    public static double ticksPerMm = 0.0;    // e.g. 19.894 for goBILDA 4-bar 32 mm pod

    public static void apply() {
        KodiConfig.setPursuitConstants(
                hV, hA, hBr,
                vV, vA, vBr,
                rV, rA, rBr
        );
        KodiConfig.setTolerance(toleranceXY, toleranceR, targetR, targetT);
        KodiConfig.timeoutSec       = timeoutSec;
        KodiConfig.kalmanQ          = kalmanQ;
        KodiConfig.kalmanR          = kalmanR;
        KodiConfig.glideDecelFwd    = glideDecelFwd;
        KodiConfig.glideDecelStrafe = glideDecelStrafe;
        KodiConfig.setTicksPerMm(ticksPerMm); // ignores <= 0 automatically inside the library
    }
}
```

Then in `MyRobot.java`:

```java
public static void setConstants() {
    PursuitConstants.apply();
}
```

> **Note during live tuning:** `KodiConfig` is already marked with `@Config` in KodiVisualizer, and KodiPursuit reads `KodiConfig` every 10 ms while a path runs. Because `MyRobot.builder(...)` calls `setConstants()` every time you press **Init**, `PursuitConstants.apply()` overwrites `KodiConfig` at the next init. While tuning live between runs without redeploying, edit **`KodiConfig`** in the **Config** tab or edit the numbers inside **`PursuitConstants`** before building, so they survive robot restarts.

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

### Check that the numbers hold

Do this once you have constants that look stable:

1. Type them into `setConstants()` and redeploy, because live edits are lost when the robot restarts.
2. Run each driving test (3 to 7 and 10) at least 5 times with them. One good run can be luck: it may only work at the
   battery level you have right now.
3. When all the tests are done, swap in a fresh, fully charged battery and check the constants again with the same
   tests. This keeps the values close to how the robot will behave in a real match.

## Step 6: Drive your first path

Type your tuned numbers into `MyRobot.setConstants()` first (Step 5), then make this OpMode:

```java
@Autonomous(name = "MyFirstAuto", group = "Kodi")
public class MyFirstAuto extends LinearOpMode {

    @Override
    public void runOpMode() {
        MyRobot bot = new MyRobot(hardwareMap, telemetry);
        try {
            while (opModeInInit()) {
                bot.initLoop();                  // shows problems while you wait
            }

            if (opModeIsActive()) {
                bot.kodiPursuit
                        .goTo(0, 1000)           // 1 meter forward, keep heading
                        .goTo(0, 0, 90)          // return facing 90 degrees
                        .execute();              // start; returns at once, the robot drives from a timer
            }

            while (opModeIsActive() && bot.kodiPursuit.busy()) {
                bot.update();                    // runs the robot & subsystems (telemetry opt-in, zero extra latency)
            }
        } finally {
            bot.shutdown();                      // always: mechanisms off, motors and timers stopped
        }
    }
}
```

`goTo` only **queues** a point and returns the same `KodiPursuit`, which is why calls chain; nothing moves until
`execute()`. `busy()` is true while the path runs. The next section explains every call in detail.

**Worked when:** the robot drives and stops within the tolerance.

### Why try/finally

The library already stops the motors when you press Stop or the OpMode ends on an exception (`OpModeGuard`, which
listens to the SDK). The `finally` makes sure `bot.shutdown()` also runs on every way out of your code, so your
subsystems are switched off and shut down cleanly.

## How `goTo` and KodiPursuit work

A path has three phases, and each call belongs to exactly one of them.

1. **Queue.** `goTo(...)` adds a waypoint to a list and returns the *same* `KodiPursuit`, so
   `kodiPursuit.goTo(1, 2).goTo(3, 4)` is just `kodiPursuit.goTo(1, 2); kodiPursuit.goTo(3, 4);` on one line.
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

![KodiPursuit lookahead geometry](docs/lookahead.svg)

- **Lookahead point F.** The robot R is projected onto the segment from the previous waypoint A to the target B,
  giving P. F lies `targetR + targetT * d` further along the segment, where `d` is the distance from R to the line. Far
  from the line the lookahead is longer, which pulls the robot back faster. Within `targetR` of B (or when F would
  pass B) it steers at B itself.
- **Speed.** Forward, strafe and rotation each have their own profile: power ramps up at `*A` per second to at most
  `*V`, and inside the brake distance `*Br` (mm, degrees for rotation) it follows an arctan curve down to zero.
- **Safety.** The path ends and the motors stop on a per-waypoint `timeoutSec`, if the localization is lost or
  unhealthy (a position older than about 250 ms counts, and the path ends `LOCALIZATION_LOST`), on `kill()`, or at
  once as `NOT_TUNED` when a value that must be above 0 is still 0 (Step 5).

### Asking KodiPursuit what it is doing

| Call | Returns | Answers | Blocks? |
|---|---|---|---|
| `busy()` | `boolean` | Is a path running right now? | no |
| `finished()` | `boolean` | Opposite of `busy()`: nothing is running (done, stopped, timed out, or never started) | no |
| `nearTarget(radiusMm)` | `boolean` | Is the robot **about to stop** within `radiusMm` of the path's **last** waypoint? | no |
| `status()` | `PathStatus` | `IDLE`, `RUNNING`, `FINISHED`, `TIMED_OUT`, `LOCALIZATION_LOST`, `KILLED` or `NOT_TUNED` | no |
| `waypointIndex()` | `int` | Which waypoint it is chasing (`-1` before the first run) | no |
| `kill()` | `void` | Stops the path and the robot now | briefly |
| `shutdown()` | `void` | `kill()` plus stops the odometry timer; `robot.shutdown()` calls it for you | briefly |

`nearTarget(radiusMm)` returns a **`boolean`** (`true` once the [predicted stop point](#predicted-stop-point) is within
`radiusMm` of the last waypoint, `false` before any path starts). With the glide settings at 0 it simply means
"currently within the radius". `robot.near(x, y, r)` (exposed as `bot.near(x, y, r)` in `MyRobot`, also returning a
**`boolean`**) is the same check for any point you name, useful for starting subsystems early:

```java
bot.kodiPursuit.goTo(400, 0).goTo(900, 500, 90).execute();

while (opModeIsActive() && bot.kodiPursuit.busy()) {
    bot.update();
    if (bot.kodiPursuit.nearTarget(200)) bot.intake.collect();  // start the intake while still gliding in
}
// here status() tells you why it ended: FINISHED is the good one
```

## Choosing coordinates and tolerances

**Coordinates.** The spot and direction the robot has when it is built is `(0, 0, 0)`. From there `+X` is right, `+Y` is
forward, and headings are degrees counter-clockwise. Measure every point from that starting pose. `.startPose(...)`, or
the five-argument `new MyRobot(hardwareMap, telemetry, x, y, heading)`, only places the robot on the KodiVisualizer field;
it does not change the coordinates you drive to.

**When a waypoint counts.** A pass-through point (no heading, not the last) is passed once the robot is within
`targetR`. A point with a heading, and the last point of a path, finish within `toleranceXY` **and** `toleranceR`. The
path ends the first time the robot is inside them, so it may still coast a little. Tuner test 10 measures where it really
comes to rest.

**How tight.** While testing, start loose (for example 30 mm and 3 degrees) so paths end reliably. For a match, tighten
only as far as the task needs and test 10 still passes: tighter values take longer and can end in `TIMED_OUT`.

**Tip.** Keep your points in one class that KodiVisualizer can edit, so you can change them between runs without
rebuilding. It needs `com.kodivisualizer.Config` and `public static`, non-`final` fields:

```java
@Config
public static class AutoPoints {
    public static double PICKUP_X = 600, PICKUP_Y = 600, PICKUP_HEADING = 90;
}
```

## Step 7: Try the sample auto

Driving is only half of an autonomous. KodiPursuit runs from its own timer; your mechanisms (intake, lift, claw)
run from your OpMode loop, one `update()` per loop. The repo has a complete working example, written with a plain
`switch`, so you can watch it move before you write anything. Everything that is only setup lives in separate classes,
so the OpMode shows just the steps:

| File (in `templates/`) | What it is |
|---|---|
| `MyRobot` | **All the setup in one place**: constants objects (Step 3), subsystems, init screen, telemetry-free `update()`, `near()`, `shutdown()` |
| `RobotConfig` | The names, directions and powers of your mechanisms (Step 8) |
| `Intake` | A one-motor intake: `collect()`, `eject()`, `stop()` |
| `AutoTemplate` | The auto: a `switch (step)`, one `case` per step (works for both robots) |
| `TeleOpTemplate` | Manual driving and the intake (see [TeleOp](#teleop)) |
| `TunerTemplate` | The tuner, reusing the names from `MyRobot` |

Copy those six files into your TeamCode, delete `@Disabled`, and edit the constants in `MyRobot` (Steps 2, 3 and 5).
The auto itself is this, and **it is the part you edit**:

```java
private enum Step { GO_TO_PICKUP, WAIT_FOR_PIECE, GO_TO_SCORE, RELEASE, DONE }

@Override
public void runOpMode() {
    MyRobot bot = new MyRobot(hardwareMap, telemetry);
    ElapsedTime timer = new ElapsedTime();
    try {
        while (opModeInInit()) {
            bot.initLoop();
        }

        Step step = Step.GO_TO_PICKUP;
        if (opModeIsActive()) bot.kodiPursuit.goTo(600, 600, 90).execute();

        while (opModeIsActive() && step != Step.DONE) {
            bot.update();

            if (bot.kodiPursuit.status() == PathStatus.NOT_TUNED) continue;

            switch (step) {
                case GO_TO_PICKUP:
                    if (bot.near(600, 600, 150)) bot.intake.collect();
                    if (bot.kodiPursuit.finished()) {
                        PathStatus st = bot.kodiPursuit.status();
                        if (st == PathStatus.NOT_TUNED) break;
                        if (st != PathStatus.FINISHED) {
                            bot.intake.stop();
                            step = Step.DONE;
                            break;
                        }
                        timer.reset();
                        step = Step.WAIT_FOR_PIECE;
                    }
                    break;

                case WAIT_FOR_PIECE:
                    if (timer.seconds() > 1.5) {
                        bot.intake.stop();
                        bot.kodiPursuit.goTo(0, 1200, 0).execute();
                        step = Step.GO_TO_SCORE;
                    }
                    break;

                case GO_TO_SCORE:
                    if (bot.kodiPursuit.finished()) {
                        PathStatus st = bot.kodiPursuit.status();
                        if (st == PathStatus.NOT_TUNED) break;
                        if (st != PathStatus.FINISHED) {
                            bot.intake.stop();
                            step = Step.DONE;
                            break;
                        }
                        bot.intake.eject();
                        timer.reset();
                        step = Step.RELEASE;
                    }
                    break;

                case RELEASE:
                    if (timer.seconds() > 0.8) {
                        bot.intake.stop();
                        step = Step.DONE;
                    }
                    break;

                case DONE:
                    break;
            }
        }
    } finally {
        bot.shutdown();
    }
}
```

While the status is `NOT_TUNED` the `switch` is skipped, so no step runs without driving. If a drive ends in anything
other than `FINISHED` (timed out, localization lost or killed), the auto stops the intake and ends.
Each `case` is one step: it says what to do while the step lasts and changes `step` when it is done. To change the
auto, change the numbers or add a step (a new name in the `Step` enum and a new `case`). **Waiting is a timer**
(`ElapsedTime`), never `sleep()`: a sleeping OpMode cannot keep the robot, the telemetry or the stop button going.
`bot.near(x, y, radius)` returns a **`boolean`** that turns `true` once the robot is *about to stop* near a point (it
uses the [predicted stop point](#predicted-stop-point)), so a mechanism can start before the robot arrives.

What you should see: the robot drives to `(600, 600)` and turns to face 90 degrees; the intake starts while it is still
gliding in; 1.5 s later the robot drives to `(0, 1200)`, and the intake spits out for 0.8 s. **Until the pursuit values
are set above 0 it does not drive at all** and the Driver Station shows `NOT TUNED: set ... above 0`: see
[Step 5](#step-5-save-your-numbers).

**Worked when:** the intake starts before the robot has fully stopped at the pickup and is stopped again at the end.

## TeleOp

`TeleOpTemplate` is manual driving for the same `MyRobot`. On gamepad 1:

| Control | What it does |
|---|---|
| Left stick | Drives field-centric: forward is always the way the robot faced when odometry started |
| Right stick X | Turns (right = clockwise) |
| Right bumper | Intake collects while held |
| Left bumper | Intake ejects while held |
| A, sticks at rest | Drives by itself back to `(0, 0)` facing `0` |
| Any stick while it drives itself | Cancels the path and gives you the robot back |

Stick values under 0.1 count as 0. The drive back to the start needs tuned pursuit values (Step 5); manual driving does
not. In your own TeleOp, manual driving is `bot.robot.driveFieldCentric(x, y, turn)`; it does nothing while a path is
running.

### Testing the drive back to the start

Check this before you rely on the A button in a match. Use tuned pursuit values and clear the floor, because the robot
drives back without avoiding anything.

1. Put the robot on the floor, mark its position and the direction it faces with tape, then press Init and play. That
   spot is `(0, 0)` facing `0`.
2. Drive to another position and heading, let go of the sticks and press A.
3. Wait until `Auto driving` is false, then compare the robot with the mark, both position and direction.
4. Repeat 5 times from that position, then do the same from several other positions and headings.

If it misses, look at the `X`, `Y`, `Heading` and `Pathing` lines on the Driver Station first:

| You see | What to adjust |
|---|---|
| The telemetry reads close to `0, 0, 0` but the robot is off the mark | The position reading is wrong, so pursuit values will not help. Run tuner test 2, then check the pod offsets, and `TICKS_PER_MM` with two wheels |
| It drives past the start and stops, or swings back | Raise `vBr` / `hBr` (`rBr` for the heading), or lower `vV` / `hV` (`rV`) |
| It ends `FINISHED` but not close enough | Lower `toleranceXY` / `toleranceR`, then check them with tuner test 10 |
| It ends `TIMED_OUT` | Raise `timeoutSec`, or `toleranceXY` / `toleranceR` |

Save the numbers you change in `setConstants()` (Step 5) and repeat the test.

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
    public static final int SUBSYSTEM_ID = 0;

    private final KodiMotor motor;
    private double power = 0.0;
    private double lastDt = 0.01;

    public Intake(KodiRobot robot) {
        this(robot.motor(RobotConfig.HardwareNames.INTAKE, RobotConfig.IntakeConstants.REVERSED, MotorTier.AUXILIARY));
    }

    public Intake(KodiMotor motor) {
        this.motor = motor;
    }

    @Override
    public int subsystemId() {
        return SUBSYSTEM_ID;
    }

    public void collect() {
        setPower(RobotConfig.IntakeConstants.COLLECT_POWER);
    }

    public void eject() {
        setPower(RobotConfig.IntakeConstants.EJECT_POWER);
    }

    public void stop() {
        setPower(0.0);
    }

    public void setPower(double newPower) {
        power = Math.max(-1.0, Math.min(1.0, newPower));
    }

    public double getPower() {
        return power;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake power", "%.2f", Math.abs(power) < 0.005 ? 0.0 : power);
    }

    @Override
    public void compute(double dtSeconds) {
        if (dtSeconds > 0) lastDt = dtSeconds;
        motor.setPower(power);
    }

    @Override
    public void writeActuators() {
        motor.flush(lastDt);
    }
}
```

From the OpMode you only call `intake.collect()`, `intake.eject()` or `intake.stop()`. The `KodiMotor` skips a hub write
when the power did not really change, and scales it when the battery sags. A wrong name in `RobotConfig` is listed on the
Driver Station instead of crashing. Don't forget to add your subsystem in your `MyRobot` class:

```java
intake = new Intake(robot);
exampleSubsystem = new ExampleSubsystem(robot);
robot.add(exampleSubsystem, intake);
```

Because the powers are `public static` and not `final` and carry `@Config`, you can change them from
KodiVisualizer while the OpMode runs; the new power is used the next time `collect()` or `eject()` is called.

To test a mechanism on a laptop with no robot, build it with `new Intake(KodiMotor.detached())` and call `compute(dt)`
and `writeActuators()` yourself (see `IntakeTest`).

### Priority

The **id is the priority**: every loop the scheduler reads, computes and writes subsystems from id 0 upwards, so
give the mechanism that must run first the lowest id. The id has no effect on power. The motor's tier in
`robot.motor(name, reversed, tier)` decides who loses power first when the battery sags:

| `MotorTier` | Use it for | What it does |
|---|---|---|
| `CRITICAL` | A shooter or anything that must stay at a steady speed | Voltage-compensated, never shed |
| `DRIVETRAIN` | Important mechanisms | Scaled down smoothly when the battery sags, not shed |
| `AUXILIARY` (default) | Intakes and conveyors | Shed first (below 9.6 V), restored at 10.2 V |

Each loop runs four stages in a fixed order, the same for every subsystem: `readSensors`, then `compute`, then the
power-budget step, then `writeActuators`. A beginner only needs `compute` (decide the power) and `writeActuators` (one
line). Add `readSensors` when you have a sensor to read. Nothing is allocated during a loop, and a subsystem that
throws is recorded while the rest keep running. Recorded errors appear with the setup problems (on the Driver Station
and in `robot.getProblems()`) as a count and the last error.

## Step 9: Telemetry at 10 Hz (opt-in)

Driver Station telemetry is slow and allocates, so `bot.update()` skips telemetry completely to keep Control Hub loop
latency low. When you want 10 Hz telemetry (during testing or debugging), call `bot.updateWithTelemetry()` or pass a
`Runnable` to `bot.update(myLines)`:

```java
Runnable myLines = () -> {                       // make it once, before the loop
    bot.robot.addInt("Pieces", 3);
    bot.robot.addDouble("Speed (mm/s)", bot.robot.speed(), 0);          // value, number of decimals
    bot.robot.addPose("Predicted stop", bot.robot.predictedPose().x,
            bot.robot.predictedPose().y, bot.robot.predictedPose().theta);
    bot.robot.addBoolean("Ready", true);
    bot.robot.addData("Intake", bot.intake.getPower());
};

while (opModeIsActive()) {
    bot.update(myLines);                         // runs myLines only when a 100 ms frame is due
}
```

Inside, `update(myLines)` asks `robot.telemetryDue()`, prints the robot and intake lines, runs your lines, and calls
`robot.sendTelemetry()`.

How it works:

- **The window.** `telemetryDue()` compares the clock with the last time a frame was sent and returns `true` only when
  at least 100 ms have passed (the interval can be changed but never below 50 ms). On a 100 Hz loop that is about one
  loop in ten. On the other nine loops nothing is formatted and nothing is sent.
- **Numbers print like `printf`.** `addDouble("x", 1.5, 3)` shows `1.500`; `-0.0004` with 3 decimals shows `0.000`.
  A bad number shows as a word instead of throwing: `NaN`, `Inf`, `-Inf`, or `OVR` for one too large to print.
  Poses print as `(120.5, -30.0, 90.0 deg)` (millimetres and degrees).
- **No garbage.** The lines are written into 32 buffers made once at the start, so a frame creates no new objects. A
  33rd line is ignored, not an error.
- **`robot.printTelemetry()` goes through the same window.** Without `MyRobot`, call it and your `add...` lines between
  `telemetryDue()` and `sendTelemetry()`. If you would rather use ordinary `telemetry.addData(...)` calls, finish the
  loop with `robot.flushTelemetry()` instead of `telemetry.update()`: it sends the frame when the window is open and
  clears the lines when it is not.
- **During init** `robot.initLoop()` uses the same gate and returns at once between frames, so the init loop is just
  `while (opModeInInit())`.
- **Tested without a robot.** The gate counts frames sent and loops skipped, and its tests use a virtual clock.

## Predicted stop point

Every localization (Pinpoint and two-wheel) also gives you a **filtered velocity** and a **predicted stop point**:
where the robot will coast to if the power were cut now. It is for autos: start a mechanism a little early so it is
ready exactly when the robot arrives. `bot.near(...)` (returns `boolean`) in the sample auto uses it.

`robot.motion()` is one consistent snapshot (pose, raw and filtered velocity in mm/s, predicted stop);
`robot.predictedPose()` and `robot.speed()` are shortcuts. Forward and sideways deceleration differ, so there are
live settings in KodiVisualizer (`KodiConfig`): `kalmanQ`, `kalmanR` (the [Kalman filter](#the-kalman-velocity-filter)), `glideDecelFwd`
(about 2000 mm/s^2) and `glideDecelStrafe` (about 3000 mm/s^2); at 0 the predicted stop point is simply the current pose.
Tuner test 7 tells you the deceleration values for your robot. KodiPursuit itself does not use the prediction, so
tuning it never changes how paths are driven.

### The Kalman velocity filter

Raw velocity is noisy, and a noisy velocity makes the predicted stop jump around. `KF` is a one-value
Kalman filter, and one runs on each of x and y velocity. Two numbers set it: **`kalmanQ`** (process noise: how fast the
real velocity can change, so higher means it follows quicker) and **`kalmanR`** (measurement noise: how much you distrust
the sensor, so higher means smoother). Only their ratio really matters. Both start at 0, and **the filter acts only when
both are above 0**; otherwise the raw velocity is used. Good first values are Q 0.1 and R 1; raise Q if the filtered speed
lags behind real pushes, raise R if it is still jumpy. Tuner test 9 prints raw and filtered speed side by side so you can
see the effect live. It filters velocity only, never the pose, so paths are driven exactly as before.

## KodiVisualizer (Recommended)

If you add [KodiVisualizer](https://github.com/Naimad213/KodiVisualiser) to your robot app, KodiPursuit feeds it by
itself: `robot.update()` sends the robot's pose from the start (millimetres and degrees), its raw and filtered speed and
the path status about 40 times a second, and lets the app edit your `@Config` values.
It shows `KodiConfig` and `RobotConfig` in its Config tab. Tell it where the robot starts on the field with one optional
line in the builder, `.startPose(xMm, yMm, headingDegrees)` (it only places the robot on that field, the odometry still starts at 0).

## What it protects you from

- Wrong hardware name, null telemetry, missing localization: collected into one readable list instead of a crash.
- `brakeDist = 0` or NaN from KodiVisualizer, NaN poses, vertical path segments: handled (see the unit tests).
- A stuck robot: the per-waypoint timeout stops it; `kodiPursuit.status()` says why.
- A dead odometry thread or a lost Pinpoint: KodiPursuit stops the motors.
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
| Pose drifts while turning in place | Pod offsets | Measure them and set `.forwardPodX(...)` / `.strafePodY(...)` for Option A (Pinpoint) or `.podOffsets(...)` for Option B (two wheels) |
| Overshoots the target | Brake distance too short | Raise `vBr` / `hBr` / `rBr`, or lower `vV` |
| Cuts corners too much | Lookahead too long | Lower `targetR` |
| `NOT TUNED: set ...` and the robot will not move | Pursuit values are still 0 | Set the listed values above 0 in KodiVisualizer (`KodiConfig`) or `MyRobot.setConstants()`, see Step 5 |
| "TICKS_PER_MM is 0" (two wheels) | The encoder scale was never set | Set `KodiConfig.TICKS_PER_MM` for your wheels (Step 3, Option B) |
| Path ends `LOCALIZATION_LOST` | The position could not be read, or no new position arrived for about 250 ms | Check the Pinpoint or encoder wiring and run tuner test 2; restart the OpMode if it does not come back |
| `Subsystem errors: ...` on telemetry | One of your subsystems threw an error | Read the last error in the message and fix that subsystem |
| Path ends `TIMED_OUT` | A waypoint took longer than `timeoutSec`, or the tolerance is too tight | Raise `timeoutSec` or `toleranceXY` |
| `Subsystem id N is already used by ...` | Two subsystems share an id | Give each its own id from 1 to 15 (lower runs first) |
| The tuner ended with `KodiTuner EMERGENCY STOP` | START was pressed (or START + A while binding a gamepad) | Bind gamepads during init, then re-run the OpMode |
| Predicted stop jumps around | Raw velocity is noisy | Set `kalmanQ` and `kalmanR` above 0 (try 0.1 and 1), tuner test 9 |

## Upgrading

- **From the centimetre version:** every length moved to millimetres. Multiply your old `targetR`, `hBr`, `vBr`,
  `toleranceXY` and every `goTo(x, y)` coordinate by 10. `TICKS_TO_CM_GOBILDA` is now `TICKS_PER_MM` (19.894 for
  the goBILDA 4-bar pod). `execute()` now clears the queued points, so the next chain starts fresh.
- **`velocityFilter` became the Kalman filter** (`kalmanQ`, `kalmanR`; both 0 = no filtering). `MotionMath.lowPass` is gone.
- **Pursuit values and `TICKS_PER_MM` now default to 0** and an untuned KodiPursuit ends in `NOT_TUNED` instead of
  driving. Type your tuned numbers into `MyRobot.setConstants()` (Step 5).
- **`follower` renamed to `kodiPursuit`:** `robot.kodiPursuit()` and `bot.kodiPursuit` replace `robot.follower()` and `bot.follower`.
- **`bot.update()` is now telemetry-free** by default to keep Control Hub latency low; use `bot.updateWithTelemetry()` or `bot.update(myLines)` when you want 10 Hz telemetry.
- **A position older than about 250 ms now ends the path** as `LOCALIZATION_LOST`.
- **The sample auto now ends** when a drive does not end in `FINISHED`. If you copied `AutoTemplate` earlier, make the
  same change in your copy.
- **New:** KodiVisualizer is fed automatically when it is installed, and `RobotConfig` powers are editable at run time.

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
- `KodiPathingTest` runs the real KodiPursuit timer against a fake drive and a fake position: an `Error` thrown by the
  drive, `kill()` while driving, `execute()` called twice, `shutdown()` called twice, and the timer thread ending by
  itself once a path is over.
- `KodiRobotSafetyTest` checks `emergencyStop()` and `shutdown()` without hardware.
- `SchedulerTest`, `TelemetryCompactTest`, `IntakeTest` and `KFTest` run the scheduler, the 10 Hz telemetry gate, the
  sample intake and the Kalman filter, including checks that nothing is allocated while they run (these skip
  themselves on a JVM that cannot measure allocation).
- `MyRobotConstantsTest` checks that `KodiConfig.applyPursuitConstants`, `applyTolerance`, `setTicksPerMm`, and
  `templates/MyRobot` work cleanly, and that the builder reports incomplete constants as readable problems on a safe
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

## Contact

* **EMAIL:** contact@kodikas.site
* **INSTAGRAM:** [team_kodikas](https://tinyurl.com/55vpc3be)
* **FACEBOOK:** [Kodikas Robotics](https://www.facebook.com/kodikas.robotics/)
