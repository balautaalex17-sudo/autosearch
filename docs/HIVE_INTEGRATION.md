# Hive Vision on this robot

This integration uses Hive Vision v2.0.0's Java library and its SSD-MobileNetV2
detector with FTC SDK **12.0.0** and Pedro **2.1.1**. No SDK downgrade is needed.
The source is pinned in `third_party/hive-vision/UPSTREAM.md`.

## Driver Station modes

| Mode, group Hive | Purpose |
| --- | --- |
| **Hive Ball Search** | On branch `alex-main`: search clockwise for the first ball, then follow visible Hive detections using Downloads AutoTest driving; stop on loss. No distance-based arrival stop or intake. |
| **Hive Pinpoint Collect (disabled)** | Scan and remember ball positions, plan an approach with Pedro, finish with camera tracking and collect. Requires checked Pinpoint tuning and a starting pose. |

Hive Ball Search is the only enabled TeamCode routine. Hive Pinpoint Collect
is marked `@Disabled` and is hidden from the Driver Station. The old Auto Ball
Search and its Python pipeline integration have been removed. Hive requires
live camera pipeline **1**. Installing the APK does not upload a camera model.

## Visible-target driving on this branch

`HiveRobot.controller()` enables `setFollowVisibleTarget(true)` on the existing
controller. Hive detection, selected-colour filtering, confidence >=0.50 and
single-frame acceptance remain. On a real selected detection:

```java
forward = 0.25;
turn = clip(tx * 0.0015, -0.4, 0.4);
leftFront = leftRear = forward + turn;
rightFront = rightRear = forward - turn;
```

The shared wheel cap remains 0.45. There is no minimum steering boost, initial
alignment gate, range-based speed adjustment or arrival stop. Before the first
accepted ball, a healthy empty/rejected scene commands clockwise search: left
wheels +0.45, right wheels -0.45. The existing estimated 360-degree sweep budget
ends an unsuccessful search after about 4 seconds of commanded turning; this
does not measure actual rotation. The first accepted frame switches to following.
After following a ball, a missing detection or remembered prediction immediately
zeroes all drive powers. An accepted real detection resumes following, but loss
does not restart search. Intake stays off and pickup counts stay zero.
The 20-second whole-run limit, camera-fault shutdown, B and Driver Station STOP
still end the run. Camera recovery after a fault cannot restart it automatically.

The stored camera geometry is not required for this angle-only mode. It remains
required by distance-based library helpers and Pinpoint. Constructing a plain
`BallChaseController` still selects the old distance/pickup behavior unless the
visible-target option is explicitly enabled; the disabled Pinpoint planner is unchanged.

## Camera files and installation

Run from the project root:

```powershell
.\vision\hive-v2\Download-Model.ps1
```

The script downloads the pinned model and labels to `build/hive-camera`, verifies
their SHA256 hashes, and makes no connection to the robot. Upload BOTH files in
the Limelight dashboard:

1. Select pipeline **1**, type **Neural Detector**.
2. Upload `best_limelight3a_ssd_mobilenetv2_300x300_v2_int8_dets25.tflite` and `labels.txt`.
3. Select **CPU**, input **300 x 300**, confidence threshold **0.50**, matching the robot code.
4. Keep the crosshair at the optical centre for angle-based distance calculations.
5. Save the pipeline. With an actual target visible, check the class and angles in the Limelight dashboard.

Class order is `0 yellow_pollen`, `1 red_nectar`, `2 blue_nectar`. The release is
not trained to identify the old DECODE purple/green balls as these three classes.
The green ball visible in the robot photo is not a Hive target class.

The adapter requires numeric fields, the expected class name and ID, pipeline 1,
an advancing timestamp, and receipt age 0..200 ms. It supports both `pTYPE` and
SDK12's `pipelineType` field names. Camera label matching does not verify the
model weights installed on the camera; upload the verified files above.

Upstream installation details and training provenance:
https://github.com/hivevisionftc/Hive-Vision/releases/tag/v2.0.0

## Calibration in code

The owner requested removing the separate setup program. All current-robot
measurements and checks now live in:

`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hive/robot/RobotCalibration.java`

Edit this file, rebuild the APK and install the update. Each Hive run uses those
code values directly. Old saved calibration is no longer loaded and cannot
override an edit. There is no separate save button or setup OpMode.

| Field | Current value | Meaning |
| --- | --- | --- |
| `cameraHeightCm` | **27.5 cm** | User-measured height from lens centre to floor. |
| `driveVerified` | **true** | Uses left REVERSE/right FORWARD from the DECODE TeleOp the owner confirmed works on this robot on 2026-10-22. New Hive build still needs a physical test. |
| `cameraPitchDeg` | **25 degrees, ESTIMATED** | Temporary tilt down from horizontal. |
| `ballCenterCm` | **7.62 cm, ESTIMATED** | Temporary floor-to-centre ball height (upstream 3 inches). |
| `pickupDistanceCm` | **40.64 cm, ESTIMATED** | Temporary horizontal lens-to-ball pickup distance (upstream 16 inches). |
| `geometryEstimated` | **true** | Geometry remains estimated; angle-only follow telemetry says distance is not used. |

The owner previously requested estimates for the distance-based camera hunt. These
are [Hive v2's original starting values](https://raw.githubusercontent.com/hivevisionftc/Hive-Vision/5181638d3856124a09bff3f9c345d8eb21034c2a/ftc_ball_chase_lib/final/HiveConfig.java),
not measurements of this robot or its balls. In distance-based modes, a wrong tilt
or pickup distance can make the robot stop too far away or drive too close. Replace all three with real
measurements and set `geometryEstimated=false` after checking them. The measured
lens height remains 27.5 cm. Invalid geometry blocks distance-based modes; it
does not block angle-only following on this branch. Camera health and detection
checks always apply. Pinpoint refuses estimated geometry.

For a spherical ball resting on the floor, centre height is half its diameter.
For pickup distance, place the ball directly ahead at the desired intake point
and measure along the floor between the point below the lens and the point
below the ball centre. Measure tilt down from horizontal; enter zero only if
the camera is level. Use the actual Hive target, not an old game element.

The code uses centimetres and degrees and converts lengths to inches once in
`apply()`. With a target centred horizontally, distance is
`(lens height - ball centre height) / tan(tilt - vertical angle)`.
A camera ray that cannot reach the ball's height cannot authorize a distance-based
approach; angle-only following does not use this range. The Limelight
still needs to be connected with the model installed in pipeline 1.

For Pinpoint mode, the same file also contains camera forward/left offsets,
starting field X/Y **inches**, heading **degrees counterclockwise**, and the
Pinpoint tuning check. These are not needed for direct Hive Ball Search.
Update the code pose if the robot starts elsewhere. Field bounds are 6..138
inches; paths are not obstacle-aware.

## Robot mapping and first-test limits

- Motors: `leftfront`/`leftrear` **REVERSE**, `rightfront`/`rightrear` **FORWARD**, BRAKE,
  RUN_WITHOUT_ENCODER. This follows the later AutoSearch motor correction.
- Limelight: `limelight`. Intake: `motor_intake`, FORWARD, BRAKE.
- No old turret, launcher servos or old colour sensors are commanded.
- Visible-target forward power **0.25**, turn **tx * 0.0015** capped at **+/-0.4**,
  wheel power capped at **0.45**. Pedro drivetrain cap remains **0.30**.
- Confidence **0.50**, **one valid frame** to adopt a target, **20 seconds** maximum
  run time. Without a gamepad, the preset is **yellow**;
  use the Driver Station phone's **INIT / START / STOP** controls. Optional gamepad
  A during INIT selects colour. Pickup-goal controls do not apply to this mode.
- Driver Station STOP ends the mode; gamepad B is an optional stop that retains
  the active result screen. Normal and exceptional
  exits stop drivetrain, intake and camera. Stale/frozen/malformed camera data
  ends the run. A fresh empty scene permits the bounded initial search; after
  following a ball, loss keeps the robot stopped while waiting for its return.

After a run, the motors, intake and camera stop before the result screen waits
for Driver Station STOP. **Stopped** and the full per-second timeline remain available
after phone STOP as saved telemetry. Hive Ball Search distinguishes a camera fault,
the initial search sweep limit, the run time limit, Driver B and Driver Station STOP. Missing geometry does not
prevent this angle-only mode from running; unverified wheel mapping still does.
The camera message is captured from the final loop, including the frame that
caused a fault. Following does not report any pickup attempts. A blocked start
also keeps its reason visible. This screen
does not restart motion when the camera recovers.

The build labelled **Hive v13 search then chase 2026-10-28** shows a fixed,
scrollable **SAVED RUN** timeline after an automatic finish, B, or phone STOP.
It replaces the generic "Robot is stopped" message and the old rotating result
pages. Each row covers one second starting at START: `s=1` covers 0..1 seconds,
`s=2` covers 1..2, and so on. Exactly 5 seconds gives 5 rows; exactly 10 gives
10. The partial final second, if any, is included and marked `(partial)`.
Time waiting in INIT, hardware cleanup and time spent reading results are excluded.

Rows use simple descriptions such as `No yellow ball detected, rotate right`,
`Yellow ball lost, stop and wait`, and `Yellow ball detected, drive toward it`.
The live State row shows the same actions. One valid frame accepts a ball;
there is no candidate stage or confirmation counter in the default configuration.
Searching names the selected colour; chase actions use the actual tracker target
class (yellow, red or blue), not the first detector row.
The reusable distance mode's pickup actions retain the approached ball's colour
even after it leaves the camera view. Missing colour evidence is explicitly unknown. The colour is saved
with each action, so later selections cannot rewrite earlier seconds. All seconds
are retained, including unchanged actions and the beginning of the run. Several
actions within one second share a row in chronological order. Only consecutive
unchanged samples collapse; a loss followed by another detection stays visible in order.
The earlier `(2x)` grouping is no longer used, because it hid the order of events.
This is command history, not measured physical movement. Intake actions remain
labelled pickup attempts. The exact stop cause is shown above the timeline.
Blocked starts and STOP during INIT say `No run started` rather than inventing
activity. Scroll the phone's telemetry panel to read the whole run; the view
does not rotate while reading and needs no gamepad.

`HiveConfig.CONFIRM_FRAMES=1` accepts the first valid detection immediately, as
requested by the owner. It still requires the selected colour, confidence >=0.50,
valid detector fields and a healthy, fresh pipeline 1 frame. Visible-target
driving then applies without a range check. A returning ball also needs only
one observation. The tracker retains its brief lock, but predictions are
labelled `Red ball lost, stop and wait` and never authorize movement. Camera faults,
the whole-hunt deadline and STOP retain priority. Motor mapping and calibration
are unchanged. These are command checks, not physical motion verification.

The reusable tracker still supports optional multi-frame confirmation through
`requireConfirmation(...)` or a higher `CONFIRM_FRAMES` value. Its candidate hold
and progress diagnostics remain tested for that optional configuration; the
active routine does not enable it. Search sweep accounting excludes paused time.

Pressing INIT for any user OpMode clears the saved display. This is in-memory
retention until INIT or a Robot Controller app/robot restart. Detailed camera,
motor, travel and last-movement evidence remain in the Robot Controller log.
During INIT and the hunt, the four detailed pages below still cycle automatically
every two seconds. Optional D-pad left/right changes the live page immediately;
holding a direction changes it once. Live pages have at most eleven entries;
the finished timeline contains all run seconds and may require scrolling.

| Page | What to read |
| --- | --- |
| SUMMARY | State, exact decision reason, selected real/remembered target and tx/ty degrees, current wheel/intake power, camera freshness and the visible-target stopping rule. Angle-only mode says distance is not used and hides pickup goals. Travel since START stays visible on every page. |
| CAMERA | Actual/expected pipeline, detector type and valid flag, raw timestamp, distinct timestamps, unchanged-frame duration, receipt age, row parsing/rejection counts, selected colour/confidence gate, and single-frame acceptance rule. All values come from the result already read by control; displaying a page does not refresh the camera. |
| DRIVE | Requested body motion and each configured motor's current power, direction, run mode, encoder ticks and tick change. Encoders are sampled at most every 250 ms during control; unavailable readings are labelled. Tick change measures shaft rotation, not floor travel. |
| HISTORY | Last nonzero movement with its reason, corresponding four wheel powers, target that authorized it, and the last four timestamped state/decision events. This short live history is separate from the full finished timeline. |

In this branch, initial SEARCHING commands left +0.45/right -0.45 with intake off.
WAITING after target loss means all outputs zero. CHASING a centred ball commands
0.25 on all wheels. A positive tx increases left-wheel power and decreases
right-wheel power; negative tx does the opposite. Target loss immediately
returns to WAITING without coasting or rotating. Compare the target and wheel
commands with the actual scene. There is no range or 15-degree alignment gate.

On 2026-10-22 the saved run showed `tx=+20.8`, `ty=+17.0`, confidence `0.97`,
and a fresh pipeline-1 frame. The controller requested `forward=0`, `turn=+0.08`,
with LF/RF/LB/RB `+0.08/-0.08/+0.08/-0.08`; the owner observed forward pulses.
The working DECODE TeleOp reference uses left REVERSE/right FORWARD, whereas
Hive had both sides REVERSE. v6 corrects the right pair across hardware init,
controller/wrapper setup and the disabled Pedro factory. v13 preserves that
mapping and all wheel power caps; the enabled sequence is now search -> visible
ball -> forward with steering -> stop on loss. The older distance-mode replay
test checks direction-adjusted wheel commands,
including the old mapping as a negative control, rather than only logical
`getPower()` signs. It does not measure physical movement or minimum turn power.
All four encoders were zero in the saved run despite reported movement; those
counts do not validate distance or rotation. Check encoder connections/configuration
separately. Direct Hive camera chase does not use encoders to steer.

In the reusable distance mode only, an advisory appears if a real target's range fails to decrease by more than
3 cm over 1.5 seconds of forward commands with advancing frames. It can indicate
a wrong target, geometry error or absent/slipping wheel travel; it does not prove
which one. It resets after range progress or an interruption of real-target
forward motion. Slow control loops also produce a hint. These readouts and
warnings do not change motion tuning or stop rules.

The standard Robot Controller log receives entries tagged **HiveDiagnostics**:
one per second, with changed decisions eligible every 250 ms, and a forced final
entry after motor/intake/camera cleanup. Entries include the build, decision,
camera evidence, target, outputs, counts, geometry and retained last movement.
Android/FTC provides the log timestamps and normal rotating log storage; this is
not a separate unlimited recording. Retrieve the Robot Controller log promptly
after a failed run and search for that tag. Runtime exceptions keep their SDK
error display and also write the final diagnostic entry when a snapshot exists.
The finished timeline freezes at the end of control; detailed logs retain the
last camera reading without claiming the camera is still live. `HiveStoppedTelemetry` registers a telemetry
action on SDK12's built-in DefaultOpMode at PreStart, after the SDK's telemetry
reset. This action changes only the display; the original default OpMode and
its motor shutdown/failsafe loop still run. It never calls a camera or motor,
starts a thread, or delays STOP. SDK error displays are not suppressed.
No phone webpage or image forwarding is added.

### Travel distance and its calibration

**Travel since START** uses the four drive encoders, with a new software baseline
at START. It does not reset hardware encoders, change motor modes, use motor power
as a speed measurement, or enable Pinpoint. Forward and sideways translation are
separated using the mecanum wheel pattern; an ideal opposite-side turn cancels
instead of adding fake forward travel. The display retains forward/right encoder
contributions and a sampled path total. Forward then reverse adds to path travel
even when their signed forward contributions cancel. These are body-axis encoder
estimates, not field coordinates. Slip, incorrect wheel mapping and movement that
reverses between 250 ms samples can make the estimate inaccurate.

The wheel diameter/motor gearing or a measured floor scale is not known. Therefore
`RobotCalibration.driveCmPerTick` defaults to `Double.NaN`: the screen explicitly
shows **cm UNCALIBRATED** and reports encoder ticks instead of inventing centimetres.
Missing encoder readings show unknown/incomplete travel, never a complete cm total.
This optional diagnostic calibration does not block the existing autonomous hunt.

To enable centimetres later, measure a controlled straight-only floor movement
and divide its actual distance in cm by the absolute forward encoder contribution
shown for that movement. Set that positive value in `driveCmPerTick`, rebuild and
install. Centimetre values remain labelled **EST** because drive-wheel slip and
mecanum strafe still need physical validation. The count baseline and history reset
each run, and the final travel is frozen after cleanup and included in the standard
**HiveDiagnostics** log after phone STOP. The simplified finished timeline does
not show travel measurements.

The DECODE Pinpoint profile retains mass 16.4 kg, x/y velocity 80.308/59.15,
forward pod Y -7.36 inches, strafe pod X 1.276 inches, `pinpoint`, 4-bar pod
resolution, forward encoder FORWARD and strafe encoder REVERSED. These inherited
values need checking against the current robot before enabling field movement.

## What the counts mean

Visible-target following leaves all pickup counts at zero. The following applies
to the retained distance-based controller, wrappers and disabled Pinpoint mode.

Without an intake sensor, a dwell completing is a **completed pickup attempt**,
not proof that a ball entered. `getPickups()` retains Hive's original API name;
telemetry calls the value completed attempts. `getConfirmedPickups()` reports
sensor-backed events separately; it stays zero with no sensor.

An optional active-low digital beam can be named in `HiveConfig.PICKUP_BEAM_NAME`.
The adapter latches a new clear-to-blocked transition, credits it once, and
does not count a beam already blocked at START as a new pickup. Custom sensors
can implement `PickupConfirmer`; a full-storage signal can implement
`BallWrangler.FullSensor`. No sensor hardware is assumed to exist on this robot.

## Included Hive capabilities

| Capability | API |
| --- | --- |
| All three classes, confidence filtering, nearest target and temporal lock | `BallTracker` |
| Visible-target following, or reusable distance-based search/chase/coast/pickup | `BallChaseController` |
| Scan, cluster field observations, remember balls, plan/travel/turn/chase | `BallChaseFollower` |
| Collect a number of balls, select colours, time budget, optional confirmation | `BallHunt` |
| Count and find nearest/leftmost/rightmost/biggest/best-scored target | `BallWrangler` |
| Grab one/two/up-to/all, approach, align, nudge, back off, intake/reverse | `BallWrangler` |
| Scan left/right, conditional commands, fallbacks, per-step timeout, chaining | `BallWrangler` |
| Camera-only commands; optional custom heading/pose/full sensor | `MecanumWrangler` |
| Field target projection, go to/search at/return to pose via Pedro | `PedroWrangler` |
| Ray projection, area calibration math, pickup pose math | `BallMath` |

Helpers are available through `HiveRobot.controller()`, `.mecanum()` and
`.pedro(follower)`. The factories check the corresponding code calibration.
For example, inside an autonomous OpMode's `runOpMode()`:

```java
try (HiveRobot robot = new HiveRobot(hardwareMap)) {
    robot.startCamera();
    while (opModeInInit()) {
        robot.tracker.update();
        telemetry.addData("Camera", robot.source.getStatus());
        telemetry.update();
        sleep(20);
    }
    if (isStopRequested() || !robot.source.healthy()) return;
    robot.mecanum().yellows().scanRight().grabUpTo(2).within(12).go(this);
}
```

`go()` owns the loop. For `start()/update()` usage, the caller owns the lifecycle
and must stop/abort on STOP or exceptions. With Pedro, update the follower each
cycle too. The supplied `HiveAuto` shows the full INIT, validation and cleanup
sequence. Raw queries return detections, not necessarily the selected locked target;
motor actions apply the configured detection checks (one valid frame by default).
Without a heading sensor, camera-only scan
angles and `backOff` distance are estimates from motor command time.

API compatibility: `then(other)` moves the other wrapper's steps; pickup counts
for those moved steps remain on their original wrapper, as in upstream Hive.
Use one wrapper per robot where possible. The copied upstream `MODULES.md`
documents the full fluent API, but this guide and `HiveConfig` define local defaults.

## Verification and remaining robot tests

```powershell
.\tests\hive\Run-Tests.ps1 -JavaHome 'C:\path\to\jdk-17'
.\gradlew.bat :TeamCode:assembleDebug --console=plain --no-configuration-cache
```

Hive desktop tests use real SDK12/Pedro classes and fake cameras, sensors and
motors. They check parsing, confirmation, stale/frozen data, motor signs and
limits, pickup counts, timeouts, field planning and fluent commands. Upstream
regression tests explicitly use upstream synthetic tuning; integration tests
exercise the actual conservative robot defaults.

These tests do not establish camera accuracy, floor stopping distance, intake
success, field-path clearance or physical direction. The APK and camera files
must still be installed. Test preview first, then raised-wheel directions, then
one slow approach in clear space. Compare detectors on the same recorded
scenes before claiming one detector is better.
