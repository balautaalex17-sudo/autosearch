# Hive Vision on this robot

This integration uses Hive Vision v2.0.0's Java library and its SSD-MobileNetV2
detector with FTC SDK **12.0.0** and Pedro **2.1.1**. No SDK downgrade is needed.
The source is pinned in `third_party/hive-vision/UPSTREAM.md`.

## Driver Station modes

| Mode, group Hive | Purpose |
| --- | --- |
| **Hive Ball Search** | On `alex-main`: one-frame acquisition, relative coordinate approach using Pinpoint, bounded prediction during gaps, estimated standoff stop; intake off. |
| **Hive Pinpoint Collect (disabled)** | Scan and remember ball positions, plan an approach with Pedro, finish with camera tracking and collect. Requires checked Pinpoint tuning and a starting pose. |

Hive Ball Search is the only enabled TeamCode routine. Hive Pinpoint Collect
is marked `@Disabled` and is hidden from the Driver Station. The old Auto Ball
Search and its Python pipeline integration have been removed. Hive requires
live camera pipeline **1**. Installing the APK does not upload a camera model.

## Coordinate driving on this branch

`HiveRobot.controller()` enables `setCoordinateTracking(...)`. INIT resets the
configured `pinpoint` device once, using DECODE's pod offsets, pod type and
encoder directions. Keep the robot stationary during calibration. A missing,
calibrating or faulty Pinpoint blocks START; invalid, stale, discontinuous or
faulty odometry during the run stops all motion. The relative origin needs no
absolute field starting pose. This does not enable the disabled Pedro collector.

One selected-colour detection at confidence >=0.85 is enough. `BallMath` projects
the camera ray onto the estimated ball-centre-height plane; `CoordinateTarget`
stores that location in Pinpoint coordinates. New observations match the same
colour within 12 inches of the world target, rather than within a stale image
angle. Reject rays that cannot meet that plane and targets beyond 120 inches.
Camera forward/left offsets rotate with the robot. Pinpoint changes the relative
range and bearing even when the image is temporarily empty.

Before acquisition, healthy empty frames permit the existing clockwise search:
left +0.45, right -0.45, capped by an estimated 360-degree sweep of command time
(about four seconds, not measured rotation). Once acquired, approach uses:

- Forward only when the clockwise target bearing is inside 15 degrees.
- Forward power `clip((rangeIn - 16) * 0.03, 0, 0.25)`.
- Turn `clip(bearingDeg * 0.0015, -0.4, 0.4)`, with minimum 0.08 outside
  5 degrees and zero turn inside that tolerance.
- Zero wheel power within the estimated **16-inch / 40.64cm robot-centre standoff**.
- Shared wheel cap 0.45; intake remains off and pickup counts remain zero.

During a healthy gap, both forward and turn requests are capped at 0.10.
Prediction expires after **250ms OR 3 inches / 7.62cm of travel since the last
accepted real observation**, whichever happens first. This is the blind-travel
limit, not the total approach distance. Repeated reads of the same image cannot
renew the target or move its world coordinate along with the robot. A new
matching observation corrects the estimate and refreshes its age/travel limit.
After expiry, stop and wait for real reacquisition without restarting search.

Camera faults, Pinpoint faults, the 20-second whole-run limit, B and Driver
Station STOP still stop the run. A fault cannot automatically restart it.
This model assumes a briefly stationary ball and camera mounting facing forward.
Geometry, camera latency and unverified odometry can still make its coordinates
inaccurate. Estimates are explicitly labelled in telemetry.

Plain `BallChaseController` construction retains the original distance/pickup
behavior and three-frame tracker default. Its optional angle-only following
mode is also retained. The enabled OpMode explicitly selects one-frame coordinate
tracking; disabled absolute-field collection retains its measured-calibration gate.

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
3. Select **CPU**, input **300 x 300**, confidence threshold **0.85**, matching the robot code.
   The camera was unreachable during the detection-settings restoration on
   2026-10-28; its last verified setting was 0.50. The Java code rejects
   detections below 0.85 even if the camera still sends them. Set and verify the
   camera threshold separately when it is connected.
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

Edit `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hive/robot/RobotCalibration.java`,
rebuild and install. There is no separate setup OpMode or saved-preference override.

| Field | Current value | Evidence |
| --- | --- | --- |
| `cameraHeightCm` | 27.5cm | User measured lens centre to floor. |
| `driveVerified` | true | Owner-confirmed DECODE TeleOp mapping: left REVERSE, right FORWARD. |
| `cameraPitchDeg` | 25 degrees down | ESTIMATE authorized by owner. |
| `ballCenterCm` | 7.62cm | ESTIMATE of floor-to-ball-centre height. |
| `cameraForwardCm`, `cameraLeftCm` | 0 / 0cm | ESTIMATE: lens at robot centre. |
| `geometryEstimated`, `cameraOffsetsEstimated` | true | Never describe these settings as measured. |
| `pinpointVerified` | false | Device READY is not physical calibration verification. |
| `pickupDistanceCm` | 40.64cm | Retained estimate for reusable pickup helpers. |

The active approach's robot-centre standoff is separately configured in
`HiveConfig.COORD_STOP_RANGE_IN` (16 inches). The owner explicitly authorized
estimates for relative coordinate approach on 2026-10-28. Invalid numeric
geometry still blocks it; it does not require a measured absolute field pose.
The disabled field collector still requires measured geometry and offsets,
verified Pinpoint, and starting X/Y in inches plus counterclockwise heading.

For a ball resting on the floor, centre height is half its diameter. Measure
camera tilt down from horizontal and camera offsets forward/left from the
odometry robot centre. `apply()` converts centimetres to inches once. With a
horizontally centred ball, range is `(lens height - ball height) / tan(tilt - ty)`.
Wrong tilt or ball height causes a wrong range even when Pinpoint works perfectly.
The camera must face forward; no estimated camera yaw correction is introduced.

Pinpoint settings match DECODE: forward pod Y -7.36 inches, strafe pod X 1.276
inches, 4-bar pod resolution, forward encoder FORWARD and strafe encoder REVERSED.
These are inherited settings, not newly measured calibration. Check forward,
left and rotation readings against the robot before trusting predicted motion.

## Robot mapping and first-test limits

- Motors: `leftfront`/`leftrear` REVERSE, `rightfront`/`rightrear` FORWARD;
  BRAKE and RUN_WITHOUT_ENCODER. The DECODE reference project is unchanged.
- Camera: `limelight`, pipeline 1. Odometry: `pinpoint`. Intake: `motor_intake`,
  FORWARD/BRAKE, held at zero. No DECODE collection servo sequence is added.
- One accepted frame at >=0.85 confidence, selected colour yellow by default.
  Optional A in INIT changes colour. Phone INIT/START/STOP works without a gamepad.
- Forward <=0.25, wheel cap 0.45, 20-second deadline. Blind prediction is <=250ms
  and <=3 inches, with forward/turn requests <=0.10, then hold for reacquisition.
- Stale/frozen/malformed camera data or odometry faults stop the run. B and STOP
  work during search, approach, prediction and waiting. All exits zero outputs.

After installing, verify the live detector and Pinpoint directions, then test
one approach in clear space. A short occlusion should produce slow prediction;
a longer occlusion should stop. Check actual stopping distance against the
estimated standoff and correct the geometry from measurements as available.

**Hive v15 coordinate search 2026-10-28** retains the scrollable SAVED RUN
per-second timeline after finish, B or phone STOP. Each row includes changes in
order, such as `Yellow ball detected in one frame, drive toward estimated position`,
`Yellow ball lost briefly, estimate retained`, then an expired-estimate or
stopping-distance hold. These are commanded actions, not proof of floor motion.
The target colour comes from the coordinate lock, not the first detector row.

The active mode uses `requireConfirmation(1)`. `HiveConfig.CONFIRM_FRAMES=3`
remains the reusable library default; its candidate holds remain unchanged.
A blocked START and STOP in INIT say `No run started`. The timeline excludes
INIT, cleanup and time spent reading the result. The last partial second is
marked, and all run seconds remain available by scrolling.

Pressing INIT clears the saved display. Detailed camera, motor, travel and
last-movement evidence remain in the Robot Controller log. During INIT and the
hunt, four pages cycle every two seconds; optional D-pad changes the live page.
They fit eleven entries, while the finished timeline may require scrolling.

| Page | What to read |
| --- | --- |
| SUMMARY | Decision, estimated X/Y, relative range/bearing, age, SEEN/PREDICTED label, wheel powers, camera health and estimated geometry. |
| CAMERA | Pipeline, type, valid flag, timestamps, age, parsing counts, class/confidence gate and one-frame rule. |
| DRIVE | Body request; motor power, direction, mode and encoder ticks. Ticks are not measured floor travel. |
| HISTORY | Last nonzero movement, its wheel powers and target, and recent decisions. |

The earlier photographed off-axis turn replay remains in the regression suite.
It checks direction-adjusted commands against the owner's working DECODE
left-REVERSE/right-FORWARD mapping. It does not prove physical wheel motion.
Active coordinate steering uses Pinpoint position/heading; drive-wheel encoder
travel shown on screen is a separate diagnostic.

Only the reusable distance mode retains the advisory for range not falling
3cm over 1.5 seconds. That advisory does not modify motor commands.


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

Coordinate approach leaves all pickup counts at zero. The following applies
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
| Coordinate approach, angle-only following, or reusable distance/pickup | `BallChaseController` |
| Relative world target and odometry adapter | `CoordinateTarget`, `RobotPoseSource`, `PinpointPoseSource` |
| Scan, cluster field observations, remember balls, plan/travel/turn/chase | `BallChaseFollower` |
| Collect a number of balls, select colours, time budget, optional confirmation | `BallHunt` |
| Count and find nearest/leftmost/rightmost/biggest/best-scored target | `BallWrangler` |
| Grab one/two/up-to/all, approach, align, nudge, back off, intake/reverse | `BallWrangler` |
| Scan left/right, conditional commands, fallbacks, per-step timeout, chaining | `BallWrangler` |
| Camera-only commands; optional custom heading/pose/full sensor | `MecanumWrangler` |
| Field target projection, go to/search at/return to pose via Pedro | `PedroWrangler` |
| Ray projection, area calibration math, pickup pose math | `BallMath` |

Helpers are available through `HiveRobot.controller()`, `.mecanum()` and
`.pedro(follower)`. The factories check the corresponding code calibration. Call `initCoordinateTracking(hardwareMap)` once during INIT before using `.controller()`; the supplied HiveAuto shows that lifecycle.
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
motor actions apply the configured detection checks (three distinct frames by default).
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

Hive desktop tests use real SDK12/Pedro classes and fake cameras, Pinpoint, sensors and
motors. They check parsing, confirmation, stale/frozen data, motor signs and
limits, one-frame coordinates, motion compensation, duplicate frames, prediction expiry, odometry faults, pickup counts, timeouts, field planning and fluent commands. Upstream
regression tests explicitly use upstream synthetic tuning; integration tests
exercise the actual conservative robot defaults.

These tests do not establish camera accuracy, floor stopping distance, intake
success, field-path clearance or physical direction. The APK and camera files
must still be installed. Test preview first, then raised-wheel directions, then
one slow approach in clear space. Compare detectors on the same recorded
scenes before claiming one detector is better.
