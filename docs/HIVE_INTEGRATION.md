# Hive Vision on this robot

This integration uses Hive Vision v2.0.0's Java library and its SSD-MobileNetV2
detector with FTC SDK **12.0.0** and Pedro **2.1.1**. No SDK downgrade is needed.
The source is pinned in `third_party/hive-vision/UPSTREAM.md`.

## Driver Station modes

| Mode, group Hive | Purpose |
| --- | --- |
| **Hive Ball Search** | Full camera search, confirmed target lock, steering/approach, brief target-loss coast and intake dwell. Uses the owner's requested temporary geometry; no odometry required. |
| **Hive Pinpoint Collect** | Scan and remember ball positions, plan an approach with Pedro, finish with camera tracking and collect. Requires checked Pinpoint tuning and a starting pose. |

`Auto_BALL_SEARCH` continues to use the original `yellow_pollen.py` v2 on camera
pipeline **0**. Both Hive autonomous modes require live camera pipeline **1**.
The separate three-second rotation test has been removed. The Android APK
contains both implementations; installing it does not upload a camera model.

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
3. Select **CPU**, input **300 x 300**, confidence threshold **0.85** initially.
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
| `driveVerified` | **true** | Owner confirmed forward/turn wheel directions physically correct. |
| `cameraPitchDeg` | **25 degrees, ESTIMATED** | Temporary tilt down from horizontal. |
| `ballCenterCm` | **7.62 cm, ESTIMATED** | Temporary floor-to-centre ball height (upstream 3 inches). |
| `pickupDistanceCm` | **40.64 cm, ESTIMATED** | Temporary horizontal lens-to-ball pickup distance (upstream 16 inches). |
| `geometryEstimated` | **true** | INIT/run telemetry labels the three values as temporary estimates. |

The owner requested estimates to enable the full direct camera hunt now. These
are [Hive v2's original starting values](https://raw.githubusercontent.com/hivevisionftc/Hive-Vision/5181638d3856124a09bff3f9c345d8eb21034c2a/ftc_ball_chase_lib/final/HiveConfig.java),
not measurements of this robot or its balls. A wrong tilt or pickup distance can
make the robot stop too far away or drive too close. Replace all three with real
measurements and set `geometryEstimated=false` after checking them. The measured
lens height remains 27.5 cm. Invalid numeric values still block motion; estimates
do not bypass camera health or detection checks. Pinpoint refuses estimated geometry.

For a spherical ball resting on the floor, centre height is half its diameter.
For pickup distance, place the ball directly ahead at the desired intake point
and measure along the floor between the point below the lens and the point
below the ball centre. Measure tilt down from horizontal; enter zero only if
the camera is level. Use the actual Hive target, not an old game element.

The code uses centimetres and degrees and converts lengths to inches once in
`apply()`. With a target centred horizontally, distance is
`(lens height - ball centre height) / tan(tilt - vertical angle)`.
A camera ray that cannot reach the ball's height is rejected. The Limelight
still needs to be connected with the model installed in pipeline 1.

For Pinpoint mode, the same file also contains camera forward/left offsets,
starting field X/Y **inches**, heading **degrees counterclockwise**, and the
Pinpoint tuning check. These are not needed for direct Hive Ball Search.
Update the code pose if the robot starts elsewhere. Field bounds are 6..138
inches; paths are not obstacle-aware.

## Robot mapping and first-test limits

- Motors: `leftfront`, `rightfront`, `leftrear`, `rightrear`, all **REVERSE**, BRAKE,
  RUN_WITHOUT_ENCODER. This follows the later AutoSearch motor correction.
- Limelight: `limelight`. Intake: `motor_intake`, FORWARD, BRAKE.
- No old turret, launcher servos or old colour sensors are commanded.
- Direct forward power maximum **0.25**, search turn **0.45**, final approach turn
  maximum **0.25**, wheel power capped at **0.45**. Pedro drivetrain cap is **0.30**.
- Confidence **0.85**, **3 distinct frames** to adopt a target, **20 seconds** maximum
  hunt time. A during INIT selects colour; D-pad chooses **1..3 completed attempts**.
- B during a run or Driver Station STOP ends the mode. Normal and exceptional
  exits stop drivetrain, intake and camera. Stale/frozen/malformed camera data
  ends the hunt; a fresh empty scene permits searching.

After a run, the motors, intake and camera stop before the result screen waits
for Driver Station STOP. Read **Stopped** and **Camera at stop** before pressing
STOP. Hive Ball Search distinguishes a camera fault, invalid geometry, the hunt
time limit, an exhausted search sweep and the completed pickup-attempt goal.
The camera message is captured from the final loop, including the frame that
caused a fault. Without an intake sensor, a completed attempt is still not a
confirmed pickup. A blocked start also keeps its reason visible. This screen
does not restart motion when the camera recovers.

The DECODE Pinpoint profile retains mass 16.4 kg, x/y velocity 80.308/59.15,
forward pod Y -7.36 inches, strafe pod X 1.276 inches, `pinpoint`, 4-bar pod
resolution, forward encoder FORWARD and strafe encoder REVERSED. These inherited
values need checking against the current robot before enabling field movement.

## What the counts mean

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
| Search/chase/coast/intake/pickup with no odometry | `BallChaseController` |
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
sequence. Raw queries return candidates, not necessarily confirmed targets;
motor actions wait for confirmation. Without a heading sensor, camera-only scan
angles and `backOff` distance are estimates from motor command time.

API compatibility: `then(other)` moves the other wrapper's steps; pickup counts
for those moved steps remain on their original wrapper, as in upstream Hive.
Use one wrapper per robot where possible. The copied upstream `MODULES.md`
documents the full fluent API, but this guide and `HiveConfig` define local defaults.

## Verification and remaining robot tests

```powershell
.\tests\hive\Run-Tests.ps1 -JavaHome 'C:\path\to\jdk-17'
.\tests\ball-search\Run-Tests.ps1 -JavaHome 'C:\path\to\jdk-17'
python -m unittest discover -s tests/ball-search -p 'test_*.py'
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
one slow approach in clear space. Compare Python and Hive on the same recorded
scenes before claiming one detector is better.
