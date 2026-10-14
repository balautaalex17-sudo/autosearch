# Hive Vision on this robot

This integration uses Hive Vision v2.0.0's Java library and its SSD-MobileNetV2
detector with FTC SDK **12.0.0** and Pedro **2.1.1**. No SDK downgrade is needed.
The source is pinned in `third_party/hive-vision/UPSTREAM.md`.

## Driver Station modes

| Mode, group Hive | Purpose |
| --- | --- |
| **Hive Vision Setup** | Live detections and saved calibration. Never obtains or powers a motor. |
| **Hive Ball Search** | Camera search, confirmed target lock, slow approach, brief target-loss coast and intake dwell. No odometry required. |
| **Hive Pinpoint Collect** | Scan and remember ball positions, plan an approach with Pedro, finish with camera tracking and collect. Requires checked Pinpoint tuning and a starting pose. |

`Auto_BALL_SEARCH` continues to use the original `yellow_pollen.py` v2 on camera
pipeline **0**. The Hive modes select camera pipeline **1**. The Android APK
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
5. Save the pipeline. In `Hive Vision Setup`, check that the correct class and angles appear.

Class order is `0 yellow_pollen`, `1 red_nectar`, `2 blue_nectar`. The release is
not trained to identify the old DECODE purple/green balls as these three classes.
The green ball visible in the robot photo is not a Hive target class.

The adapter requires numeric fields, the expected class name and ID, pipeline 1,
an advancing timestamp, and receipt age 0..200 ms. It supports both `pTYPE` and
SDK12's `pipelineType` field names. Camera label matching does not verify the
model weights installed on the camera; upload the verified files above.

Upstream installation details and training provenance:
https://github.com/hivevisionftc/Hive-Vision/releases/tag/v2.0.0

## Calibration with the photo estimate

The starting lens height is **24 cm**, estimated from the user's 2026-10-14 robot
photo, with approximately **+/-5 cm uncertainty**. It is explicitly displayed as
an estimate. Camera tilt starts at **0 degrees**, a provisional level-mount
assumption. These are not measurements or camera calibration results.

The setup screen uses centimetres and degrees; Hive and Pedro internally use
inches and radians where indicated. Values are saved on this Robot Controller
and survive restarting the OpMode or installing an update with app data retained.

- D-pad **up/down**: select a field.
- D-pad **left/right**: change it by 1; hold **LB** for 0.1 steps. For yes/no fields, toggle.
- **A**: save all fields.
- **B**: cycle preview between yellow, red and blue.
- **X**: with a confirmed ball at the intake and valid geometry, capture its
  estimated floor distance as the pickup distance. Press A to save it.

For a direct driving test, enter the actual **ball centre height** and
**camera-to-ball floor distance at pickup**, check the provisional tilt, and
mark the **wheel directions checked** field after a wheels-raised test. Height
can remain the photo estimate, as requested. Unset ball size/pickup distance
keeps automatic motion blocked and the setup screen gives the exact reason.
Measure ball centre height for the selected game element, not the old green ball.

Distance is `(lens height - ball centre height) / tan(tilt - vertical angle)`.
An angle above the horizon cannot give a valid floor distance. If a level mount
loses the ball well before the intake, adjust the mount or the approach design;
do not compensate by increasing the blind coast time. X cannot capture a ball
that the camera cannot see.

For Pinpoint mode, also enter camera forward/left offsets from drivetrain centre,
starting field X/Y **inches**, heading **degrees counterclockwise**, and mark
Pinpoint tuning checked. Re-enter the start pose if the robot starts elsewhere.
The current template field bounds are 6..138 inches; paths are not obstacle-aware.

## Robot mapping and first-test limits

- Motors: `leftfront`, `rightfront`, `leftrear`, `rightrear`, all **REVERSE**, BRAKE,
  RUN_WITHOUT_ENCODER. This follows the later AutoSearch motor correction.
- Limelight: `limelight`. Intake: `motor_intake`, FORWARD, BRAKE.
- No old turret, launcher servos or old colour sensors are commanded.
- Direct forward power maximum **0.15**, search turn **0.20**, final approach turn
  maximum **0.25**, wheel power capped at **0.30**. Pedro drivetrain cap is **0.30**.
- Confidence **0.85**, **3 distinct frames** to adopt a target, **20 seconds** maximum
  hunt time. A during INIT selects colour; D-pad chooses **1..3 completed attempts**.
- B during a run or Driver Station STOP ends the mode. Normal and exceptional
  exits stop drivetrain, intake and camera. Stale/frozen/malformed camera data
  ends the hunt; a fresh empty scene permits searching.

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
`.pedro(follower)`. The factories check the corresponding saved calibration.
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
