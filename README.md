# Hive Ball Search

FTC SDK 12.0 Robot Controller project. **Autonomous -> Hive -> Hive Ball Search**
is the only enabled TeamCode routine. The old Auto Ball Search implementation,
Python pipelines, tests and setup guides have been removed. Hive Pinpoint Collect
remains in source with `@Disabled`, so it is hidden from the Driver Station.

Branch **`alex-main`** combines Hive ball selection with the driving
rule from the Downloads `AutoTest.java`. It first searches by rotating clockwise,
then follows a currently visible selected ball. It stops when that detection is
lost and resumes when it returns.
There is **no distance-based arrival stop**: a ball that remains visible keeps
authorizing forward motion. Intake stays off; this mode does not collect or count pickups.

## Run Hive Ball Search

1. Install the Hive v2 model and labels in Limelight **pipeline 1**, using
   [the camera installation and calibration guide](docs/HIVE_INTEGRATION.md).
2. Build and install the APK separately. Installing the APK does not configure
   the camera.
3. Select **Hive Ball Search**. During INIT, A selects yellow/red/blue (default yellow).
4. Start with a healthy camera feed. Before the first accepted ball, the robot
   searches clockwise: left wheels **+0.45**, right wheels **-0.45**.
   The **first valid camera frame** starts following: forward
   power **0.25**, turn **tx * 0.0015** clamped to **+/-0.4**, left wheels
   **forward + turn**, right wheels **forward - turn**. The shared wheel cap is
   **0.45**. There is no turn-in-place alignment gate or distance-based slowing.
   An empty initial search ends at the existing estimated 360-degree sweep
   budget, about 4 seconds of commanded turning. This is not measured rotation.
   The normal whole-run budget is **20 seconds**. Camera failure, B or
   Driver Station STOP ends the run. **SAVED RUN** then shows a fixed, scrollable
   timeline of the entire run until the next INIT: one row for each second.
   Exactly 5 seconds gives 5 rows; exactly 10 gives 10. A partial final second
   is included and marked. These are recorded commands, not measured movement.
   Ball actions include the detected colour, for example **Yellow ball detected,
   drive toward it**. Loss is labelled **Yellow ball lost, stop and wait**.
   Changes stay in order within each second. Search rows name the requested
   colour. There is no candidate stage or frame counter.

One detection must still match the selected colour, meet **0.50 confidence** and
come from a healthy, fresh pipeline 1 frame. The tracker then uses its existing
brief target lock, but **predicted positions never authorize motion** in this
mode. After following a ball, the first missing/rejected frame zeroes the motors,
including at close range, without restarting search. Healthy target loss allows
reacquisition; a camera fault ends the run
and requires a new INIT/START. Motor directions and stored calibration are unchanged.

The reusable distance-based controller and disabled Pinpoint planner retain
their original pickup behavior. HiveRobot explicitly selects visible-target
following for this branch's enabled OpMode.

## Robot configuration and DECODE cross-check

Calibration lives in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hive/robot/RobotCalibration.java`.
Lens-to-floor height is measured at **27.5 cm**. Tilt **25 degrees**, ball centre
height **7.62 cm**, and pickup distance **40.64 cm** are temporary estimates.
Edit calibration and rebuild to change it.
These distances do not gate or stop visible-target following. They still apply
to the reusable distance-based helpers and disabled Pinpoint mode.

Checked against the owner's working local `../DECODE/DECODE/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TeleOp`
and `pedroPathing/Constants.java` on 2026-10-22:

- Drive names match: `leftfront`, `rightfront`, `leftrear`, `rightrear`.
- Intake matches `IntakeV3Hardware`: `motor_intake`, FORWARD direction, BRAKE.
- The retained Pedro factory matches DECODE's tuning and Pinpoint offsets
  (-7.36 / 1.276 inches), pod type, encoder directions and `pinpoint` name.
  Its power cap is reduced from 1.0 to 0.3. This field mode is disabled.
- Hive uses **left REVERSE, right FORWARD**, matching the working DECODE TeleOp.
  The previous all-REVERSE setup inverted the right pair relative to that
  reference. With the photographed turn command, this produced forward effort
  in the reference command model. The current build is labelled **Hive v13
  search then chase 2026-10-28** and preserves that direction fix.
- DECODE also operates `carrot`, `stanga` and `dreapta` collection servos.
  This branch leaves the intake off and does not reproduce that servo sequence.

This is a source comparison, not proof of physical collection. The separate
DECODE checkout and old archive copies are not inputs to this project's build.

## Build and verification

Use JDK 17 and Android SDK platform 35. Configure the SDK through Android Studio
or an untracked `local.properties` file.

```powershell
.\tests\hive\Run-Tests.ps1
.\gradlew.bat :TeamCode:assembleDebug --console=plain --no-configuration-cache
```

The test runner defaults to Android Studio's bundled JDK; pass `-JavaHome` if
needed. It uses cached FTC12/Pedro dependencies, Android SDK 35 and disposable
camera/motor fixtures, with no robot connection. On a fresh checkout, build
first to populate the dependency cache.

APK: `TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`.

After installation, confirm that only **Hive Ball Search** appears among this
project's TeamCode routines. Check the live pipeline 1 feed, raised-wheel
motor directions, left/right steering, stop on target loss and resume on a fresh
detection in clear space. A visible ball inside the former pickup distance must
still command forward movement; use STOP to end the test.
Desktop tests cannot verify camera accuracy or physical pickup.

## Project layout

- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hive/`: Hive detection,
  tracking, search, collection and reusable helpers.
- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Hardware/DrivetrainHardware.java`:
  shared drivetrain used by Hive.
- `vision/hive-v2/`: pinned camera model downloader.
- `tests/hive/`: Hive desktop behavior and safety checks.
- `docs/HIVE_INTEGRATION.md`: camera installation, calibration and API guide.
- `FtcRobotController/`, `gradle/`: application and build tooling.

Build outputs, APKs, caches and local settings are excluded from Git. The supplied
FTC debug keystore is for development. Maintenance rules are in `AGENTS.md`.

Source copyright notices are retained in [SOURCE_NOTICES.txt](doc/legal/SOURCE_NOTICES.txt).
