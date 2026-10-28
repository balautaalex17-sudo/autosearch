# Hive Ball Search

FTC SDK 12.0 Robot Controller project. **Autonomous -> Hive -> Hive Ball Search**
is the only enabled TeamCode routine. The old Auto Ball Search implementation,
Python pipelines, tests and setup guides have been removed. Hive Pinpoint Collect
remains in source with `@Disabled`, so it is hidden from the Driver Station.

Branch **`alex-main`** searches clockwise, accepts a selected ball from **one
valid frame at 85% confidence**, then approaches its estimated position.
Pinpoint tracks robot motion so brief camera gaps do not immediately lose the
target. The robot slows and stops near the estimated ball. Intake stays off;
this mode does not collect or count pickups.

## Run Hive Ball Search

1. Install the Hive v2 model and labels in Limelight **pipeline 1**, using
   [the camera installation and calibration guide](docs/HIVE_INTEGRATION.md).
2. Build and install the APK separately. Installing the APK does not configure
   the camera.
3. Configure the DECODE odometry device as **`pinpoint`**. Select **Hive Ball Search**.
   Keep the robot still during INIT while Pinpoint resets/calibrates and wait for READY.
   A selects yellow/red/blue (default yellow).
4. Start with a healthy camera feed and READY Pinpoint. Before the first accepted ball, the robot
   searches clockwise: left wheels **+0.45**, right wheels **-0.45**.
   One frame accepts a valid coordinate target. It turns toward that position,
   drives when the bearing is within **15 degrees**, and uses forward power up
   to **0.25**, slowing to zero at an estimated **16 inches / 40.64cm from robot centre**.
   Turning uses clockwise bearing * 0.0015, a 0.08 minimum outside 5 degrees,
   and a 0.4 maximum. The shared wheel cap remains **0.45**.
   An empty initial search ends at the existing estimated 360-degree sweep
   budget, about 4 seconds of commanded turning. This is not measured rotation.
   The normal whole-run budget is **20 seconds**. Camera failure, B or
   Driver Station STOP ends the run. **SAVED RUN** then shows a fixed, scrollable
   timeline of the entire run until the next INIT: one row for each second.
   Exactly 5 seconds gives 5 rows; exactly 10 gives 10. A partial final second
   is included and marked. These are recorded commands, not measured movement.
   Actions name the colour and distinguish real observations, temporary
   predictions, expired estimates and the estimated stopping distance.

During a healthy camera gap, the robot can continue toward the remembered
coordinate with forward/turn requests capped at **0.10**, for at most **250ms
or 3 inches / 7.62cm of travel since the last real observation**, whichever comes
first. These limits apply to blind travel, not the whole approach. New accepted
observations refresh them; re-reading the same image does not. After expiry it
stops and waits without restarting search. Camera or Pinpoint faults end the
run and require a new INIT/START. Projection rejects above-horizon rays and
targets farther than 120 inches; the same-colour world-position match gate is 12 inches.

The reusable distance-based controller and disabled Pinpoint planner retain
their original pickup behavior and three-frame default. HiveRobot explicitly
selects one-frame coordinate tracking for this branch's enabled OpMode.

## Robot configuration and DECODE cross-check

Calibration lives in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hive/robot/RobotCalibration.java`.
Lens-to-floor height is measured at **27.5 cm**. Tilt **25 degrees**, ball centre
height **7.62 cm**, and camera forward/left offsets **0 / 0 cm** are estimates.
The coordinate standoff is set in `HiveConfig.COORD_STOP_RANGE_IN` (16 inches).
The reusable pickup helper retains its estimated 40.64cm pickup distance.
Edit calibration and rebuild to change it.
The owner authorized estimates for this relative approach. Pinpoint calibration
has not been physically verified, and `pinpointVerified` remains false.
The disabled absolute-field collector still requires measured calibration and a starting pose.

Checked against the owner's working local `../DECODE/DECODE/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TeleOp`
and `pedroPathing/Constants.java` on 2026-10-22:

- Drive names match: `leftfront`, `rightfront`, `leftrear`, `rightrear`.
- Intake matches `IntakeV3Hardware`: `motor_intake`, FORWARD direction, BRAKE.
- The retained Pedro factory matches DECODE's tuning and Pinpoint offsets
  (-7.36 / 1.276 inches), pod type, encoder directions and `pinpoint` name.
  Its power cap is reduced from 1.0 to 0.3. This field mode is disabled.
- Hive uses **left REVERSE, right FORWARD**, matching the working DECODE TeleOp.
  The current build is labelled **Hive v15 coordinate search 2026-10-28**.
- Active coordinate tracking uses the same DECODE Pinpoint pod offsets,
  resolution and encoder directions, without enabling the Pedro path planner.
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
camera/Pinpoint/motor fixtures, with no robot connection. On a fresh checkout, build
first to populate the dependency cache.

APK: `TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`.

After installation, confirm that only **Hive Ball Search** appears among this
project's TeamCode routines. Check the live pipeline 1 feed, raised-wheel
motor directions and Pinpoint forward/left/rotation signs, then a slow approach
in clear space. Briefly hide the ball and verify slow prediction followed by a
stop on a prolonged loss; confirm it stops near the estimated standoff.
Desktop tests cannot verify camera accuracy, physical stopping distance or pickup.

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
