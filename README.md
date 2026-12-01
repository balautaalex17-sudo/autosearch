# Hive Ball Search

Autonomous code for our **FIRST Tech Challenge (FTC) robotics team**, written by Alex, team programmer.

The robot turns in place, looks for a ball of the chosen colour (yellow, red or blue) with a neural-network detector running on a Limelight 3A camera, confirms it, then drives to it on its own. Everything runs on the robot during the autonomous period, with no driver input.

- **Vision:** Limelight 3A neural detector (custom 3-class model: yellow, red and blue balls), confidence and freshness checks on every frame.
- **Localisation:** goBILDA Pinpoint 2-pod odometry. The newest version (branch `alex-main`) projects the detection onto the field floor and drives to that point on odometry alone.
- **Safety:** time budget, wheel power caps, camera and odometry fault stops, B / STOP abort.
- **Diagnostics:** Driver Station pages with a per-second timeline of every run, so a field test can be debugged afterwards.

Related: a [physics simulator of the team's robot](https://github.com/balautaalex17-sudo/ftc-robot-simulator) that runs the team's real Java code on the official DECODE field.

---

FTC SDK 12.0 Robot Controller project. **Autonomous -> Hive -> Hive Ball Search**
is the only enabled TeamCode routine. The old Auto Ball Search implementation,
Python pipelines, tests and setup guides have been removed. Hive Pinpoint Collect
remains in source with `@Disabled`, so it is hidden from the Driver Station.

## Run Hive Ball Search

1. Install the Hive v2 model and labels in Limelight **pipeline 1**, using
   [the camera installation and calibration guide](docs/HIVE_INTEGRATION.md).
2. Build and install the APK separately. Installing the APK does not configure
   the camera.
3. Select **Hive Ball Search**. During INIT, A selects yellow/red/blue and the
   D-pad selects **1..3 collection attempts** (default one).
4. Start with a healthy camera feed. The robot searches clockwise at **0.45**,
   stops for a candidate, confirms it over three frames, approaches at up to **0.25**, and runs
   the intake. The normal hunt budget is **20 seconds**. Camera failure, B or
   Driver Station STOP ends the run. **SAVED RUN** then shows a fixed, scrollable
   timeline of the entire run until the next INIT: one row for each second.
   Exactly 5 seconds gives 5 rows; exactly 10 gives 10. A partial final second
   is included and marked. These are recorded commands, not measured movement.
   Ball actions include the detected colour and confirmation progress, for example
   **Yellow ball candidate 1/3**, **candidate 2/3**, and **confirmed 3/3, drive toward it**.
   Losing a candidate says **count reset 0/3**. Changes stay in order within each
   second, including a reset followed by a new 1/3. Search rows name the requested colour.

A missed candidate frame keeps the wheels and intake stopped for **0.5 seconds
after the last fresh candidate detection**. Three new confirming frames allow
approach; otherwise search resumes when that hold expires. Pauses do not count
toward the estimated search rotation. Camera faults and STOP still halt the run.

Without an intake sensor, a completed attempt does not prove a collected ball.

## Robot configuration and DECODE cross-check

Calibration lives in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hive/robot/RobotCalibration.java`.
Lens-to-floor height is measured at **27.5 cm**. Tilt **25 degrees**, ball centre
height **7.62 cm**, and pickup distance **40.64 cm** are temporary estimates,
labelled as such on the Driver Station. Edit calibration and rebuild to change it.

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
  in the reference command model. The current build is labelled **Hive v10
  candidate counts 2026-10-22** and preserves that direction fix.
- DECODE also operates `carrot`, `stanga` and `dreapta` collection servos.
  Hive runs the intake motor only; it does not reproduce that servo sequence.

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
motor directions and one controlled approach/intake attempt in clear space.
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
