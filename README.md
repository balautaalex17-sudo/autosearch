# FTC AutoSearch

FTC SDK 12.0 Android Robot Controller project with autonomous Limelight target search and yellow BIOBUZZ pollen detection.

## Hive Vision integration

The **Hive** Driver Station group adds **Hive Ball Search** and
**Hive Pinpoint Collect**. These use the Hive v2 neural detector in Limelight
pipeline **1**, with tracking, distance estimates, intake control, optional
sensor confirmation and DECODE/Pedro field planning. The starting lens height
is the measured **27.5 cm from lens to floor**. Measurements are edited in
`hive/robot/RobotCalibration.java`, then included in a rebuilt APK. Wheel
directions are confirmed. At the owner's request, the three unknown measurements
use temporary Hive starting values: **25 degrees tilt**, **7.62 cm ball centre**,
and **40.64 cm pickup distance**. They are labelled **estimated** on the Driver
Station and need physical tuning. There is no setup program or saved-settings override.

Select **Autonomous -> Hive Ball Search** for the full camera search and intake
sequence. With fresh Limelight neural detector frames from pipeline **1**, it
searches clockwise at **0.45**, confirms a ball over three camera frames,
steers and approaches at up to **0.25**, and runs the intake for collection.
During INIT, A selects yellow/red/blue and D-pad chooses **1..3 attempts**
(default one). The normal hunt budget is **20 seconds**, with a bounded search
sweep. Camera failure, B or Driver Station STOP ends the run. Without an intake
sensor, completion is an attempt, not proof that a ball entered. The separate
three-second movement test has been removed.

Start with [the Hive installation and calibration guide](docs/HIVE_INTEGRATION.md).
It includes the verified model downloader, all included APIs and test commands.
The original Python search below uses pipeline **0**.

## Active autonomous behavior

Select **Autonomous -> Auto_BALL_SEARCH** on the Driver Station.

- With a usable target: drive forward at power `0.25`, steering with `tx * 0.0015`, clamped to `-0.4..0.4`.
- Without a usable target: search clockwise, commanding both left motors `+0.45` and both right motors `-0.45`.
- Both right motors use `REVERSE`, matching the left motors and this robot's reported mounting.
- A usable result requires pipeline 0, a valid target, receipt age `0..200 ms`, finite angles and a confirmed version 2 packet from `yellow_pollen.py`. Older detector packets are rejected.
- Normal exit stops the motors and Limelight.

There is no automatic distance/area stop in the active autonomous OpMode. Verify wheel directions with the wheels raised before driving. Local tests do not prove physical movement or camera detection accuracy.

## Camera installation

The Android APK and Limelight Python pipeline are installed separately. Building or installing the APK does not configure the camera.

- Required active detector: [`vision/yellow_pollen.py`](vision/yellow_pollen.py). Install it as Python/SnapScript in **pipeline 0**, following [`vision/YELLOW_POLLEN.md`](vision/YELLOW_POLLEN.md). The Driver Station identifies this integration as `yellow_pollen.py v2`.
- Earlier detector, retained for reference: [`vision/pollen_pipeline.py`](vision/pollen_pipeline.py), documented in [`vision/POLLEN_SETUP.md`](vision/POLLEN_SETUP.md). Its version 1 packets cannot trigger approach in this APK.

The fresh detector has local pixel-test coverage; its documentation records that it has not yet been uploaded to the camera. Field tuning and validation remain necessary.

## Build

Open the project in Android Studio. Install Android SDK platform 35 and use JDK 17. Set your local Android SDK path through Android Studio or an untracked `local.properties` file.

```powershell
.\gradlew.bat :TeamCode:assembleDebug --console=plain --no-configuration-cache
```

APK output: `TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`.

## Tests

```powershell
python -m unittest discover -s tests/ball-search -p 'test_*.py'
.\tests\ball-search\Run-Tests.ps1 -PythonExe 'C:\path\to\python.exe'
```

Python tests require NumPy and OpenCV. Java/reference tests currently depend on the original FTC12 reference files at the Windows paths configured in `Check-Ftc12Reference.ps1` and `Run-Tests.ps1`, the local FTC12 Gradle cache and Android SDK. Those external reference files are not included here. Pass `-JavaHome` to the Java runner if your JDK is installed elsewhere.

## Project layout

- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/Auto_BALL_SEARCH.java`: active autonomous control.
- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Hardware/`: drivetrain, Limelight wrapper and pollen evidence validation.
- `vision/`: Limelight Python detectors, setup guides and local verification records.
- `tests/ball-search/`: local behavior and image-processing tests.
- `FtcRobotController/`, `gradle/`, Gradle scripts: Android application and build tooling.

Older webcam/LB assistance classes remain as historical source. [`BALL_SEARCH_SETUP.md`](BALL_SEARCH_SETUP.md) and [`BALL_SEARCH_REVIEW.md`](BALL_SEARCH_REVIEW.md) describe that older prototype, not the active autonomous flow. Project maintenance rules are in [`AGENTS.md`](AGENTS.md).

Build output, APKs, caches and local settings are excluded from Git. The supplied FTC debug keystore is retained because the Android build uses it; do not use it as a production signing key.
