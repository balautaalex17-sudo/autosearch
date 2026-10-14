# FTC AutoSearch

FTC SDK 12.0 robot project with Limelight ball detection and autonomous collection.

## Modes

| Driver Station mode | Camera pipeline | Behavior |
| --- | --- | --- |
| Auto_BALL_SEARCH | 0, Python | Search clockwise and follow confirmed yellow pollen. Stop manually. |
| Hive Vision Setup | 1, Neural Detector | Preview detections and save calibration. Motors stay off. |
| Hive Ball Search | 1, Neural Detector | Track a selected ball, approach slowly and run the intake. |
| Hive Pinpoint Collect | 1, Neural Detector | Remember ball positions and approach using Pedro and Pinpoint. |

Camera files and the Android APK must be installed separately.

- [Hive installation and calibration](docs/HIVE_INTEGRATION.md)
- [Python detector installation](vision/YELLOW_POLLEN.md)
- [Auto_BALL_SEARCH setup](BALL_SEARCH_SETUP.md)

The Hive model detects yellow pollen, red nectar and blue nectar. It does not
detect the old DECODE green/purple balls. The default lens height is an estimated
24 cm. Enter the remaining measurements and check wheel directions before driving.

## Build

Open in Android Studio with JDK 17 and Android SDK platform 35.

```powershell
.\gradlew.bat :TeamCode:assembleDebug --console=plain --no-configuration-cache
```

APK: `TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`.

## Tests

```powershell
python -m unittest discover -s tests/ball-search -p 'test_*.py'
.\tests\ball-search\Run-Tests.ps1 -JavaHome 'C:\path\to\jdk-17' -PythonExe 'C:\path\to\python.exe'
.\tests\hive\Run-Tests.ps1 -JavaHome 'C:\path\to\jdk-17'
```

Python tests require NumPy and OpenCV. Java tests use cached SDK12/Pedro libraries
and Android SDK platform 35. The legacy source check also needs the original FTC12
files at the path configured in `tests/ball-search/Check-Ftc12Reference.ps1`.
Tests simulate camera and motor inputs; physical detection and collection need
robot testing.

## Layout

- TeamCode: robot control and Hive integration.
- vision: camera scripts and model downloader.
- tests: image-processing and control tests.
- FtcRobotController: FTC application and samples.
- third_party/hive-vision: Hive API reference, provenance and license.
- doc/legal: source copyright notices and other licenses.

Build output and local settings are excluded from Git. The supplied FTC debug
keystore is included for development builds.
