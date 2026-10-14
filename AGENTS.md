# Active behavior: corrected FTC12 approach, clockwise search and camera-result validation

2026-10-14 Hive integration: the user authorized Hive v2 robot functionality on
`alex-main`, using current hardware and DECODE context, plus a photo-based lens
height estimate. New code lives under `teamcode/hive`; setup/search/Pinpoint
OpModes use neural detector pipeline 1. Lens height starts at 24 cm, explicitly
estimated (+/-5 cm); tilt 0 is provisional. Saved configuration supplies the
remaining geometry. New Hive modes may approach, stop, operate motor_intake,
and use Pinpoint; this exception does not change the legacy Auto_BALL_SEARCH
contract below. Preserve its reference test. See docs/HIVE_INTEGRATION.md and
third_party/hive-vision/UPSTREAM.md. Run tests/hive/Run-Tests.ps1, legacy tests,
Python tests and the SDK12 build for changes to these modes. Never describe
unconfirmed pickup attempts or desktop fixtures as verified physical pickups.

2026-10-09 yellow finder integration: the active APK now requires the independent
`vision/yellow_pollen.py` contract version 2. The older `pollen_pipeline.py` version
1 is retained only as history and must not trigger approach. Preserve the existing
movement equations and motor directions. Test real yellow finder packets through
the production Java wrapper and OpMode using the disposable pixel/motor fixtures.

2026-10-09 update: the user requested FTC12-based false-positive rejection for
yellow BIOBUZZ pollen in AutoSearch. The earlier `vision/pollen_pipeline.py`
implements FTC12 yellow/circle processing plus shape, CAD/drawing hole-ratio
checks and three-frame confirmation. `Hardware/PollenTargetFilter.java` validates
the active version 2 evidence packet, and `LimelightGPDetection.hasTarget` must require it.
This explicitly extends the older reference-only camera checks below. Keep
approach equations, clockwise search power and drivetrain calibration unchanged.
Install `yellow_pollen.py` in Limelight pipeline 0 separately from the APK; do not claim
an APK build configures the camera. See `vision/YELLOW_POLLEN.md` for setup and
field-calibration limits. Run the Python pixel tests plus the existing Java tests
and Android build for active detection changes. The source reference check must
continue protecting original drive behavior while allowing the pollen gate and
its telemetry. Never replace this with generic `isValid()` fallback.

The user wants AutoTest's target-following behavior and has clarified that the current Auto_BALL_SEARCH must rotate right when no ball is visible. This supersedes the earlier no-target stop instruction.

Reference main folder:
C:\Users\cycla\Downloads\FtcRobotController-12.0 (2)\FtcRobotController-12.0\FtcRobotController-12.0\TeamCode\src\main

- Auto/AutoTest.java under java/org/firstinspires/ftc/teamcode is authoritative for target following and normal shutdown.
- Auto_BALL_SEARCH.java preserves AutoTest's target-following equations and shutdown. Allowed differences are its class name, clockwise search, one camera result per loop, usable-result validation and camera/motor telemetry.
- Use Autonomous: after START, a usable target means forward 0.25 and turn tx * 0.0015 clamped to +/-0.4. No usable target means tank-style clockwise rotation in place: both left wheels +0.45, both right wheels -0.45. The user requested three times the previous 0.15 search power on 2026-10-09; this triples commanded power, not a measured rotation speed. On normal exit, stop motors and Limelight.
- Hardware/LimelightGPDetection.java preserves the corrected hardware name limelight, pipeline 0 and start/stop. Following the reported always-forward bug, usable results require isValid(), pipeline 0, receipt age 0..200 ms and finite tx/ty. This does not identify a ball or detect a frozen camera image with freshly received results.
- On 2026-10-09 the user reported SEARCHING RIGHT with left +0.15/right -0.15 physically moving straight forward. For this robot both right motors now use REVERSE, matching the left motors. This calibration supersedes the reference's right-side FORWARD directions. Preserve motor names, braking, wheel-mixing equations and all other constructor behavior. Confirm actual wheel direction with wheels raised; local mounting-model tests are not physical verification.
- Do not reintroduce LB assistance, joystick mode, alignment states, measured stopping, intake or Pinpoint into this flow unless requested.
- There is no automatic distance/area stop. Receipt-age validation does not prove ball identity; tune the camera's pipeline 0 to detect balls and reject the background.
- SDK12 dependencies and app version 12.0 / code 63 are retained.
- Run tests/ball-search/Run-Tests.ps1 and the Android build for active behavior changes. The reference check compares the complete source allowing only the listed explicit changes, including the two right-motor direction corrections and direction/rear-power telemetry. Behavior tests run the production OpMode and camera wrapper with real SDK12 results and a test-only camera/lifecycle, without robot access. Recover modeled body motion using the motor directions and the mounting signs inferred from the user's observation; test forward, sideways and rotation components.
- Legacy assistance classes/tests remain as inactive history. Their past results do not describe the active OpMode.
- Never edit the corrected reference folder as part of this project change.
- Follow the user's teaching instructions and language. Desktop fixtures do not prove physical robot behavior.
