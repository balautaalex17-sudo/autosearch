# Active behavior: Hive Ball Search only

2026-10-28 latest owner request on `alex-main`: one-frame confirmation followed
by driving toward estimated ball coordinates. The owner explicitly said
"no use estimates" when asked for camera measurements and Pinpoint verification.
This supersedes the earlier angle-only following and three-frame restoration
for the active OpMode. Keep confidence >=0.85; the reusable tracker default is
three frames, but active coordinate mode explicitly selects one frame.

HiveRobot initializes Pinpoint once in INIT using the DECODE pod settings.
Wait for READY, use a relative origin, and stop on invalid/faulty odometry.
Camera height stays measured at 27.5cm; tilt 25deg, ball centre 7.62cm and
camera offsets 0/0cm are ESTIMATES. Do not set pinpointVerified or mark these
as measured. The disabled absolute-field collector keeps its measured gates.

Initial clockwise search retains the bounded command-time sweep. One valid
selected-colour observation is projected onto the ball-height plane. Subsequent
observations match the target in world coordinates, not stale image angles.
Pinpoint motion updates relative range/bearing. Forward motion requires a
bearing inside 15deg, uses at most 0.25, slows near the estimated 16in robot-centre
standoff and stops there. During healthy missing detections, prediction is
limited to 250ms OR 3in of travel since the last accepted real observation;
forward/turn requests are capped at 0.10. These are blind-gap limits, not total
approach distance. A duplicate camera frame cannot renew the estimate.
After expiry, stop and wait for real reacquisition without restarting search.
Keep intake off, wheel cap 0.45, camera-fault shutdown, 20-second budget, B/STOP,
and the full saved timeline. Plain library construction retains distance/pickup.

Camera pipeline 1 should use detector_conf=0.85. The camera was unreachable
during this work; its last verified setting was 0.50. Java rejects detections
below 0.85 regardless. Do not claim camera upload, APK installation or physical
Pinpoint validation from local fixtures/builds.

2026-10-22 correction: the owner reported forward pulses while saved telemetry
requested a pure turn (+left/-right), then identified DECODE/DECODE/TeamCode/src/
main/java/org/firstinspires/ftc/teamcode/TeleOp as working on this same robot.
Those TeleOps and their pedroPathing/Constants use LEFT REVERSE, RIGHT FORWARD.
This current user-confirmed reference supersedes the old all-REVERSE assumption.
Keep Hive's hardware init, controller/wrapper helpers and Pedro factory consistent
with this mapping. Do not change the DECODE reference project. New Hive physical
rotation, traction and collection still require a robot test after installation.

2026-10-16: The owner requested removal of legacy Auto Ball Search and made
Hive Ball Search the only active routine. Legacy Auto/ code, Python camera
pipelines, wrappers and legacy tests/guides are removed. Keep the shared
Hardware/DrivetrainHardware.java used by Hive. HivePinpointAuto remains
@Disabled; do not enable another routine without an explicit request.

2026-10-14 Hive integration: the user authorized Hive v2 robot functionality on
`alex-main`, using current hardware and DECODE context, plus a photo-based lens
height estimate. New code lives under `teamcode/hive`; search/Pinpoint
OpModes use neural detector pipeline 1. On 2026-10-15 the user measured lens-to-floor
height at 27.5 cm, replacing the 24 cm photo estimate. Later on 2026-10-15 the
owner requested removing Hive Vision Setup and moving calibration into code.
RobotCalibration.java is authoritative; do not load old SharedPreferences.
driveVerified is true using the working TeleOp mapping identified above. The owner
says tilt, ball centre height and pickup distance are all unknown, explicitly
requested estimates, and clarified that the goal is full Hive camera search,
approach and intake collection. RobotCalibration now uses temporary upstream
starting values of 25 degrees, 7.62 cm ball centre and 40.64 cm pickup distance,
with geometryEstimated=true. Never call these measured or physically verified.
Direct Hive Ball Search is enabled; the disabled absolute-field collector
remains blocked until measured geometry and field calibration are provided.
The latest relative-coordinate behavior is specified at the top. Search uses 0.45 power,
approach up to 0.25 and wheel commands capped at 0.45. The three-second
Hive Auto Drive Test and camera-free TeleOp experiment have been removed.
Live healthy pipeline 1 frames remain required; camera failure ends the hunt.

Run tests/hive/Run-Tests.ps1 and the SDK12 Android build for changes.
Preserve left-REVERSE/right-FORWARD motor directions and camera calibration.
The local DECODE folder is read-only reference material. Hive does not implement DECODE's carrot,
stanga and dreapta servo sequence. Do not edit DECODE or external FTC reference
folders as part of this cleanup. Preserve SDK12 and app version 12.0/code 63.
See docs/HIVE_INTEGRATION.md and third_party/hive-vision/UPSTREAM.md.
Never describe desktop fixtures or unconfirmed attempts as physical pickups.
Follow the user's teaching instructions and language.
