# Active behavior: Hive Ball Search only

2026-10-28 latest owner instruction: implement the complete save-once plan on
`alex-main`: rotate slowly, accept one easy detection, save its coordinates,
drive forward to that destination without camera revalidation, stop and finish.
This supersedes the earlier 85% threshold, 250ms/3in prediction expiry, repeated
coordinate corrections and arrival hold.

Active mode uses `COORD_MIN_CONF=0.50`, one distinct frame, and search turn 0.25.
Plain library trackers retain MIN_CONF=0.85 and CONFIRM_FRAMES=3; per-instance
configuration applies the easier settings only to the active coordinate mode.
Keep selected-colour, valid camera data and plausible floor-projection checks
before acquisition. Choose the nearest valid projected target in that frame.

After saving a destination, do not read or require the camera again during
that run. New images, missing detections, confidence changes, frozen frames and
camera disconnects cannot replace or erase it. Only live Pinpoint updates its
relative range/bearing. No 250ms/3in expiry. Before acquisition, camera faults
still stop search. Pinpoint faults, B, STOP and the 20-second budget always stop.

Turn toward the saved position; advance only inside 15deg, without strafing or
reversing. Forward power is 0.07..0.25 as range decreases (the existing 0.07
friction floor). Stop within the estimated 16in robot-centre standoff and enter
DONE. Later sightings or noisy distance readings cannot restart motion.
Keep intake off, wheel cap 0.45 and the full saved timeline. Camera telemetry
after saving must be labelled as an acquisition snapshot, not fresh evidence.

Initialize Pinpoint once in INIT using DECODE's pod settings; wait for READY.
The owner explicitly authorized estimates: measured lens height 27.5cm,
estimated tilt 25deg, ball centre 7.62cm, camera forward/left offsets 0/0cm.
Do not mark these measured or set pinpointVerified. The disabled absolute-field
collector keeps its measured-calibration gates. Do not edit the DECODE reference.

Camera pipeline 1 should use detector_conf=0.50. The camera is currently
unreachable; its last saved verified profile already used 0.50. The offline
Prepare-Camera-Profile.ps1 copies a user export and changes only that setting.
Do not claim live camera upload, APK installation or physical verification from
local fixtures/builds. Current build label: Hive v16 saved target 2026-10-28.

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
The latest saved-coordinate behavior is specified at the top. Active search uses 0.25 power,
approach up to 0.25 and wheel commands capped at 0.45. The three-second
Hive Auto Drive Test and camera-free TeleOp experiment have been removed.
Healthy pipeline 1 is required until acquisition; after saving, the active approach uses Pinpoint alone.

Run tests/hive/Run-Tests.ps1 and the SDK12 Android build for changes.
Preserve left-REVERSE/right-FORWARD motor directions and camera calibration.
The local DECODE folder is read-only reference material. Hive does not implement DECODE's carrot,
stanga and dreapta servo sequence. Do not edit DECODE or external FTC reference
folders as part of this cleanup. Preserve SDK12 and app version 12.0/code 63.
See docs/HIVE_INTEGRATION.md and third_party/hive-vision/UPSTREAM.md.
Never describe desktop fixtures or unconfirmed attempts as physical pickups.
Follow the user's teaching instructions and language.
