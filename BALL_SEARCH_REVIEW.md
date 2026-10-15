# Current version: AutoTest approach, clockwise search and motor-direction correction

Date: 2026-10-09.

The user wants the corrected AutoTest approach and has clarified that the current Auto_BALL_SEARCH should rotate right when no ball is visible.

Active file:
C:\Users\cycla\Desktop\Robotica\AutoBallSearch-Android\TeamCode\src\main\java\org\firstinspires\ftc\teamcode\Auto\Auto_BALL_SEARCH.java

Reference:
C:\Users\cycla\Downloads\FtcRobotController-12.0 (2)\FtcRobotController-12.0\FtcRobotController-12.0\TeamCode\src\main\java\org\firstinspires\ftc\teamcode\Auto\AutoTest.java

The active OpMode preserves the reference's target-following equations and normal shutdown. Differences are the class name, clockwise-search branch, one validated camera result per loop and camera/motor diagnostics. The camera wrapper rejects invalid, stale, wrong-pipeline and non-finite getter results. The drivetrain differs from the reference in exactly two motor-direction assignments: rightfront and rightback are now REVERSE. Motor names, braking and wheel-mixing equations are preserved.

The direction correction follows the user's physical report: SEARCHING RIGHT, left +0.15/right -0.15, still moved the robot straight forward. For that reported mounting, reversing the right motors changes the right side from forward to backward during search. This is a calibration based on the report, pending wheels-raised confirmation of each wheel and actual floor motion. The corrected APK shows Drive setup: RIGHT MOTORS REVERSED, motor directions and all four powers.

Select Autonomous -> Auto_BALL_SEARCH.

| Condition | Active command |
| --- | --- |
| INIT | Initialize drivetrain and Limelight pipeline 0 |
| START | Begin autonomous loop |
| Valid target | Forward 0.25; turn tx * 0.0015, clamped to +/-0.4 |
| Left wheels | forward + turn |
| Right wheels | forward - turn |
| No usable target | Both left wheels +0.45, both right wheels -0.45: tank-style clockwise rotation in place |
| Normal loop exit | All motors zero, camera polling stopped |

LB assistance, manual joystick driving, alignment states, measured stopping and the previous controller's stop-priority fix are not part of this active program. It does not stop automatically at a distance or target area. Usable results require pipeline 0, receipt age 0..200 ms, a valid-target flag and finite tx/ty getters. It continues forward while such a target is reported; otherwise it searches until a target is found or STOP ends the loop. Receipt age does not detect a frozen image downloaded repeatedly, and validity does not prove ball identity. The separate SDK-default malformed-JSON gap from review remains unchanged by this motor-direction fix; the user's SEARCHING RIGHT telemetry points to drivetrain behavior rather than the target-following branch.

## Verification

- Complete source comparison passed with the explicitly listed OpMode and camera changes. Drivetrain comparison permits only the two right-motor direction corrections in the original constructor, before existing unused helper extensions.
- All eight FTC dependencies remain 12.0.0; app metadata remains versionName 12.0 / versionCode 63.
- The search power is now 0.45, three times its previous 0.15 value, as requested. The target-following equations and corrected motor directions are retained. Physical rotation speed is not measured.
- 25516 behavior assertions passed after the tripled search-power change, including modeled zero forward/sideways movement, clockwise rotation, target loss/recovery and normal shutdown. Android :TeamCode:assembleDebug also succeeded with the updated 0.45 command.
- Tests execute both the active and original OpMode source with identical camera/lifecycle fixtures and the production drivetrain using real FTC12 motor interfaces. All four commands match on valid targets; no-target frames verify the intentional clockwise-search difference. Body-motion checks include motor directions and mounting signs inferred from the user's report, and verify forward, sideways and rotation components. A regression case reproduces straight-forward search with the old directions and modeled in-place rotation with the corrected directions. Cases also cover centered/left/right targets, turn clamps, target loss/recovery, telemetry, and motor/camera shutdown on normal exit.
- Android :TeamCode:assembleDebug succeeded after the direction/telemetry changes. APK: C:\Users\cycla\Desktop\Robotica\AutoBallSearch-Android\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk.
- Test-only camera/lifecycle classes are under tests/ball-search/autotest-fixtures and are excluded from the Android app.

ADB reported no connected devices; no robot motion was commanded and no APK was installed. Actual wheel direction, detection, physical movement and FTC runtime shutdown still need hardware verification. With wheels raised, search must drive the left side forward and right side backward, with front/rear agreeing on each side. Use Driver Station STOP to end movement while a target remains valid.

Previous assistance code and reports are preserved at:
C:\Users\cycla\Desktop\Robotica\learning-docs\working\ball-search-autotest-behavior\before

Files before this motor-direction change are preserved at:
C:\Users\cycla\Desktop\Robotica\learning-docs\working\ball-search-right-direction-fix\before

Unused assistance classes remain in the source tree; their historical tests do not describe the active AutoTest flow.
