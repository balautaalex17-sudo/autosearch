# AutoTest approach with clockwise autosearch

Project: C:\Users\cycla\Desktop\Robotica\AutoBallSearch-Android

Select **Autonomous → Auto_BALL_SEARCH**.

The active program is copied from Auto/AutoTest.java in:
C:\Users\cycla\Downloads\FtcRobotController-12.0 (2)\FtcRobotController-12.0\FtcRobotController-12.0\TeamCode\src\main

The target-following equations follow AutoTest. The no-target branch rotates clockwise instead of stopping, and camera results are validated once per loop. Both right motors now use REVERSE to correct the user's reported SEARCHING RIGHT (+0.15/-0.15) physically driving straight forward. Motor names and braking follow the corrected source.

1. Configure limelight and motors leftfront, rightfront, leftrear, rightrear.
2. Ensure Limelight pipeline 0 detects the intended target.
3. INIT starts the camera; START begins the autonomous loop.
4. While a target is valid, forward power is 0.25 and turn is tx * 0.0015, limited to +/-0.4. Left wheels receive forward + turn; right wheels receive forward - turn.
5. With no usable target, both left motor powers are +0.45 and both right powers are -0.45, commanding tank-style clockwise rotation in place until a target is found or STOP is pressed. This is three times the old 0.15 search power. A lost target returns to this search branch.
6. STOP ends the loop, stops all four motors and stops camera polling.

There is no LB takeover, manual joystick control, alignment phase, measured stopping threshold, intake or Pinpoint in this OpMode. It continues forward while the target remains valid, even when close. Stop it using Driver Station STOP.

Usable results require pipeline 0, receipt age 0..200 ms, a valid-target flag and finite tx/ty. These checks do not establish ball identity or advancing camera-image timestamps. The separate malformed-JSON gap identified in review is not the cause indicated by the user's SEARCHING RIGHT telemetry and remains unchanged in this motor-direction fix.

Install the rebuilt APK and check Drive setup: RIGHT MOTORS REVERSED, with both displayed directions REVERSE. Raise the wheels and verify search: left +0.45 should drive the left side forward; right -0.45 should drive the right side backward. Front and rear wheels on each side must agree. Then verify target detection switching to forward/steering, target loss switching back to search, and STOP. Local tests use simulated camera and lifecycle inputs plus the reported mounting signs; they do not establish physical wheel direction, camera detection or motion. Tripled motor power does not guarantee three times the physical rotation speed.

## Local verification

From C:\Users\cycla\Desktop\Robotica\AutoBallSearch-Android:

    $taskJava = 'C:\Users\cycla\Desktop\Robotica\learning-docs\working\ball-search-verification\java17\jdk-17.0.20.1+1'
    .\tests\ball-search\Run-Tests.ps1 -JavaHome $taskJava
    $env:JAVA_HOME = $taskJava
    .\gradlew.bat :TeamCode:assembleDebug --console=plain --no-configuration-cache

The runner compares active source with the reference and executes both OpMode implementations with the same fixtures and actual FTC12 motor interfaces. Test-only lifecycle/camera classes live under tests, outside the Android source tree.

The previous assistance version is preserved at:
C:\Users\cycla\Desktop\Robotica\learning-docs\working\ball-search-autotest-behavior\before
