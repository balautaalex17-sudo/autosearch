# AutoBallSearch Android FTC

## Fresh yellow detector, 2026-10-09

The independent implementation requested from scratch is
[`vision/yellow_pollen.py`](vision/yellow_pollen.py). Its algorithm, camera setup,
packet contract, test commands and installation steps are in
[`vision/YELLOW_POLLEN.md`](vision/YELLOW_POLLEN.md). It preserves the original
detector as a fallback source file. The new script has not been uploaded to the
camera; building the APK does not install it.

## Active OpMode: Autonomous -> Auto_BALL_SEARCH

Yellow BIOBUZZ pollen detection now requires the companion Limelight Python
pipeline. Install **both** the script and APK following [POLLEN_SETUP.md](vision/POLLEN_SETUP.md).
FTC12 yellow/color-circle logic is strengthened with shape, perforation and
three-frame confirmation checks based on the official pollen drawing/CAD.
The APK alone does not configure Limelight. Generic valid targets are rejected.

The active FTC SDK12 OpMode follows a usable Limelight target at forward power 0.25, with turn = tx * 0.0015 clamped to +/-0.4. Without a usable target it searches clockwise using tank-style rotation in place: both left wheels +0.45, both right wheels -0.45. Search power is three times the previous 0.15; actual rotation speed is not measured.

Motor-direction correction, 2026-10-09: the user observed SEARCHING RIGHT with those powers driving straight forward. Both right motors now use REVERSE, as do the left motors, to match that reported mounting. The new APK displays Drive setup: RIGHT MOTORS REVERSED. First verify with wheels raised that the left side drives the robot forward and the right side backward during search. Actual rotation remains a hardware check.

A usable result has a valid target, pipeline 0, receipt age 0..200 ms, finite tx/ty and the confirmed pollen evidence packet. The Driver Station displays the raw valid flag, pollen evidence, result age, pipeline/type, target area and motor powers. These filters reduce specific false positives but still require field validation. There is no distance/area stop or frozen-image check.

Run `tests/ball-search/Run-Tests.ps1` and the Android build below. Install the resulting APK and test with wheels raised first: no ball should show SEARCHING RIGHT and left/right powers +0.45/-0.45; a detected ball should show FOUND. If FOUND remains with no ball, check pipeline 0 in Limelight's web interface. Desktop tests do not prove physical rotation.

## Historical LB/webcam prototype notes

Proiect Android separat: C:\Users\cycla\Desktop\Robotica\AutoBallSearch-Android

Driver Station: **TeleOp → BALL: Hold LB to Approach**. LB ținut pornește căutarea, alinierea și apropierea. Eliberarea LB revine la joystickuri. Fără intake.

Detectorul folosește exact setările active din exemplul FTC 12 ConceptVisionColorLocator_Circle.java: ARTIFACT_PURPLE, Webcam 1 la 320×240, aria 50..20000 și circularitatea 0.6..1. Centrul, raza și aria rămân în pixeli. Nu există diametru fizic al mingii sau estimare de distanță.

Exemplul FTC doar afișează detecțiile. Controlul robotului și oprirea automată sunt extensii ale acestui proiect. Pragul de oprire nu are o valoare numerică implicită: îl măsori pe robot.

## Utilizare

1. INIT, cu robotul nemișcat până când Pinpoint afișează READY.
2. Așază o singură minge în față, la poziția unde vrei să oprească robotul. Cercul trebuie să fie centrat și complet în zona detectată.
3. Apasă A. Stop area trebuie să afișeze aria măsurată.
4. START. Ține LB pentru o încercare automată. Eliberează LB pentru joystickuri.

Măsurarea se păstrează pentru rularea curentă și se repetă la următoarea INIT. Dacă lipsește, LB comandă zero, iar joystickurile rămân disponibile la eliberare. Robotul oprește automat când aria mingii selectate atinge aria măsurată. Nu garantează o distanță fizică precisă.

Detalii: [BALL_SEARCH_SETUP.md](BALL_SEARCH_SETUP.md). Rezultate: [BALL_SEARCH_REVIEW.md](BALL_SEARCH_REVIEW.md). [AGENTS.md](AGENTS.md) cere verificarea sursei FTC 12 înaintea deciziilor importante.

## Fișiere

Directorul C:\Users\cycla\Desktop\Robotica\AutoBallSearch-Android\TeamCode\src\main\java\org\firstinspires\ftc\teamcode\Auto conține:

- Auto_BALL_SEARCH.java: cameră, măsurarea prin A, LB, Pinpoint și telemetrie.
- WebcamBallProcessor.java: detectorul FTC și rezultate în pixeli.
- BallSearchController.java: căutare, aliniere, urmărire și oprire după aria măsurată.
- BallFrameTiming.java: verifică dacă imaginile sunt proaspete.
- BallSearchButtonControl.java: începe/resetează încercarea la apăsarea/eliberarea LB.

DrivetrainHardware.java este în C:\Users\cycla\Desktop\Robotica\AutoBallSearch-Android\TeamCode\src\main\java\org\firstinspires\ftc\teamcode\Hardware și folosește șasiul DECODE. TeamCode are șase fișiere Java de robot.

## Compilare

Proiectul include modulul FTC Robot Controller, resursele Android și Gradle. Dependențele rămân FTC SDK 11.0.0, care suportă API-urile folosite de exemplul FTC 12. Android SDK este instalat separat la C:\Users\cycla\AppData\Local\Android\Sdk.

Pe acest calculator, din folderul proiectului:

    $env:JAVA_HOME = 'C:\Users\cycla\Desktop\Robotica\learning-docs\working\ball-search-verification\java17\jdk-17.0.20.1+1'
    .\gradlew.bat :TeamCode:assembleDebug --console=plain --no-configuration-cache

APK: C:\Users\cycla\Desktop\Robotica\AutoBallSearch-Android\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk

Testele folosesc date simulate și verifică întâi setările contra fișierului FTC 12 furnizat de utilizator. Testele și compilarea au trecut; detectarea și oprirea fizică se verifică pe robot.
