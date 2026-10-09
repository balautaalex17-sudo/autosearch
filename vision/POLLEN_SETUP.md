# Historical detector

The active AutoSearch now requires `yellow_pollen.py` contract version 2.
This older script emits version 1, which the current APK rejects.
Use [YELLOW_POLLEN.md](YELLOW_POLLEN.md) for installation and current movement integration.

# AutoSearch: yellow BIOBUZZ pollen

This changes the active `Auto_BALL_SEARCH` Limelight path. It does not activate the
historical `WebcamBallProcessor` or require a second webcam.

## Install both parts

1. Back up/export the camera's existing pipeline 0 in its web interface.
2. Set pipeline 0 to Python/SnapScript and load `pollen_pipeline.py`. Save it.
   Use a normal, unrotated, undistorted-color BGR input at 320x240 initially;
   turn off any additional color thresholding or geometric transformations.
3. Install the built `TeamCode/build/outputs/apk/debug/TeamCode-debug.apk` using
   your normal FTC Robot Controller installation process.
4. With wheels raised, run Autonomous -> Auto_BALL_SEARCH. A confirmed candidate
   shows `Pollen evidence: true` and `Target: FOUND`. A generic Color pipeline
   result, absent script or unconfirmed candidate cannot trigger forward motion.
   They produce `SEARCHING RIGHT`, at the existing left +0.45 / right -0.45 power.

The APK alone does NOT install this script on Limelight. No camera upload or APK
installation was performed during the local build. The script uses Limelight's
documented `runPipeline(image, llrobot)` return contract. Verify on your camera's
installed firmware that PythonOut and the selected contour arrive together.

## What is official and what is tuning

Verified 2026-10-09:

- [AndyMark BIOBUZZ scoring elements](https://andymark.com/products/biobuzz-scoring-elements):
  pollen is yellow, part `am-5851_yellow`.
- [Official drawing, revision 1, 2026-09-11](https://s3.amazonaws.com/docusync-files/bc64addc5b9b6e528cb96de4e498ffd2134eb656232d4f0e3c7f5c1ebd057b58/am-5851_yellow%20Pollen.pdf):
  outer diameter 2.8 in (71.12 mm), 26 holes called out at 0.4 in,
  shell thickness 0.07 in. Do not expect all 26 holes to be visible in one view.
- [Official CAD](https://s3.amazonaws.com/docusync-files/3876dea7b683c2085286da2899504555aab1a13720ab8c02c1d0107e1095f445/am-5851_yellow%20Pollen.STEP),
  saved in `reference/am-5851_yellow-Pollen.STEP`: inch units, outer sphere radius
  1.4, inner sphere radius 1.33. Cylindrical surfaces include radius 0.22;
  therefore hole matching uses a broad ratio, not exact CAD/print equality.
  CAD COLOUR_RGB is a display material, not the yellow camera threshold.
- FTC SDK **12.0.0** `ColorRange.YELLOW` uses YCrCb minimum `(32,128,0)` and
  maximum `(255,170,120)`. These values were read from the installed official
  `Vision-12.0.0-sources.jar`. They are a generic yellow range, not an official
  BIOBUZZ-specific calibrated color specification.
- The FTC 12 `ConceptVisionColorLocator_Circle.java` sample provides the model:
  smooth, threshold, close perimeter holes, external contours, area and circularity.
  The Limelight version implements that approach with OpenCV, rather than trying
  to run the Android-only FTC VisionPortal inside the camera.
- [Limelight Python API example](https://github.com/LimelightVision/LimelightDocs/blob/master/docs/software_change_log.rst)
  documents returning a contour, annotated BGR image and custom numeric array.

Additional filters are provisional engineering choices, NOT official dimensions:

| Check | Initial value / purpose |
|---|---|
| Extra HSV range | H 18..40, S 80..255, V 45..255; reject neutral/incorrect colors |
| Circularity | >=0.75; FTC sample starts at 0.6 |
| Long/short side ratio | <=1.20; reject strips and elongated objects |
| Contour / convex hull area | >=0.90; reject irregular outlines |
| Contour / enclosing circle area | >=0.82; reject squares |
| Original yellow coverage | 45..96%; allow holes, reject solid yellow disks |
| Visible enclosed holes | >=2; equivalent hole/ball diameter ratio 0.35..1.6 times 0.4/2.8 |
| Minimum diameter | 32 pixels at 320-pixel image width, scaled with resolution |
| Border | Whole fitted circle must be inside image with 2-pixel margin |
| Confirmation | 3 consecutive consistent processed frames, gaps <=200 ms |

Closing is applied only to a smoothed mask for outer-shape measurements. The
original unsmoothed yellow mask supplies hole and coverage evidence. This avoids
filling away the holes that distinguish pollen from ordinary solid yellow objects.
Shape metrics operate on all candidates before choosing a target, not simply the
largest yellow patch. A unique nearby candidate is tracked across frames; an
ambiguous association resets confirmation.

The measured physical dimensions affect the **hole-to-ball proportion**, which
works without knowing distance. There is no absolute-size or distance gate:
that needs measured camera intrinsics/mounting and an independent distance or
floor-plane constraint. A distant large object can resemble a nearby small one.
No unmeasured camera geometry is invented in this implementation.

## Field validation still required

Test actual pollen near/far, rotated, under bright/dim lighting, against the
objects previously misdetected. Record accepted pollen and false positives
separately. Test red/blue nectar, yellow clothing, tape, tools, flowers, screens,
and perforated objects. Tune using camera snapshots, then repeat the same scenes.

This deliberately favors rejection: small/distant balls, partly hidden balls,
edge-clipped balls, yellow backgrounds visible through holes, or motion blur
during the fast search can prevent confirmation. Those are false negatives to
measure before lowering thresholds. Similar perforated yellow objects can still
pass. This is geometric filtering, not proof of object identity.

The Java wrapper still enforces pipeline 0, valid result, receipt age 0..200 ms
and finite tx/ty. Receipt freshness does not detect a frozen image repeatedly
delivered as fresh; the packet counter is exposed but is not a frozen-stream
watchdog. The existing forward/turn equations, motor directions, search power
and absence of an automatic distance stop are preserved.

## Packet and verification

PythonOut first 8 values: `[5851, 1, confirmed, frameCounter, circularity,
aspectRatio, yellowCoverage, diameter/imageWidth]`. FTC 12 pads PythonOut to 32
values. Java checks the marker, version, confirmation flag, finite values and
metric bounds before allowing approach. The returned contour is empty while
unconfirmed; therefore the camera should also report no valid target then.

Local checks:

```powershell
& .\build\pollen-vision-venv\Scripts\python.exe .\tests\ball-search\test_pollen_pipeline.py
.\tests\ball-search\Run-Tests.ps1
.\gradlew.bat :TeamCode:assembleDebug --console=plain --no-configuration-cache
```

The Python test environment has NumPy/OpenCV; these desktop versions are not a
claim about the versions installed in the Limelight. Synthetic image tests prove
the tested filters behave as intended, not a real-world detection accuracy rate.
Java tests run the production OpMode/wrapper with SDK12 result parsing and
disposable motors/camera, without robot access.
