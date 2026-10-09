# Fresh yellow pollen detector

`yellow_pollen.py` is a new implementation. It does not import or modify the
older `pollen_pipeline.py`, and it does not require a neural-network model.
It is intended for the yellow perforated ball shown in this chat.

## Algorithm, in order

1. Resize the processing image to at most 320 pixels wide. The returned outline
   is scaled back to the original camera resolution.
2. Select yellow in **HSV**, a representation that separates color from brightness.
   Initial OpenCV bounds: H 18..40, S 85..255, V 45..255.
3. Measure the **convex hull**, the tight envelope around an object's outline.
   Require a round, compact shape; reject strips, rectangles and broken outlines.
4. Check the original yellow pixels inside that outline. Require two separate,
   dark, enclosed gaps with plausible hole-to-ball proportions. Glare, outside
   background, tiny noise specks and solid yellow disks do not count as holes.
5. Keep one target across frames using position and size. A new target needs
   three consecutive observations; a gap over 200 ms, a jump, a resolution
   change, loss or ambiguity resets confirmation. Never return a stale contour.
6. Return the confirmed outline to Limelight, which computes its standard target
   measurements. Return the eight-number evidence packet used by Java as well.

This is a set of measurable checks, not a claim that any yellow object is pollen.
The quality score used to resolve candidate ordering is not a probability.

## Starting camera settings

Use the settings verified in the camera view in this chat:

| Setting | Value |
|---|---:|
| Input / orientation | Camera / Normal |
| Resolution | 640x480 |
| Exposure (.01 ms) | 1000 = 10 ms |
| Black-level offset | 0 |
| Sensor gain | 15 |
| Red / blue balance | 1273 / 1479 |

These settings were checked with the **previous neural detector**, not with this
new Python script on the camera. The neural confidence value 0.50 has no role in
this algorithm. Do not increase gain or exposure just to make the whole room
bright: the yellow surface needs usable detail, without excessive noise or blur.

## Integration and installation

The script uses the documented
[Limelight SnapScript contract](https://docs.limelightvision.io/docs/docs-limelight/pipeline-python/snapscript-pipelines):
`runPipeline(image, llrobot)` returns `(contour, image, llpython)`.
Input and output images are BGR. An empty contour means no confirmed target.

1. Export the current camera pipeline before replacing its type or script.
2. Set the desired Limelight pipeline to Python/SnapScript. Paste or upload the
   complete `yellow_pollen.py` file, save, and check the camera's error display.
3. For this project's `Auto_BALL_SEARCH`, install it in **pipeline 0**. For a
   camera-only preview, use a backed-up spare pipeline and do not run the OpMode.
4. Check the video: orange outline = confirming; green outline = confirmed.
   `NO POLLEN` or `AMBIGUOUS` must produce no valid target.
5. Reload the dashboard and confirm the script and settings were retained.
6. The Android APK and camera script are separate installations. The code here
   does not upload either one automatically.

Packet, compatible with `Hardware/PollenTargetFilter.java`:

| Index | Meaning |
|---:|---|
| 0 | Marker 5851 |
| 1 | Contract version 2, identifies this finder |
| 2 | 1 only when confirmed, otherwise 0 |
| 3 | Frame counter, 1..1,000,000,000 |
| 4 | Circularity of the outer convex hull |
| 5 | Long/short side ratio |
| 6 | Fraction of the inner disk containing yellow pixels |
| 7 | Fitted diameter / image width |

Java still requires valid results from pipeline 0, finite angles, age at most
200 ms, and a valid evidence packet. It never falls back to generic `isValid()`.
Only version 2 is accepted. The older `pollen_pipeline.py` emits version 1 and
cannot trigger forward motion in the updated APK. Install this script and the
matching APK together. Driver Station telemetry shows `yellow_pollen.py v2`.
The packet counter is diagnostic; it is not a frozen-image watchdog.

## What to tune, and what cannot be assumed

- At least 10% image-width ball diameter is required. This keeps existing Java
  validation compatible and allows hole evidence at the processing resolution.
  Smaller/distant balls are deliberately rejected. There is no distance estimate.
- At least two dark holes must be visible. Occlusion, heavy blur or yellow
  background seen through the holes can cause rejection.
- Two similarly sized plausible balls without an established target produce
  `AMBIGUOUS`. Move the camera/view so one can be selected clearly.
- A photograph or another perforated yellow round object can still resemble a
  ball. Geometric filtering alone cannot prove physical identity.
- Field lighting and robot motion require recorded positive **and** negative
  examples. Do not judge success only by whether a box appears.
- The diameter ratio uses the previously checked drawing's 0.4/2.8 proportion;
  it is a broad image filter, not a physical-size measurement. See
  [the original source notes](POLLEN_SETUP.md#what-is-official-and-what-is-tuning).

## Local verification

From `C:\Users\cycla\Desktop\Robotica\AutoBallSearch-Android`:

```powershell
& .\build\pollen-vision-venv\Scripts\python.exe .\tests\ball-search\test_yellow_pollen.py
.\tests\ball-search\Run-Tests.ps1
$env:JAVA_HOME = 'C:\Users\cycla\Desktop\Robotica\learning-docs\working\ball-search-verification\java17\jdk-17.0.20.1+1'
.\gradlew.bat :TeamCode:assembleDebug --console=plain --no-configuration-cache
```

Python tests use synthetic pixels, including brightness/rotation/size variations,
wrong colors, perforated non-round shapes, glare, blur, JPEG noise, multiple
targets, loss, timing gaps, resolution changes and input/output integrity.
They do not measure real camera accuracy or camera-side runtime.

The Java runner also executes `export_yellow_movement_fixtures.py` to generate
real finder packets from synthetic left, center and right balls, confirmation,
loss/recovery, ambiguity and rejected objects. These packets pass through the
production camera wrapper and OpMode with disposable motors. Injected horizontal
angles represent Limelight measurements; this test does not calibrate camera angles.
Pass `-PythonExe` to the runner when using an environment outside the local build folder.

The existing autonomous routine searches at left +0.45/right -0.45 when no
target is accepted, and drives forward at 0.25 when one is accepted. It has no
automatic distance stop. Validate camera detection first; then test the robot
with wheels raised before a controlled floor trial. The new file does not alter
those drive equations.
