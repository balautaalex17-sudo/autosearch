# Hive Vision provenance

Upstream: https://github.com/hivevisionftc/Hive-Vision

Pinned source: `v2.0.0`, commit `5181638d3856124a09bff3f9c345d8eb21034c2a`.

Imported `ftc_ball_chase_lib/final/*.java`, `wrapper/*.java` and regression fixtures
into the `org.firstinspires.ftc.teamcode.hive` namespace. Original copyright and
MIT terms are in [LICENSE](LICENSE). [MODULES.md](MODULES.md) is an upstream API
reference, not the configuration authority for this robot.

Local adaptations: SDK12 raw result validation and a single reading per control
cycle, distinct-frame confirmation, frozen/stale frame stops, current motor
names/directions, bounded slow-test motion, honest attempt/sensor counts,
finite geometry checks, a calibration screen and DECODE Pinpoint integration.
See `docs/HIVE_INTEGRATION.md` for the actual defaults and installation steps.

The model downloader obtains the pinned SSD-MobileNetV2 TFLite and labels directly
from upstream and checks SHA256. Model weights, training datasets, YOLO artifacts,
Ultralytics tooling and demo footage are not redistributed in this repository.
The unchanged upstream [third-party notices](THIRD_PARTY_NOTICES.md) describe
materials in the full upstream repository; those materials are not all included here.

Upstream v2 credits the FTC-BioBuzz dataset by Bluedarkup (MIT) and Chunc Pollen
by Arush's Workspace (CC BY 4.0). Model/dataset details and terms:
https://github.com/hivevisionftc/Hive-Vision/releases/tag/v2.0.0

The DECODE follower profile was adapted from the user's local
`DECODE/DECODE/TeamCode/.../pedroPathing/Constants.java`. Right motor directions
use the later correction recorded in this project's AGENTS.md. The profile
requires physical rechecking if the chassis, pods, gearing or weight changed.
