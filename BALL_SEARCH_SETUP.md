# Auto_BALL_SEARCH setup

Configure these hardware names:

| Hardware | Name |
| --- | --- |
| Limelight | limelight |
| Drive motors | leftfront, rightfront, leftrear, rightrear |

All four drive motors use REVERSE and BRAKE. Check each wheel with the robot
raised before a floor test.

1. Install [yellow_pollen.py](vision/yellow_pollen.py) in Limelight pipeline 0
   using [the camera guide](vision/YELLOW_POLLEN.md).
2. Install the Android APK.
3. Select **Autonomous > Auto_BALL_SEARCH**. INIT starts camera polling.
4. START begins movement. Use Driver Station STOP to end it.

A target must come from pipeline 0, be at most 200 ms old, have finite angles and
carry a confirmed version 2 pollen packet. A valid target commands forward power
0.25 and turn `tx * 0.0015`, limited to -0.4..0.4. Without a usable target, left
motors receive +0.45 and right motors -0.45 to search clockwise.

This mode has no automatic distance stop or intake control. It continues to
approach while a target is accepted. For distance-based collection, use the
[Hive modes](docs/HIVE_INTEGRATION.md).
