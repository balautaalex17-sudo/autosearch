"""Real finder packets from synthetic pixels; injected angles, no camera/robot."""
import json
import sys
from pathlib import Path

from test_yellow_pollen import p, scene, ball
import numpy as np


rows = []


def record(name, detector, image, now, tx, accepted, age_ms=0):
    contour, _, packet = detector.process(image, now)
    # Synthetic tx represents Limelight's angle measurement, not camera calibration.
    rows.append(dict(name=name, packet=packet, valid=len(contour) > 0,
                     tx=tx, accepted=accepted, age_ms=age_ms))


for name, x, tx in (("left", 90, -20), ("center", 160, 0), ("right", 230, 20)):
    detector = p.PollenDetector()
    image = scene(center=(x, 120))
    for i in range(3):
        record(name+" frame "+str(i+1), detector, image, 1+i/30, tx, i == 2)
    record(name+" stale", detector, image, 1.1, tx, False, age_ms=201)
    record(name+" loss", detector, np.zeros_like(image), 1.13, tx, False)
    for i in range(3):
        record(name+" recovery "+str(i+1), detector, image, 1.16+i/30, tx, i == 2)

ambiguous = scene(center=(90, 120), radius=25)
ball(ambiguous, center=(230, 120), radius=25)
for name, image in (("ambiguous", ambiguous), ("solid yellow disk", scene(holes=0)),
                    ("wrong color", scene(color=(220, 0, 0)))):
    detector = p.PollenDetector()
    for i in range(3):
        record(name+" frame "+str(i+1), detector, image, 2+i/30, 0, False)

# Reproduce an old confirmed packet while keeping Limelight's generic valid flag.
legacy = dict(rows[2], name="old detector contract", packet=list(rows[2]["packet"]),
              accepted=False)
legacy["packet"][1] = 1
rows.append(legacy)

destination = Path(sys.argv[1])
destination.parent.mkdir(parents=True, exist_ok=True)
destination.write_text(json.dumps(rows, allow_nan=False), encoding="utf-8")
print("Exported", len(rows), "Python finder movement fixtures")
