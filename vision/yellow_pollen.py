"""Fresh Limelight SnapScript detector for yellow, perforated pollen balls.

BGR image in -> selected contour, annotated BGR image, eight numbers out.
No motors, network calls, trained model or file access. See YELLOW_POLLEN.md.
"""
import math
import time

import cv2
import numpy as np


# HSV separates color (hue) from color strength (saturation) and brightness.
# OpenCV hue runs from 0 to 179. These are starting bounds, not universal values.
HSV_LOW = (18, 85, 45)
HSV_HIGH = (40, 255, 255)
WORK_WIDTH = 320
MIN_DIAMETER_FRACTION = 0.10  # Smaller balls do not have reliable hole evidence.
MIN_CIRCULARITY = 0.75
MAX_ASPECT = 1.20
MIN_SOLIDITY = 0.85
MIN_CIRCLE_FILL = 0.82
MIN_COVERAGE = 0.45
MAX_COVERAGE = 0.96
# Drawing ratio: 0.4-inch holes / 2.8-inch ball; allow perspective and blur.
HOLE_RATIO = 0.4 / 2.8
MIN_HOLES = 2
CONFIRM_FRAMES = 3
MAX_GAP_SECONDS = 0.20
MAX_SEEDS = 64  # Fail closed if an unusually cluttered frame exceeds the budget.
CONTRACT_VERSION = 2  # Java accepts this finder, not the older pollen pipeline.


def _valid_image(image):
    return (isinstance(image, np.ndarray) and image.dtype == np.uint8
            and image.ndim == 3 and image.shape[2] == 3
            and min(image.shape[:2]) >= 16)


def _hole_evidence(yellow, brightness, disk, cx, cy, radius):
    """Count dark, enclosed gaps of plausible size inside this ball only."""
    shell_values = brightness[(yellow != 0) & (disk != 0)]
    if shell_values.size == 0:
        return 0
    shell_brightness = float(np.median(shell_values))
    gaps = cv2.bitwise_and(cv2.bitwise_not(yellow), disk)
    count, labels, stats, centers = cv2.connectedComponentsWithStats(gaps, 8)
    holes = []
    for label in range(1, count):
        x, y, w, h, pixels = stats[label]
        equivalent_radius = math.sqrt(float(pixels) / math.pi)
        ratio = equivalent_radius / radius
        if not 0.45 * HOLE_RATIO <= ratio <= 1.65 * HOLE_RATIO:
            continue
        if max(w, h) / max(1, min(w, h)) > 2.6:
            continue
        hx, hy = centers[label]
        # Reject gaps touching the outer silhouette. They are background, not holes.
        ys, xs = np.nonzero(labels[y:y+h, x:x+w] == label)
        if np.any((xs+x-cx)**2 + (ys+y-cy)**2 >= (0.90 * radius)**2):
            continue
        hole_values = brightness[y:y+h, x:x+w][labels[y:y+h, x:x+w] == label]
        if float(np.median(hole_values)) > 0.80 * shell_brightness:
            continue  # A white reflection is not a dark opening.
        holes.append((float(hx), float(hy)))
    # Two adjacent noise flecks should not count as independent perforations.
    if not any(math.hypot(a[0]-b[0], a[1]-b[1]) >= radius * 0.25
               for i, a in enumerate(holes) for b in holes[i+1:]):
        return 0
    return len(holes)


def _analyze(image):
    """Use bounded image size, then measure color, outer shape and inner holes."""
    height, width = image.shape[:2]
    work_width = min(width, WORK_WIDTH)
    work_height = max(1, int(round(height * work_width / width)))
    work = (image if work_width == width else
            cv2.resize(image, (work_width, work_height), interpolation=cv2.INTER_AREA))
    hsv = cv2.cvtColor(work, cv2.COLOR_BGR2HSV)
    yellow = cv2.inRange(hsv, HSV_LOW, HSV_HIGH)
    # Closing connects tiny breaks; raw yellow is retained for checking holes.
    outline_mask = cv2.morphologyEx(yellow, cv2.MORPH_CLOSE,
                                   cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    contours, _ = cv2.findContours(outline_mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    min_diameter = MIN_DIAMETER_FRACTION * work_width
    seeds = [c for c in contours if cv2.contourArea(c) >= 0.4 * min_diameter**2]
    if len(seeds) > MAX_SEEDS:
        return [], "CLUTTER"
    candidates = []
    for contour in seeds:
        # Convex hull = a tight rubber band around the outline; it bridges edge holes.
        hull = cv2.convexHull(contour)
        hull_area = cv2.contourArea(hull)
        perimeter = cv2.arcLength(hull, True)
        if hull_area <= 0 or perimeter <= 0:
            continue
        circularity = min(1.0, 4 * math.pi * hull_area / (perimeter * perimeter))
        (_, _), (rect_w, rect_h), _ = cv2.minAreaRect(hull)
        if min(rect_w, rect_h) <= 0:
            continue
        aspect = max(rect_w, rect_h) / min(rect_w, rect_h)
        (cx, cy), radius = cv2.minEnclosingCircle(hull)
        solidity = cv2.contourArea(contour) / hull_area
        circle_fill = hull_area / (math.pi * radius * radius)
        if (2*radius < min_diameter or circularity < MIN_CIRCULARITY
                or aspect > MAX_ASPECT or solidity < MIN_SOLIDITY
                or circle_fill < MIN_CIRCLE_FILL):
            continue
        if (cx-radius < 2 or cy-radius < 2
                or cx+radius >= work_width-2 or cy+radius >= work_height-2):
            continue  # Edge-clipped balls cannot supply complete shape evidence.
        x0, y0 = int(cx-radius), int(cy-radius)
        x1, y1 = int(math.ceil(cx+radius))+1, int(math.ceil(cy+radius))+1
        local_yellow = yellow[y0:y1, x0:x1]
        disk = np.zeros_like(local_yellow)
        local_cx, local_cy = cx-x0, cy-y0
        cv2.circle(disk, (round(local_cx), round(local_cy)),
                   max(1, int(radius-1)), 255, -1)
        coverage = cv2.countNonZero(cv2.bitwise_and(local_yellow, disk)) / cv2.countNonZero(disk)
        if not MIN_COVERAGE <= coverage <= MAX_COVERAGE:
            continue
        holes = _hole_evidence(local_yellow, hsv[y0:y1, x0:x1, 2], disk,
                               local_cx, local_cy, radius)
        if holes < MIN_HOLES:
            continue
        quality = (0.45*circularity + 0.35*circle_fill + 0.20*min(holes/4.0, 1.0))
        # Return contours in ORIGINAL image pixels, so Limelight's tx/ty are correct.
        full_contour = np.rint(hull.astype(np.float64)
                              * np.array([width/work_width, height/work_height])).astype(np.int32)
        candidates.append(dict(x=cx/work_width, y=cy/work_height,
                               radius=radius/work_width, circularity=circularity,
                               aspect=aspect, coverage=coverage, holes=holes,
                               quality=quality, contour=full_contour))
    # Prefer the larger fully-qualified ball; do not rank unvalidated yellow blobs.
    candidates.sort(key=lambda c: (-c['radius'], -c['quality'], c['x']))
    return candidates, "CANDIDATE" if candidates else "NO POLLEN"


def find_candidates(image):
    """Stateless entry point for offline image tests and threshold tuning."""
    return _analyze(image)[0] if _valid_image(image) else []


class PollenDetector:
    """Track one observed ball; never emit a predicted target during a dropout."""
    def __init__(self):
        self.previous = None
        self.streak = 0
        self.last_time = None
        self.shape = None
        self.sequence = 0
        self.status = "NO POLLEN"

    def _select(self, candidates, now, shape):
        consecutive = (self.last_time is not None and self.shape == shape
                       and 0 < now-self.last_time <= MAX_GAP_SECONDS)
        chosen = None
        continuing = False
        if consecutive and self.previous is not None:
            old = self.previous
            matches = [c for c in candidates
                       if math.hypot(c['x']-old['x'], (c['y']-old['y'])*shape[0]/shape[1])
                       <= max(0.025, 1.25*old['radius'])
                       and 0.65 <= c['radius']/old['radius'] <= 1.55]
            if len(matches) > 1:
                self.status = "AMBIGUOUS"
                return None, 0
            if len(matches) == 1:
                chosen, continuing = matches[0], True
        if chosen is None and candidates:
            if (len(candidates) > 1
                    and candidates[1]['radius'] >= 0.85*candidates[0]['radius']
                    and abs(candidates[0]['quality']-candidates[1]['quality']) < 0.08):
                self.status = "AMBIGUOUS"
                return None, 0
            chosen = candidates[0]
        return chosen, (min(CONFIRM_FRAMES, self.streak+1) if continuing
                        else 1 if chosen is not None else 0)

    def process(self, image, now=None):
        now = time.monotonic() if now is None else float(now)
        self.sequence = self.sequence % 1000000000 + 1
        packet = [5851, CONTRACT_VERSION, 0, self.sequence, 0, 0, 0, 0]
        output = np.empty((0, 1, 2), dtype=np.int32)
        valid = _valid_image(image) and math.isfinite(now)
        candidates, self.status = _analyze(image) if valid else ([], "INVALID INPUT")
        shape = image.shape[:2] if valid else None
        chosen, self.streak = self._select(candidates, now, shape)
        self.previous, self.last_time, self.shape = chosen, now if valid else None, shape
        annotated = image.copy() if isinstance(image, np.ndarray) else image
        if chosen is not None:
            confirmed = self.streak >= CONFIRM_FRAMES
            packet[2] = int(confirmed)
            packet[4:] = [chosen['circularity'], chosen['aspect'],
                          chosen['coverage'], 2*chosen['radius']]
            self.status = "POLLEN" if confirmed else "CONFIRM %d/%d" % (self.streak, CONFIRM_FRAMES)
            if confirmed:
                output = chosen['contour']
            cv2.drawContours(annotated, [chosen['contour']], -1,
                             (0, 255, 0) if confirmed else (0, 165, 255), 2)
        if valid:
            cv2.putText(annotated, self.status, (8, 22), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (255, 255, 255), 1, cv2.LINE_AA)
        return output, annotated, packet


_detector = PollenDetector()


def runPipeline(image, llrobot):
    """Limelight calls this once per frame; llrobot is reserved for future inputs."""
    return _detector.process(image)
