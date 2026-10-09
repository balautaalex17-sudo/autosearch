"""Limelight pipeline 0: FTC 12 color/blob logic with BIOBUZZ pollen filters.

Install this file in Limelight's Python/SnapScript pipeline, not on the Hub.
Input is BGR, per Limelight's runPipeline API. Thresholds need field validation.
See POLLEN_SETUP.md for sources, tradeoffs, calibration and packet layout.
"""
import math
import time
import cv2
import numpy as np

# Official am-5851_yellow drawing: inches. CAD outer sphere radius is 1.4 in.
POLLEN_DIAMETER_MM = 2.8 * 25.4
HOLE_DIAMETER_MM = 0.4 * 25.4
HOLE_TO_BALL_RATIO = HOLE_DIAMETER_MM / POLLEN_DIAMETER_MM
# FTC SDK 12.0 ColorRange.YELLOW, in YCrCb (brightness + two color channels).
YELLOW_MIN = (32, 128, 0)
YELLOW_MAX = (255, 170, 120)
MIN_CIRCULARITY = 0.75
MAX_ASPECT = 1.20
MIN_DENSITY = 0.90
MIN_CIRCLE_FILL = 0.82
MIN_YELLOW_COVERAGE = 0.45
MAX_YELLOW_COVERAGE = 0.96
MIN_DIAMETER_320 = 32  # Holes must be resolvable; deliberately rejects distant dots.
CONFIRM_FRAMES = 3
_previous = None
_streak = 0
_sequence = 0
_last_time = 0.0


def yellow_mask(image):
    raw = cv2.inRange(cv2.cvtColor(image, cv2.COLOR_BGR2YCrCb), YELLOW_MIN, YELLOW_MAX)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    return cv2.bitwise_and(raw, cv2.inRange(hsv, (18, 80, 45), (40, 255, 255)))


def find_candidates(image):
    """Return shape-qualified candidates; never interpret CAD RGB as camera RGB."""
    height, width = image.shape[:2]
    scale = width / 320.0
    # FTC circle sample smooths colors, closes perimeter divots, then fits circles.
    blurred = cv2.GaussianBlur(image, (5, 5), 0)
    # Also require actual chroma: neutral white/gray lies near the broad YCrCb boundary.
    raw = yellow_mask(image)
    smooth = yellow_mask(blurred)
    # Keep the raw mask for hole/color checks. Closing is only for the outer contour.
    kernel_size = max(3, int(round(15 * scale)) | 1)
    closed = cv2.morphologyEx(smooth, cv2.MORPH_CLOSE,
                             np.ones((kernel_size, kernel_size), dtype=np.uint8))
    contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if not 50 * scale * scale <= area <= 20000 * scale * scale:
            continue
        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 0:
            continue
        circularity = 4 * math.pi * area / (perimeter * perimeter)
        (_, _), (rw, rh), _ = cv2.minAreaRect(contour)
        if min(rw, rh) <= 0:
            continue
        aspect = max(rw, rh) / min(rw, rh)
        (x, y), radius = cv2.minEnclosingCircle(contour)
        hull_area = cv2.contourArea(cv2.convexHull(contour))
        fill = area / (math.pi * radius * radius)
        if (circularity < MIN_CIRCULARITY or aspect > MAX_ASPECT
                or hull_area <= 0 or area / hull_area < MIN_DENSITY
                or fill < MIN_CIRCLE_FILL or 2 * radius < MIN_DIAMETER_320 * scale):
            continue
        # A clipped circle cannot provide trustworthy proportions or hole evidence.
        if x - radius < 2 or y - radius < 2 or x + radius >= width - 2 or y + radius >= height - 2:
            continue
        disk = np.zeros_like(raw)
        cv2.circle(disk, (round(x), round(y)), max(1, int(radius - 1)), 255, -1)
        coverage = cv2.countNonZero(cv2.bitwise_and(raw, disk)) / cv2.countNonZero(disk)
        if not MIN_YELLOW_COVERAGE <= coverage <= MAX_YELLOW_COVERAGE:
            continue
        # CAD/drawing ratio supplies scale-independent hole bounds. Foreshortening,
        # blur and manufacturing differences mean this is a range, not an exact size.
        x0, y0 = max(0, int(x-radius-2)), max(0, int(y-radius-2))
        x1, y1 = min(width, int(x+radius+3)), min(height, int(y+radius+3))
        raw_contours, hierarchy = cv2.findContours(raw[y0:y1, x0:x1], cv2.RETR_CCOMP,
                                                  cv2.CHAIN_APPROX_SIMPLE)
        holes = 0
        if hierarchy is not None:
            for hole, entry in zip(raw_contours, hierarchy[0]):
                if entry[3] < 0:
                    continue
                hole_area = cv2.contourArea(hole)
                ratio = math.sqrt(max(0, hole_area) / math.pi) / radius
                moments = cv2.moments(hole)
                if moments['m00'] <= 0:
                    continue
                hx = x0 + moments['m10'] / moments['m00']
                hy = y0 + moments['m01'] / moments['m00']
                if (0.35 * HOLE_TO_BALL_RATIO <= ratio <= 1.6 * HOLE_TO_BALL_RATIO
                        and math.hypot(hx-x, hy-y) < radius * 0.85):
                    holes += 1
        if holes < 2:
            continue
        candidates.append(dict(contour=contour, x=x, y=y, radius=radius,
                               circularity=circularity, aspect=aspect, coverage=coverage))
    return sorted(candidates, key=lambda c: c['radius'], reverse=True)


def runPipeline(image, llrobot):
    """Only return a target contour after three consecutive consistent images."""
    global _previous, _streak, _sequence, _last_time
    _sequence = (_sequence % 1000000000) + 1
    now = time.monotonic()
    candidates = find_candidates(image)
    chosen = candidates[0] if candidates else None
    if _previous is not None and now - _last_time <= 0.2:
        matches = [c for c in candidates
                   if math.hypot(c['x']-_previous['x'], c['y']-_previous['y'])
                   <= max(12, _previous['radius'])
                   and 0.70 <= c['radius']/_previous['radius'] <= 1.40]
        if len(matches) == 1:
            chosen = matches[0]
            _streak += 1
        else:
            _streak = 1 if chosen is not None else 0
    else:
        _streak = 1 if chosen is not None else 0
    _previous, _last_time = chosen, now
    packet = [5851, 1, 0, _sequence, 0, 0, 0, 0]
    output = np.empty((0, 1, 2), dtype=np.int32)
    if chosen is not None:
        packet[4:] = [chosen['circularity'], chosen['aspect'], chosen['coverage'],
                      2 * chosen['radius'] / image.shape[1]]
        if _streak >= CONFIRM_FRAMES:
            packet[2] = 1
            output = chosen['contour']
        cv2.drawContours(image, [chosen['contour']], -1,
                         (0, 255, 0) if packet[2] else (0, 165, 255), 2)
    return output, image, packet
