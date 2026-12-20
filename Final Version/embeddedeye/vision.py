"""Detection of ONE coloured target (hardware-free: testable on any PC)."""
from collections import namedtuple

import cv2
import numpy as np

from embeddedeye import config

Target = namedtuple("Target", "cx cy area bbox ex ey")
_KERNEL = np.ones((5, 5), np.uint8)


def colour_mask(bgr, ranges):
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _KERNEL)    # remove noise
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _KERNEL)   # fill holes
    return mask


def find_target(bgr, ranges, min_area=config.MIN_AREA_PX):
    """Largest colour blob. Return (Target or None, mask).

    ex, ey: normalized error in [-1, 1] relative to the image centre
            (ex > 0: target to the right; ey > 0: target below)."""
    mask = colour_mask(bgr, ranges)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask
    c = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(c)
    m = cv2.moments(c)
    if area < min_area or m["m00"] == 0:
        return None, mask
    cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
    h, w = bgr.shape[:2]
    return Target(cx, cy, area, cv2.boundingRect(c), (cx - w / 2) / (w / 2), (cy - h / 2) / (h / 2)), mask


def draw(bgr, target, state, pan_deg, tilt_deg, colour):
    """Draw the centre, dead zone, target, and state on the image (in place)."""
    h, w = bgr.shape[:2]
    dx, dy = int(config.DEAD_ZONE * w / 2), int(config.DEAD_ZONE * h / 2)
    cv2.rectangle(bgr, (w // 2 - dx, h // 2 - dy), (w // 2 + dx, h // 2 + dy), (255, 255, 255), 1)
    cv2.drawMarker(bgr, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
    if target is not None:
        x, y, bw, bh = target.bbox
        cv2.rectangle(bgr, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
        cv2.circle(bgr, (int(target.cx), int(target.cy)), 5, (0, 0, 255), -1)
    cv2.putText(bgr, f"{colour} | {state} | pan {pan_deg:+.1f} tilt {tilt_deg:+.1f}",
                (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    return bgr
