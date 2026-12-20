#!/usr/bin/env python3
"""Detect a specific object passing in front of the OV5647 camera.

Use an existing reference photograph:
    python3 FINAL/specific_object_detector.py --reference object.jpg

Or capture a reference crop from the centre of the camera:
    python3 FINAL/specific_object_detector.py --capture-reference

The reference crop is saved to FINAL/object_reference.jpg.
"""

from argparse import ArgumentParser
from pathlib import Path
import time

import cv2
import numpy as np
from picamera2 import Picamera2

WIDTH = 1280
HEIGHT = 720
DEFAULT_REFERENCE = Path(__file__).resolve().parent / "object_reference.jpg"


def parse_args() -> ArgumentParser:
    parser = ArgumentParser(description="Detect a specific object with a saved reference image")
    parser.add_argument("--reference", type=Path, default=DEFAULT_REFERENCE)
    parser.add_argument("--capture-reference", action="store_true")
    parser.add_argument("--threshold", type=float, default=0.65)
    parser.add_argument("--stable-frames", type=int, default=3)
    parser.add_argument("--max-drift", type=float, default=20.0)
    parser.add_argument("--roi", default="320,120,640,480")
    parser.add_argument("--debug", action="store_true")
    parser.add_argument("--show", action="store_true")
    return parser


def parse_roi(value: str) -> tuple[int, int, int, int]:
    parts = [int(item.strip()) for item in value.split(",")]
    if len(parts) != 4:
        raise ValueError("ROI must be: x,y,width,height")
    return tuple(parts)


def capture_reference(camera: Picamera2, roi: tuple[int, int, int, int], output: Path) -> np.ndarray:
    x, y, width, height = roi
    frame_bgr = camera.capture_array()
    frame_height, frame_width = frame_bgr.shape[:2]

    x = max(0, min(x, frame_width - 1))
    y = max(0, min(y, frame_height - 1))
    width = max(1, min(width, frame_width - x))
    height = max(1, min(height, frame_height - y))

    reference = frame_bgr[y : y + height, x : x + width].copy()
    if not cv2.imwrite(str(output), reference):
        raise RuntimeError(f"Could not save reference: {output}")
    print(f"Reference saved: {output} ({width}x{height})")
    return reference


def find_best_reference_match(frame_bgr: np.ndarray, reference: np.ndarray):
    """Return the best reference match across several scales."""
    frame_gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    reference_gray = cv2.cvtColor(reference, cv2.COLOR_BGR2GRAY)
    frame_height, frame_width = frame_gray.shape
    best = None

    for scale in np.linspace(0.5, 1.5, 11):
        scaled_width = max(20, int(reference_gray.shape[1] * scale))
        scaled_height = max(20, int(reference_gray.shape[0] * scale))
        if scaled_width >= frame_width or scaled_height >= frame_height:
            continue

        scaled = cv2.resize(reference_gray, (scaled_width, scaled_height), interpolation=cv2.INTER_AREA)
        result = cv2.matchTemplate(frame_gray, scaled, cv2.TM_CCOEFF_NORMED)
        _, score, _, location = cv2.minMaxLoc(result)

        if best is None or score > best[0]:
            best = (float(score), location[0], location[1], scaled_width, scaled_height)

    if best is None:
        return None

    score, x, y, width, height = best
    return {
        "score": score,
        "x": x,
        "y": y,
        "width": width,
        "height": height,
        "cx": x + width / 2.0,
        "cy": y + height / 2.0,
    }


def match_reference(frame_bgr: np.ndarray, reference: np.ndarray, threshold: float):
    """Find a reference match above the configured threshold."""
    match = find_best_reference_match(frame_bgr, reference)
    if match is None or match["score"] < threshold:
        return None
    return match


def main() -> None:
    args = parse_args().parse_args()
    roi = parse_roi(args.roi)

    camera = Picamera2()
    camera.configure(
        camera.create_video_configuration(
            main={"size": (WIDTH, HEIGHT), "format": "RGB888"}
        )
    )
    camera.start()
    time.sleep(1)

    try:
        if args.capture_reference:
            reference = capture_reference(camera, roi, args.reference)
        else:
            reference = cv2.imread(str(args.reference), cv2.IMREAD_COLOR)
            if reference is None:
                raise FileNotFoundError(
                    f"Reference not found: {args.reference}. "
                    "Use --capture-reference or provide --reference object.jpg"
                )
            print(f"Reference loaded: {args.reference}")

        positions = []
        print("Detection running. Press Ctrl+C to stop.")

        while True:
            frame_bgr = camera.capture_array()
            best_match = find_best_reference_match(frame_bgr, reference)
            match = best_match if best_match and best_match["score"] >= args.threshold else None

            if args.debug and best_match is not None:
                print(f"BEST SCORE={best_match['score']:.3f}")

            if match is None:
                positions.clear()
                if args.show:
                    cv2.imshow("Specific object detector", frame_bgr)
            else:
                positions.append((match["cx"], match["cy"]))
                if len(positions) > args.stable_frames:
                    positions.pop(0)

                stable = len(positions) == args.stable_frames
                if stable:
                    points = np.array(positions)
                    drift = float(np.max(np.ptp(points, axis=0)))
                    stable = drift <= args.max_drift

                if stable:
                    print(
                        f"OBJECT DETECTED score={match['score']:.2f} "
                        f"centre=({match['cx']:.0f},{match['cy']:.0f})"
                    )

                if args.show:
                    color = (0, 255, 0) if stable else (0, 165, 255)
                    cv2.rectangle(
                        frame_bgr,
                        (match["x"], match["y"]),
                        (match["x"] + match["width"], match["y"] + match["height"]),
                        color,
                        2,
                    )
                    cv2.putText(
                        frame_bgr,
                        f"score={match['score']:.2f}",
                        (match["x"], max(20, match["y"] - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        color,
                        2,
                    )
                    cv2.imshow("Specific object detector", frame_bgr)

            if args.show and cv2.waitKey(1) & 0xFF == ord("q"):
                break

    except KeyboardInterrupt:
        print("\nDetection stopped.")
    finally:
        camera.stop()
        camera.close()
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
