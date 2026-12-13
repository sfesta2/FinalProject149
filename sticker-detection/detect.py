import argparse
import json
import math
from pathlib import Path

import cv2


WEIGHTS = Path(__file__).with_name("stickers.pt")
CLASSES = ("tree", "stocking", "candy", "flower", "circle")
IMAGE_TYPES = {".png", ".jpg", ".jpeg", ".bmp", ".webp", ".tif", ".tiff"}


class StickerDetector:
    def __init__(self, model=WEIGHTS, confidence=0.40, iou=0.45):
        from ultralytics import YOLO
        self.model = YOLO(str(model))
        self.confidence = confidence
        self.iou = iou

    def detect(self, frame):
        h, w = frame.shape[:2]
        result = self.model.predict(frame, imgsz=512, rect=False, conf=self.confidence,
                                    iou=self.iou, verbose=False)[0]
        detections = []
        for x1, y1, x2, y2, score, cls in result.boxes.data.tolist():
            cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
            detections.append({
                "class": result.names[int(cls)], "confidence": round(score, 4),
                "xyxy": [round(v, 2) for v in (x1, y1, x2, y2)],
                "center_px": [round(cx, 2), round(cy, 2)],
                "offset_px": [round(cx - w / 2, 2), round(cy - h / 2, 2)],
            })
        return detections


def overlap(a, b):
    width = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    return intersection / max(area_a + area_b - intersection, 1e-6)


class CenterTracker:
    def __init__(self, target=None, tolerance=0.05, frames=5, horizontal_only=False):
        self.target, self.tolerance, self.frames = target, tolerance, frames
        self.horizontal_only = horizontal_only
        self.previous = None
        self.streak = 0
        self.frame_size = None

    def update(self, detections, w, h):
        candidates = [d for d in detections if self.target in (None, d["class"])]
        selected = None
        if self.previous and self.frame_size == (w, h):
            matches = [(overlap(self.previous["xyxy"], d["xyxy"]), d)
                       for d in candidates if d["class"] == self.previous["class"]]
            score, match = max(matches, key=lambda pair: pair[0], default=(0, None))
            if score >= 0.25:
                selected = match
        if selected is None:
            self.streak = 0
            selected = min(candidates, default=None,
                           key=lambda d: math.hypot(d["offset_px"][0] / w, d["offset_px"][1] / h))
        self.previous, self.frame_size = selected, (w, h)
        tx = self.tolerance * w
        ty = h / 2 if self.horizontal_only else self.tolerance * h
        aligned = False
        if selected is not None:
            dx, dy = selected["offset_px"]
            aligned = abs(dx) <= tx and abs(dy) <= ty
        self.streak = self.streak + 1 if aligned else 0
        return {"frame_size": [w, h], "frame_center_px": [w / 2, h / 2],
                "tolerance_px": [round(tx, 2), round(ty, 2)], "detections": detections,
                "selected": selected, "aligned": aligned, "centered_frames": self.streak,
                "found": self.streak >= self.frames}


def draw(frame, state):
    out = frame.copy()
    origin = tuple(map(round, state["frame_center_px"]))
    tx, ty = map(round, state["tolerance_px"])
    x, y = origin
    cv2.rectangle(out, (x - tx, y - ty), (x + tx, y + ty), (190, 190, 190), 1)
    cv2.drawMarker(out, origin, (255, 255, 255), cv2.MARKER_CROSS, 20, 2)
    for det in state["detections"]:
        x1, y1, x2, y2 = map(round, det["xyxy"])
        cx, cy = map(round, det["center_px"])
        color = (45, 210, 255) if det is state["selected"] else (80, 210, 90)
        label = f"{det['class']} {det['confidence']:.2f} ({cx}, {cy})"
        cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)
        cv2.circle(out, (cx, cy), 4, color, -1)
        pos = (x1, max(18, y1 - 5))
        cv2.putText(out, label, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, label, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
    status = "NO TARGET"
    if state["selected"]:
        dx, dy = state["selected"]["offset_px"]
        cv2.line(out, origin, tuple(map(round, state["selected"]["center_px"])), (255, 255, 255), 1)
        status = "ALIGNED" if state["aligned"] else "TRACKING"
        if state["found"]:
            status = "FOUND"
        status = f"{status}  dx={dx:+.0f} dy={dy:+.0f}"
    cv2.putText(out, status, (8, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (40, 195, 245), 2)
    return out


def main():
    parser = argparse.ArgumentParser(description="Detect maze stickers and report their centers.")
    parser.add_argument("--source", default="0", help="image, video, stream URL, or camera index")
    parser.add_argument("--target", choices=CLASSES)
    parser.add_argument("--model", type=Path, default=WEIGHTS)
    parser.add_argument("--confidence", type=float, default=0.40)
    parser.add_argument("--tolerance", type=float, default=0.05)
    parser.add_argument("--frames", type=int, default=5)
    parser.add_argument("--save", type=Path, help="annotated image or MP4 output")
    parser.add_argument("--jsonl", action="store_true")
    parser.add_argument("--no-window", action="store_true")
    args = parser.parse_args()
    if not (0 < args.confidence < 1 and 0 < args.tolerance < 0.5 and args.frames >= 1):
        parser.error("Check --confidence, --tolerance and --frames.")
    source = Path(args.source)
    still = source.is_file() and source.suffix.lower() in IMAGE_TYPES
    if args.save:
        if args.save.resolve() == source.resolve():
            parser.error("Choose an output different from the input.")
        if args.save.suffix.lower() not in (IMAGE_TYPES if still else {".mp4"}):
            parser.error("Use an image extension for a still or .mp4 for a video.")
        args.save.parent.mkdir(parents=True, exist_ok=True)
    detector = StickerDetector(args.model, args.confidence)
    tracker = CenterTracker(args.target, args.tolerance, args.frames)
    cap = None if still else cv2.VideoCapture(int(args.source) if args.source.isdecimal() else args.source)
    writer = None
    index = 0
    try:
        while True:
            frame = cv2.imread(str(source)) if still else cap.read()[1]
            if frame is None:
                if index == 0:
                    raise SystemExit(f"Could not read {args.source}")
                break
            h, w = frame.shape[:2]
            state = tracker.update(detector.detect(frame), w, h)
            state["frame"] = index
            if still or args.jsonl:
                print(json.dumps(state), flush=True)
            annotated = draw(frame, state)
            if args.save and still and not cv2.imwrite(str(args.save), annotated):
                raise OSError(f"Could not write {args.save}")
            if args.save and not still:
                if writer is None:
                    fps = cap.get(cv2.CAP_PROP_FPS)
                    writer = cv2.VideoWriter(str(args.save), cv2.VideoWriter_fourcc(*"mp4v"),
                                             fps if 0 < fps <= 120 else 20, (w, h))
                    if not writer.isOpened():
                        raise OSError(f"Could not write {args.save}")
                writer.write(annotated)
            index += 1
            if not args.no_window:
                cv2.imshow("Maze stickers", annotated)
                if cv2.waitKey(0 if still else 1) & 0xff in (27, ord("q")):
                    break
            if still:
                break
    finally:
        if cap is not None:
            cap.release()
        if writer is not None:
            writer.release()
        if not args.no_window:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
