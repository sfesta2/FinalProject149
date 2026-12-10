import argparse
from pathlib import Path

from ultralytics import YOLO


ROOT = Path(__file__).resolve().parent


def stop_after_nine(trainer):
    # The first run stopped after epoch 9 of its 22-epoch cosine schedule.
    if trainer.epoch + 1 == 9:
        trainer.stop = True


def train(initial_weights, device):
    shared = dict(
        project=str(ROOT / "runs"), device=device, imgsz=384, batch=16, workers=0,
        optimizer="AdamW", lrf=0.10, warmup_epochs=1, cos_lr=True,
        weight_decay=0.0005, freeze=6, seed=715, patience=8, amp=False,
        mosaic=0.25, translate=0.06, scale=0.15, degrees=5, fliplr=0.25,
        hsv_h=0.008, hsv_s=0.24, hsv_v=0.22,
    )
    model = YOLO(initial_weights)
    model.add_callback("on_fit_epoch_end", stop_after_nine)
    model.train(data=str(ROOT / "data/synthetic.yaml"), name="synthetic",
                epochs=22, lr0=0.0015, close_mosaic=4, **shared)

    model = YOLO(model.trainer.best)
    model.train(data=str(ROOT / "data/mixed.yaml"), name="mixed",
                epochs=12, lr0=0.00075, close_mosaic=3, **shared)
    return model.trainer.best


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Train the five-class sticker detector.")
    parser.add_argument("--weights", default="yolo11n.pt", help="initial YOLO11n weights")
    parser.add_argument("--device", help="cpu, mps, or a CUDA device number")
    args = parser.parse_args()
    if not (ROOT / "data/images/train").is_dir():
        parser.error("Extract data/scenes.zip into data/ first.")
    print(train(args.weights, args.device))
