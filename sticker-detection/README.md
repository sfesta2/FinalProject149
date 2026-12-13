# Maze sticker detection

YOLO11n detects five sticker types: tree, stocking, candy cane, flower, and circle. The candy class covers standalone candy canes. A candy cane printed on a stocking is part of the stocking.

Run these commands from `sticker-detection/`. Tested with Python 3.12 and PyTorch 2.8.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python detect.py --source sample.jpg --no-window --save result.jpg
```

The image command draws the boxes and prints their coordinates in the original image. For a video, use `--source clip.mp4 --target candy --jsonl --no-window --save result.mp4`. Each frame reports the selected box's center and its pixel offset from the image center. Positive offsets mean right and down. The default confidence threshold is 0.40. The target must stay within 5% of the frame width and height from center for five consecutive frames to set `found`.

## Live robot camera

In the desktop Python environment above, start the preview from `sticker-detection/`:

```sh
python service.py yahboom@172.20.10.5
```

The window shows the camera image, sticker boxes and pixel offsets. The program starts a small relay over SSH on the ROS 2 Humble host (domain 40). It subscribes to the existing `/camera/image_raw` topic and sends the latest frame as JPEG, at most 10 times per second. YOLO runs on the desktop. Press Q in the window or Ctrl-C in the terminal to stop. Use `--no-window` for headless operation.

To start the preview **and a navigation mission** together, supply the path to this checkout on the ROS host. The normal camera and base drivers should already be running. A pending `data/map.json` can start the robot immediately.

```sh
python service.py yahboom@172.20.10.5 --nav-dir /path/to/FinalProject149
```

If you start navigation separately, use the preview command above and run `python3 maze-navigation-python/robot.py --stickers` on the ROS host. Use one navigation process per robot. Closing the desktop program also stops a navigation process started with `--nav-dir`.

At each marked wall the robot stops, faces the wall and uses the pan/tilt camera to center a visible sticker. Maps specify wall cells, so any of the five sticker classes can confirm a target. After five fresh centered detections it keeps that frame with its box and center, and resumes the route. If 15 seconds pass without confirmation, it pauses with the target still pending. After restoring the detector or moving the sticker into view, retry from the ROS host in the mission's domain:

```sh
ros2 service call /maze/retry_photo std_srvs/srv/Trigger '{}'
```

## Training

```sh
python -m zipfile -e data/scenes.zip data
python train.py --device cpu
```

Use `--device mps` on Apple Silicon or `--device 0` for CUDA. The first run downloads pretrained YOLO11n weights. New checkpoints go under `runs/`. The supplied `stickers.pt` is already trained.

The images come from one photo of 19 stickers. Five were held out, one per class. The first stage trained for nine epochs on 360 synthetic scenes made from the other 14 stickers by changing their backgrounds, positions, scales and angles. The second stage added 180 crops of the original photo, with the five held-out stickers masked, and continued for 12 epochs. Validation used 70 synthetic scenes in stage one and added 30 photo crops in stage two.

The archive contains the exact images and YOLO labels for both stages and the test split. `data/source-boxes.json` records each sticker's split and its box in the original photo as `[left, top, right, bottom]`.

## Results

On 120 synthetic test images there were 272 labeled targets and 255 predicted boxes. At a confidence threshold of 0.40, 246 predictions matched the correct class with IoU of at least 0.50. This gives 96.5% precision and 90.4% recall. The sheet photo produced 19 correct detections. Performance on physical maze footage has not been measured.

[Training curves](results/loss.png) · [Stage one log](results/synthetic.csv) · [Stage two log](results/mixed.csv)

The detector was fine-tuned from [Ultralytics YOLO11n](https://docs.ultralytics.com/models/yolo11/). The checkpoint retains its upstream license metadata.
