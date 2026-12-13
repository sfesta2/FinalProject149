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

Navigation runs YOLO on the same Ubuntu VM as `robot.py`. From the repository root, set up the CPU runtime once per checkout (ROS Humble, system Python 3.10):

```sh
/usr/bin/python3 -m venv --system-site-packages sticker-detection/.venv-vm
sticker-detection/.venv-vm/bin/python -m pip install 'numpy<2' 'onnxruntime==1.20.1'
```

Use the usual ROS terminal and domain for your robot. From the repository root run:

```sh
python3 maze-navigation-python/robot.py
```

After navigation reaches the photo cell and finishes turning toward the target, it starts a local CPU process using `stickers.onnx`. The process reads the VM’s ROS camera topic and reports boxes and center offsets to navigation. If fresh ROS images stop arriving, it tries the camera driver’s still-image endpoint. Completing or pausing the photo stop releases the camera subscription and stops the process. A retry launches it again. Use `--no-stickers` for ordinary photos.

For the optional Mac workflow, start `python service.py yahboom@172.20.10.5` from the desktop detector environment and pass `--external-stickers` to navigation on the VM. Use `--preview` on the Mac for a standalone continuous preview.

At each photo stop, the gimbal first looks straight along the calibrated home direction. An empty frame advances a horizontal sweep in 10-degree steps. It reverses at each limit (35° and 90° with the current home of 80°). A visible sticker interrupts the sweep. The gimbal corrects horizontal offset while keeping the map-start tilt of −75° fixed. After a pan command it allows 0.4 seconds to settle before accepting a frame.

Any of the five sticker classes can confirm a marked wall. Five fresh detections of the same sticker within 5% of the image width from the vertical centerline confirm the photo, regardless of height. Navigation saves the annotated frame, returns the pan to home, and resumes. After 30 seconds without confirmation, the detector goes idle and the target remains pending. After restoring the detector or moving the sticker into view, retry from the ROS host in the mission's domain:

```sh
ros2 service call /maze/retry_photo std_srvs/srv/Trigger '{}'
```

## Training

```sh
python -m zipfile -e data/scenes.zip data
python train.py --device cpu
```

Use `--device mps` on Apple Silicon or `--device 0` for CUDA. The first run downloads pretrained YOLO11n weights. New checkpoints go under `runs/`. The supplied `stickers.pt` is already trained.

The first two training stages used one photo of 19 stickers. Five were held out, one per class. The first stage trained for nine epochs on 360 synthetic scenes made from the other 14 stickers by changing their backgrounds, positions, scales and angles. The second stage added 180 crops of the original photo, with the five held-out stickers masked, and continued for 12 epochs. Validation used 70 synthetic scenes in stage one and added 30 photo crops in stage two.

The archive contains the exact images and YOLO labels for both stages and the test split. `data/source-boxes.json` records each sticker's split and its box in the original photo as `[left, top, right, bottom]`.

## Results

The shipped weights add 18 epochs of fine-tuning on 40 labeled robot-camera frames, 66 resized or blurred variants, and 60 examples from the earlier training data. The 40 original frames include seven empty views. The model retains the five class IDs and the 512 × 512 ONNX input.

On 24 held-out frames from the same capture session, the original and updated models matched 8 and 18 of 19 stickers, respectively (confidence 0.40, matching IoU 0.50, ROS relay JPEG quality 80). The updated model missed one tree clipped at the right edge. Both models gave zero detections on the five empty frames. On the earlier 120-image synthetic test, matches changed from 246 to 242 of 272 and false positives from nine to five. New maze layouts and complete navigation runs require separate evaluation.

[Training curves](results/loss.png) · [Stage one log](results/synthetic.csv) · [Stage two log](results/mixed.csv)

The detector was fine-tuned from [Ultralytics YOLO11n](https://docs.ultralytics.com/models/yolo11/). The checkpoint retains its upstream license metadata.
