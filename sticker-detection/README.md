# Maze sticker detection

The default mission uses the camera's ESPDet-Pico QAT model for four active
classes: stocking, candy, flower and circle. Tree is inactive in that model.
The optional computer YOLO11n workflow below retains the original five class
IDs, including tree. The candy class covers standalone candy canes. A candy
cane printed on a stocking is part of the stocking.

Run these commands from `sticker-detection/`. Tested with Python 3.12 and PyTorch 2.8.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python detect.py --source sample.jpg --no-window --save result.jpg
```

The image command draws the boxes and prints their coordinates in the original image. For a video, use `--source clip.mp4 --target candy --jsonl --no-window --save result.mp4`. Each frame reports the selected box's center and its pixel offset from the image center. Positive offsets mean right and down. The default confidence threshold is 0.40. The target must stay within 5% of the frame width and height from center for five consecutive frames to set `found`.

## Live robot camera

### Default: ESP32 onboard inference

On the ROS Humble VM, the standard mission command uses the camera's deployed
ESPDet-Pico INT8 QAT model. It does not load the VM's ONNX detector:

```sh
bash slam/mission.sh start
```

The saved Robot Manager camera IP is used automatically. Its legacy
`http://IP:81/stream` setting is converted to the firmware API at `http://IP`.
Override a changed address with `--esp32-camera http://CAMERA_IP`. No Wi-Fi
credentials are stored in this repository. A validated camera frame and the
sensor/SLAM preflight are required before the motion task starts.

The bridge needs ROS `cv_bridge`, OpenCV and NumPy, available in the vendor VM.
If `sticker-detection/.venv-vm/bin/python` exists, it is used; otherwise the
system Python is used. Model identity, frame sequence, JPEG size/hash and boxes
are validated before results reach `/maze/stickers`. Existing class-unique
search and annotated-photo behavior remain in the navigation task.

Explicit alternatives:

```sh
# Computer YOLO on the new firmware's frames (requires the CPU runtime below):
bash slam/mission.sh start --esp32-detector yolo

# Original ROS camera driver and local YOLO, for the old camera firmware:
bash slam/mission.sh start --camera-backend legacy
```

There is no automatic fallback to another detector. Inspect
`data/.mission/esp32_camera.log` for the actual backend and camera errors.
The matching firmware source and model are in
[`camera-firmware/esp32-s3`](../camera-firmware/esp32-s3/README.md).

### Optional computer YOLO runtime

For explicit computer inference, set up the CPU runtime once per checkout
(ROS Humble, system Python 3.10):

```sh
/usr/bin/python3 -m venv --system-site-packages sticker-detection/.venv-vm
sticker-detection/.venv-vm/bin/python -m pip install 'numpy<2' 'onnxruntime==1.20.1'
```

The older standalone entry point below still uses local VM YOLO. The standard
SLAM mission entry point above defaults to onboard inference. Use the usual ROS
terminal and domain for your robot. From the repository root run:

```sh
python3 maze-navigation-python/robot.py
```

After navigation reaches the photo cell and finishes turning toward the target, it starts a local CPU process using `stickers.onnx`. The process reads the VM’s ROS camera topic and reports boxes and center offsets to navigation. If fresh ROS images stop arriving, it tries the camera driver’s still-image endpoint. Completing or pausing the photo stop releases the camera subscription and stops the process. A retry launches it again. Use `--no-stickers` for ordinary photos.

For the optional Mac workflow, start `python service.py yahboom@172.20.10.5` from the desktop detector environment and pass `--external-stickers` to navigation on the VM. Use `--preview` on the Mac for a standalone continuous preview.

Each target in one mission must have a different detected class. At a photo stop, navigation considers all detections in each fresh frame and chooses the highest-confidence class not already assigned to a completed target. The default confidence threshold is 0.40; the sticker may appear anywhere in the frame. A previously used class does not complete another target, even when the detector selects it ahead of a new class in the same frame. A new map clears the class assignments; retrying a paused target preserves them.

The accepted photo includes boxes, class names and confidence scores for the visible detections, plus a banner naming the class assigned to this target. Navigation saves the photo and class metadata immediately after each successful target, so the website can show them before the robot returns home. `data/results.json` includes `class`, `confidence` and `detections` alongside the existing target, position and image filename. A missing or corrupt JPEG keeps the target pending and searching; it is never reported as a completed recognition.

Fresh frames containing only previously used classes, no detections or an unusable photo advance the horizontal sweep in 10° steps between 35° and 90° at a fixed tilt of −75°. Frames captured before the 0.4-second pan-settling cutoff, older than two seconds, repeated or outside the current photo stop are ignored. The sweep continues while fresh detector frames arrive, until a new class with a valid photo is found or the mission is stopped. If no fresh detector frames arrive for 30 seconds, or the detector exits, the target remains pending and the search pauses. After restoring the camera/detector, retry from the ROS host in the mission's domain:

```sh
ros2 service call /maze/retry_photo std_srvs/srv/Trigger '{}'
```

### Debugging a photo stop

ROS logs tagged `[stickers]` include the target, model startup, camera source, published results, frame age, scan commands, detection confidence and the return to navigation. A timeout records how many results arrived, how many were empty and how many were rejected. With ROS Humble's default logging configuration, read the latest events on the VM with:

```sh
grep -hF '[stickers]' "${ROS_LOG_DIR:-${ROS_HOME:-$HOME/.ros}/log}"/*.log | sort -k2,2 | tail -60
```

## Training

### Collect a mission for reviewed training data

```sh
bash slam/mission.sh start --collect-training
```

Save a new map as usual. A passive side process samples `/camera/image_raw` at up to one image per second and preferentially keeps the exact unannotated JPEG from a photo-stop detector result when available. It publishes no robot or gimbal commands and does not run another detector. Stop with Ctrl+C or `bash slam/mission.sh stop`; collection stops with the mission manager. Ordinary starts and read-only checks do not collect images.

Each run creates `data/training-captures/<UTC-session>/` with `images/`, `manifest.jsonl`, `capture.json`, the navigation trace written during collection, and snapshots of available mission JSON files. ROS samples are saved as lossless PNGs of the driver's decoded image (the driver may resize the sensor image); detector JPEGs retain their original bytes. The manifest records source timestamps, dimensions, available predictions and latest received pose/command context. Pose timestamps are retained; this context is not a synchronized ground-truth position. Exact duplicate image bytes are skipped. Defaults limit each run to 1,800 images or 512 MiB of image data; reaching the limit stops image recording while navigation continues. `capture.json` reports counts, limits and completion state. The capture directory is ignored by Git.

All frames start as **unreviewed**, and predictions are explicitly not ground truth. Visually review the raw images before writing YOLO annotations: label every visible target instance, use empty labels only for confirmed target-free frames, and keep unclear/blurred frames out of training. Do not label a whole target stop using its expected target name. Select diverse hard negatives and positive views, and split by capture session or scene before training so nearby frames do not leak into validation/test. A single mission is useful collection, not proof of model improvement; evaluate false positives and per-class recall on separate reviewed scenes before replacing the live model.

```sh
python -m zipfile -e data/scenes.zip data
python train.py --device cpu
```

Use `--device mps` on Apple Silicon or `--device 0` for CUDA. The first run downloads pretrained YOLO11n weights. New checkpoints go under `runs/`. The supplied `stickers.pt` is already trained.

The first two training stages used one photo of 19 stickers. Five were held out, one per class. The first stage trained for nine epochs on 360 synthetic scenes made from the other 14 stickers by changing their backgrounds, positions, scales and angles. The second stage added 180 crops of the original photo, with the five held-out stickers masked, and continued for 12 epochs. Validation used 70 synthetic scenes in stage one and added 30 photo crops in stage two.

The archive contains the exact images and YOLO labels for both stages and the test split. `data/source-boxes.json` records each sticker's split and its box in the original photo as `[left, top, right, bottom]`.

## Legacy computer model results

The shipped weights add 18 epochs of fine-tuning on 40 labeled robot-camera frames, 66 resized or blurred variants, and 60 examples from the earlier training data. The 40 original frames include seven empty views. The model retains the five class IDs and the 512 × 512 ONNX input.

On 24 held-out frames from the same capture session, the original and updated models matched 8 and 18 of 19 stickers, respectively (confidence 0.40, matching IoU 0.50, ROS relay JPEG quality 80). The updated model missed one tree clipped at the right edge. Both models gave zero detections on the five empty frames. On the earlier 120-image synthetic test, matches changed from 246 to 242 of 272 and false positives from nine to five. New maze layouts and complete navigation runs require separate evaluation.

[Training curves](results/loss.png) · [Stage one log](results/synthetic.csv) · [Stage two log](results/mixed.csv)

The detector was fine-tuned from [Ultralytics YOLO11n](https://docs.ultralytics.com/models/yolo11/). The checkpoint retains its upstream license metadata.
