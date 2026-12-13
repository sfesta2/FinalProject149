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

On the ROS host, start navigation with the usual command from the repository root:

```sh
python3 maze-navigation-python/robot.py
```

The paired Mac waits while the robot drives. It opens the YOLO preview when the robot reaches a free cell adjacent to a marked wall and finishes facing that wall. After each photo or timeout, it closes the preview and stops sending camera frames to the Mac. The loaded model can be reused at the next stop. To run the original photo-only mode, add `--no-stickers`.

### Pair the Mac once

In the desktop Python environment above, from `sticker-detection/`, check that SSH works without a password prompt, then install the login agent:

```sh
ssh -o BatchMode=yes yahboom@172.20.10.5 true
python service.py yahboom@172.20.10.5 --install
```

If you currently use a password, connect to the robot network and use `ssh-copy-id yahboom@172.20.10.5` with your SSH public key, then repeat the check. The Mac must be logged in and able to reach the VM. The agent retries after network interruptions and uses ROS domain 40 (`--domain` to override). During a photo stop the relay subscribes to the VM's existing camera topic. If fresh ROS images stop arriving, it tries the camera driver’s configured Yahboom still-image endpoint during that stop. Logs are in `~/Library/Logs/maze-stickers.log`. Use this revision on both the ROS host and the Mac. Rerun the install command after switching the Mac to this revision to restart the existing watcher, or if you move the checkout or Python environment.

For an interactive SSH session with the same arrival trigger, run `python service.py yahboom@172.20.10.5` before navigation. Add `--preview` for continuous bench testing. Only one relay streams the camera per domain. To remove the login agent:

```sh
launchctl bootout "gui/$(id -u)/org.finalproject149.sticker-watch"
rm ~/Library/LaunchAgents/org.finalproject149.sticker-watch.plist
```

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

The images come from one photo of 19 stickers. Five were held out, one per class. The first stage trained for nine epochs on 360 synthetic scenes made from the other 14 stickers by changing their backgrounds, positions, scales and angles. The second stage added 180 crops of the original photo, with the five held-out stickers masked, and continued for 12 epochs. Validation used 70 synthetic scenes in stage one and added 30 photo crops in stage two.

The archive contains the exact images and YOLO labels for both stages and the test split. `data/source-boxes.json` records each sticker's split and its box in the original photo as `[left, top, right, bottom]`.

## Results

On 120 synthetic test images there were 272 labeled targets and 255 predicted boxes. At a confidence threshold of 0.40, 246 predictions matched the correct class with IoU of at least 0.50. This gives 96.5% precision and 90.4% recall. The sheet photo produced 19 correct detections. Performance on physical maze footage has not been measured.

[Training curves](results/loss.png) · [Stage one log](results/synthetic.csv) · [Stage two log](results/mixed.csv)

The detector was fine-tuned from [Ultralytics YOLO11n](https://docs.ultralytics.com/models/yolo11/). The checkpoint retains its upstream license metadata.
