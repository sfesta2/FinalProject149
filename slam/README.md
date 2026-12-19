# SLAM navigation from main

This branch starts at `main` (`7cfc317`). `Mission`, A*, target detection,
photographs and return remain the main implementation. The old `slam_robot.py`,
motion budgets and SLAM arrival-angle rejection are not part of this branch.

## Position and control

`pose_estimator.py` anchors the axle pose to time-stamped SLAM `/pose` fixes.
Wheel **forward velocity** from `/odom_raw` and IMU heading predict only the
motion since that fix. Neither raw-wheel heading nor the drifting fused
odometry position defines the long-term position. Prediction to current time
is limited to 1.25 seconds beyond measured feedback; missing/stale feedback
stops the action. After braking, the adapter waits for feedback captured after
the zero command before starting another action.

Main's speed bands, IMU turn loop, heading gain, steering limit and physical
turn sequence remain. Translation uses the predicted SLAM position. Turns use
a global target converted to a fixed IMU reference for that turn. Normal map
corrections are not rejected by fixed 3-degree or 5-cm gates. A completed move
must put the measured body in its intended cell before the mission advances.

`reference()` aligns the actual body center at the supplied start cell and
actual heading once. This transform is fixed for the mission, without snapping
poses to cell centers or repeatedly resetting the reference.

The separate calibrated scan branch preserves the vendor TF tree:

| Frame | Position along the robot's forward axis from the axle |
|---|---:|
| `base_footprint` (axle; SLAM `/pose`) | 0 m |
| `slam_body` (body center) | -0.056 m |
| `slam_laser` | -0.084 m |

Only the scan's frame label changes. Ranges, angles, intensities and capture
timestamps are preserved. Matcher parameters come from the recorded manual
validation (`smear=0.01`, search resolution `0.005`, queue `10`). The 2-cm SLAM
display map is separate from the unchanged 35-cm planning grid.

Obstacle checks use three distinct scans and the measured laser geometry at
capture time. A continuous facing box surface is occupied evidence; parallel
side walls alone are insufficient. Unknown/contradictory observations preserve
the prior coarse map. The pure box-face classifier and recorded fixture are
carried over from the independently tested perception work.

## Run

For normal use, run one command from the repository root:

```bash
bash slam/mission.sh start
```

It restores missing base/camera processes, starts a fresh SLAM map, waits for
feedback and starts the complete task. Camera recognition defaults to the
ESP32-S3 onboard QAT model; its HTTP address comes from the saved Robot Manager
camera IP. Add `--esp32-camera http://CAMERA_IP` to override the address.
The first validated camera frame is required before starting the motion task.
Use `--esp32-detector yolo` for computer YOLO on the new firmware's images, or
`--camera-backend legacy` for the original ROS camera driver/local YOLO path.
Keep this terminal open. In the editor,
select **this checkout's `data/` folder**, set the actual start/heading, then
click Save map. Existing maps are ignored. The camera address comes from the
saved Robot Manager configuration. Repeated starts do not create extra tasks.

Before carrying the robot to a new start, stop the task and mapping together:

```bash
bash slam/mission.sh stop
```

Wait for the stopped message, reposition the robot, then run `start` again.
Ctrl+C in the start terminal also stops both. Base/camera remain connected.
`bash slam/mission.sh status` shows the supervisor state. Logs are under
`data/.mission/`, including `task.log`, `mapper.log` and `preflight.log`.
For a startup/stop check without creating a motion task, use
`bash slam/mission.sh check`. Other SLAM stacks in the same ROS domain must
be stopped separately; this script only stops mapping/tasks from this checkout.

The individual entry points below remain available for diagnostics.

Run these commands on the ROS virtual machine in this checkout. The base stack
must be running in domain 40. Stop the previous SLAM mapper/scan bridge before
starting this map; `start-slam.sh` refuses another mapper. This launch starts
SLAM and scan geometry, **never a motion task**:

```bash
bash slam/start-slam.sh
```

If the base stack has also been stopped, use
`bash slam/start-slam.sh start_base:=true` instead. The default reuses an
already running base stack. Without its micro-ROS agent, the robot can answer
ping while `/imu`, `/odom_raw` and laser messages are all absent. If SLAM is
already running, restore only the base stack in a ROS/domain-40 terminal with
`ros2 launch microros_v2_bringup car_base.launch.py`; do not start another mapper.

Read-only feedback/geometry check (no `/cmd_vel` publisher):

```bash
bash slam/start-task.sh
```

To inspect the still-running manual-validation stack without changing it:

```bash
bash slam/start-task.sh --scan-topic /slam_validation/scan --body-frame slam_validation_body
```

The first motion validation reproduces all 21 recorded visits. Set the actual
starting `heading` in `data/manual-validation-route.json` before running; it is
deliberately unset because the physical heading must be known. Labels follow
the editor: A-D are x columns, 1-5 are y rows. In the user's rotated physical
view A1 is bottom-left, B1 is above A1, A2 is right of A1. Editor headings are
`0=right`, `1=up`, `2=left`, `3=down` (so physical-view B1 is editor heading 0,
and physical-view A2 is editor heading 3).

```bash
bash slam/start-task.sh --drive --route data/manual-validation-route.json
```

Full task from an explicit fresh editor map, including sticker photographs and
return to start:

```bash
bash slam/start-task.sh --drive --map /absolute/path/to/task.json
```

Or `bash slam/start-task.sh --drive` waits for a **new** editor submission to
this checkout's `data/` directory. A map already present when the process starts
is ignored. The editor and task must refer to the same checkout. Camera/YOLO
setup remains the main procedure in `sticker-detection/README.md`; a new Git
worktree may share the existing ignored `.venv-vm` environment. `--no-stickers`
uses main's ordinary-photo path, and `--external-stickers` uses its external
detector path. The motion preflight does not certify camera/detector readiness.

Interrupting, closing the terminal or receiving a feedback error publishes zero
velocity through the task's shutdown path. A process lock and ROS graph check
prevent concurrent copies/known manual controllers. There is no one-cell or
two-cell run quota. Logs are written to `data/navigation-trace.jsonl`; route
results go to `data/route-result.json`, full task outputs retain main's files.

## Validation

```bash
source /opt/ros/humble/setup.bash
source /home/yahboom/microros_ws/install/setup.bash
ROS_DOMAIN_ID=155 ROS_LOCALHOST_ONLY=1 python3 -m unittest discover -s maze-navigation-python -p 'test_*.py'
```

Tests cover delayed capture-time prediction, re-optimization at an unchanged
timestamp, curved motion, angle wrap, braking, stale data, body/axle geometry,
all route revisits, rectangular planning, new obstacles, photographs and return.
Adapter tests import ROS but do not create nodes or velocity publishers.
Only manual localization has been physically validated so far; automated motion
and the complete photo mission still require a supervised real-robot run.
