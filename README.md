# FinalProject149

Start a mission on the ROS VM with:

```sh
bash slam/mission.sh start
```

The default uses **ESP32-S3 onboard QAT detection**, with the camera address
from Robot Manager. Choose this checkout's `data/` folder in the editor, set
the physical start/heading and Save map. To override the address, add
`--esp32-camera http://CAMERA_IP`. Stop with `bash slam/mission.sh stop`.

For camera setup, annotated results and explicit computer-YOLO alternatives,
see [Live robot camera](sticker-detection/README.md#live-robot-camera).

The deployed camera application source, modified sensor driver and selected
model are in [camera-firmware/esp32-s3](camera-firmware/esp32-s3/README.md).
Updating the repository does not reflash the camera.

For main-based SLAM positioning and automatic tasks, see [SLAM navigation](slam/README.md).
