# ESP32-S3 onboard sticker detector

Source snapshot of the deployed ESPDet-Pico QAT camera application, including
the modified GC2145 camera driver and the exact selected model. The mission
uses this firmware by default; pulling this repository does not flash hardware.

## Hardware and model

- Yahboom camera: ESP32-S3, 4 MiB Flash, 2 MiB PSRAM, GC2145; pinout and the
  existing board identity guard are in `main/camera_board.hpp` and `app_main.cpp`.
- RGB letterbox input 320 x 320; INT8; active classes stocking, candy, flower,
  circle. Class ID 0 (tree) remains reserved and inactive.
- `main/model.espdl`: 502,192 bytes, SHA256
  `87d0260d141131289e39971538341cf2e5b9a6139528c2a11b33bdbda734a0ea`.
- Sensor profile `factory2024_qvga_yuv`; same-frame detection metadata and QVGA
  JPEG at `GET /mission/frame`; identity/heap/register status at `GET /status`.
- The deployed source predates this repository packaging. Its ten-frame
  hardware check measured 1015–1206 ms for capture plus inference and HTTP
  retrieval; this is not pure inference latency or a long-duration guarantee.

## Build without flashing

Use ESP-IDF **5.4.3** and its ESP32-S3 tools, then:

```sh
cd camera-firmware/esp32-s3
bash prepare-deps.sh
idf.py set-target esp32s3
idf.py build
```

`prepare-deps.sh` pins ESP-DL v3.3.15 at commit
`512ed0b0dc5f5320f3d9ca5a5aea189803f87f31`. The component manifest pins the
JPEG/FFT packages. The modified camera driver is vendored with its upstream
license. The root repository license and upstream dependency/model terms apply.
The embedded model is derived from the project's ESPDet-Pico training workflow.

For an existing offline SDK cache, pass `-DESP_DL_DIR=/path/to/esp-dl/esp-dl`
and `-DCAMERA_SUPPORT_COMPONENTS=/path/to/offline-components`, with
`IDF_COMPONENT_MANAGER=0`. That directory must contain components named
`dl_fft`, `esp_jpeg` and `esp_new_jpeg` (symlinks to the corresponding
`espressif__...` cache directories work). No build command here writes to a
connected board.

## Existing-device installation boundary

This application reads the existing `YAHBOOM` Wi-Fi settings from NVS; it does
not provision credentials. `partitions.csv` matches the existing camera layout.
There are no credentials, NVS dumps, full-chip backups or compiled application
binaries in this directory.

The validated installation workflow backed up the full 4 MiB chip, checked
identity and partition layout, wrote only the application at **0x10000**, and
verified that non-application bytes were unchanged. Preserve that workflow and
the device-specific backup when installing or rolling back. A generic full
`idf.py flash` is not the application-only procedure. This source snapshot is
not provisioning software for arbitrary ESP32 boards.

## Mission

```sh
bash slam/mission.sh start
```

The host bridge validates the model/board identity and matching JPEG hash,
converts detections to `/maze/stickers`, and supplies `/camera/image_raw` for
the UI and optional collection. It retains the original mission search and
annotated-photo behavior. Override a changed IP with
`--esp32-camera http://CAMERA_IP`; see `../../sticker-detection/README.md`.
