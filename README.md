# xiao_camera_driver

ROS 2 Python driver for **Seeed Studio XIAO ESP32S3 Sense** camera over HTTP stream.

This package connects to camera firmware that exposes:
- MJPEG stream endpoint (default: `http://<camera_ip>:81/stream`)
- control endpoint (default: `http://<camera_ip>:80/control?var=...&val=...`)

It publishes:
- `/xiao/camera/image_raw` (`sensor_msgs/msg/Image`)

## Hardware and Firmware

Target board:
- Seeed Studio XIAO ESP32S3 Sense

Useful references you provided:
- Seeed Wiki (camera usage):
  - https://wiki.seeedstudio.com/cn/xiao_esp32s3_camera_usage/
- Arduino firmware repo (recommended for this driver):
  - https://github.com/limengdu/SeeedStudio-XIAO-ESP32S3-Sense-camera/tree/main/CameraWebServer_for_esp-arduino_2.0.x
- On-board native ROS path (micro-ROS):
  - https://github.com/2b-t/esp32s3-microros

### Compatibility Note

This `xiao_camera_driver` is designed for the **HTTP CameraWebServer** style firmware.

If you switch to on-board native micro-ROS publishing on ESP32S3, the architecture changes:
- you may not need this HTTP bridge package,
- or you need a different ROS-side integration path.

## Workspace Layout

Typical package path:
- `~/OV3660_ws/src/xiao_camera_driver`

Key files:
- `xiao_camera_driver/http_camera_node.py`
- `launch/camera_driver.launch.py`
- `config/params.yaml`

## Dependencies

Python runtime dependencies used by the node:
- `rclpy`
- `sensor_msgs`
- `cv_bridge`
- `opencv-python` (via `cv2`)
- `requests`
- `PyYAML`

System dependencies (example on Ubuntu + ROS 2):

```bash
sudo apt update
sudo apt install -y ros-$ROS_DISTRO-cv-bridge ros-$ROS_DISTRO-sensor-msgs python3-opencv python3-requests python3-yaml
```

## Quick Start

### 1. Flash camera firmware to XIAO ESP32S3 Sense

Use Arduino IDE and the CameraWebServer example from:
- https://github.com/limengdu/SeeedStudio-XIAO-ESP32S3-Sense-camera/tree/main/CameraWebServer_for_esp-arduino_2.0.x

After boot, confirm camera IP address from serial monitor / router.

need to notice:
in the firmware code, the following config of network should be changed to fit your network
`
const char *ssid = "your network name";
const char *password = "password";
`

### 2. Configure parameters

Edit:
- `config/params.yaml`

Important fields:
- `camera_ip`
- `stream_port` (default `81`)
- `control_port` (default `80`)
- `framesize` (e.g. `HVGA`, `VGA`, `HD`)

### 3. Build once

From workspace root:

```bash
cd ~/OV3660_ws
colcon build
source install/setup.bash
```

### 4. Run

```bash
ros2 launch xiao_camera_driver camera_driver.launch.py
```

### 5. Verify

```bash
ros2 topic list | grep xiao
ros2 topic hz /xiao/camera/image_raw
```

(Optional)

```bash
rqt_image_view
```

Then select `/xiao/camera/image_raw`.

## Parameter Behavior (Important)

Current behavior in this package:
- The node tries to load defaults from `src/xiao_camera_driver/config/params.yaml` at startup.
- Therefore, for parameter-only changes in YAML:
  - edit YAML,
  - restart node,
  - no rebuild required.

When rebuild is still needed:
- you changed Python code, launch files, or package metadata.

## Runtime Parameter Updates

You can update many parameters at runtime via ROS 2 params.

Examples:

```bash
ros2 param set /http_camera_node brightness 1
ros2 param set /http_camera_node contrast -1
ros2 param set /http_camera_node framesize VGA
```

The node maps ROS parameters to camera HTTP control API (`/control?var=<name>&val=<value>`).


## Notes

- `srv/SetCameraParam.srv` exists in this repository, but service wiring is not currently active in the node implementation.
- License and package metadata in `package.xml` are still placeholders and can be improved for release.
