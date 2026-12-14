# marker_detection_ros

ROS1 package for `YOLO + SignpostCNN` signpost detection and coarse 3D
localization.

## Structure

Active files:

- `scripts/marker_detection_node.py`
- `launch/marker_detection.launch`
- `config/marker_detection.yaml`
- `models/yolo_best.pt`
- `models/signpost_cnn_best.pth`
- `requirements_jetson_orin.md`

The package has been cleaned to keep a single runtime path. The old
template/contour-based detector is no longer part of the package.

## Topic Contract

Topic: `/marker_detection/detections`  
Type: `std_msgs/String`

Payload example:

```json
{"detections":[{"id":3,"x":0.12,"y":-0.03,"z":1.45}]}
```

Payload schema:

- `detections`: array of detections for the current frame
- `id`: detected signpost id, for example `3` for `S3`
- `x`: signpost center x in FCU/IMU frame, meters
- `y`: signpost center y in FCU/IMU frame, meters
- `z`: signpost center z in FCU/IMU frame, meters

No message is published for frames without detections.

## Runtime

Start the full pipeline with:

```bash
roslaunch marker_detection_ros marker_detection.launch
```

The launch file starts:

- `usb_cam`
- `marker_detection_node.py`
- `image_view` for `/marker_detection/image` and `/marker_detection/cnn_input` when `visualize:=true`

## Configuration

Main config:

- `config/marker_detection.yaml`

Model paths are package-relative by default:

```yaml
yolo_weights: "models/yolo_best.pt"
cnn_weights: "models/signpost_cnn_best.pth"
```

Relative paths are resolved against the `marker_detection_ros` package
directory at runtime, so the package can be moved to another workspace without
editing absolute paths.

Important parameters:

- `image_topic`
- `device`
- `half_precision`
- `imgsz`
- `yolo_conf`
- `cls_threshold`
- `sign_target_width_m`
- `sign_target_height_m`
- `distance_estimation_mode`
- `visualize` in `launch/marker_detection.launch` is the final switch for overlay/CNN preview publishing when launched via `roslaunch`

CNN classification uses 8-way softmax:

- `S1`, `S2`, `S3`, `S5`, `S6`, `S8`, `S10`
- `others`

At runtime, predictions of `others` or scores below `cls_threshold` are treated
as `unknown` and are not published.

## Position Estimate

The current node uses:

- YOLO bbox center as image center `(u, v)`
- bbox edge centers for rough depth estimation
- configured bbox physical width/height as the real-world target size
- camera intrinsics from `config/marker_detection.yaml`

By default, the runtime does not apply distortion correction. Depth is estimated
from bbox geometry, then transformed from camera frame to FCU/IMU frame using:

```text
p_imu = R(camera_to_imu) * p_camera + t(camera_to_imu)
```

This is a coarse estimate. If the YOLO box style changes, retune:

- `sign_target_width_m`
- `sign_target_height_m`

## Jetson Orin Notes

Detailed Jetson setup is documented in:

- `requirements_jetson_orin.md`

The default runtime configuration uses CUDA directly:

- `device: "cuda"` uses CUDA by default
- `half_precision: true` enables FP16 only on CUDA devices

### Install Runtime Dependencies on Orin

Install the Python packages into the same Python environment used by ROS.
For a standard ROS1 Noetic setup on Ubuntu 20.04, that is usually the system
`python3`.

1. Check JetPack/L4T:

```bash
dpkg-query --show nvidia-l4t-core
```

2. Install base runtime packages:

```bash
sudo apt update
sudo apt install -y nvidia-jetpack python3-pip python3-setuptools python3-wheel python3-opencv
python3 -m pip install --upgrade pip
```

3. Install PyTorch from NVIDIA's Jetson wheel matching your JetPack version.
Do not use the generic x86 PyPI wheel on Jetson.

Official references:

- https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html
- https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform-release-notes/pytorch-jetson-rel.html

Example workflow:

```bash
# Replace TORCH_INSTALL with the exact NVIDIA Jetson wheel URL for your
# JetPack version and Python ABI.
export TORCH_INSTALL='<paste_nvidia_jetson_torch_wheel_url_here>'
python3 -m pip install --no-cache-dir "$TORCH_INSTALL"
```

4. Install `torchvision` compatible with that Jetson PyTorch build.

Verify:

```bash
python3 -c "import torch, torchvision; print(torch.__version__); print(torchvision.__version__)"
```

5. Install `ultralytics`:

```bash
python3 -m pip install --no-cache-dir ultralytics
```

6. Prefer JetPack/system OpenCV first:

```bash
python3 -c "import cv2; print(cv2.__version__)"
```

If `cv2` already imports, do not additionally install `opencv-python`.

### Quick Verification

Run this in the same shell you will use for ROS:

```bash
python3 - <<'PY'
import cv2
import torch
import torchvision
import ultralytics
print("cv2", cv2.__version__)
print("torch", torch.__version__, "cuda", torch.cuda.is_available())
print("torchvision", torchvision.__version__)
print("ultralytics", ultralytics.__version__)
PY
```

## Deploy

Typical deploy flow:

```bash
cd ~/Code/ros/cam_ws
catkin_make
source devel/setup.bash
roslaunch marker_detection_ros marker_detection.launch
```
