# Jetson Orin Runtime Setup

This package runs a Python ROS1 node and needs its runtime dependencies
installed into the same Python environment used by ROS.

For a standard ROS1 Noetic setup on Ubuntu 20.04, that is usually the system
`python3`.

## Target Environment

This guide targets the following configuration:

| Item    | Value                          |
|---------|--------------------------------|
| Device  | Jetson Orin NX                 |
| L4T     | 35.6.4 (JetPack 5.1.5)        |
| CUDA    | 11.4.315                       |
| Python  | 3.8 (Ubuntu 20.04 / ROS Noetic default) |

## 1. Check JetPack / L4T

```bash
dpkg-query --show nvidia-l4t-core
```

Record the installed L4T version before choosing any wheel.

## 2. Install Base Packages

```bash
sudo apt update
sudo apt install -y \
  nvidia-jetpack \
  python3-pip \
  python3-setuptools \
  python3-wheel \
  python3-opencv

python3 -m pip install --upgrade pip
```

Notes:

- `python3-opencv` is preferred on Jetson.
- If `python3 -c "import cv2"` already works, do not add `opencv-python`
  unless you have a real reason.

## 3. Install PyTorch for Jetson

Do not use the generic x86 PyPI wheel on Jetson.

L4T 35.6.4 belongs to the JetPack 5.1.x family and is binary-compatible with
L4T 35.4.1 wheels. The recommended wheel for Python 3.8 / CUDA 11.4 is
PyTorch 2.1.0:

```bash
wget https://developer.download.nvidia.com/compute/redist/jp/v512/pytorch/torch-2.1.0a0+41361538.nv23.06-cp38-cp38-linux_aarch64.whl
python3 -m pip install --no-cache-dir torch-2.1.0a0+41361538.nv23.06-cp38-cp38-linux_aarch64.whl
```

> **If the URL above returns 404**, find the correct wheel from one of these
> sources and look for a wheel matching **JetPack 5.1.x / L4T 35.x /
> Python 3.8 / aarch64**:
>
> - https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html
> - https://elinux.org/Jetson_Zoo#Pytorch
> - https://forums.developer.nvidia.com/t/pytorch-for-jetson-version-archive/80000

## 4. Install torchvision

Install a `torchvision` build compatible with the installed Jetson PyTorch
wheel. For PyTorch 2.1.0, build torchvision 0.16.0 from source:

```bash
sudo apt install -y libjpeg-dev zlib1g-dev libpython3-dev
git clone --branch v0.16.0 https://github.com/pytorch/vision torchvision
cd torchvision
export BUILD_VERSION=0.16.0
python3 setup.py install --user
cd ..
```

**PyTorch ↔ torchvision version compatibility:**

| PyTorch | torchvision |
|---------|-------------|
| 2.1.x   | 0.16.x      |
| 2.0.x   | 0.15.x      |
| 1.13.x  | 0.14.x      |

Verify:

```bash
python3 -c "import torch, torchvision; print(torch.__version__); print(torchvision.__version__)"
```

## 5. Install ultralytics

```bash
python3 -m pip install --no-cache-dir ultralytics
```

## 6. Verify the Runtime

Run this in the same shell that will later run ROS:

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

Expected outcome:

- `cv2` imports successfully
- `torch.cuda.is_available()` returns `True`
- `torch`, `torchvision`, and `ultralytics` all import in the same Python
  interpreter used by ROS

## 7. Common Failure Mode

If all imports work in one shell but the ROS node still fails with
`ModuleNotFoundError`, ROS is probably using a different Python environment.

Check:

```bash
which python3
python3 -c "import sys; print(sys.executable)"
```

Then make sure ROS launches with that same interpreter and package set.

## Common Issues

| Problem | Solution |
|---------|----------|
| `torch.cuda.is_available()` returns `False` | Likely installed x86 wheel instead of Jetson wheel; reinstall with Jetson-specific wheel |
| Python version mismatch | Wheel filename contains `cp38` for Python 3.8; match to your Python version |
| pip install torch architecture incompatible | Ensure the wheel is `linux_aarch64` |
| ROS node `ModuleNotFoundError` | ROS may be using a different Python path; check with `which python3` |
