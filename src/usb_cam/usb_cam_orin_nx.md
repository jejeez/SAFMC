### USB Camera Setup for Orin NX

Compile `usb_cam` from source

```bash
cd ~/aeromaze/cam_ws/src
git clone https://github.com/ros-drivers/usb_cam.git
cd usb_cam
git checkout 0.3.7
```

Install the dependencies:
```bash
sudo apt remove -y libpostproc-dev
sudo apt install -y pkg-config libavcodec-dev libswscale-dev libavutil-dev ffmpeg
sudo apt install -y ros-noetic-camera-info-manager ros-noetic-image-view v4l-utils
```

and compile the `usb_cam` pkg:
```bash
cd ~/aeromaze/cam_ws
catkin build
```
