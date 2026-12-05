# Camera node
`ros2 run camera_ros camera_node --ros-args   -p width:=640   -p height:=480   -p framerate:=30.0   -p format:=RGB888`

To give user permission to camera, `sudo usermod -aG video $USER
# log out and back in (or reboot); `newgrp video` works for the current shell only`

Calibration file error is expected. Images will publish as usual. To remove error, `sudo apt install ros-humble-camera-calibration
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
  --ros-args -r image:=/camera/image_raw -r camera:=/camera`.