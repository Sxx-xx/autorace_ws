#!/bin/bash
# Lane camera: the Logitech C920 (11 cm up, 40 deg down), 432x240 (16:9-ish, so the full 70 deg
# width is kept). Re-encoded on the Pi at JPEG quality 50 (11 KB a frame; the C920's own MJPEG
# passthrough was 75 KB a frame, 1.5 MB/s, and the largest stream on the Wi-Fi). passthrough:=true restores it.
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=30
exec python3 $HOME/csi_camera.py --ros-args -r __ns:=/camera_lane \
  -p v4l2_device:=/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0 \
  -p width:=432 -p height:=240 -p fps:=20 -p passthrough:=false -p jpeg_quality:=50 -p fov_deg:=70.4 \
  -p frame_id:=camera_lane_link
