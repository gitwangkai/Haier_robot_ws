#!/bin/bash
# Apply a known-good V4L2 control set to the Realtek R04M-R-Camera on hotplug.
# Invoked by 99-usb-camera-r04m.rules. The same values are mirrored in
# param/r04m_camera.yaml so the camera behaves identically under usb_cam.
#
# WARNING: out-of-range values can wedge UVC devices until they are replugged.

sleep 1

DEVICE="$1"

if [ -e "$DEVICE" ]; then
    echo "Configuring USB camera r04m at $DEVICE" > /dev/kmsg
    v4l2-ctl -d "$DEVICE" -c contrast=40
    v4l2-ctl -d "$DEVICE" -c saturation=64
    v4l2-ctl -d "$DEVICE" -c hue=0
    v4l2-ctl -d "$DEVICE" -c white_balance_automatic=1
    v4l2-ctl -d "$DEVICE" -c gamma=300
    v4l2-ctl -d "$DEVICE" -c sharpness=90
    v4l2-ctl -d "$DEVICE" -c backlight_compensation=0
    v4l2-ctl -d "$DEVICE" -c exposure_time_absolute=166
    v4l2-ctl -d "$DEVICE" -c auto_exposure=3
    v4l2-ctl -d "$DEVICE" -c brightness=0
fi
