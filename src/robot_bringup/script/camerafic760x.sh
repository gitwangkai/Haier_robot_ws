#!/bin/bash
# Apply the default V4L2 control set to the "Image+ Fic760xUsbCamera" (eba4:1303)
# on hotplug. Invoked by 99-usb-camera-r04m.rules for that USB id only.
#
# The values mirror param/fic760x_camera.yaml so the head camera behaves the same
# whether it is configured by udev or by usb_cam.
#
# Range notes for this model (much smaller than the R04M!):
#   brightness/contrast/saturation/hue/sharpness 1-64, gamma 0-64,
#   backlight_compensation 0-3, power_line_frequency 0-2.
#   No exposure/gain controls exist.
#
# WARNING: out-of-range values can wedge UVC devices until they are replugged.

sleep 1

DEVICE="$1"

if [ -e "$DEVICE" ]; then
    echo "Configuring USB camera Fic760x at $DEVICE" > /dev/kmsg
    v4l2-ctl -d "$DEVICE" -c brightness=32
    v4l2-ctl -d "$DEVICE" -c contrast=32
    v4l2-ctl -d "$DEVICE" -c saturation=32
    v4l2-ctl -d "$DEVICE" -c hue=32
    v4l2-ctl -d "$DEVICE" -c gamma=32
    v4l2-ctl -d "$DEVICE" -c sharpness=32
    v4l2-ctl -d "$DEVICE" -c backlight_compensation=0
    v4l2-ctl -d "$DEVICE" -c white_balance_automatic=1
    v4l2-ctl -d "$DEVICE" -c power_line_frequency=1
    v4l2-ctl -d "$DEVICE" -c focus_automatic_continuous=1
fi
