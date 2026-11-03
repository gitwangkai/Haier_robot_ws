#!/usr/bin/env bash
set -e

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

sudo cp "$SCRIPT_DIR/99-usb-camera.rules" /etc/udev/rules.d/
sudo cp "$SCRIPT_DIR/99-usb-camera-r04m.rules" /etc/udev/rules.d/
sudo install -m 0755 "$SCRIPT_DIR/camerar04m.sh" /etc/udev/rules.d/camerar04m.sh
sudo install -m 0755 "$SCRIPT_DIR/camerafic760x.sh" /etc/udev/rules.d/camerafic760x.sh
sudo udevadm control --reload-rules
sudo udevadm trigger