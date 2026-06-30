#!/usr/bin/env bash
set -e

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

sudo cp "$SCRIPT_DIR/99-usb-devices.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo service udev restart
sudo udevadm trigger --subsystem-match=tty