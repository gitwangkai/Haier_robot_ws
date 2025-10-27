sudo cp 99-usb-devices.rules /etc/udev/rules.d/
sudo udevadm control
sudo service udev restart
sudo udevadm trigger