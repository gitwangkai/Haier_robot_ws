#!/bin/bash
sudo cp ros_launch.service /etc/systemd/system
sudo cp eth2_ip_guard.service /etc/systemd/system
sudo systemctl daemon-reload
sudo systemctl enable eth2_ip_guard.service
sudo systemctl start eth2_ip_guard.service
sudo systemctl enable ros_launch.service
sudo systemctl start ros_launch.service

