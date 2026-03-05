#!/bin/bash
sudo ifconfig eth2 down
sudo ifconfig eth2 up
sudo ifconfig eth2 192.168.158.15/24
sudo ifconfig eth1 down
sudo ifconfig eth1 up
sudo ifconfig eth1 192.168.3.120/24
sudo chmod 666 /dev/ttyCH343USB0
sudo chmod 666 /dev/ttyCH343USB1
sudo chmod 666 /dev/ttyCH343USB2
sudo chmod 666 /dev/ttyCH343USB3
sudo ip link set down can2
sudo ip link set can2 up type can bitrate 1000000
sudo ip link set up can2
sleep 1
sudo ip -details -statistics link show can2
sudo ip link set down can3
sudo ip link set can3 up type can bitrate 250000
sudo ip link set up can3
sleep 1
sudo ip -details -statistics link show can3

