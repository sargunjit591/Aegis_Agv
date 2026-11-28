#!/bin/bash
# Install the AGV stall units. Copies, reloads and ENABLES them (start at boot). Does NOT start them.
set -e
cd "$(dirname "$0")"
UNITS="agv-bridge agv-lidar-front agv-lidar-rear agv-imu agv-oak stall-supervisor"
for u in $UNITS; do sudo cp "$u.service" /etc/systemd/system/; done
sudo systemctl daemon-reload
for u in $UNITS; do sudo systemctl enable "$u.service"; done
cat <<MSG
Installed and enabled (not started).
Start (on the floor):  sudo systemctl start agv-bridge agv-lidar-front agv-lidar-rear agv-imu agv-oak stall-supervisor
Stop:                  sudo systemctl stop stall-supervisor agv-oak agv-imu agv-lidar-front agv-lidar-rear agv-bridge
Logs:                  journalctl -u stall-supervisor -f      (or any agv-*.service)
MSG
