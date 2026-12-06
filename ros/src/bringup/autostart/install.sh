#!/bin/bash
# Makes Jetson 1 start the navigation by itself at every boot. Run it once on Jetson 1, after building the image and the
# workspace, with no container running:
#   sudo ~/naviGoat/ros/src/bringup/autostart/install.sh
set -e  # stop at the first command that fails

HERE=$(dirname "$(realpath "$0")")    # this folder, bringup/autostart
REPO=$(realpath "$HERE/../../../..")   # the repository, e.g. /home/navigoat/naviGoat
DOCKER=$(command -v docker)            # the docker program, usually /usr/bin/docker

# fill in the service file's two blanks and put it where systemd looks for services
sed -e "s|@REPO@|$REPO|g" -e "s|@DOCKER@|$DOCKER|g" "$HERE/navigoat-jetson1.service" \
  > /etc/systemd/system/navigoat-jetson1.service
systemctl enable docker                  # docker itself has to start at boot too
systemctl daemon-reload                  # systemd reads the new file
systemctl enable --now navigoat-jetson1  # start it at every boot, and right now
echo "Installed, starting now. Its output: journalctl -u navigoat-jetson1 -f"
