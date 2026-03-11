#!/bin/bash
set -e

pip3 install -r ros2/requirements.txt
pip3 install -r ros2/requirements_dev.txt

sudo apt-get update
sudo rosdep update
sudo rosdep install --from-paths ros2 --ignore-src -r -y