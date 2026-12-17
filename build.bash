#!/bin/bash
cd "$(dirname "$0")"
source setup.bash
colcon build --base-paths src --symlink-install --packages-select tire_cell
