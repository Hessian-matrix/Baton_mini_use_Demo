#!/bin/bash

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_NAME="baton_mini_use_demo"

if [[ "$(basename "$(dirname "${SCRIPT_DIR}")")" == "src" ]]; then
    WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
else
    WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
fi

if [[ "${ROS_VERSION:-}" == "2" ]]; then
    if ! command -v colcon >/dev/null 2>&1; then
        echo "ROS2 environment not found. Please source your ROS2 setup.bash first."
        exit 1
    fi

    cd "${WORKSPACE_DIR}"
    colcon build --packages-select "${PACKAGE_NAME}" --cmake-args -DUSE_ROS=ON
elif [[ "${ROS_VERSION:-}" == "1" ]]; then
    if ! command -v catkin_make >/dev/null 2>&1; then
        echo "ROS1 environment not found. Please source your ROS1 setup.bash first."
        exit 1
    fi

    cd "${WORKSPACE_DIR}"
    if [[ ! -e src/CMakeLists.txt ]]; then
        catkin_init_workspace src
    fi

    catkin_make --pkg "${PACKAGE_NAME}" --cmake-args -DUSE_ROS=ON
else
    echo "ROS_VERSION is not set. Please source a ROS1 or ROS2 setup.bash first."
    exit 1
fi

echo "ROS build for ${PACKAGE_NAME} completed in ${WORKSPACE_DIR}"
