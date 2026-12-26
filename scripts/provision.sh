#!/bin/bash
set -e

echo "=== Updating apt ... ==="
sudo apt-get -y update
echo -e "\e[0;32m[OK]\e[0m"

echo "=== Installing dep from apt ... ==="
PACKAGES=(
    python3-pip
    python3-venv
    python-is-python3
    clang-tidy
    ros-jazzy-desktop
    ros-dev-tools
    ros-jazzy-joint-state-publisher-gui
    ros-jazzy-xacro
    ros-jazzy-joy
    ros-jazzy-ros2-control
    ros-jazzy-ros2-controllers
    ros-jazzy-ament-clang-tidy
    can-utils
    qt6-base-dev
    qt6-tools-dev
    qt6-webengine-dev
    qt6-webengine-dev-tools
    libqt6charts6-dev
    libqt6svg6-dev
    libqt6webenginecore6-bin
    python3-gi
    libssh-dev
    sl
    clang-format
    libopencv-dev
    openssh-server
    libgstreamer1.0-dev
    gstreamer1.0-plugins-base
    gstreamer1.0-plugins-good
    gstreamer1.0-plugins-bad
    gstreamer1.0-plugins-ugly
    libgstreamer-plugins-base1.0-dev
    libgstrtspserver-1.0-dev
    libpsl-dev
    libcurl4-openssl-dev
    python3-setuptools
    python3-can
    python3-matplotlib
    valgrind 
)

sudo apt-get install "${PACKAGES[@]}" -y

echo -e "\e[0;32m[OK]\e[0m"

echo -e "=== \e[0;32m[SUCCESS]\e[0m Depedencies updated ==="
