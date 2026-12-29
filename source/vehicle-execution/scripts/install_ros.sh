#!/usr/bin/env bash
# Run explicitly as root in Ubuntu 24.04. Installs system packages.
set -euo pipefail
test "$(id -u)" = 0
. /etc/os-release
test "$VERSION_CODENAME" = noble
test "$(dpkg --print-architecture)" = amd64
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends curl ca-certificates gnupg software-properties-common
add-apt-repository -y universe
curl --fail --location --retry 3 --max-time 60 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/vehicle-execution-ros.gpg
echo 'deb [arch=amd64 signed-by=/usr/share/keyrings/vehicle-execution-ros.gpg] http://packages.ros.org/ros2/ubuntu noble main' > /etc/apt/sources.list.d/vehicle-execution-ros2.list
apt-get update
apt-get install -y --no-install-recommends ros-jazzy-ros-base ros-jazzy-ros-gz
