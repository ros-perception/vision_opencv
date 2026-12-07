#!/bin/bash
# Check that a package using cv_bridge finds it with only the dependencies that cv_bridge exports to it
# (build_export_depend, buildtool_export_depend and exec_depend, as the build farm installs for the packages
# depending on cv_bridge), and not the build only ones of cv_bridge.
# usage: check_exported_deps.sh <stage> where <stage> is
#   build: build and install cv_bridge into /ws/install with all its dependencies
#   use:   install only its exported dependencies, and configure a package using cv_bridge
set -exo pipefail
STAGE=$1

export DEBIAN_FRONTEND=noninteractive
apt-get update -qq
apt-get install -y -qq --no-install-recommends curl ca-certificates gnupg lsb-release python3-pip > /dev/null
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2-testing/ubuntu $(lsb_release -cs) main" \
  > /etc/apt/sources.list.d/ros2.list
apt-get update -qq
apt-get install -y -qq --no-install-recommends python3-rosdep python3-colcon-common-extensions \
  ros-${ROS_DISTRO}-ament-cmake build-essential cmake > /dev/null
rosdep init > /dev/null || true
rosdep update --rosdistro "${ROS_DISTRO}" > /dev/null

if [ "${STAGE}" = build ]; then
  rosdep install -y -q --rosdistro "${ROS_DISTRO}" --from-paths /src/cv_bridge --ignore-src
  . /opt/ros/${ROS_DISTRO}/setup.sh
  cd /ws
  colcon build --base-paths /src/cv_bridge --install-base /ws/install --cmake-args -DBUILD_TESTING=OFF
else
  rosdep install -y -q --rosdistro "${ROS_DISTRO}" --from-paths /src/cv_bridge --ignore-src \
    --dependency-types build_export --dependency-types buildtool_export --dependency-types exec
  mkdir -p /tmp/user/build
  cat > /tmp/user/CMakeLists.txt <<'EOS'
cmake_minimum_required(VERSION 3.20)
project(cv_bridge_user)
find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
EOS
  . /opt/ros/${ROS_DISTRO}/setup.sh
  . /ws/install/setup.sh
  cmake -S /tmp/user -B /tmp/user/build
fi
