#!/usr/bin/env bash
set -euo pipefail

# Builds RobotecAI ros2-for-unity for ROS 2 Jazzy and places the resulting
# Unity asset directory at /opt/ros2_for_unity_asset/Ros2ForUnity.
#
# Can be run during `docker build` (default) or manually inside the container
# whenever custom messages in rugged_sim/msg/ change:
#   INCLUDE_RUGGED_MSGS=true /usr/local/bin/build_ros2_for_unity.sh

ROS2_FOR_UNITY_REPO="${ROS2_FOR_UNITY_REPO:-https://github.com/RobotecAI/ros2-for-unity.git}"
# Map legacy default "jazzy" to the actual upstream branch name.
if [ -z "${ROS2_FOR_UNITY_BRANCH:-}" ] || [ "${ROS2_FOR_UNITY_BRANCH}" = "jazzy" ]; then
    ROS2_FOR_UNITY_BRANCH="feature/jazzy-support"
fi
BUILD_DIR="${BUILD_DIR:-/opt/ros2_for_unity_src}"
OUT_DIR="${OUT_DIR:-/opt/ros2_for_unity_asset/Ros2ForUnity}"
INCLUDE_RUGGED_MSGS="${INCLUDE_RUGGED_MSGS:-false}"
RUGGED_SIM_SRC="${RUGGED_SIM_SRC:-/root/ros2_ws/src/rugged_sim}"

set +u
source /opt/ros/jazzy/setup.bash
set -u

mkdir -p "$(dirname "${BUILD_DIR}")" "$(dirname "${OUT_DIR}")"

if [ ! -d "${BUILD_DIR}/.git" ]; then
    echo "[build_ros2_for_unity] Cloning ${ROS2_FOR_UNITY_REPO} (${ROS2_FOR_UNITY_BRANCH})..."
    git clone --branch "${ROS2_FOR_UNITY_BRANCH}" --depth 1 "${ROS2_FOR_UNITY_REPO}" "${BUILD_DIR}"
else
    echo "[build_ros2_for_unity] Reusing existing checkout at ${BUILD_DIR}"
fi

cd "${BUILD_DIR}"

echo "[build_ros2_for_unity] Pulling dependent repositories..."
./pull_repositories.sh

if [ "${INCLUDE_RUGGED_MSGS}" = "true" ] && [ -d "${RUGGED_SIM_SRC}/msg" ]; then
    echo "[build_ros2_for_unity] Staging rugged_sim custom messages..."
    CUSTOM_MSG_PKG="${BUILD_DIR}/src/ros2cs/src/rugged_sim_msgs"
    mkdir -p "${CUSTOM_MSG_PKG}/msg"
    cp -f "${RUGGED_SIM_SRC}"/msg/*.msg "${CUSTOM_MSG_PKG}/msg/"
    cat > "${CUSTOM_MSG_PKG}/package.xml" <<'EOF'
<?xml version="1.0"?>
<package format="3">
  <name>rugged_sim_msgs</name>
  <version>1.0.0</version>
  <description>Custom Livox message definitions extracted from rugged_sim for ros2-for-unity.</description>
  <maintainer email="fra@todo.todo">fra</maintainer>
  <license>TODO</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <build_depend>rosidl_default_generators</build_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <depend>std_msgs</depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
EOF
    cat > "${CUSTOM_MSG_PKG}/CMakeLists.txt" <<'EOF'
cmake_minimum_required(VERSION 3.8)
project(rugged_sim_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CustomMessage.msg"
  "msg/CustomPoint.msg"
  "msg/CustomMsg.msg"
  DEPENDENCIES std_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
EOF
fi

echo "[build_ros2_for_unity] Building standalone ros2-for-unity asset..."
./build.sh --standalone --clean-install

if [ -d "${BUILD_DIR}/install/asset/Ros2ForUnity" ]; then
    rm -rf "${OUT_DIR}"
    mkdir -p "${OUT_DIR}"
    rsync -a "${BUILD_DIR}/install/asset/Ros2ForUnity/" "${OUT_DIR}/"
    echo "[build_ros2_for_unity] Installed Ros2ForUnity asset to ${OUT_DIR}"
elif [ -d "${BUILD_DIR}/install/asset" ]; then
    rm -rf "${OUT_DIR}"
    mkdir -p "${OUT_DIR}"
    rsync -a "${BUILD_DIR}/install/asset/" "${OUT_DIR}/"
    echo "[build_ros2_for_unity] Installed ros2-for-unity asset to ${OUT_DIR}"
else
    echo "[build_ros2_for_unity] ERROR: Expected install/asset output not found in ${BUILD_DIR}" >&2
    exit 1
fi
