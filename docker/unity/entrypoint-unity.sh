#!/usr/bin/env bash
set -euo pipefail

ROS2_WS="${ROS2_WS:-/home/ubuntu/ros2_ws}"
REPO_DIR="${ROS2_WS}/src/rugged_sim"
UNITY_PROJECT="${REPO_DIR}/unity"

ROBOT="${ROBOT:-bunker}"
WORLD="${WORLD:-forest_ground-50-medium.world}"
FOG_ENABLED="${FOG_ENABLED:-false}"
FOG_INTENSITY="${FOG_INTENSITY:-}"
FOG_SIZE="${FOG_SIZE:-}"
WIND_X="${WIND_X:-}"
WIND_Y="${WIND_Y:-}"
WIND_Z="${WIND_Z:-}"
HEADLESS="${HEADLESS:-false}"
START_RVIZ="${START_RVIZ:-true}"
UNITY_MODE="${UNITY_MODE:-auto}" # auto | editor | player | hub | shell
UNITY_BINARY="${UNITY_BINARY:-}"
UNITY_EDITOR="${UNITY_EDITOR:-/opt/unity/Editors/${UNITY_VERSION:-6000.0.32f1}/Editor/Unity}"
LICENSE_ULF="${HOME}/.local/share/unity3d/Unity/Unity_lic.ulf"
LICENSE_XML="${HOME}/.config/unity3d/Unity/licenses/UnityEntitlementLicense.xml"

has_unity_license() {
    [ -f "${LICENSE_XML}" ] || [ -f "${LICENSE_ULF}" ]
}

PIDS=()
cleanup() {
    echo "[entrypoint] Shutting down background processes..."
    for pid in "${PIDS[@]:-}"; do
        if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then
            kill -TERM "${pid}" 2>/dev/null || true
        fi
    done
    wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# 1. Source ROS 2 Jazzy
set +u
source /opt/ros/jazzy/setup.bash
set -u

if [ "${UNITY_MODE}" = "shell" ]; then
    set +u
    [ -f "${ROS2_WS}/install/setup.bash" ] && source "${ROS2_WS}/install/setup.bash"
    set -u
    exec bash
fi

# 2. Build rugged_sim without Gazebo plugins (unity/ is ignored via COLCON_IGNORE)
if [ -d "${REPO_DIR}" ]; then
    echo "[entrypoint] Building rugged_sim ROS 2 package (RUGGED_SIM_BUILD_GAZEBO_PLUGINS=OFF)..."
    cd "${ROS2_WS}"
    colcon build --packages-select rugged_sim \
        --cmake-args -DRUGGED_SIM_BUILD_GAZEBO_PLUGINS=OFF
    set +u
    source "${ROS2_WS}/install/setup.bash"
    set -u
else
    echo "[entrypoint] WARNING: ${REPO_DIR} not mounted; skipping colcon build."
fi

# 3. Export Unity world manifests if missing
if [ -f "${REPO_DIR}/scripts/export_unity_manifests.py" ] && \
   [ ! -f "${UNITY_PROJECT}/Assets/StreamingAssets/Worlds/forest_ground-50-medium.json" ]; then
    echo "[entrypoint] Generating Unity world manifests..."
    python3 "${REPO_DIR}/scripts/export_unity_manifests.py"
fi

# 4. Sync prebuilt ros2-for-unity asset into the mounted Unity project if absent
if [ -d "/opt/ros2_for_unity_asset/Ros2ForUnity" ] && \
   [ -d "${UNITY_PROJECT}/Assets" ] && \
   [ ! -d "${UNITY_PROJECT}/Assets/Ros2ForUnity" ]; then
    echo "[entrypoint] Installing prebuilt ros2-for-unity into ${UNITY_PROJECT}/Assets/Ros2ForUnity..."
    mkdir -p "${UNITY_PROJECT}/Assets/Ros2ForUnity"
    rsync -a /opt/ros2_for_unity_asset/Ros2ForUnity/ "${UNITY_PROJECT}/Assets/Ros2ForUnity/"
fi

# 5. Start RViz2 in the background
if [ "${START_RVIZ}" = "true" ] && [ -f "${REPO_DIR}/docker/shared_folder/rugged_sim.rviz" ]; then
    echo "[entrypoint] Starting RViz2..."
    rviz2 -d "${REPO_DIR}/docker/shared_folder/rugged_sim.rviz" &
    PIDS+=($!)
fi

# 6. Start ROS 2 companion launch (robot_state_publisher + magnetometer node)
LAUNCH_ARGS=(
    "robot:=${ROBOT}"
    "world:=${WORLD}"
    "fog_enabled:=${FOG_ENABLED}"
    "headless:=${HEADLESS}"
)
[ -n "${FOG_INTENSITY}" ] && LAUNCH_ARGS+=("fog_intensity:=${FOG_INTENSITY}")
[ -n "${FOG_SIZE}" ] && LAUNCH_ARGS+=("fog_size:=${FOG_SIZE}")
[ -n "${WIND_X}" ] && LAUNCH_ARGS+=("wind_x:=${WIND_X}")
[ -n "${WIND_Y}" ] && LAUNCH_ARGS+=("wind_y:=${WIND_Y}")
[ -n "${WIND_Z}" ] && LAUNCH_ARGS+=("wind_z:=${WIND_Z}")

echo "[entrypoint] Starting ros2 launch rugged_sim unity.launch.py ${LAUNCH_ARGS[*]}..."
ros2 launch rugged_sim unity.launch.py "${LAUNCH_ARGS[@]}" &
PIDS+=($!)

# Optional CLI license activation for Unity Editor
activate_unity_license_if_provided() {
    if has_unity_license; then
        return 0
    fi
    if [ -n "${UNITY_USERNAME:-}" ] && [ -n "${UNITY_PASSWORD:-}" ] && [ -x "${UNITY_EDITOR}" ]; then
        echo "[entrypoint] Activating Unity license via CLI..."
        ACT_ARGS=(-quit -batchmode -nographics -username "${UNITY_USERNAME}" -password "${UNITY_PASSWORD}")
        [ -n "${UNITY_SERIAL:-}" ] && ACT_ARGS+=(-serial "${UNITY_SERIAL}")
        "${UNITY_EDITOR}" "${ACT_ARGS[@]}" || echo "[entrypoint] WARNING: CLI license activation returned non-zero."
    fi
}

# 7. Launch Unity based on UNITY_MODE
if [ "${UNITY_MODE}" = "player" ]; then
    if [ -z "${UNITY_BINARY}" ] || [ ! -x "${UNITY_BINARY}" ]; then
        echo "[entrypoint] ERROR: UNITY_MODE=player requires an executable UNITY_BINARY path." >&2
        exit 1
    fi
    PLAYER_ARGS=(
        "--world" "${WORLD}"
        "--robot" "${ROBOT}"
        "--fog-enabled" "${FOG_ENABLED}"
    )
    [ "${HEADLESS}" = "true" ] && PLAYER_ARGS+=("-batchmode")
    [ -n "${FOG_INTENSITY}" ] && PLAYER_ARGS+=("--fog-intensity" "${FOG_INTENSITY}")
    [ -n "${FOG_SIZE}" ] && PLAYER_ARGS+=("--fog-size" "${FOG_SIZE}")
    [ -n "${WIND_X}" ] && PLAYER_ARGS+=("--wind-x" "${WIND_X}")
    [ -n "${WIND_Y}" ] && PLAYER_ARGS+=("--wind-y" "${WIND_Y}")
    [ -n "${WIND_Z}" ] && PLAYER_ARGS+=("--wind-z" "${WIND_Z}")
    echo "[entrypoint] Launching standalone Unity player: ${UNITY_BINARY} ${PLAYER_ARGS[*]}"
    "${UNITY_BINARY}" "${PLAYER_ARGS[@]}"
    exit $?
fi

if [ "${UNITY_MODE}" = "editor" ] || [ "${UNITY_MODE}" = "auto" ]; then
    activate_unity_license_if_provided
    if [ -x "${UNITY_EDITOR}" ] && has_unity_license; then
        UNITY_LOG="/tmp/unity-editor.log"
        rm -f "${UNITY_LOG}" && touch "${UNITY_LOG}"
        tail -n 0 -F "${UNITY_LOG}" &
        PIDS+=($!)
        EDITOR_ARGS=(-projectPath "${UNITY_PROJECT}" -logFile "${UNITY_LOG}")
        [ "${HEADLESS}" = "true" ] && EDITOR_ARGS+=(-batchmode)
        echo "[entrypoint] Detected Unity license; launching Unity Editor on ${UNITY_PROJECT} (log: ${UNITY_LOG})..."
        LD_PRELOAD="/usr/local/lib/libunity_focus_guard.so${LD_PRELOAD:+:${LD_PRELOAD}}" \
            "${UNITY_EDITOR}" "${EDITOR_ARGS[@]}"
        exit $?
    fi
    if [ "${UNITY_MODE}" = "editor" ]; then
        echo "[entrypoint] ERROR: Unity Editor or license not found (${LICENSE_XML} / ${LICENSE_ULF})." >&2
        echo "[entrypoint] Run with UNITY_MODE=hub once to sign in, or set UNITY_USERNAME/UNITY_PASSWORD." >&2
        exit 1
    fi
    echo "[entrypoint] No Unity license found; launching Unity Hub for one-time sign-in."
fi

echo "[entrypoint] Launching Unity Hub..."
unityhub --no-sandbox
