#!/usr/bin/env bash
set -euo pipefail

TARGET_USER="ubuntu"
TARGET_HOME="/home/ubuntu"
TARGET_RUNTIME="/tmp/runtime-ubuntu"

# Unity 6000.0 Linux Editor shows a "running as root" GTK dialog before
# Application initializes, which segfaults in Application::HandleEditorFocusChange.
# Fix ownership of mounted volumes and previous root-created Unity project dirs,
# then drop privileges to the built-in non-root 'ubuntu' user (UID 1000).
if [ "$(id -u)" -eq 0 ]; then
    mkdir -p \
        "${TARGET_HOME}/.config/unity3d" \
        "${TARGET_HOME}/.config/unityhub" \
        "${TARGET_HOME}/.local/share/unity3d" \
        "${TARGET_HOME}/.cache/unity3d" \
        "${TARGET_HOME}/ros2_ws/src" \
        "${XDG_DATA_HOME:-/opt/unity/data}/keyrings" \
        "${TARGET_RUNTIME}"
    chmod 700 "${TARGET_RUNTIME}"
    chown -R "${TARGET_USER}:${TARGET_USER}" \
        "${TARGET_HOME}/.config" \
        "${TARGET_HOME}/.local" \
        "${TARGET_HOME}/.cache" \
        "${TARGET_HOME}/ros2_ws" \
        "${XDG_DATA_HOME:-/opt/unity/data}" \
        "${TARGET_RUNTIME}"

    # Clean up ownership of root-created Unity folders from earlier runs.
    UNITY_PROJ="${ROS2_WS:-${TARGET_HOME}/ros2_ws}/src/rugged_sim/unity"
    for d in Library Logs Temp obj UserSettings ProjectSettings Assets/Ros2ForUnity; do
        if [ -e "${UNITY_PROJ}/${d}" ]; then
            chown -R "${TARGET_USER}:${TARGET_USER}" "${UNITY_PROJ}/${d}" || true
        fi
    done

    # Make sure XAUTHORITY is readable by ubuntu if mounted.
    if [ -n "${XAUTHORITY:-}" ] && [ -r "${XAUTHORITY}" ]; then
        cp -f "${XAUTHORITY}" /tmp/.unity_xauth 2>/dev/null || true
        if [ -f /tmp/.unity_xauth ]; then
            chown "${TARGET_USER}:${TARGET_USER}" /tmp/.unity_xauth
            chmod 600 /tmp/.unity_xauth
            export XAUTHORITY=/tmp/.unity_xauth
        fi
    fi

    exec runuser -u "${TARGET_USER}" -- env \
        HOME="${TARGET_HOME}" \
        USER="${TARGET_USER}" \
        LOGNAME="${TARGET_USER}" \
        ROS2_WS="${ROS2_WS:-${TARGET_HOME}/ros2_ws}" \
        XDG_RUNTIME_DIR="${TARGET_RUNTIME}" \
        XDG_CURRENT_DESKTOP="${XDG_CURRENT_DESKTOP:-GNOME}" \
        XDG_DATA_HOME="${XDG_DATA_HOME:-/opt/unity/data}" \
        NO_AT_BRIDGE="${NO_AT_BRIDGE:-1}" \
        GDK_BACKEND="${GDK_BACKEND:-x11}" \
        "$0" "$@"
fi

# Re-exec inside a D-Bus session bus if none is active so gnome-keyring-daemon
# (org.freedesktop.secrets) and xdg-desktop-portal (file chooser) both work.
if [ -z "${DBUS_SESSION_BUS_ADDRESS:-}" ]; then
    exec dbus-run-session -- "$0" "$@"
fi

export XDG_CURRENT_DESKTOP="${XDG_CURRENT_DESKTOP:-GNOME}"

# Match gnome-keyring's actual data dir (XDG_DATA_HOME=/opt/unity/data).
KEYRING_DIR="${XDG_DATA_HOME:-${HOME}/.local/share}/keyrings"
mkdir -p "${KEYRING_DIR}"
chmod 700 "${KEYRING_DIR}"

# Create an unlocked plaintext "login" keyring on first run so gnome-keyring
# satisfies /org/freedesktop/secrets/collection/login and never prompts via gcr.
if [ ! -f "${KEYRING_DIR}/default" ]; then
    printf "login" > "${KEYRING_DIR}/default"
fi
if [ ! -f "${KEYRING_DIR}/login.keyring" ]; then
    cat > "${KEYRING_DIR}/login.keyring" <<'EOF'
[keyring]
display-name=login
ctime=0
mtime=0
lock-on-idle=false
lock-after=false
EOF
    chmod 600 "${KEYRING_DIR}/login.keyring"
fi

# Start and unlock the Secret Service daemon non-interactively.
if command -v gnome-keyring-daemon >/dev/null 2>&1; then
    KEYRING_ENV="$(printf '\n' | gnome-keyring-daemon --replace --unlock --daemonize --components=secrets 2>/dev/null || true)"
    if [ -n "${KEYRING_ENV}" ]; then
        eval "${KEYRING_ENV}"
        export GNOME_KEYRING_CONTROL
    fi
fi

exec /usr/local/bin/entrypoint-unity.sh "$@"
