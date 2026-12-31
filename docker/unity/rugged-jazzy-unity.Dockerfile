FROM ros:jazzy-ros-base

LABEL maintainer="Duarte Cruz <duarte.cruz@adai.pt>"

SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

# Unity & ros2-for-unity build configuration
ARG UNITY_VERSION=6000.0.32f1
ARG UNITY_CHANGESET=b2e806cf271c
ARG INSTALL_UNITY_EDITOR=true
ARG PREBUILD_ROS2_FOR_UNITY=true
ARG ROS2_FOR_UNITY_BRANCH=jazzy

# System tools, .NET SDK (for ros2cs), X11/Vulkan/OpenGL/EGL deps for Unity Hub & Editor
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    git-lfs \
    curl \
    wget \
    gnupg \
    ca-certificates \
    lsb-release \
    patchelf \
    rsync \
    vim \
    nano \
    python3 \
    python3-scipy \
    python3-pip \
    python3-vcstool \
    python3-colcon-common-extensions \
    python3-rosdep \
    dotnet-sdk-8.0 \
    xvfb \
    dbus-x11 \
    xdg-utils \
    libasio-dev \
    libtinyxml2-dev \
    libvulkan1 \
    mesa-vulkan-drivers \
    libgl1 \
    libglu1-mesa \
    libgbm1 \
    libnss3 \
    libxss1 \
    libxtst6 \
    libx11-xcb1 \
    libxcb-dri3-0 \
    libdrm2 \
    libgtk-3-0t64 \
    libasound2t64 \
    libsecret-1-0 \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 Jazzy dependencies needed for rugged_sim (without gz-sim) + CycloneDDS + RViz2
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-${ROS_DISTRO}-ament-cmake \
    ros-${ROS_DISTRO}-rosidl-default-generators \
    ros-${ROS_DISTRO}-rosidl-default-runtime \
    ros-${ROS_DISTRO}-std-msgs \
    ros-${ROS_DISTRO}-sensor-msgs \
    ros-${ROS_DISTRO}-geometry-msgs \
    ros-${ROS_DISTRO}-nav-msgs \
    ros-${ROS_DISTRO}-rosgraph-msgs \
    ros-${ROS_DISTRO}-rclcpp \
    ros-${ROS_DISTRO}-rclpy \
    ros-${ROS_DISTRO}-tf2-ros \
    ros-${ROS_DISTRO}-ament-index-cpp \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-joint-state-publisher \
    ros-${ROS_DISTRO}-rviz2 \
    ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    ros-${ROS_DISTRO}-teleop-twist-keyboard \
    && rm -rf /var/lib/apt/lists/*

# Install Unity Hub from official APT repository
RUN install -d /etc/apt/keyrings \
    && curl -fsSL https://hub.unity3d.com/linux/keys/public | gpg --dearmor -o /etc/apt/keyrings/unityhub.gpg \
    && printf "Types: deb\nURIs: https://hub.unity3d.com/linux/repos/deb\nSuites: stable\nComponents: main\nSigned-By: /etc/apt/keyrings/unityhub.gpg\n" \
       > /etc/apt/sources.list.d/unityhub.sources \
    && apt-get update \
    && apt-get install -y --no-install-recommends unityhub \
    && rm -rf /var/lib/apt/lists/*

# Install standalone Unity CLI + Unity 6 LTS Editor + Linux IL2CPP build module
ENV UNITY_NON_INTERACTIVE=1
ENV XDG_DATA_HOME=/opt/unity/data
ENV PATH="/root/.local/bin:${PATH}"

RUN mkdir -p /opt/unity/Editors /opt/unity/data \
    && if [ "${INSTALL_UNITY_EDITOR}" = "true" ]; then \
         curl -fsSL https://unity.com/install.sh | bash \
         && export PATH="/root/.local/bin:/usr/local/bin:${PATH}" \
         && UNITY_BIN="$(command -v unity || find /root /usr/local /opt -maxdepth 4 -type f -name unity 2>/dev/null | head -n 1)" \
         && test -n "${UNITY_BIN}" \
         && ln -sf "${UNITY_BIN}" /usr/local/bin/unity \
         && unity install-path -s /opt/unity/Editors \
         && unity install "${UNITY_VERSION}" --accept-eula -m linux-il2cpp --yes \
         && unity cache clean -y; \
       fi

# Copy helper scripts
COPY build_ros2_for_unity.sh /usr/local/bin/build_ros2_for_unity.sh
COPY entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/build_ros2_for_unity.sh /usr/local/bin/entrypoint.sh

# Optionally prebuild ros2-for-unity standalone asset for Jazzy
RUN if [ "${PREBUILD_ROS2_FOR_UNITY}" = "true" ]; then \
      ROS2_FOR_UNITY_BRANCH="${ROS2_FOR_UNITY_BRANCH}" /usr/local/bin/build_ros2_for_unity.sh; \
    fi

# Install native Mozilla Firefox (.deb, non-snap) and register unityhub:// + https://
# URI handlers so Unity Hub OAuth login works end-to-end inside Docker.
# Placed after step 9 so the Unity Editor and ros2-for-unity layers stay cached.
RUN install -d -m 0755 /etc/apt/keyrings /usr/share/applications /usr/local/share/applications /etc/xdg \
    && curl -fsSL https://packages.mozilla.org/apt/repo-signing-key.gpg | gpg --dearmor -o /etc/apt/keyrings/packages.mozilla.org.gpg \
    && echo "deb [signed-by=/etc/apt/keyrings/packages.mozilla.org.gpg] https://packages.mozilla.org/apt mozilla main" \
       > /etc/apt/sources.list.d/mozilla.list \
    && printf "Package: *\nPin: origin packages.mozilla.org\nPin-Priority: 1000\n" \
       > /etc/apt/preferences.d/mozilla \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
       firefox \
       desktop-file-utils \
       libglib2.0-bin \
       shared-mime-info \
    && rm -rf /var/lib/apt/lists/* \
    && printf "[Desktop Entry]\nName=Unity Hub\nComment=Unity Hub\nExec=/usr/bin/unityhub --no-sandbox %%u\nType=Application\nTerminal=false\nMimeType=x-scheme-handler/unityhub;\n" \
       > /usr/share/applications/unityhub.desktop \
    && cp /usr/share/applications/unityhub.desktop /usr/local/share/applications/unityhub.desktop \
    && printf "[Default Applications]\nx-scheme-handler/unityhub=unityhub.desktop\nx-scheme-handler/http=firefox.desktop\nx-scheme-handler/https=firefox.desktop\ntext/html=firefox.desktop\n" \
       > /usr/share/applications/mimeapps.list \
    && cp /usr/share/applications/mimeapps.list /etc/xdg/mimeapps.list \
    && update-desktop-database /usr/share/applications /usr/local/share/applications

ENV BROWSER=/usr/bin/firefox

# Install gnome-keyring + libsecret-tools so Unity Hub can store OAuth credentials
# via org.freedesktop.secrets inside Docker. Placed after step 10 to preserve cache.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       gnome-keyring \
       libsecret-tools \
    && rm -rf /var/lib/apt/lists/*

# Install xdg-desktop-portal (GTK backend) so Unity Hub 4's file browser works
# via org.freedesktop.portal.Desktop. Placed after step 11 to preserve cache.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       xdg-desktop-portal \
       xdg-desktop-portal-gtk \
       gsettings-desktop-schemas \
       adwaita-icon-theme \
    && rm -rf /var/lib/apt/lists/* \
    && install -d /etc/xdg/xdg-desktop-portal \
    && printf "[preferred]\ndefault=gtk\norg.freedesktop.impl.portal.FileChooser=gtk\n" \
       > /etc/xdg/xdg-desktop-portal/portals.conf

COPY unity_focus_guard.c /tmp/unity_focus_guard.c
RUN gcc -shared -fPIC -O2 /tmp/unity_focus_guard.c -o /usr/local/lib/libunity_focus_guard.so -ldl \
    && rm -f /tmp/unity_focus_guard.c

COPY entrypoint-unity.sh /usr/local/bin/entrypoint-unity.sh
COPY entrypoint-wrapper.sh /usr/local/bin/entrypoint-wrapper.sh
RUN chmod +x /usr/local/bin/entrypoint-unity.sh /usr/local/bin/entrypoint-wrapper.sh

# Ensure Unity Editor, prebuilt ros2-for-unity, and data dir are accessible to
# the built-in non-root 'ubuntu' user (UID 1000) to avoid Unity 6's root-dialog segfault.
RUN chmod -R a+rX /opt/unity/Editors /opt/ros2_for_unity_asset \
    && mkdir -p /home/ubuntu/ros2_ws/src \
    && chown -R ubuntu:ubuntu /home/ubuntu/ros2_ws /opt/unity/data

# Workspace & runtime environment
ENV ROS2_WS=/home/ubuntu/ros2_ws
ENV UNITY_VERSION=${UNITY_VERSION}
ENV UNITY_EDITOR=/opt/unity/Editors/${UNITY_VERSION}/Editor/Unity
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV __NV_PRIME_RENDER_OFFLOAD=1
ENV __GLX_VENDOR_LIBRARY_NAME=nvidia

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /home/ubuntu/.bashrc \
    && echo "[ -f ${ROS2_WS}/install/setup.bash ] && source ${ROS2_WS}/install/setup.bash" >> /home/ubuntu/.bashrc \
    && echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> /home/ubuntu/.bashrc \
    && echo "cd ${ROS2_WS}" >> /home/ubuntu/.bashrc \
    && chown ubuntu:ubuntu /home/ubuntu/.bashrc

WORKDIR ${ROS2_WS}

ENTRYPOINT ["/usr/local/bin/entrypoint-wrapper.sh"]
