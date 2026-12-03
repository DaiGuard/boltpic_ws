FROM osrf/ros:humble-desktop

ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ROS 2 Humble / Gazebo Fortress / RealSense / OpenGL 描画用パッケージを導入
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    libegl1 \
    libgl1-mesa-dri \
    libgl1-mesa-glx \
    libglvnd0 \
    mesa-utils \
    python3-pip \
    python3-pytest \
    python3-vcstool \
    python3-wheel \
    ros-humble-cv-bridge \
    ros-humble-realsense2-camera \
    ros-humble-realsense2-description \
    ros-humble-ros-gz \
    ros-humble-rqt-image-view \
    ros-humble-tf-transformations \
    ros-humble-vision-msgs \
    ros-humble-xacro \
    sudo \
    x11-apps \
    && rm -rf /var/lib/apt/lists/*

# ホストと UID/GID を合わせた非 root ユーザーを作成（マウント先の権限整合用）
RUN if ! getent group "${USER_GID}" >/dev/null; then \
        groupadd --gid "${USER_GID}" "${USERNAME}"; \
    fi \
    && GROUP_NAME="$(getent group "${USER_GID}" | cut -d: -f1)" \
    && if ! id -u "${USER_UID}" >/dev/null 2>&1; then \
        useradd --uid "${USER_UID}" --gid "${GROUP_NAME}" -m -s /bin/bash "${USERNAME}"; \
    fi \
    && ACTUAL_USER="$(id -nu "${USER_UID}")" \
    && usermod -aG video "${ACTUAL_USER}" || true \
    && if getent group render >/dev/null; then usermod -aG render "${ACTUAL_USER}"; fi \
    && echo "${ACTUAL_USER} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${ACTUAL_USER}" \
    && chmod 0440 "/etc/sudoers.d/${ACTUAL_USER}"

# ワークスペースと永続ボリューム用ディレクトリをユーザー所有で事前作成
RUN mkdir -p /ws/src /ws/build /ws/install /ws/log /ws/outputs /tmp/runtime-ros \
    && chown -R "${USER_UID}:${USER_GID}" /ws /tmp/runtime-ros \
    && chmod 0700 /tmp/runtime-ros

COPY entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh

USER ${USER_UID}:${USER_GID}
WORKDIR /ws

ENV PATH="/home/${USERNAME}/.local/bin:${PATH}"

# AGENTS.md 準拠: システム Python (--user) へ CPU 版 PyTorch / Ultralytics / CLIP を導入
RUN /usr/bin/python3 -m pip install --user --no-cache-dir \
    --index-url https://download.pytorch.org/whl/cpu \
    --extra-index-url https://pypi.org/simple \
    "numpy==1.26.4" \
    "opencv-python>=4.7,<4.12" \
    "setuptools>=77.0.3,<80" \
    "packaging>=22" \
    torch \
    torchvision \
    ultralytics \
    && /usr/bin/python3 -m pip install --user --no-cache-dir \
    ftfy \
    regex \
    tqdm \
    wcwidth \
    && /usr/bin/python3 -m pip install --user --no-cache-dir --no-build-isolation --no-deps \
    "git+https://github.com/ultralytics/CLIP.git@7ffa84b3bfa40c42ecc1c77147a855e69cb2dd40" \
    && /usr/bin/python3 -c "import clip, cv2, numpy, ultralytics; print('CLIP:', clip.__file__)"

# 対話シェル起動時に ROS 2 Humble を自動読み込み（overlay はビルド前競合防止のため手動読込）
RUN { \
      echo ""; \
      echo "# ROS 2 Humble setup"; \
      echo "source /opt/ros/humble/setup.bash"; \
    } >> ~/.bashrc

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
