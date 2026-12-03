#!/usr/bin/env bash
set -e

# Qt / GUI アプリ向けの XDG_RUNTIME_DIR を確保
if [ -n "${XDG_RUNTIME_DIR:-}" ]; then
    mkdir -p "${XDG_RUNTIME_DIR}"
    chmod 0700 "${XDG_RUNTIME_DIR}" 2>/dev/null || true
fi

# ROS 2 Humble 環境を読み込む（ワークスペース overlay はビルド前競合を避けるため明示読込）
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash

exec "$@"
