#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APPIMAGE="$SCRIPT_DIR/QGroundControl.AppImage"
URL="https://github.com/mavlink/qgroundcontrol/releases/download/v4.2.6/QGroundControl.AppImage"

if [[ ! -f "$APPIMAGE" ]]; then
  echo "[下载] QGroundControl v4.2.6 AppImage ..."
  wget -O "$APPIMAGE" "$URL"
fi

chmod +x "$APPIMAGE"
# 清空 ROS 注入的 LD_LIBRARY_PATH，避免与 AppImage 内置 Qt 库冲突
export LD_LIBRARY_PATH=""
exec "$APPIMAGE" "$@"
