#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ACTION="${1:-install}"

case "$ACTION" in
  install)
    shopt -s nullglob
    debs=("$SCRIPT_DIR"/*.deb)
    if [[ ${#debs[@]} -eq 0 ]]; then
      echo "未在 $SCRIPT_DIR 找到任何 .deb 文件。"
      echo "请按 tools/deb/README.md 从官方下载 ARM64 安装包放入本目录后再运行。"
      exit 1
    fi
    for deb in "${debs[@]}"; do
      echo "[安装] $(basename "$deb")"
      sudo dpkg -i "$deb" || true
    done
    echo "[修复依赖] sudo apt-get install -f -y"
    sudo apt-get update -qq
    sudo apt-get install -f -y
    echo "安装完成。"
    ;;

  remove)
    for pkg in clash-verge nomachine; do
      if dpkg -s "$pkg" >/dev/null 2>&1; then
        echo "[卸载] $pkg"
        sudo dpkg -r "$pkg"
      else
        echo "[跳过] 未安装 $pkg"
      fi
    done
    ;;

  *)
    echo "用法: $0 [install|remove]"
    exit 1
    ;;
esac
