#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ACTION="${1:-install}"

# 实测固定版本号（可通过环境变量覆盖）
CLASH_VERGE_VERSION="${CLASH_VERGE_VERSION:-1.7.7}"
NOMACHINE_VERSION="${NOMACHINE_VERSION:-9.1.24_6}"

CLASH_DEB="clash-verge_${CLASH_VERGE_VERSION}_arm64.deb"
NOMACHINE_DEB="nomachine_${NOMACHINE_VERSION}_arm64.deb"
CLASH_URL="https://github.com/clash-verge-rev/clash-verge-rev/releases/download/v${CLASH_VERGE_VERSION}/${CLASH_DEB}"

install_deb() {
  local path="$1"
  echo "[安装] $(basename "$path")"
  sudo dpkg -i "$path" || true
}

case "$ACTION" in
  install)
    installed_any=0

    # 1. Clash Verge Rev (GPL-3.0，本地缺失时自动从官方 Release 拉取指定版本)
    if [[ ! -f "$SCRIPT_DIR/$CLASH_DEB" ]]; then
      echo "[下载] $CLASH_DEB ..."
      wget -O "$SCRIPT_DIR/$CLASH_DEB" "$CLASH_URL"
    fi
    install_deb "$SCRIPT_DIR/$CLASH_DEB"
    installed_any=1

    # 2. NoMachine (闭源免费软件，需手动从官网下载指定版本放入本目录)
    if [[ -f "$SCRIPT_DIR/$NOMACHINE_DEB" ]]; then
      install_deb "$SCRIPT_DIR/$NOMACHINE_DEB"
      installed_any=1
    else
      echo "[提示] 未找到 $NOMACHINE_DEB，已跳过 NoMachine 安装。"
      echo "       请从 https://downloads.nomachine.com/ 下载 ARM64 版放入 $SCRIPT_DIR 后重跑。"
    fi

    if [[ "$installed_any" -eq 1 ]]; then
      echo "[修复依赖] sudo apt-get install -f -y"
      sudo apt-get update -qq
      sudo apt-get install -f -y
    fi
    echo "完成。"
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
