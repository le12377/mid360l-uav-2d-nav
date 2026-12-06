# 机载辅助工具（隔离存放）

本目录与 ROS 功能包完全隔离，用于存放 Orange Pi 5 Max（ARM64）实测可用的辅助 `.deb` 安装包与一键安装脚本。

> **版权与体积说明**：`.gitignore` 已默认忽略 `*.deb`——其中 **NoMachine** 属于闭源商业免费软件，其许可协议限制未经授权二次分发；**Clash Verge**（GPL-3.0）安装包亦超过 40 MB。因此仓库仅保留脚本与版本号清单，请从官方渠道下载对应 ARM64 `.deb` 放入本目录后安装。

## 实测版本清单（ARM64）

| 软件 | 实测版本文件名 | 协议 | 官方获取地址 |
|---|---|---|---|
| **Clash Verge Rev** | `clash-verge_1.7.7_arm64.deb` | GPL-3.0 | https://github.com/clash-verge-rev/clash-verge-rev/releases/download/v1.7.7/clash-verge_1.7.7_arm64.deb |
| **NoMachine** | `nomachine_9.1.24_6_arm64.deb` | 闭源免费（不可二次分发） | https://downloads.nomachine.com/ |

## 安装与卸载命令

> 注意：`dpkg -i` 是**安装**（install），`dpkg -r` 是**卸载**（remove）。

```bash
# 方式一：使用隔离脚本按指定实测版本安装（自动拉取 Clash Verge 1.7.7；NoMachine 需手动放入本目录）
chmod +x install_tools.sh
./install_tools.sh install

# 如需覆盖版本号：
# CLASH_VERGE_VERSION=1.7.7 NOMACHINE_VERSION=9.1.24_6 ./install_tools.sh install

# 方式二：手动单个安装
sudo dpkg -i clash-verge_1.7.7_arm64.deb
sudo dpkg -i nomachine_9.1.24_6_arm64.deb
sudo apt-get install -f -y   # 若提示缺依赖，自动修复

# 卸载（dpkg -r 后接软件包名，不是 .deb 文件名）
./install_tools.sh remove
# 或手动：
# sudo dpkg -r clash-verge
# sudo dpkg -r nomachine
```
