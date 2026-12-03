# 从零部署指南（新电脑）

> 适用：在**一台全新电脑**上复现本项目的 Autoware L4 仿真环境。
> 本机参考环境：Ubuntu + Docker 29.1.3 + Autoware Universe (Jazzy) + ROS 2 Jazzy。
> 文中 `$HOME` 指当前用户家目录；本机为 `/home/wayne`。

---

## 0. 环境要求

| 项 | 最低 | 推荐 |
|---|---|---|
| 系统 | Ubuntu 22.04（Jammy） | Ubuntu 24.04（Noble） |
| 架构 | x86_64 | x86_64 |
| 内存 | 16 GB | 32 GB |
| 磁盘 | 60 GB 可用 | 120 GB SSD |
| 显卡 | 无独显可跑（CPU 渲染） | NVIDIA + 驱动（可选 GPU 包） |
| 网络 | 能访问 `ghcr.io` 或国内加速站 `ghcr.1ms.run` | 稳定 100Mbps |

**磁盘占用预估**：镜像 23 GB（runtime 11.2 + devel 11.6）+ 编译产物 8–12 GB + 地图/数据 2 GB。

---

## 1. 安装 Docker

```bash
# 🖥 宿主机（需 sudo，此步骤请自己执行）
# 1) 安装依赖
sudo apt-get update
sudo apt-get install -y ca-certificates curl gnupg

# 2) 添加 Docker 官方 GPG key
sudo install -m 0755 -d /etc/apt/keyrings
curl -fsSL https://download.docker.com/linux/ubuntu/gpg | \
  sudo gpg --dearmor -o /etc/apt/keyrings/docker.gpg
sudo chmod a+r /etc/apt/keyrings/docker.gpg

# 3) 添加 apt 源（国内可换为 mirrors.tuna.tsinghua.edu.cn/docker-ce）
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.gpg] \
https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) stable" | \
  sudo tee /etc/apt/sources.list.d/docker.list > /dev/null

# 4) 安装
sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin

# 5) 当前用户加入 docker 组（避免每条命令 sudo）
sudo usermod -aG docker $USER
newgrp docker          # 或注销重登
```

验证：

```bash
docker version --format 'Client {{.Client.Version}} / Server {{.Server.Version}}'
docker run --rm hello-world
```

> **常见问题**：装完立刻 `docker ps` 报 `permission denied while trying to connect to the Docker daemon socket` → 组身份未生效，执行 `newgrp docker` 或重新登录；仍不行用 `sudo setfacl -m u:$USER:rw /var/run/docker.sock`。
> Docker 服务重启后 socket ACL 会失效，需重新 `setfacl`。

---

## 2. 目录规划

```bash
# 🖥 宿主机
mkdir -p $HOME/.cache/awtest/{ws,data,ccache-backup}
```

| 宿主机路径 | 容器内路径 | 用途 |
|---|---|---|
| `$HOME/.cache/awtest/ws` | `/home/aw/ws` | Autoware 源码 + 编译产物（bind mount，持久） |
| `$HOME/.cache/awtest/data` | `/home/aw/autoware_data` | 地图、数据包 |
| `$HOME/.cache/awtest/ccache-backup/.ccache` | `/home/aw/.ccache` | 编译缓存（devel 容器） |
| `$HOME/.cache/awtest/cyclonedds-wlan.xml` | `/cyclonedds.xml`（只读） | DDS 配置 |

---

## 3. DDS 配置（必须按新机器网卡修改）

```bash
# 🖥 先看本机网卡名
ip -br link
# 例如输出：wlo1  UP  ...   ← 无线网卡
#          enp3s0 UP  ...   ← 有线网卡
```

创建 `$HOME/.cache/awtest/cyclonedds-wlan.xml`，把 `NetworkInterface name` 改成上一步看到的网卡名：

```xml
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config"
            xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
            xsi:schemaLocation="https://cdds.io/config https://raw.githubusercontent.com/eclipse-cyclonedds/cyclonedds/master/etc/cyclonedds.xsd">
  <Domain Id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="wlo1" priority="default" multicast="default"/>
      </Interfaces>
      <AllowMulticast>default</AllowMulticast>
      <MaxMessageSize>65500B</MaxMessageSize>
    </General>
    <Discovery>
      <ParticipantIndex>none</ParticipantIndex>
    </Discovery>
    <Internal>
      <SocketReceiveBufferSize min="1MB"/>
      <Watermarks>
        <WhcHigh>500kB</WhcHigh>
      </Watermarks>
    </Internal>
  </Domain>
</CycloneDDS>
```

> 网卡名不对会导致**所有 ROS 话题互相看不到**，且无明确报错。换网络环境（有线/无线切换）时要同步修改。

---

## 4. 拉取镜像

```bash
# 🖥 方式 A：直连 ghcr.io（网络好时）
docker pull ghcr.io/autowarefoundation/autoware:universe-jazzy
docker pull ghcr.io/autowarefoundation/autoware:universe-devel-jazzy

# 🖥 方式 B：国内加速站（ghcr.io 不可达时）
docker pull ghcr.1ms.run/autowarefoundation/autoware:universe-jazzy
docker pull ghcr.1ms.run/autowarefoundation/autoware:universe-devel-jazzy
# 拉完打回原名，供 Dockerfile 使用
docker tag ghcr.1ms.run/autowarefoundation/autoware:universe-jazzy \
           ghcr.io/autowarefoundation/autoware:universe-jazzy
docker tag ghcr.1ms.run/autowarefoundation/autoware:universe-devel-jazzy \
           ghcr.io/autowarefoundation/autoware:universe-devel-jazzy
```

**镜像说明**：

| 镜像 | 大小 | 用途 |
|---|---|---|
| `universe-jazzy` | 11.2 GB | 运行时：跑仿真栈 + RViz（无编译工具链） |
| `universe-devel-jazzy` | 11.6 GB | 开发：带 gcc/ccache，用于 colcon build |

两者都预装了 `/opt/autoware`（Tier IV 官方编译好的约 200 个包）。

---

## 5. 构建自定义镜像（可选，推荐）

官方镜像每次新建容器都要重新装 tmux/gdb/vim。用仓库内 Dockerfile 固化：

```bash
# 🖥 在仓库根执行（Dockerfile.autoware-sim / Dockerfile.autoware-dev）
docker build -f Dockerfile.autoware-sim -t autoware-sim:custom .
docker build -f Dockerfile.autoware-dev -t autoware-dev:custom .
```

两个 Dockerfile 的作用：

| 文件 | 基础镜像 | 额外安装 |
|---|---|---|
| `Dockerfile.autoware-sim` | universe-jazzy | tmux、gdb、net-tools、iputils-ping、vim |
| `Dockerfile.autoware-dev` | universe-devel-jazzy | tmux、vim、python3-pip |

> 两者都把 Ubuntu/ROS 源换成清华镜像，否则 build 阶段 apt 会非常慢。
> 以后要加工具，在对应 Dockerfile 的 `apt-get install` 里加一行重新 build 即可。
> 基础镜像升级时改 `ARG TAG=...`。

---

## 6. 准备源码

### 6.1 官方 Autoware 源码

```bash
# 🐳 在 aw_dev 容器内执行（或任意有 vcs/rosdep 的环境）
cd /home/aw/ws
git config --global url."https://gh-proxy.com/https://github.com/".insteadOf "https://github.com/"
git clone --depth 1 --branch 2.0.0 https://github.com/autowarefoundation/autoware.git
cd autoware
mkdir -p src
vcs import --shallow src < repositories/autoware.repos
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install -y --from-paths src --ignore-src --rosdistro jazzy
```

### 6.2 本项目自定义包

```bash
# 🐳 或 🖥 在 ws/autoware/src/local 位置
cd /home/aw/ws/autoware
mkdir -p src/local
cd src/local
git clone git@github.com:WayneCherish/AutowareForFoda.git .
# 仓库内包含：
#   keyboard_speed_controller/    C++ 键盘控速节点
#   keyboard_speed_control/       Python 旧版键盘节点
#   data_replay/                  数据采集/回放模块
#   docs/                         全部项目文档（本文件所在处）
```

---

## 7. 编译

### 7.1 启动开发容器 `aw_dev`

```bash
# 🖥
docker run -d --rm --name aw_dev --network host --entrypoint bash \
  -v $HOME/.cache/awtest/ws:/home/aw/ws \
  -v $HOME/.cache/awtest/ccache-backup/.ccache:/home/aw/.ccache \
  autoware-dev:custom -lc 'sleep infinity'
```

### 7.2 全量编译（首次，约 1–3 小时）

```bash
# 🐳 aw_dev
docker exec -it aw_dev bash
cd /home/aw/ws
bash build_autoware.sh
```

`build_autoware.sh` 做的事：

| 步骤 | 内容 |
|---|---|
| 1 | apt 源换清华镜像 + 强制 IPv4 |
| 2 | 通过 `gh-proxy.com` 代理克隆 autoware `2.0.0`，`vcs import` 全部子仓库 |
| 3 | `rosdep install` 补齐依赖 |
| 4 | `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 4` |

> 无 CUDA 的机器会跳过约 8 个 GPU 包（cuda_utils、tensorrt_* 等），build 末尾和 `source install/setup.bash` 时输出 `not found`，**属正常现象**，不影响仿真。

### 7.3 增量编译（日常）

```bash
# 🐳 aw_dev
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
cd /home/aw/ws/autoware
colcon build --symlink-install --packages-select keyboard_speed_controller data_replay \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

编译后**必须重启对应节点**才生效（编译只更新磁盘文件，运行中的进程仍用旧代码）。

---

## 8. 运行与验证

### 8.1 启动运行时容器 `autoware_sim`

```bash
# 🖥 先授权 X11（每次宿主机重启后都要执行一次）
xhost +local:

# 🖥 启动容器
docker run -d --rm --name autoware_sim --network host --entrypoint bash \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -e DISPLAY=$DISPLAY \
  -v $HOME/.cache/awtest/ws:/home/aw/ws \
  -v $HOME/.cache/awtest/data:/home/aw/autoware_data \
  -v $HOME/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  autoware-sim:custom -lc 'sleep infinity'
```

### 8.2 启动仿真栈（tmux 两窗口）

```bash
# 🖥 进容器
docker exec -it -u 1000 autoware_sim bash

# 🐳 建会话
tmux new-session -d -s aw -n autoware
tmux new-window -t aw -n keyboard

# 🐳 window 0：仿真 + RViz
tmux send-keys -t aw:0 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:0 "source /home/aw/ws/autoware/install/setup.bash 2>/dev/null" Enter
tmux send-keys -t aw:0 "ros2 launch keyboard_speed_controller keyboard_demo.launch.py \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning mode:=limit" Enter

# 🐳 等 60 秒后 window 1：键盘节点
tmux send-keys -t aw:1 "source /opt/autoware/setup.bash" Enter
tmux send-keys -t aw:1 "source /home/aw/ws/autoware/install/setup.bash 2>/dev/null" Enter
tmux send-keys -t aw:1 "ros2 run keyboard_speed_controller keyboard_speed_controller_node \
  --ros-args -p mode:=limit -p initial_speed:=1.0 -p max_speed:=2.0 -p speed_step:=0.2" Enter
```

### 8.3 验收

按顺序检查，全部通过才算部署成功：

| # | 检查 | 期望 |
|---|---|---|
| 1 | `pgrep -af "[k]eyboard_demo.launch"` | 只有 1 个进程 |
| 2 | `ros2 node list \| wc -l` | ≈ 110（>200 说明重复栈） |
| 3 | RViz 窗口 | 弹出，显示地图/车辆/轨迹 |
| 4 | 设起点 + 终点 | `routing state = 2` |
| 5 | 发 gear DRIVE(2) | `gear_report = 2` |
| 6 | 切 AUTONOMOUS | `mode = 2`，`is_paused = false` |
| 7 | 车速 | > 0，车开始移动 |
| 8 | tmux window 1 按 `w`/`s` | 车速跟随变化 |

详细步骤与排错见 `docs/l4_debug_manual.md`（L4 调试操作手册）。

---

## 9. 网络受限环境的额外处理

| 场景 | 处理 |
|---|---|
| `ghcr.io` 不可达 | 用 `ghcr.1ms.run` 拉取后 `docker tag` 回原名 |
| GitHub 克隆慢/失败 | `git config --global url."https://gh-proxy.com/https://github.com/".insteadOf "https://github.com/"` |
| apt 慢 | Dockerfile 已换清华源；宿主机也建议换 |
| `rosdep update` 失败 | `export ROSDISTRO_INDEX_URL=https://mirrors.tuna.tsinghua.edu.cn/rosdistro/index-v4.yaml` |
| 公司代理 | `export https_proxy=http://<proxy>:<port>`，且 Docker daemon 需单独配置代理 |

---

## 10. 备份与迁移

### 10.1 代码

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local
git push origin --all          # 推送所有分支
```

分支约定：

| 分支 | 内容 |
|---|---|
| `master` | 基线（键盘包 + 文档） |
| `feature/keyboard-speed` | 键盘控速 |
| `feature/data-replay` | 数据采集/回放 |

### 10.2 镜像（离线迁移）

```bash
# 🖥 导出
docker save autoware-sim:custom | gzip > autoware-sim-custom.tar.gz

# 🖥 导入（新机器）
gunzip -c autoware-sim-custom.tar.gz | docker load
```

### 10.3 不需要备份的东西

| 内容 | 原因 |
|---|---|
| `build/` `install/` `log/` | 可重新编译生成 |
| 容器本身 | `--rm` 设计为一次性；重建即可 |
| 容器内 `/tmp` | 临时文件 |

---

## 11. 常见问题

| 现象 | 原因 | 解决 |
|---|---|---|
| `permission denied ... docker.sock` | 用户不在 docker 组 | `sudo usermod -aG docker $USER && newgrp docker` |
| 容器内 ROS 话题互相看不到 | DDS 网卡名不对 | 按 §3 改 `cyclonedds-wlan.xml` |
| RViz 无法启动、无报错 | 没执行 xhost | `xhost +local:` |
| `source install/setup.bash` 报 GPU 包 not found | 无 CUDA | 忽略 |
| 容器重建后 tmux 没了 | `--rm` 容器 | 用自定义镜像（预装 tmux）并重建会话 |
| 车不动、`hazard level=3` | gate 锁死 | 重启仿真栈，按 `docs/l4_debug_manual.md` §7.11 |
| 重复节点、话题重复发布 | 起了两套 launch | 只保留一套，`pkill` 多余进程 |
| 编译很慢 | 没装 ccache / 并行数低 | 用 devel 镜像（自带 ccache），`--parallel-workers` 调到物理核数 |

---

## 12. 部署完成检查清单

- [ ] `docker version` 客户端/服务端均可用
- [ ] 两个官方镜像 + 两个 custom 镜像存在
- [ ] `$HOME/.cache/awtest/{ws,data,ccache-backup}` 存在
- [ ] `cyclonedds-wlan.xml` 网卡名与本机一致
- [ ] `src/local` 已克隆，三个分支齐全
- [ ] `colcon build` 成功，`install/` 下能看到 `keyboard_speed_controller`
- [ ] `xhost +local:` 已执行，RViz 能弹出
- [ ] 节点数 ≈ 110，单栈
- [ ] 起点/终点/档位/模式四步走通，车速 > 0
- [ ] 键盘 `w`/`s` 能改变限速

---

## 13. 相关文档

| 文档 | 内容 |
|---|---|
| `docs/l4_debug_manual.md` | L4 日常调试操作手册（首选） |
| `docs/keyboard_manual_v2.md` | 键盘控速 L1–L4 分级验证 |
| `docs/rviz_config_record.md` | RViz 配置项与历史修复记录 |
| `docs/keyboard_dev_tutorial.md` | 键盘节点开发教程（代码结构） |
| `docs/data_replay_plan.md` | 数据采集/回放模块开发计划 |
| `docs/architecture.md` | 数据回放架构设计 |
