# Autoware Docker 实测项目

> 把 **Autoware 2.0（universe）** 在 **Ubuntu 26.04** 上跑起来、并完成全量源码编译的完整记录与可复现操作手册。
> 目标机器：`wayne-NUC`，Ubuntu 26.04 LTS (resolute)，无 NVIDIA 显卡，8 核 / 30 GB / 314 GB，`sudo` 需交互式密码。
> 实测日期：2026-11-28。

本目录是这个项目的根。**想复现/重跑看操作手册，想快速了解项目现状看本页。**

---

## 1. 当前状态（一眼看板）

| 阶段 | 状态 | 关键结果 |
|---|---|---|
| 环境核查 | ✅ | 26.04 无 ROS2；Docker Hub 被墙；ghcr 通但 blob 限速 → 判定走 Docker |
| Docker 安装 | ✅ | `docker.io` 29.1.3；`docker.sock` 用 `setfacl` 给当前用户（免 sudo 免重登） |
| 镜像拉取 | ✅ | 运行版 11.2 GB + 开发版 11.6 GB，走 `ghcr.1ms.run` 代理 |
| 运行 planning sim | ✅ | 110 个 ROS 节点 / 583 个话题，RViz 窗口正常弹出；设起点终点后车辆行驶（mode=2，0.94→1.42 m/s） |
| 源码全量编译 | ✅ | **502 / 502 包通过，0 失败，耗时 2 h 33 min 15 s，EXIT=0** |
| 重编译（误删后恢复） | ✅ | 误 `docker start aw_build` 触发脚本内 `rm -rf autoware`，源码与产物被清空；挂回 559 MB ccache 重编，**502/502、0 失败、39 min 31 s、BUILD_EXIT=0**（日志 `ws/build2.log`） |
| 编译产物属主 | ✅ | `build/` `install/` `log/` 已 `chown` 回宿主机用户，IDE 可编辑 |
| 源码 → 运行闭环 | ⬜ 可选 | 尚未从源码 `install/` 启动 sim 验证；运行验证用的是预编译镜像 |
| 节点开发 demo | ✅ | 自研包 `keyboard_speed_control`（Python 原型）：limit 1.0 → 0.9998 m/s；override 6.0 → 5.99 m/s（超规划上限 4.17），横向仍由轨迹跟随 |
| C++ 生产版 + 实车部署 | ✅ | `keyboard_speed_controller`（C++/ament_cmake）：话题/参数与 Python 版完全一致；端到端实测 target 1.0→车速 1.0012、2.5→2.5021 m/s，`current_max_velocity` 精确跟随；含一键组合 demo launch + 自定义 RViz；键盘/自动驾驶切换操作见教程第 15 节，实车集成/安全/迁移清单见第 16–18 节 |
| 磁盘清理 | ⬜ 可选 | KVM/qemu 残留约 2 GB 可清理（不影响主任务） |

---

## 2. 产物与路径速查

| 东西 | 路径 | 说明 |
|---|---|---|
| 📘 操作手册 | [Autoware_Docker_安装与实测指南.md](./Autoware_Docker_安装与实测指南.md) | 纯命令行、踩坑用删除线标注，重跑看这个 |
| 📗 节点开发教程 | [Autoware_节点开发教程_键盘控速.md](./Autoware_节点开发教程_键盘控速.md) | 键盘控速 + 轨迹跟随，含完整代码、两种实现方案与实测数据 |
| 📕 调试手册（新版） | [Autoware_键盘控速_调试手册_v2.md](./Autoware_键盘控速_调试手册_v2.md) | **推荐**：基于自定义镜像（autoware-sim:custom 预装 tmux/gdb）、已验证的话题架构（发 candidates + TRANSIENT_LOCAL）、selector 仲裁逻辑、tmux 两窗口工作流、gear 初始化 |
| 🛠 **L4 调试操作手册** | [Autoware_L4调试操作手册.md](./Autoware_L4调试操作手册.md) | **日常调试主入口**（L4 之后用）：docker/tmux/source/colcon 操作细节、RViz 面板与布局保存（XDG 持久化）、命令行观测、状态判读速查、故障决策树、键盘节点专项 |
| 📕 调试手册（旧版） | [Autoware_键盘控速_调试手册.md](./Autoware_键盘控速_调试手册.md) | IDE 看码、容器内编译、gdb 断点、rosbag 录放、PlotJuggler 时间轴曲线、与现有组件联调（保留作历史排查记录） |
| 🖥 RViz 配置与修复记录 | [Autoware_RViz配置与修复记录.md](./Autoware_RViz配置与修复记录.md) | 自定义 RViz 的图层/QoS/工具配置，以及每次修复的问题、原因与验证（含"设终点无路线"） |
| 📂 自研包（Python 原型） | `/home/wayne/.cache/awtest/ws/autoware/src/local/keyboard_speed_control` | `src/local/` 不受 `vcs import` 影响 |
| 📂 自研包（C++ 生产版） | `/home/wayne/.cache/awtest/ws/autoware/src/local/keyboard_speed_controller` | 可直接拷入实车工作区；含 `launch/keyboard_demo.launch.py` 与 `config/keyboard_demo.rviz` |
| 🚀 一键 demo 入口 | `ros2 launch keyboard_speed_controller keyboard_demo.launch.py map_path:=... mode:=limit` | 仿真栈 + C++ 节点 + 自定义 RViz 一条命令起（详见教程第 14 节） |
| 🔁 一键重置 demo | `/home/wayne/.cache/awtest/ws/demo_reset.sh`（容器内 `/home/aw/ws/demo_reset.sh`） | 清路线→设起点终点→档位 DRIVE→切 AUTONOMOUS→打印自检，替代逐条敲命令 |
| 🎛️ RViz 面板 | `keyboard_demo.rviz` 已预置 | 左侧 OperationMode（点按钮切 AUTONOMOUS/STOP）、Route（清/设路线）、AutowareState（状态总览）；Displays 含 SteeringAngle 转角、VelocityHistory 速度、ConsoleMeter 仪表 |
| 📂 源码工作区（宿主机） | `/home/wayne/.cache/awtest/ws/autoware` | IDE 直接打开此目录；代码在 `src/{core,universe,launcher,sensor_component}` |
| 📂 编译产物 | `/home/wayne/.cache/awtest/ws/autoware/{build,install,log}` | 502 包；属主 `wayne:wayne` |
| 📄 编译日志 | `/home/wayne/.cache/awtest/ws/build2.log` | 第二次编译（1.6 MB，`Summary: 502 packages finished [39min 31s]`）；首次日志已被误删事故覆盖，结论保留在手册 8.2 |
| 🗺️ 示例地图 | `/home/wayne/.cache/awtest/data/maps/sample-map-planning` | planning sim 用 |
| 📡 DDS 配置 | `/home/wayne/.cache/awtest/cyclonedds-wlan.xml` | 绑 `wlo1` + `ParticipantIndex none`，本机启动 sim 必须 |
| 🐳 运行镜像 | `ghcr.io/autowarefoundation/autoware:universe-jazzy` | 预编译，直接跑 sim |
| 🐳 开发镜像 | `ghcr.io/autowarefoundation/autoware:universe-devel-jazzy` | 编译源码用 |
| 📦 编译容器 | `aw_dev`（运行中，`sleep infinity` 保活） | 进去 `docker exec -it aw_dev bash` |
| ⚠️ 危险容器 | `aw_build`（已退出，**不要 start**） | CMD 是 `bash build_autoware.sh`，脚本第一条 `rm -rf autoware` |

---

## 3. 关键决策（为什么是这样）

1. **Docker，不原生安装**：26.04 没有 ROS 2 的 apt 源，Autoware 的 Ansible 只认 22.04/24.04，硬上代价极高。
2. **不用 conda**：镜像内是系统 Python 3.12 + ROS 2 Jazzy，全程不涉及 conda。
3. **镜像走 `ghcr.1ms.run` 代理**：Docker Hub 被墙；`ghcr.io` 通但 blob 域名 `pkg-containers.githubusercontent.com` 限速到 0–27 KB/s，代理后约 5 MB/s。拉取后 `docker tag` 回 `ghcr.io/...` 原名。
4. **运行用 `--network host` + 自定义 CycloneDDS**：默认 bridge 网络只有 `lo`，而本机 `lo` 不支持组播 → DDS 建域失败；自定义配置绑 `wlo1` 解决。100+ 节点会耗尽 participant 索引 → 改 `<ParticipantIndex>none</ParticipantIndex>`。
5. **编译 `--parallel-workers 4`**：30 GB 内存下 8 核全开容易在感知大包上 OOM，4 较稳。
6. **源码放宿主机 bind mount**：容器只负责编译环境，源码/产物始终在宿主机，IDE 可直接打开，删容器不丢。
7. **`chown` 要绕过 entrypoint**：容器默认 root，产物属主是 root；但镜像 entrypoint 会把命令降权为 `aw` 用户再 exec，直接 `docker run -u 0 chown` 会 `Operation not permitted`，必须加 `--entrypoint /bin/sh`。

---

## 4. 任务时间线（对应整段对话）

1. 核查环境 → 判定原生安装不可行，确定 Docker 路线。
2. 装 `docker.io` → 解决 `docker.sock` 权限（`usermod` + `setfacl`，让已开的 IDE 进程也能用）。
3. 拉镜像（`ghcr.1ms.run` 代理）→ 运行版 + 开发版落地。
4. 下载示例地图（S3 限速 27 KB/s → 16 路 range 并行下载，sha256 校验通过）。
5. 运行 planning sim → 解决 DDS 组播（`lo`）与 participant 索引两个坑 → 110 节点 / 583 话题 / RViz 正常。
6. 起开发容器 `aw_build` → 修 apt（清华源 + `ForceIPv4`）→ 修 rosdep（`ROSDISTRO_INDEX_URL` 指清华）→ `vcs import --shallow`（`insteadOf` 到 gh-proxy）。
7. `colcon build` 全量编译 → 2 h 33 min，**502/502，0 失败**，容器自然退出（`EXIT=0`）。
8. 编译产物 `chown` 回宿主机用户（发现 entrypoint 降权坑，用 `--entrypoint /bin/sh` 绕过）。
9. 演示调通：RViz 设起点/终点 → 切 AUTONOMOUS → 车辆行驶；同时定位两个使用坑：RViz 关了自动重启、误点 Local 导致 MRM 锁死（见手册 6.7 / 6.8）。
10. 误 `docker start aw_build` → 脚本 `rm -rf autoware` 清空工作区 → 抢救 ccache、重新拉源码，15:01 起在新容器 `aw_dev` 重编，39 min 31 s 后 **502/502 通过、0 失败**。
11. 编译后验证：`chown` 回 `wayne`；`source install/setup.bash` 后 `ros2 pkg list` = 798，关键包前缀指向自编译 `install/`。
12. 整理项目文档：Docker 配置、源码拉取与编译、日常命令行操作；补充 Docker / Git 常规操作（手册第 13 节）。
13. 开发并实测节点 demo `keyboard_speed_control`：方案 A（外部限速）1.0 → 0.9998 m/s；方案 B（改门控输入）6.0 → 5.99 m/s，横向保持轨迹跟随；教程见 `Autoware_节点开发教程_键盘控速.md`。

---

## 5. 待办 / 下一步

- [ ] **可选**：从源码 `install/setup.bash` 启动一次 planning sim，做「编译 → 运行」闭环验证（与预编译镜像路径对比）。
- [ ] **可选**：清理 `/home/wayne/.cache/awtest/qemu` 及 VM 残留，释放约 2 GB 磁盘。
- [ ] **长期**：把「cyclonedds.xml 网卡名」「chown 绕过 entrypoint」这两个反复出现的坑固化（已写入手册第 10.5 节）。

---

## 6. 如何继续这个项目

- **想重跑 / 复现**：看操作手册第 12 节「最短可复现路径（TL;DR）」。
- **想改代码 + 增量编译**：IDE 打开 `/home/wayne/.cache/awtest/ws/autoware`，改完后：
  ```bash
  docker exec -it aw_dev bash
  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install --packages-select <包名> --cmake-args -DCMAKE_BUILD_TYPE=Release
  ```
  > **不要 `docker start aw_build`**：它一启动就会执行脚本里的 `rm -rf autoware`，把源码和 2.5 小时的编译产物全部删掉（已实际发生过一次）。
- **想跑 sim**：手册第 6 节；不想被 RViz 自动重启烦，见 6.7；车不动见 6.8。
- **日常命令（话题/服务/日志/rqt/gdb）**：手册 10.7；改代码与加包：10.8；Git 回滚与备份：10.9；Docker/Git 基础操作：第 13 节。
- **想写自己的节点**：看 [节点开发教程](Autoware_节点开发教程_键盘控速.md)，从键盘控速 demo 起步。
- **遇到问题**：先查手册第 9 节「问题汇总」（共 21 条）。
