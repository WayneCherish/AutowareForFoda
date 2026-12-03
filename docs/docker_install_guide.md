# Autoware 2.0（universe）在 Ubuntu 26.04 上的 Docker 安装与实测记录

> 目标机器：`wayne-NUC`，Ubuntu 26.04 LTS (resolute)，8 核 / 30 GB 内存 / 314 GB 可用磁盘，无 NVIDIA 显卡，`sudo` 需交互式密码。
> 实测日期：2026-11-28。
> 本文所有命令均为「一条一条敲」的形式，不含任何脚本；被删除线划掉的命令是**实际走过但失败/走错**的步骤，旁边注明了原因，保留下来供排错时对照。
>
> **本机实测路径约定**（后文命令全部按这个来；换机器时把 `/home/wayne/.cache/awtest` 整体替换成你自己的目录即可）：
>
> | 用途       | 宿主机路径                                           | 容器内路径                    |
> | -------- | ----------------------------------------------- | ------------------------ |
> | 总目录      | `/home/wayne/.cache/awtest`                     | —                        |
> | 地图/数据    | `/home/wayne/.cache/awtest/data`                | `/home/aw/autoware_data` |
> | DDS 配置   | `/home/wayne/.cache/awtest/cyclonedds-wlan.xml` | `/cyclonedds.xml`        |
> | 源码/编译工作区 | `/home/wayne/.cache/awtest/ws`                  | `/home/aw/ws`            |
> | 编译日志     | `/home/wayne/.cache/awtest/ws/build.log`        | `/home/aw/ws/build.log`  |
>
> **按需求跳读**：Docker 安装与配置 → 第 4、6.2–6.4 节；源码拉取与编译 → 第 7 节；日常命令行操作（ROS 2、改代码、备份）→ 第 10.2、10.7–10.9 节；踩坑速查 → 第 9 节。

***

## 0. 先说结论

| 问题                                     | 结论                                                                                                                                                                                                                                       |
| -------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 能否在 Ubuntu 26.04 上「原生 apt 安装」Autoware？ | **不能**。Autoware 2.0 官方只支持 Ubuntu 22.04 + ROS 2 Humble、Ubuntu 24.04 + ROS 2 Jazzy；26.04 既没有 ROS 2 的 apt 源，Autoware 的 Ansible 也会直接拒绝非 22.04/24.04 的发行版。                                                                                    |
| 能否不用 conda？                            | **可以，全程不涉及 conda**。Docker 镜像内是系统自带的 Python 3.12 + ROS 2 Jazzy，没有 conda。                                                                                                                                                                  |
| 最终采用的方式                                | **Docker**：宿主机只装 `docker.io`，Autoware 跑在官方 24.04/Jazzy 镜像里。                                                                                                                                                                              |
| 是否实测通过                                 | **运行**：`universe-jazzy` 镜像启动 planning simulator 成功，110 个 ROS 节点、583 个话题，RViz 窗口正常弹出。<br>**编译**：`universe-devel-jazzy` 镜像内对 Autoware 2.0.0 全量源码 `colcon build`，**502/502 包通过、0 失败**；首次 2 h 33 min，挂 ccache 重编 39 min 31 s，结果见第 8.2、8.3 节。 |
| 已知限制                                   | 本机无 GPU，感知类模型（TensorRT/CUDA）不可用；planning simulator 使用的是 dummy perception，规划/控制链路可以正常跑。HuggingFace 被墙，ML 模型无法下载，不影响本 demo。                                                                                                                |

***

## 1. 环境事实核对（实测）

```bash
cat /etc/os-release | head -3
# Ubuntu 26.04 LTS (Resolute Raccoon)  VERSION_CODENAME=resolute

ls /opt/ros
# ls: cannot access '/opt/ros': No such file or directory   （没有任何 ROS 2）

apt-cache policy ros-jazzy-desktop
# 无候选版本（26.04 的 apt 源里没有 ROS 2）

nproc; free -g | head -2; df -h /
# 8 核 / 30 GB / 314 GB 可用

sudo -n true
# sudo: interactive authentication is required   （sudo 必须人工输密码）
```

网络可用性实测（这是后面很多问题的根源）：

| 目标                                                  | 结果                  | 说明                                                  |
| --------------------------------------------------- | ------------------- | --------------------------------------------------- |
| `https://registry-1.docker.io`                      | 不通                  | **Docker Hub 被墙**，`hello-world` 拉不下来                |
| `https://ghcr.io`                                   | 通                   | Autoware 官方镜像仓库                                     |
| `https://pkg-containers.githubusercontent.com`      | **限速**（约 0～27 KB/s） | ghcr 的实际 blob 存储域名，直连 `docker pull ghcr.io/...` 会卡死 |
| `https://github.com`                                | 通                   | 源码可以 clone                                          |
| `https://huggingface.co`                            | 不通                  | ML 模型（artifacts）下载不了                                |
| `https://autoware-files.s3.us-west-2.amazonaws.com` | 通但极慢（约 27 KB/s）     | 示例地图下载源                                             |
| `https://mirrors.tuna.tsinghua.edu.cn`              | 通，很快                | 后面用于 apt / rosdep 加速                                |
| `https://ghcr.1ms.run`                              | 通，约 5 MB/s          | ghcr 的国内代理，最终用它拉镜像                                  |

***

## 2. 为什么不能原生安装（以及为什么不建议硬上）

- ROS 2 Jazzy 的官方二进制只发布到 Ubuntu 24.04（noble）；Humble 只到 22.04（jammy）。26.04（resolute）没有对应 deb。
- Autoware 2.0 的 Ansible 安装脚本会读取 `/etc/os-release`，只认 22.04/24.04，其它版本直接报错退出。
- 绕过方式（自己编译 ROS 2、自己解决 26.04 的 ABI/依赖）代价极高且没有官方支持，不值得。

实际验证过的反例（在 24.04 环境里也踩到了 ROS 源的问题，可作为参考）：

```bash
~~sudo apt install -y ros-jazzy-desktop~~        # 问题：26.04 源里根本没有这个包
~~curl -sSL http://packages.ros.org/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg~~
# 问题：2026 年这个 key 已过期，apt update 报 EXPKEYSIG F42ED6FBAB17C654
# 正确做法（24.04 机器上）：
gpg --keyserver hkps://keyserver.ubuntu.com --recv-keys F42ED6FBAB17C654
gpg --export F42ED6FBAB17C654 | sudo tee /usr/share/keyrings/ros-archive-keyring.gpg >/dev/null
```

结论：**走 Docker，且不需要 conda**。

***

## 3. Docker 对新手意味着什么（优缺点）

优点：

1. Autoware 的依赖（ROS 2 Jazzy、CUDA 相关库、几百个 apt 包）全部封装在镜像里，不会污染 26.04 宿主机。
2. 官方提供编译好的镜像，跳过「装 ROS → 装依赖 → 编译」这一最容易失败的过程。
3. 环境可整体删除（`docker rmi`），出问题重来成本低。
4. 镜像内部就是 Ubuntu 24.04，与官方支持矩阵完全一致。

缺点 / 本机会遇到的坑：

1. 占磁盘：一个镜像落地约 11 GB（本文用到运行版 + 开发版，共约 23 GB）。
2. 图形界面要手动转发（`DISPLAY` + `/tmp/.X11-unix` + `xhost`）。
3. 网络：Docker Hub 不可达；ghcr 的 blob 域名被限速，必须换国内代理。
4. 容器内 DDS 默认绑定 `lo`，而本机 `lo` 不支持组播，需要自定义 CycloneDDS 配置（第 6.4 节）。
5. 容器内默认 `root` 用户，生成的文件属主也是 root，需要时可 `--user $(id -u):$(id -g)`。

***

## 4. 安装 Docker（宿主机，需要 sudo，由用户执行）

> 以下命令全部在宿主机普通终端执行。实测 Ubuntu 26.04 自带的 `docker.io` 版本为 29.1.3，足够用；**不要**去加 `download.docker.com` 的源（26.04 没有对应发行版代号，会 404）。

### 4.1 安装

```bash
sudo apt update
sudo apt install -y docker.io docker-compose-v2 git
docker --version
# Docker version 29.1.3, build 29.1.3-0ubuntu4.1
containerd --version
# containerd github.com/containerd/containerd/v2 2.2.2
```

> 实测：`docker-compose-v2` 可以不装，本文只用 `docker run`；但装了以后 `docker compose` 可用，便于以后跑官方的 compose demo。

### 4.2 让当前用户能用 docker（不需要每次 sudo）

```bash
sudo usermod -aG docker $USER
newgrp docker
```

`newgrp` 只对当前终端生效；关掉终端再开、或重新登录后永久生效。

**踩坑 1（组身份未生效）**

```bash
~~sudo usermod -aG docker $USER && docker run --rm hello-world~~
# 问题：permission denied while trying to connect to the docker API at unix:///var/run/docker.sock
# 原因：usermod 只改了 /etc/group，已经打开的 shell / IDE 进程不会自动获得新组。
# 处理：newgrp docker，或注销重新登录；IDE（如 Trae）需要重启后才会继承 docker 组。
```

**踩坑 2（IDE/自动化进程拿不到组）**

如果某个进程是在 `usermod` 之前启动的（比如 Trae 的终端），`newgrp` 也救不了它，因为系统里没有 `sg`/`newgrp` 时无法切换组。用 ACL 给用户单独授权：

```bash
sudo setfacl -m u:$USER:rw /var/run/docker.sock
```

说明：只给 `$USER` 读写权限，比 `chmod 666` 安全；但 docker 服务重启后 socket 会重建，ACL 可能丢失，需要重跑。

~~sudo chmod 666 /var/run/docker.sock~~  # 能用但不推荐：任何本地用户都能控制 docker（等价 root）

### 4.3 验证 daemon 是否正常

```bash
docker info | tail -20
# 末尾应出现 Server: 段，且没有 permission denied

docker version
```

**踩坑 3（Docker Hub 被墙）**

```bash
~~docker run --rm hello-world~~
# 问题：failed to resolve reference "docker.io/library/hello-world:latest":
#       dial tcp 192.133.77.191:443: connect: connection refused
# 原因：registry-1.docker.io 在本网络不可达，与 docker 安装无关。
# 处理：不要用 hello-world 做验收；本文的 Autoware 镜像在 ghcr.io，按第 5 节走国内代理即可。
```

如果以后确实需要 Docker Hub 的镜像，可以给 daemon 配镜像加速（可选，Autoware 用不到）：

```bash
sudo mkdir -p /etc/docker
sudo tee /etc/docker/daemon.json >/dev/null <<'EOF'
{
  "registry-mirrors": ["https://docker.1ms.run"]
}
EOF
sudo systemctl restart docker
```

***

## 5. 拉取 Autoware 镜像

### 5.1 为什么不能直接 `docker pull ghcr.io/...`

```bash
~~docker pull ghcr.io/autowarefoundation/autoware:universe-jazzy~~
# 问题：manifest 能拿到，但下载 layer 时被重定向到
#       pkg-containers.githubusercontent.com，实测 0～27 KB/s，几分钟都不动。
# 原因：该 blob 域名在本网络被限速/阻断。
```

### 5.2 用国内 ghcr 代理（实测可用）

```bash
docker pull ghcr.1ms.run/autowarefoundation/autoware:universe-jazzy
docker tag  ghcr.1ms.run/autowarefoundation/autoware:universe-jazzy ghcr.io/autowarefoundation/autoware:universe-jazzy

docker pull ghcr.1ms.run/autowarefoundation/autoware:universe-devel-jazzy
docker tag  ghcr.1ms.run/autowarefoundation/autoware:universe-devel-jazzy ghcr.io/autowarefoundation/autoware:universe-devel-jazzy
```

实测数据（2026-11-28，本机）：

| 镜像                     | 用途        | 压缩下载量    | 落地大小    | 耗时      |
| ---------------------- | --------- | -------- | ------- | ------- |
| `universe-jazzy`       | 运行（无 GPU） | 约 2.7 GB | 11.2 GB | 约 4 分钟  |
| `universe-devel-jazzy` | 源码编译      | 约 2.7 GB | 11.6 GB | 约 10 分钟 |

> 如果只做运行、不编译，第二条 pull 可以不做。
> 需要固定版本时，把 tag 换成 `universe-jazzy-2.0.0` / `universe-devel-jazzy-2.0.0`。

备选代理（实测可用性依次降低）：`ghcr.nju.edu.cn`（manifest 可通）、`docker.m.daocloud.io`、`ghcr.dockerproxy.net`。

### 5.3 检查镜像

```bash
docker images | grep autoware
docker run --rm --entrypoint bash ghcr.io/autowarefoundation/autoware:universe-jazzy -lc \
  'source /opt/autoware/setup.bash; echo ROS_DISTRO=$ROS_DISTRO; ros2 pkg list | wc -l'
# ROS_DISTRO=jazzy
# 792
```

***

## 6. 运行 planning simulator（实测通过）

### 6.1 下载示例地图

官方文档用 Ansible 的 `demo_artifacts` 角色，底层就是下面这个 zip：

```bash
mkdir -p /home/wayne/.cache/awtest/data/maps
cd /home/wayne/.cache/awtest/data/maps
curl -L -o sample-map-planning.zip \
  https://autoware-files.s3.us-west-2.amazonaws.com/maps/demos/sample-map-planning.zip
unzip sample-map-planning.zip
rm sample-map-planning.zip
ls sample-map-planning
# lanelet2_map.osm  map_config.yaml  map_projector_info.yaml  pointcloud_map.pcd
```

**踩坑 4（S3 下载极慢）**

```bash
~~curl -L -o sample-map-planning.zip https://autoware-files.s3.us-west-2.amazonaws.com/maps/demos/sample-map-planning.zip~~
# 问题：单连接实测约 27 KB/s，16 MB 要 10 分钟以上。
# 处理：文件不大，等一等可以接受；想快就用多段并行下载（下面三条命令，仍然是纯命令行）。
```

并行下载（可选，约 30 秒完成，SHA256 与官方一致）：

```bash
cd /home/wayne/.cache/awtest/data/maps
seq 0 30 | xargs -P 16 -I@ sh -c 'curl -s -r $((@*524288))-$((@*524288+524287)) -o part.@ https://autoware-files.s3.us-west-2.amazonaws.com/maps/demos/sample-map-planning.zip'
cat $(ls part.* | sort -t. -k2 -n) > sample-map-planning.zip
rm -f part.*
sha256sum sample-map-planning.zip
# 5536fce7bb8db7688fdf94ec004118b898637ad0d5b6175108b10989dd6e93b9
```

### 6.2 允许容器访问图形界面

```bash
xhost +SI:localuser:root
```

（容器内默认是 root；如果以后用 `--user` 改成普通用户，把 root 换成对应用户名。）

### 6.3 自定义 CycloneDDS 配置（本机必须）

本机回环网卡 `lo` 没有 MULTICAST 标志，而镜像自带的 `/home/aw/cyclonedds.xml` 强制绑定 `lo` 并启用组播，导致 DDS 直接创建失败。用 Wi-Fi 网卡 `wlo1`（有组播）替代，并关掉 participant 索引分配。

先确认网卡名：

```bash
ip -br link
# lo / enp88s0(DOWN) / enp89s0(DOWN) / wlo1(UP) / docker0
```

创建 `/home/wayne/.cache/awtest/cyclonedds-wlan.xml`（内容如下，注意把 `wlo1` 换成你自己的 UP 且有 IP 的网卡）：

```xml
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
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

**踩坑 5（DDS 域名创建失败）**

```bash
~~docker run ... autoware:universe-jazzy   # 不带 --network host，且用镜像默认 cyclonedds.xml~~
# 问题：[ERROR] [rmw_cyclonedds_cpp]: rmw_create_node: failed to create domain
#       selected interface "lo" is not multicast-capable: disabling multicast
# 原因 1：默认 bridge 网络里只有 lo；原因 2：镜像配置强制 lo + 组播。
# 处理：--network host + 上面的自定义配置。
```

**踩坑 6（participant 索引耗尽）**

```bash
~~<ParticipantIndex>auto</ParticipantIndex>~~
# 问题：节点数到 100+ 时 rviz2 报 "Failed to find a free participant index for domain 0"
# 原因：Autoware 会启动 100 多个进程，auto 索引空间不够。
# 处理：改成 <ParticipantIndex>none</ParticipantIndex>。
```

### 6.4 启动容器

```bash
docker run -it --rm \
  --name autoware \
  --network host \
  -e DISPLAY=$DISPLAY \
  -e QT_X11_NO_MITSHM=1 \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  ghcr.io/autowarefoundation/autoware:universe-jazzy
```

参数说明：

| 参数                                  | 作用                      |
| ----------------------------------- | ----------------------- |
| `--network host`                    | 让容器直接用宿主网卡，DDS 才能正常发现节点 |
| `-e DISPLAY`                        | 把 X11 显示号传进容器           |
| `-v /tmp/.X11-unix`                 | X11 socket，RViz 显示必需    |
| `-e LIBGL_ALWAYS_SOFTWARE=1`        | 无 GPU，强制软件渲染（llvmpipe）  |
| `-e CYCLONEDDS_URI`                 | 使用第 6.3 节的 DDS 配置       |
| `-v /home/wayne/.cache/awtest/data` | 地图/模型目录                 |

容器启动后会直接进入 bash（entrypoint 已 source `/opt/ros/jazzy/setup.bash` 和 `/opt/autoware/setup.bash`）。

本次实测的实际用法是「后台启动 + 容器内自动拉起 launch」，好处是关掉终端仿真也不停、随时 `docker exec` 进去看：

```bash
docker run -d --rm --name autoware --network host --entrypoint bash \
  -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  ghcr.io/autowarefoundation/autoware:universe-jazzy \
  -lc 'source /opt/autoware/setup.bash; exec ros2 launch autoware_launch planning_simulator.launch.xml map_path:=/home/aw/autoware_data/maps/sample-map-planning vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit > /tmp/sim.log 2>&1'

docker exec autoware tail -f /tmp/sim.log   # 看启动日志（输出被重定向到容器内这个文件）
docker stop autoware                        # 停掉（带 --rm 的话容器会被一并删除）
```

### 6.5 启动 simulator

在容器内执行：

```bash
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  vehicle_model:=sample_vehicle \
  sensor_model:=sample_sensor_kit
```

> 注意：`map_path` 必须写绝对路径，不能用 `~`，否则地图加载失败（官方文档也特别标注了这一点）。

随后 RViz 自动弹出：

1. 点顶部 **2D Pose Estimate**，在地图上按住左键拖出车头方向，设置初始位姿；
2. 点 **2D Goal Pose** 设置目标点，RViz 里出现规划轨迹；
3. 点 **AUTONOMOUS** 切到自动驾驶模式（不切模式车不会动，见 6.8），车辆沿轨迹行驶（默认限速 15 km/h）。

### 6.6 验证运行结果（另开一个终端）



*`# 查看当前默认执行用户`*`  docker exec autoware whoami   `*`# 查看可用用户列表`*` docker exec autoware cat /etc/passwd | grep -E '/bin/bash|/bin/sh'`

<br />

**docker exec autoware cat /etc/passwd | grep -E '/bin/bash|/bin/sh' root:x:0:0:root:/root:/bin/bash aw:x:1000:1000::/home/aw:/bin/bash**

### docker exec -it -u aw -w /home/aw autoware bash -l

```bash
docker exec -it autoware bash -lc \
  'source /opt/autoware/setup.bash; ros2 node list | wc -l'
# 110

docker exec -it autoware bash -lc \
  'source /opt/autoware/setup.bash; ros2 topic list | wc -l'
# 583
```

宿主机侧确认 RViz 窗口确实存在（在另一个终端执行）：

```bash
xwininfo -root -tree | grep -i rviz
# ".../autoware.rviz* - RViz": ("rviz2" "rviz2")  2560x1371+25+62
```

### 6.7 RViz 关了又自己弹出来（实测坑）

现象：点了 RViz 右上角 ×，窗口消失一两秒后又重新出现，像「关不死」。

原因在 launch 文件里写死了 respawn：

```bash
# 在容器内查看（planning_simulator.launch.xml 第 42–43 行）
sed -n '38,45p' /opt/autoware/autoware_launch/share/autoware_launch/launch/planning_simulator.launch.xml
# <let name="rviz_respawn" value="false" if="$(var scenario_simulation)"/>
# <let name="rviz_respawn" value="true"  unless="$(var scenario_simulation)"/>
```

这两个 `rviz_respawn` 最终传给 `autoware.launch.xml` 的 `respawn`（第 166 行 `respawn="$(var rviz_respawn)"`），所以非 scenario 模式下 RViz 进程退出会被 launch 自动重启。

处理方式（按需要选一种，都是命令行）：

```bash
# 方式一：launch 不启 RViz（在 6.5 节命令末尾加 rviz:=false），需要时自己单独起一个
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit rviz:=false
# 另开终端：
ros2 run rviz2 rviz2 -d /opt/autoware/autoware_launch/share/autoware_launch/rviz/autoware.rviz
```

```bash
# 方式二：保留自动启动，但把 respawn 改成 false（临时改容器内文件，重建容器即恢复）
sed -i 's|value="true" unless="$(var scenario_simulation)"|value="false" unless="$(var scenario_simulation)"|' \
  /opt/autoware/autoware_launch/share/autoware_launch/launch/planning_simulator.launch.xml
```

**踩坑：命令行传 `rviz_respawn:=false` 无效**

```bash
~~ros2 launch autoware_launch planning_simulator.launch.xml ... rviz_respawn:=false~~
# 问题：rviz_respawn 在 planning_simulator.launch.xml 里是 <let> 内部变量，不是 <arg>，
#      外部传参改不了它（传了会被当未使用参数忽略/报错），RViz 仍然自动重启。
# 处理：用上面两种方式之一。
```

### 6.8 规划出路径了，车却不动（实测坑，最重要）

现象：已经点过 2D Pose Estimate 和 2D Goal Pose，RViz 里能看到规划轨迹，但车速一直是 0，模式切不到 AUTONOMOUS。

排查顺序（容器内，三条命令）：

```bash
source /opt/autoware/setup.bash

# 1) 当前模式：available=false 说明模式管理器认为条件不满足
ros2 topic echo --once /api/operation_mode/state

# 2) 失效保护状态：state=3 / behavior=2 表示已锁在紧急停车（EMERGENCY_STOP）
ros2 topic echo --once /system/fail_safe/mrm_state

# 3) 控制指令有没有在发：没有输出说明 vehicle_cmd_gate 已停止发指令
ros2 topic hz /control/command/control_cmd
```

本机实测的原因链条：

1. 在 RViz 里误点了 **Local**（本地手动模式）→ `vehicle_cmd_gate` 认为控制权不在 Autoware，停止发布 `/control/command/control_cmd`；
2. 模式管理器的门控超时 → 日志刷 `Subscribed control_cmd is timed out`，AUTONOMOUS 变为 unavailable；
3. MRM（失效保护）接管 → 锁死在 `state:3 behavior:2`（EMERGENCY\_STOP），门控日志刷 `Emergency!`，把指令压成 `velocity 0 / accel -1.5`。

- [ ] **处理：**

```bash
# 第一步：先切回 STOP，再切 AUTONOMOUS（顺序不能反）
ros2 service call /api/operation_mode/change_to_stop autoware_adapi_v1_msgs/srv/ChangeOperationMode
ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode

# 如果 API 报 not available（/api/operation_mode/state 与内部状态不一致），改用内部服务：
ros2 service call /system/operation_mode/change_operation_mode \
  autoware_system_msgs/srv/ChangeOperationMode "{mode: 2}"
# 常量：STOP=1  AUTONOMOUS=2  LOCAL=3  REMOTE=4
```

验证：

```bash
ros2 topic echo --once /api/operation_mode/state     # mode 应为 AUTONOMOUS，available=true
ros2 topic hz /control/command/control_cmd           # 应稳定在 10 Hz 左右
ros2 topic echo /vehicle/status/velocity_status      # 纵向速度应逐步上升到 1 m/s 以上
```

> **根治**：同一个容器里反复启停 launch 会残留重复节点，导致 `/api/operation_mode/state` 与内部 `/system/operation_mode/state` 的 available 不一致，怎么切都切不过去。此时删掉容器重建（`docker rm -f autoware` 后按第 6.4 节重开）比反复调服务更快。

***

## 7. 源码编译实测（`universe-devel-jazzy` 镜像）

> 只有做二次开发才需要。运行 demo 用第 6 节即可。

### 7.1 起开发容器

编译要两个多小时，建议用「后台常驻容器 + 随时 `docker exec` 进去」的方式，不要在唯一的终端里前台跑：

```bash
mkdir -p /home/wayne/.cache/awtest/ws
mkdir -p /home/wayne/.cache/awtest/ccache          # 可选：把 ccache 放宿主机，容器删了也不丢

docker run -d --name aw_dev --network host \
  --entrypoint bash \
  -v /home/wayne/.cache/awtest/ws:/home/aw/ws \
  -v /home/wayne/.cache/awtest/ccache:/home/aw/.ccache \
  ghcr.io/autowarefoundation/autoware:universe-devel-jazzy \
  -lc 'sleep infinity'

docker exec -it aw_dev bash
```

说明：

- 覆盖 `--entrypoint bash` 是为了能自由地 `sleep infinity` 保活；代价是容器内以 **root** 运行，编译产物属主也会是 root，最后要做第 7.6 节的 `chown`。
- 如果不做二次开发，只用第 6 节的运行镜像即可，本节完全不用看。
- 容器内工作区固定为 `/home/aw/ws`；宿主机对应的 `/home/wayne/.cache/awtest/ws` 可以直接用 IDE 打开（见第 10.1 节）。

### 7.2 修容器内的 apt（两个坑）

```bash
~~apt-get update~~   # 问题：卡住不动
# 原因 1：镜像里 ubuntu.sources 用的是 mirror+file:///etc/apt/ubuntu-mirrors.list，指向境外源；
# 原因 2：域名解析优先走 IPv6，而本机 IPv6 出网不通，apt 一直等超时。
# 处理：
sed -i 's|mirror+file:///etc/apt/ubuntu-mirrors.list|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' /etc/apt/sources.list.d/ubuntu.sources
echo 'Acquire::ForceIPv4 "true";' > /etc/apt/apt.conf.d/99force-ipv4
apt-get update
```

### 7.3 拉源码并安装依赖

```bash
cd /home/aw/ws
git config --global url."https://gh-proxy.com/https://github.com/".insteadOf "https://github.com/"
git config --global advice.detachedHead false
git clone --depth 1 --branch 2.0.0 https://github.com/autowarefoundation/autoware.git
cd autoware
mkdir -p src
vcs import --shallow src < repositories/autoware.repos

export ROSDISTRO_INDEX_URL=https://mirrors.tuna.tsinghua.edu.cn/rosdistro/index-v4.yaml
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install -y --from-paths src --ignore-src --rosdistro jazzy
```

**踩坑 7（GitHub 直连中途失速）**

```bash
~~vcs import src < repositories/autoware.repos~~
# 问题：前几个仓库能克隆，随后卡在 autoware_core，实测网速降到 1 KB/s，超时。
# 原因：github.com / codeload.github.com 在本网络不稳定（时快时慢）。
# 处理：用 gh-proxy.com 重写 git URL（实测 15.8 MB/s），并加 --shallow 只取最新一次提交。
```

说明：

- `git config url."https://gh-proxy.com/https://github.com/".insteadOf ...` 只影响当前容器内的 git，不会改宿主机。
- `vcs import --shallow` 会为每个仓库创建浅克隆，源码总量约 860 MB（全量历史会大很多）。
- `rosdep` 默认从 `raw.githubusercontent.com` 取数据库，本网络不通，所以必须设置 `ROSDISTRO_INDEX_URL` 指向清华镜像。

### 7.4 编译

```bash
cd /home/aw/ws/autoware
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 4
```

- `--parallel-workers 4`：30 GB 内存下比较稳；8 核全开容易在感知大包上 OOM（被 OOM killer 杀掉时容器/进程退出码是 137）。
- 全程 502 个包：首次实测 2 h 33 min；挂上 ccache 后重编 **39 min 31 s**（命中有 41%），具体记录见第 8.2、8.3 节。
- 想让它后台跑并留日志，可以不开新窗口，直接在 `docker exec` 里这样跑（一条命令，不算脚本）：
  ```bash
  nohup colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 4 > /home/aw/ws/build.log 2>&1 &
  ```
  然后随时另开终端看进度：
  ```bash
  tail -f /home/wayne/.cache/awtest/ws/build.log     # 宿主机侧（bind mount 可见）
  grep -c "Finished <<<" /home/wayne/.cache/awtest/ws/build.log
  ```
- 编译产物在容器内 `/home/aw/ws/autoware/install`（宿主机 `/home/wayne/.cache/awtest/ws/autoware/install`），`build/`、`log/` 同级。
- 结束标志：日志末尾出现 `Summary: 502 packages finished [..]`，且没有 `Failed`。

### 7.5 ccache：第二次编译能快一半

镜像里自带 `ccache`，但默认路径 `/home/aw/.ccache` 在容器内，容器一删就没了。第 7.1 节已经把它挂到宿主机：

```bash
ls -l /home/aw/.ccache          # 容器内看，应该能看到 CACHEDIR.TAG
ccache -s                       # 看命中率
```

- 首次编译全是 miss；之后删掉 `build/`、`install/` 重编，命中率高的时候能省一半以上时间。
- 本次实测因为误删过工作区一次，把 `/home/aw/.ccache`（559 MB）抢救到宿主机 `/home/wayne/.cache/awtest/ccache-backup/.ccache`，重新编译时再挂回去复用。

### 7.6 编译完必须做：把属主交还宿主机用户

容器里是 root，`src/`、`build/`、`install/` 在宿主机上属主都是 root，IDE 会「只读」。

```bash
# 容器还在运行（推荐，不需要宿主机 sudo）
docker exec -u 0 aw_dev chown -R 1000:1000 /home/aw/ws

# 容器已经删了，用一次性 root 容器，必须绕开 entrypoint
docker run --rm --entrypoint /bin/sh -u 0 \
  -v /home/wayne/.cache/awtest/ws:/hostws \
  ghcr.io/autowarefoundation/autoware:universe-devel-jazzy \
  -c 'chown -R 1000:1000 /hostws'
```

验证（容器内）：

```bash
cd /home/aw/ws/autoware
source install/setup.bash
echo $AMENT_PREFIX_PATH | tr ':' '\n' | head -3   # 前几行应出现 /home/aw/ws/autoware/install/...
ros2 pkg list | wc -l                             # 实测 798
ros2 pkg prefix autoware_planning_validator       # 应指向 /home/aw/ws/autoware/install/...
```

> source 时会打印 8 条 `not found: ".../local_setup.bash"`，对应本机无 GPU 时被跳过的 CUDA/TensorRT 包，属正常现象。

至此「从源码编译出的 Autoware」已经可用，后续改代码 → 增量编译的流程见第 10.8 节。

***

## 8. 实测记录

### 8.1 运行（`universe-jazzy`，2026-11-28）

| 项目      | 结果                                                                                                 |
| ------- | -------------------------------------------------------------------------------------------------- |
| 镜像拉取    | 2.7 GB / 约 4 分钟（走 `ghcr.1ms.run`，约 5 MB/s）                                                         |
| 镜像落地    | 11.2 GB                                                                                            |
| 启动命令    | 第 6.4 节，`--network host` + 自定义 DDS 配置                                                              |
| ROS 节点数 | 110                                                                                                |
| ROS 话题数 | 583                                                                                                |
| RViz    | 窗口正常创建（2560×1371），软件渲染                                                                             |
| 日志      | 无崩溃；`topic_rate_check` 报 ERROR 属于「尚未设置初始位姿」时的正常现象，在 RViz 里点 2D Pose Estimate 后消失                   |
| 感知      | 未加载 ML 模型（HuggingFace 不可达），planning simulator 使用 dummy perception，不影响规划演示                          |
| 演示结果    | RViz 设起点/终点 → 规划出轨迹 → 切 AUTONOMOUS 后车辆正常行驶：模式 `mode=2`，纵向速度 0.94→1.42 m/s，位置前移约 17 m（第 6.8 节的坑排除后） |

### 8.2 编译（`universe-devel-jazzy`，2026-11-28，实测完成）

| 项目     | 结果                                                                                                                                     |
| ------ | -------------------------------------------------------------------------------------------------------------------------------------- |
| 源码     | `autowarefoundation/autoware` tag `2.0.0`，`vcs import --shallow` 约 30 个仓库（860 MB，走 gh-proxy）                                           |
| 依赖     | `rosdep install` 全部满足（镜像内已带 ROS 2 Jazzy 与大部分依赖）                                                                                        |
| 编译命令   | `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 4`                                          |
| 起止     | 2026-11-28 11:27 → 14:00（北京时间）；容器内日志目录 `build_2026-11-28_03-27-14`                                                                     |
| 总耗时    | **2 h 33 min 15 s**                                                                                                                    |
| 包总数    | 502                                                                                                                                    |
| 完成     | **502 / 502**                                                                                                                          |
| 失败     | **0**                                                                                                                                  |
| 退出码    | `EXIT=0`（容器 `aw_build` 自然退出，非崩溃）                                                                                                       |
| stderr | 275 个包有 stderr 输出，全部为 C++ 编译 warning / 弃用头文件提示（如 `tl_expected` deprecated、`ament_auto_package` header install 建议），**非致命**              |
| 最后完成的包 | `autoware_minimum_rule_based_planner`（3 min 32 s）                                                                                      |
| 产物属主   | 编译后 `build/`、`install/`、`log/` 曾为 root，已用一次性 root 容器（绕过 entrypoint）`chown -R 1000:1000` 交回宿主机用户，IDE 可正常编辑（见第 10.1 节踩坑 8）               |
| 日志     | `/home/wayne/.cache/awtest/ws/build.log`（1.7 MB），末尾为 `Summary: 502 packages finished [2h 33min 15s]` + `EXIT=0`；该文件在后面的误删事故中被覆盖，详见 8.3 |

### 8.3 第二次编译（误删恢复后，2026-11-28 15:01 → 15:41）

| 项目       | 结果                                                                                                                                                                                                                                                                                                          |
| -------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 触发原因     | 误 `docker start aw_build`，脚本首行 `rm -rf autoware` 把源码和 `build/install` 全删了（见第 9 节 #16）                                                                                                                                                                                                                       |
| 恢复手段     | 源码重新 `git clone` + `vcs import --shallow`；ccache 从容器里抢救出 559 MB 并挂回宿主机                                                                                                                                                                                                                                      |
| 编译命令     | 同 7.4，`--parallel-workers 4`                                                                                                                                                                                                                                                                                |
| 总耗时      | **39 min 31 s**（ccache 命中 41%：可缓存调用 27 988 次，命中 11 518 次）                                                                                                                                                                                                                                                   |
| 完成 / 失败  | **502 / 502，0 失败**，`BUILD_EXIT=0`                                                                                                                                                                                                                                                                           |
| stderr   | 275 个包有 stderr，仍全部是 warning（`tl_expected` 弃用提示等），非致命                                                                                                                                                                                                                                                        |
| 无 GPU 跳过 | 8 个 CUDA/TensorRT 包（`autoware_cuda_utils`、`autoware_tensorrt_common/classifier/plugins`、`bevdet_vendor`、`cuda_blackboard`、`autoware_cuda_pointcloud_preprocessor`、`autoware_ground_segmentation_cuda`）只生成元数据，日志里是 `cuda is not found ... won't be built` / `TensorRT libraries are not found. Skipping`，属预期 |
| 产物规模     | `build/` 4.7 GB，`install/` 478 MB（install 下 516 个目录）                                                                                                                                                                                                                                                        |
| 验证       | `source install/setup.bash` 后 `ros2 pkg list` = **798**；`ros2 pkg prefix autoware_planning_validator` 指向 `/home/aw/ws/autoware/install/...`                                                                                                                                                                 |
| 已知无害告警   | source 时会打印 8 条 `not found: ".../local_setup.bash"`，对应上面被跳过的 CUDA 包，可忽略                                                                                                                                                                                                                                     |

***

## 9. 问题汇总（按出现顺序）

| #  | 现象                                              | 原因                                                                                                                     | 处理                                                                                         |
| -- | ----------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------ |
| 1  | `ros-jazzy-desktop` 无候选版本                       | 26.04 没有 ROS 2 二进制包                                                                                                    | 改用 Docker                                                                                  |
| 2  | ROS apt key `EXPKEYSIG F42ED6FBAB17C654`        | 2026 年 `packages.ros.org/ros.key` 已过期                                                                                  | 从 `keyserver.ubuntu.com` 重新导入（仅 24.04 原生安装时需要）                                             |
| 3  | `docker run` → permission denied on docker.sock | usermod 后组身份未在当前 shell 生效                                                                                              | `newgrp docker` 或重新登录                                                                      |
| 4  | IDE 内进程仍 permission denied                      | 进程启动早于 usermod，且系统无 `sg`/`newgrp`                                                                                      | `sudo setfacl -m u:$USER:rw /var/run/docker.sock`                                          |
| 5  | `hello-world` 拉取失败 connection refused           | Docker Hub（registry-1.docker.io）被墙                                                                                     | 不用 Hub 验收；Autoware 走 ghcr                                                                  |
| 6  | `docker pull ghcr.io/...` 卡在 layer 下载           | blob 域名 pkg-containers.githubusercontent.com 被限速                                                                       | 用 `ghcr.1ms.run` 代理                                                                        |
| 7  | DDS `failed to create domain`，提示 lo 不支持组播       | 默认 bridge 网络只有 lo；镜像配置强制 lo+组播                                                                                         | `--network host` + 自定义 CycloneDDS（绑 `wlo1`）                                                |
| 8  | rviz2 `Failed to find a free participant index` | `ParticipantIndex auto` 在 100+ 节点时耗尽                                                                                   | 改为 `none`                                                                                  |
| 9  | 示例地图下载约 27 KB/s                                 | S3 在本网络被限速                                                                                                             | 多段并行 range 下载，或耐心等待                                                                        |
| 10 | 容器内 `apt-get update` 卡死                         | `mirror+file://` 指向境外源 + IPv6 出网不通                                                                                     | 换清华源 + `Acquire::ForceIPv4`                                                                |
| 11 | `rosdep update` 失败/超时                           | 默认数据库在 raw\.githubusercontent.com                                                                                      | `ROSDISTRO_INDEX_URL` 指向清华 rosdistro 镜像                                                    |
| 12 | 感知模型下载失败                                        | huggingface.co 被墙                                                                                                      | planning simulator 用 dummy perception；真实感知需要另找模型镜像                                         |
| 13 | `docker compose` 不存在                            | 只装了 docker.io，没装 compose 插件                                                                                            | `sudo apt install -y docker-compose-v2`（本文用不到）                                             |
| 14 | `vcs import` 克隆中途卡死（约 1 KB/s）                   | github.com / codeload.github.com 在本网络不稳定                                                                               | git 配置 `insteadOf` 到 `gh-proxy.com`，并加 `--shallow`                                         |
| 15 | 容器内 `chown` 报 `Operation not permitted`         | 镜像 entrypoint 会把命令降权为 `aw`（uid 1000）后再 exec，即使 `docker run -u 0` 也不是真 root                                             | 用 `docker run --rm --entrypoint /bin/sh -u 0 ...` 绕过 entrypoint；或容器运行时用 `docker exec -u 0` |
| 16 | `docker start aw_build` 之后源码目录被清空、编译白跑          | 那个容器的 CMD 是 `bash /home/aw/ws/build_autoware.sh`，脚本第一条就是 `rm -rf autoware`                                             | **永远不要 `docker start aw_build`**；重编就新开容器、手动敲第 7 节命令                                        |
| 17 | RViz 点了关闭又自动弹回来                                 | `planning_simulator.launch.xml` 第 42–43 行把 `rviz_respawn` 设为 `true`（非 scenario 模式），最终落到 `rviz2` 的 `respawn`            | 见 6.7：`rviz:=false` 自己起 RViz，或 `sed` 改 launch 文件；命令行传 `rviz_respawn:=false` 无效             |
| 18 | 规划出轨迹，但车不动、切不到 AUTONOMOUS                       | 误点 Local → `vehicle_cmd_gate` 停发 `/control/command/control_cmd` → 门控超时 → MRM 锁死 `EMERGENCY_STOP`（`state:3 behavior:2`） | 见 6.8：先 STOP 再 AUTONOMOUS，或 `/system/operation_mode/change_operation_mode` `{mode: 2}`     |
| 19 | 同一容器反复启停 launch 后，模式怎么切都失败                      | 残留重复节点，`/api/operation_mode/state` 与内部 `/system/operation_mode/state` 的 available 不一致                                  | `docker rm -f` 后按第 6.4 节重建容器                                                               |
| 20 | 编译中途进程消失，退出码 137                                | OOM killer 杀掉了 g++（30 GB 内存 + 8 核全开）                                                                                   | `--parallel-workers 4`；必要时再加 `--executor sequential`                                       |
| 21 | 编译产物属主为 root，IDE 不能改                            | 容器用 `--entrypoint bash` 以 root 运行                                                                                      | 第 7.6 节 `chown -R 1000:1000`                                                               |

***

## 10. 日常维护与升级

### 10.1 源码位置（给 IDE 用）

本文实测把工作区放在宿主机的固定路径，容器只是 bind mount 进去，所以**源码始终在宿主机上**，不需要 `docker cp` 导出：

| 内容                | 宿主机路径                                   | 容器内路径                                      |
| ----------------- | --------------------------------------- | ------------------------------------------ |
| 仓库根               | `/home/wayne/.cache/awtest/ws/autoware` | `/home/aw/ws/autoware`                     |
| 源码（vcs 导入的 4 个分组） | `.../ws/autoware/src`                   | `/home/aw/ws/autoware/src`                 |
| 编译产物              | `.../ws/autoware/{build,install,log}`   | `/home/aw/ws/autoware/{build,install,log}` |

在 IDE 里直接「打开文件夹」选 `/home/wayne/.cache/awtest/ws/autoware` 即可，`src/core`、`src/universe`、`src/launcher`、`src/sensor_component` 就是代码结构。

**踩坑 8（文件属主是 root，IDE 改不了）**

```bash
~~在 IDE 里直接编辑 src 下的文件~~
# 问题：Permission denied
# 原因：容器默认以 root 运行，bind mount 出来的文件在宿主机上属主是 root。
# 处理：容器内用 root 把属主改回你的 uid/gid（下面两条，任选其一）。
```

```bash
# 方式一：容器还在运行时，容器内 chown（不需要宿主机 sudo）
docker exec -u 0 aw_dev chown -R $(id -u):$(id -g) /home/aw/ws

# 方式二：容器已退出/已删除时，用一次性 root 容器 chown（推荐，不需要宿主机 sudo）
#   必须加 --entrypoint /bin/sh 绕过镜像 entrypoint：
#   entrypoint 会先把权限降成 aw 用户再 exec 命令，导致即使加了 -u 0，
#   chown 对 root 文件也会报 "Operation not permitted"。
docker run --rm --entrypoint /bin/sh -u 0 \
  -v /home/wayne/.cache/awtest/ws:/hostws \
  ghcr.io/autowarefoundation/autoware:universe-devel-jazzy \
  -c 'chown -R 1000:1000 /hostws'

# 方式三：宿主机 sudo chown（容器已删除、且不想再拉镜像时用）
sudo chown -R $USER:$USER /home/wayne/.cache/awtest/ws
```

> 每次重新用 root 跑完容器（尤其是编译）后，新生成的文件会再次变成 root，重复上面一条即可。想彻底避免，可以在 `docker run` 时加 `--user $(id -u):$(id -g)`，但要注意容器内 `$HOME`、ccache 目录的权限。

### 10.2 源码更新（容器内）

```bash
docker start aw_dev            # aw_dev 的 CMD 是 sleep infinity，start 安全
docker exec -it aw_dev bash
cd /home/aw/ws/autoware
git pull
vcs import --shallow src < repositories/autoware.repos
vcs pull src
source /opt/ros/jazzy/setup.bash
export ROSDISTRO_INDEX_URL=https://mirrors.tuna.tsinghua.edu.cn/rosdistro/index-v4.yaml
rosdep update
rosdep install -y --from-paths src --ignore-src --rosdistro jazzy
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 4
```

> **不要 `docker start aw_build`**：那个容器的 CMD 是 `bash /home/aw/ws/build_autoware.sh`，脚本第一行 `rm -rf autoware`，一 start 就会把源码和编译产物全删掉（本项目已经踩过一次，白跑 2 h 33 min）。

说明：

- `vcs import` 负责把 `.repos` 里新增的仓库拉下来，`vcs pull` 负责已有仓库更新。
- 增量编译只重编改动的包；`--symlink-install` 让 Python/launch/config 改动无需重编。
- 如果更新后包被移动/删除导致编译报错，官方建议清空重来：
  ```bash
  rm -rf src/*
  vcs import --shallow src < repositories/autoware.repos
  ```
- GitHub 直连不稳定时，先执行第 7.3 节的 `git config ... insteadOf` 再更新。

### 10.3 镜像升级

```bash
# 先看有哪些固定版本 tag（推荐锁定，不用滚动 tag）
docker pull ghcr.1ms.run/autowarefoundation/autoware:universe-jazzy-2.0.0
docker tag  ghcr.1ms.run/autowarefoundation/autoware:universe-jazzy-2.0.0 ghcr.io/autowarefoundation/autoware:universe-jazzy-2.0.0

# 用新镜像重建运行容器（源码/地图都在宿主机 bind mount，不会丢）
docker rm -f autoware
docker run -it --rm --name autoware --network host \
  -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  ghcr.io/autowarefoundation/autoware:universe-jazzy-2.0.0
```

说明：

- `universe-jazzy` 是滚动 tag（跟最新构建走），升级前建议先用固定 tag 验证。
- 镜像升级只影响 `/opt/autoware` 里的预编译产物；你自己的源码工作区在宿主机，不受影响。
- 升级 devel 镜像后，最好重新跑一次 `rosdep install`，因为依赖可能变化。

### 10.4 磁盘清理

```bash
docker system df                                   # 镜像/容器/缓存占用
docker image ls | grep autoware                    # 看 autoware 镜像
docker rmi ghcr.1ms.run/autowarefoundation/autoware:universe-jazzy   # 删旧镜像
docker system prune -a                             # 清理所有未使用镜像/容器/网络（谨慎）
```

工作区里可以安全删除、需要时重新编译的目录：

```bash
rm -rf /home/wayne/.cache/awtest/ws/autoware/build
rm -rf /home/wayne/.cache/awtest/ws/autoware/install
rm -rf /home/wayne/.cache/awtest/ws/autoware/log
```

> 实测：两个镜像共约 23 GB，源码 860 MB，全量 build+install 约几十 GB。磁盘只有 314 GB，长期使用建议定期 `docker system df` 看一眼。

### 10.5 会反复出现的两个坑（建议固化）

**坑 A：docker 服务重启后 socket ACL 失效**

```bash
docker ps
# 问题：permission denied while trying to connect to the docker API ...
# 原因：docker.socket 重建后 ACL 被重置（第 4.2 节）。
# 处理：重跑一次
sudo setfacl -m u:$USER:rw /var/run/docker.sock
```

**坑 B：DDS 依赖 `--network host` + 绑定具体网卡**

```bash
~~docker run ... autoware:universe-jazzy~~   # 不带 --network host
# 问题：DDS 建域失败（lo 不支持组播）。
# 处理：启动命令里必须保留 --network host 和 -e CYCLONEDDS_URI=file:///cyclonedds.xml，
#      且 cyclonedds.xml 里的 <NetworkInterface name="wlo1"> 要跟着实际网卡改。
```

建议把第 6.4 节的 `docker run` 整段保存成自己终端里的固定命令（或写进 shell 的 alias），换网络环境（插网线、换 Wi-Fi）后用下面命令确认网卡名并改 XML：

```bash
ip -br link
ip -br addr
```

### 10.6 目录清单

- 地图 / 模型：`/home/wayne/.cache/awtest/data`（planning sim 需要 `maps/sample-map-planning`）
- 源码工作区：`/home/wayne/.cache/awtest/ws/autoware`（本文实测路径；也可以按第 7 节换成 `~/autoware_ws`）
- DDS 配置：`/home/wayne/.cache/awtest/cyclonedds-wlan.xml`
- 编译日志：`/home/wayne/.cache/awtest/ws/build.log`

### 10.7 日常命令行速查（ROS 2）

先进容器并加载两层环境（ROS 2 基础环境 + 自己编译的 install）：

```bash
docker exec -it aw_dev bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
```

看节点 / 话题 / 频率（最常用的四条）：

```bash
ros2 node list | wc -l                  # 节点数
ros2 topic list | grep -i control       # 按关键字筛话题
ros2 topic echo --once /vehicle/status/velocity_status   # 看一帧数据
ros2 topic hz /control/command/control_cmd               # 看发布频率（Ctrl+C 退出）
ros2 topic info /control/command/control_cmd -v          # 谁发谁收、QoS 是否匹配
```

看服务 / 参数 / 日志：

```bash
ros2 service list | grep operation_mode
ros2 param get /control/autoware_operation_mode_transition_manager transition_timeout

ls -lt ~/.ros/log | head                 # 每个节点自己的 rosout 日志
tail -f /tmp/sim3.log                    # 如果按第 6.4 节把 launch 输出重定向到了这里
```

图形化调试工具（镜像里默认没装 rqt 和 gdb，装一次即可）：

```bash
apt-get update
apt-get install -y gdb ros-jazzy-rqt-graph ros-jazzy-rqt-console
ros2 run rqt_graph rqt_graph             # 节点/话题连线图，排查「谁没连上」
ros2 run rqt_console rqt_console         # 汇总所有节点的日志，比翻终端快
```

`gdb` 用法示例（节点崩溃/卡死时）：

```bash
pgrep -f autoware_planning_node         # 先拿到 pid
gdb -p <pid>                            # 挂上去，输入 bt 看调用栈
```

### 10.8 改代码 → 增量编译 → 重启验证

在宿主机 IDE 里改（或容器内 `vim`），然后只编改动的包：

```bash
cd /home/aw/ws/autoware
git status                               # 确认改了哪些文件
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select <包名> --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash                # 重新 source 才生效
```

- `--packages-select` 只编一个包，几十秒到几分钟；不加则编全部（有 ccache 时也快）。
- `--symlink-install` 下，Python 文件、launch、yaml 改动**不用重编**，重新 source 甚至直接生效；C++ 改动必须重编。
- 编完先单独跑一次验证，再放进 launch：
  ```bash
  ros2 run <包名> <可执行名> --ros-args -p <参数>:=<值>
  ```

新增自己的包（放在 `src/local/` 下，不会被 `vcs pull` 覆盖）：

```bash
cd /home/aw/ws/autoware/src
mkdir -p local
ros2 pkg create --build-type ament_cmake my_local_pkg --destination-directory local
cd /home/aw/ws/autoware
colcon build --symlink-install --packages-select my_local_pkg
source install/setup.bash
```

想把新节点接进现有 launch：复制一份 launch 到自己目录，在里面加一行

```xml
<node pkg="my_local_pkg" exec="my_node" name="my_node" output="screen"/>
```

再用 `ros2 launch <你的launch文件>` 启动即可，不要直接改 `/opt/autoware` 里的文件（容器一删就没）。

### 10.9 Git 备份与回滚（改坏了怎么救）

`autoware` 主仓库和 `src/` 下每个包都是独立 git 仓库（`vcs` 管理），所以随时能看差异、能回滚：

```bash
cd /home/wayne/.cache/awtest/ws/autoware
git status
git diff                                 # 看自己改了什么
git checkout -- <文件路径>                # 丢弃某个文件的改动
git stash                                # 改动先收起来，回到干净状态
git stash pop                            # 再取回来
```

整体备份源码（不含几十 GB 的 build/install，单条约 900 MB）：

```bash
tar --exclude=build --exclude=install --exclude=log -czf ~/autoware-src-$(date +%F).tar.gz -C /home/wayne/.cache/awtest/ws/autoware .
```

想跟官方 2.0.0 对比某个文件：

```bash
cd /home/wayne/.cache/awtest/ws/autoware
git diff 2.0.0 -- src/universe/<包名>
```

***

## 11. 附：如果一定要「原生安装」

只有两种可行路径：

1. 换/装 Ubuntu 24.04（ROS 2 Jazzy）或 22.04（Humble），然后按官方 source installation 走 Ansible：
   ```bash
   git clone https://github.com/autowarefoundation/autoware.git
   cd autoware && git checkout 2.0.0
   bash ansible/scripts/install-ansible.sh
   source ~/.bashrc
   ansible-galaxy collection install -f -r ansible-galaxy-requirements.yaml
   ansible-playbook autoware.dev_env.install_dev_env --skip-tags nvidia --ask-become-pass
   ```
   注意本网络下 `raw.githubusercontent.com` 不通，Ansible collection 与 rosdep 都需要换镜像。
2. 在 26.04 上用虚拟机装 24.04（本次为验证可行性实际跑过 KVM + Ubuntu 24.04 cloud image，但用户最终选择 Docker，故不再作为主方案）。

***

## 12. 最短可复现路径（TL;DR，纯命令）

```bash
sudo apt update
sudo apt install -y docker.io git
sudo usermod -aG docker $USER
newgrp docker

docker pull ghcr.1ms.run/autowarefoundation/autoware:universe-jazzy
docker tag ghcr.1ms.run/autowarefoundation/autoware:universe-jazzy ghcr.io/autowarefoundation/autoware:universe-jazzy

mkdir -p /home/wayne/.cache/awtest/data/maps && cd /home/wayne/.cache/awtest/data/maps
curl -L -o map.zip https://autoware-files.s3.us-west-2.amazonaws.com/maps/demos/sample-map-planning.zip
unzip map.zip && rm map.zip

# 按第 6.3 节创建 /home/wayne/.cache/awtest/cyclonedds-wlan.xml（网卡名改成自己的）
xhost +SI:localuser:root
docker run -it --rm --name autoware --network host \
  -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/wayne/.cache/awtest/data:/home/aw/autoware_data \
  -v /home/wayne/.cache/awtest/cyclonedds-wlan.xml:/cyclonedds.xml:ro \
  ghcr.io/autowarefoundation/autoware:universe-jazzy

# 容器内：
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=/home/aw/autoware_data/maps/sample-map-planning \
  vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit

# 不想被 RViz「关了又弹」烦：上面命令末尾加 rviz:=false，需要时自己起
#   ros2 run rviz2 rviz2 -d /opt/autoware/autoware_launch/share/autoware_launch/rviz/autoware.rviz
# 车不动先看 /system/fail_safe/mrm_state（详见 6.8）
# 停掉整个仿真（容器是 --rm，stop 后会一并删除）：
#   docker stop autoware
```

***

## 13. Docker 与 Git 常规操作（初学者版）

### 13.1 Docker：先分清「镜像 / 容器 / 卷」

| 概念             | 一句话                 | 命令              |
| -------------- | ------------------- | --------------- |
| 镜像 image       | 只读模板，11 GB 那个       | `docker images` |
| 容器 container   | 镜像跑起来的实例，可删可重建      | `docker ps -a`  |
| 挂载 volume/bind | 宿主机目录映射进容器，数据不随容器消失 | `-v 宿主机路径:容器路径` |

最常用的 8 条：

```bash
docker ps                      # 正在运行的容器
docker ps -a                   # 包括已退出的
docker images                  # 本地镜像及大小
docker logs -f autoware        # 跟踪容器标准输出（Ctrl+C 退出，不会停容器）
docker exec -it aw_dev bash    # 进入正在运行的容器，开一个 shell
docker exec aw_dev ls /home/aw # 不进去，直接执行一条命令
docker stop autoware           # 优雅停止；--rm 容器停止后自动删除
docker cp aw_dev:/home/aw/ws/build2.log ./build2.log   # 容器 ↔ 宿主机拷文件
```

排查类：

```bash
docker inspect autoware --format '{{.State.Status}} {{.State.ExitCode}}'  # 状态/退出码
docker inspect autoware --format '{{json .Mounts}}' | python3 -m json.tool # 看挂载
docker stats --no-stream       # CPU/内存占用快照
docker system df               # 磁盘占用总览
```

清理（会删东西，先看 `docker system df` 再决定）：

```bash
docker container prune         # 删除所有已退出容器
docker image prune             # 删除悬空镜像（<none> tag）
docker system prune            # 容器+网络+悬空镜像，不含正在用的
```

> 本项目约定：仿真容器用 `--rm`（用完即删），编译容器 `aw_dev` 常驻；**不要 `docker start aw_build`**，它的启动命令里有 `rm -rf autoware`（见第 9 节 #16）。

### 13.2 Git：只记 6 个场景

**① 第一次用，先报名字**

```bash
git config --global user.name "wayne"
git config --global user.email "wayne@example.com"
git config --global --list
```

**② 看状态、看差异、看历史**

```bash
git status                     # 哪些文件改了/未跟踪
git diff                       # 未暂存的改动
git diff --staged              # 已 add 的改动
git log --oneline -10          # 最近 10 条提交
```

**③ 提交一个改动**

```bash
git add src/local/keyboard_speed_control
git commit -m "feat: 键盘控速节点（limit/override 两种模式）"
# 只改提交说明、不动内容：
git commit --amend -m "新的说明"
```

**④ 改错了，想丢弃（不可恢复，先 `git diff` 确认）**

```bash
git restore path/to/file.py            # 丢弃工作区改动
git restore --staged path/to/file.py   # 从暂存区撤回，保留工作区
```

**⑤ 想临时切走，又不想提交**

```bash
git stash push -m "wip: 键盘节点调试"
git stash list
git stash pop                  # 恢复并删除这条 stash
```

**⑥ 分支与远程**

```bash
git branch -a                  # 本地 + 远程分支
git switch -c feature/keyboard # 新建并切换
git switch main                # 切回
git remote -v
git fetch origin               # 只拉元数据
git pull --ff-only             # 快进合并（推荐，冲突时会直接报错而不是乱合并）
```

### 13.3 本项目的 Git 使用约定

- Autoware 源码（`src/{core,universe,launcher,sensor_component}`）是 `vcs import` 拉下来的，**不要在里面提交**，升级用第 10.3 节的 `vcs pull`；
- 自己写的包放 `src/local/`，单独建仓库最省心：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/keyboard_speed_control
git init
git add .
git commit -m "init: keyboard_speed_control"
```

- 整个工作区的整包备份用第 10.9 节的 `tar`，不要拿 Git 管 `build/`、`install/`、`log/`（体积大且可重建）。

***

## 14. 下一步：自己写节点

节点开发（键盘控速 + 轨迹跟随）的完整教程见同目录：
[Autoware\_节点开发教程\_键盘控速.md](./Autoware_节点开发教程_键盘控速.md)
