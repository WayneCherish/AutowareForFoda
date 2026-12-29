# Orin 端编译部署指南

**日期**: 2026-12-28  
**目标**: 在 Orin Nano 8G 上直接编译 `hil_main`，使用统一车辆参数配置

## 准备工作

### 1. 代码同步

**方案 A - Git 克隆（推荐）**：
```bash
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2
cd ~
git clone -b feature/rtk-navigation <repository-url> hil_orin_repo
cd hil_orin_repo
```

**方案 B - 从 NUC 同步**：
```bash
# 在 NUC 上执行
rsync -avz --exclude='build*' --exclude='.deps' \
  /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/ \
  jetson@192.168.100.2:~/hil_orin_repo/
```

### 2. 编译依赖检查
```bash
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2 'g++ --version && cmake --version'
```

## 编译步骤

```bash
ssh -F /tmp/ssh_clean_config jetson@192.168.100.2
cd ~/hil_orin_repo
mkdir -p build_orin && cd build_orin
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
ls -lh hil_main && file hil_main  # 应为 ELF 64-bit ARM aarch64
```

## 部署配置文件和二进制

```bash
# 在 NUC 上复制配置文件
scp /home/wayne/.cache/awtest/ws/autoware/src/local-rtk/hil_core/config/vehicle_params.conf \
  jetson@192.168.100.2:/home/jetson/

# 在 Orin 上部署二进制
cp ~/hil_orin_repo/build_orin/hil_main /home/jetson/hil_main_new
chmod +x /home/jetson/hil_main_new
```

## 运行测试

### 自主模式（Orin 独立积分位姿）
```bash
nohup /home/jetson/hil_main_new \
  192.168.100.1 5500 5500 192.168.100.1 5503 50.0 1.0 \
  /home/jetson/vehicle_params.conf \
  > /tmp/hil_orin.log 2>&1 &
```

### 注入模式（Orin 使用 Docker 位姿）
```bash
nohup /home/jetson/hil_main_new \
  192.168.100.1 5500 5500 192.168.100.1 5503 50.0 1.0 injected \
  /home/jetson/vehicle_params.conf \
  > /tmp/hil_orin.log 2>&1 &
```

### 验证参数加载
```bash
grep -A2 "CONFIG" /tmp/hil_orin.log
# 应显示: wheelbase=2.79 max_steer=0.7 a_lat_max=1
```

## 参数说明

启动参数顺序：
```
hil_main <peer_ip> <peer_port> <local_port> <mirror_ip> <mirror_port> \
         <control_freq> <a_lat_max> [injected] [config_file]
```

- `peer_ip/port`: NUC (Docker) 地址
- `local_port`: Orin 监听端口
- `mirror_ip/port`: 对比数据镜像目标（Map Editor）
- `control_freq`: 控制频率 Hz
- `a_lat_max`: 侧向加速度限制 m/s²
- `injected`: 可选，启用注入模式
- `config_file`: 可选，车辆参数配置文件

## 配置文件格式

`/home/jetson/vehicle_params.conf`:
```
wheelbase = 2.79       # 轴距 (m)
max_steer = 0.70       # 最大转角 (rad)
max_velocity = 10.0    # 最大速度 (m/s)
max_accel = 2.0        # 最大加速度 (m/s^2)
min_velocity = -2.0    # 最小速度 (m/s)
a_lat_max = 1.0        # 侧向加速度限制 (m/s^2)
a_lon_brake = 0.8      # 弯道前减速 (m/s^2)
a_lon_accel = 0.8      # 弯道后加速 (m/s^2)
preview_min = 4.0      # 最小预瞄距离 (m)
preview_max = 20.0     # 最大预瞄距离 (m)
preview_gain = 1.5     # 预瞄增益 (m per m/s)
```

修改后重启程序即可生效。

## 常见问题

**Q: 编译报错找不到 vehicle_config_loader.hpp**  
A: 代码未同步，执行 `git pull` 或 `rsync` 后重新编译。

**Q: 运行时 "Failed to load vehicle_params.conf"**  
A: 配置文件未复制，从 NUC 重新 scp。

**Q: 如何切换模式？**  
A: 修改启动参数，有 `injected` 为注入模式，无则为自主模式。

---

编译部署完成后，按 [HIL_CLEAN_START_GUIDE.md](/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/docs/HIL_CLEAN_START_GUIDE.md) 启动完整链路。
