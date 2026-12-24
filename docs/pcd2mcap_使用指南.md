# PCD → MCAP 转换工具使用指南

## 概述

`tools/pcd2mcap/` 是一个轻量级 PCD 点云文件转 MCAP 格式的工具，用于在 Foxglove Studio 中回放点云数据。

**特点**：
- 零第三方依赖，只需 Python 标准库
- 复用项目已有的 `mcap_writer` / `fox_msgs` / `protowire` 模块
- 支持按传感器前缀和批次筛选
- 自动统计有效点、NaN 点比例

## 数据结构要求

工具假设 PCD 文件位于指定目录，文件名格式为：

```
{sensor}_{seq6}_{timestamp_s}_{timestamp_ns}.pcd
```

示例：
- `front_000001_1797941392_871653080.pcd`（前视雷达，序号 1，时间戳 1797941392.871653080）
- `back_000042_1794900493_389820099.pcd`（后视雷达）

**批次划分**（根据时间戳）：
- Batch 1：时间戳 < 1795000000（2026-11-17 及之前的旧数据）
- Batch 2：时间戳 ≥ 1795000000（2026-12-22 及之后的新数据）

## 使用方法

### 基本用法

```bash
# 转换整个 pointclouds 目录
python3 tools/pcd2mcap/convert.py /path/to/pointclouds -o output.mcap

# 只转换前视雷达（front_*）
python3 tools/pcd2mcap/convert.py /path/to/pointclouds -o front.mcap --prefix front

# 只转换新数据（Batch 2）
python3 tools/pcd2mcap/convert.py /path/to/pointclouds -o new_data.mcap --batch 2

# 只转换旧数据（Batch 1）
python3 tools/pcd2mcap/convert.py /path/to/pointclouds -o old_data.mcap --batch 1

# 限制帧数快速测试
python3 tools/pcd2mcap/convert.py /path/to/pointclouds -o test.mcap --max-frames 10
```

### 参数说明

| 参数 | 必填 | 说明 |
|------|------|------|
| `pcd_dir` | ✅ | PCD 文件所在目录路径 |
| `-o, --output` | ✅ | 输出 `.mcap` 文件路径 |
| `--prefix` | ❌ | 只转换指定传感器前缀（如 `front`、`back`） |
| `--batch` | ❌ | 只转换指定批次（`1`=旧数据，`2`=新数据） |
| `--max-frames` | ❌ | 最多处理 N 帧（`0`=全部，默认 `0`） |

### 输出信息

工具会输出以下统计信息：
- 发现的 PCD 文件数和传感器数量
- 每个传感器的帧数范围
- 转换进度（每 20 帧提示一次）
- 最终统计：文件大小、耗时、时间范围、总点数、有效点比例、NaN 点比例

示例输出：
```
发现 57 个 PCD 文件，1 个传感器：
  front: 57 帧 (seq 000003-000292)

完成：output.mcap
  大小：70.6 MB，耗时 3.7s
  时间范围：1794900489.589743 ~ 1797941393.371677
  总点数：4,409,125，有效 4,133,319 (93.7%)，NaN 275,806 (6.3%)
  front: 56 帧
```

## 在 Foxglove Studio 中回放

### 启动 Foxglove

```bash
# 直接打开 MCAP 文件
foxglove-studio output.mcap

# 如果沙箱有问题，使用 --no-sandbox
foxglove-studio --no-sandbox output.mcap
```

### 查看点云

1. 打开 MCAP 文件后，左侧面板会显示通道树
2. 展开 `/sensing/lidar/front/pointcloud` 通道
3. 勾选通道，3D 视图会自动显示点云
4. 使用底部时间轴拖动回放

### 调整点云显示

在右侧面板可以调整：
- **Point Size**：点大小（建议 0.05-0.2）
- **Color Transformer**：颜色映射（Intensity、Height、Uniform 等）
- **Background Color**：背景颜色

## 实际案例

### 案例 1：转换 data-sample-update 数据集

```bash
cd /home/wayne/文档/Trae-CN/temp_20261128_01/data-sample-update

# 转换全部 57 帧
python3 ~/projects/MultiLidarPerception/tools/pcd2mcap/convert.py \
  pointclouds \
  -o ~/Desktop/front_all.mcap

# 只转换今天的 6 帧新数据
python3 ~/projects/MultiLidarPerception/tools/pcd2mcap/convert.py \
  pointclouds \
  -o ~/Desktop/front_batch2.mcap \
  --batch 2
```

### 案例 2：多雷达数据转换

如果有多个雷达的数据（front、back、left、right、mid），工具会自动为每个雷达创建独立通道：

```bash
python3 tools/pcd2mcap/convert.py /path/to/multi_lidar_data -o multi.mcap
```

输出的 MCAP 会包含：
- `/sensing/lidar/front/pointcloud`
- `/sensing/lidar/back/pointcloud`
- `/sensing/lidar/left/pointcloud`
- `/sensing/lidar/right/pointcloud`
- `/sensing/lidar/mid/pointcloud`

## 技术细节

### PCD 解析

工具复用 `tools/datasample2mcap/pointcloud_source.py` 中的 `load_pcd()` 函数，支持：
- PCD v0.7 格式（ASCII 和 binary）
- 字段：`x`、`y`、`z`、`intensity`（必需）+ 其他可选字段
- 数据类型：`float32`、`float64`、`int8/16/32/64`、`uint8/16/32/64`

### MCAP 写入

使用 `tools/waymo2mcap/mcap_writer.py` 中的 `McapWriter` 类：
- 分块索引（chunk size 8 MB）
- 消息索引（支持随机 seek）
- 摘要区（summary section）
- CRC 校验（chunk 级别）

### Foxglove Schema

使用 `foxglove.PointCloud` protobuf schema：
- 字段：`timestamp`、`frame_id`、`point_stride`、`fields`（x/y/z/intensity）、`data`
- 坐标系：`base_link`（雷达局部坐标系）
- 点格式：XYZI float32 交错排列（16 字节/点）

## 常见问题

### Q1：为什么有些 PCD 文件被跳过？

可能的原因：
- PCD 头缺少 `DATA` 行（文件损坏）
- PCD 文件为空或大小不对
- PCD 格式不支持（如 compressed）

工具会在 stderr 输出跳过原因。

### Q2：如何验证 MCAP 文件是否正确？

使用 `mcap` Python 包验证：

```python
from mcap.reader import make_reader

with open('output.mcap', 'rb') as f:
    reader = make_reader(f)
    summary = reader.get_summary()
    print(f'消息数: {summary.statistics.message_count}')
    print(f'通道数: {len(summary.channels)}')
    for ch in summary.channels.values():
        print(f'  {ch.topic}')
```

### Q3：Foxglove 无法打开 MCAP 文件？

检查：
1. 文件大小是否为 0（转换失败）
2. Foxglove 版本是否支持该 schema（建议使用最新版）
3. 使用 `--no-sandbox` 启动 Foxglove

### Q4：点云显示为空白？

检查：
1. 通道是否已勾选
2. Point Size 是否太小（建议 0.1）
3. Color Transformer 是否设置正确
4. 3D 视图的缩放是否合适（使用鼠标滚轮调整）

## 相关文件

- `tools/pcd2mcap/convert.py`：转换脚本
- `tools/datasample2mcap/pointcloud_source.py`：PCD 解析器
- `tools/waymo2mcap/mcap_writer.py`：MCAP 写入器
- `tools/waymo2mcap/fox_msgs.py`：Foxglove 消息构造
- `tools/waymo2mcap/foxproto/foxglove.desc`：Protobuf schema 描述符

## 更新历史

- **2026-12-24**：初始版本，支持 front 雷达数据转换
