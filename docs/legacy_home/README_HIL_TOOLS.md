# HiL 对比录制工具集

## 快速开始

```bash
# 1. 让车辆移动（在 RVIZ 中操作）
# 2. 录制 90 秒
bash /home/wayne/record_now.sh
# 3. 分析结果
python3 /home/wayne/analyze_hil_mcap.py /home/wayne/hil_compare_*.mcap
```

## 工具清单

### 录制脚本
- `record_now.sh` - 简单直接，推荐
- `hil_record_90s.sh` - 带前置检查
- `run_hil_recording.sh` - 带延时启动

### 分析工具
- `analyze_hil_mcap.py` - 数据分析、质量评估

### 文档
- `HIL_COMPLETE_OPERATION_GUIDE.md` - 完整操作指南
- `HIL_RECORDING_GUIDE.md` - 录制指南
- `QUICK_START.md` - 快速开始

## 系统要求

- Docker autoware_sim 运行中
- hil_gateway 节点运行中
- Orin hil_main_v3 运行中
- RVIZ 显示中
- 端口 5503 可用

## 成功标准

- 时长 >= 60 秒
- 消息数 >= 1000 条
- 车辆移动 > 10 米
- 控制指令有变化

详细文档请查看：`HIL_COMPLETE_OPERATION_GUIDE.md`
