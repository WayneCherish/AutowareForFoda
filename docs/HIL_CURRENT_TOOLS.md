# HiL 当前工具入口

本文档用于区分当前推荐流程和早期临时脚本，避免后续调试时误用旧路径。

## 当前推荐入口

整体启动和互锁检查：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
bash tools/hil_start_all.sh
```

MCAP 录制：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
DURATION=60 bash hil_gateway/tools/start_hil_recording.sh
```

MCAP 分析：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local-rtk
python3 tools/analyze_hil_mcap.py data/mcap_samples/<file>.mcap
```

## 当前端口约定

| 用途 | 默认端口 | 说明 |
|------|----------|------|
| Docker -> Orin 全局轨迹/位姿控制 | 5600 | `hil_gateway` / Orin bare-metal control 输入 |
| Orin -> Map Editor 地图请求 | 5601 | Map Editor 作为地图交互中心 |
| Docker / Orin -> Map Editor 对比镜像 | 5603 | Map Editor 实时可视化输入 |
| MCAP recorder 独立录制端口 | 5613 | 避免和 5603 共享端口导致 Map Editor 闪烁或丢包 |

`SO_REUSEPORT` 不是镜像复制。两个进程共享同一个 UDP 端口时，Linux 会在多个 socket 间分流数据，所以 MCAP recorder 不应该默认和 Map Editor 同时监听 5603。

## 旧版资料

以下文件来自 host 家目录早期临时调试流程，仅作为历史记录保留：

- `docs/legacy_home/HIL_RECORDING_GUIDE.md`
- `docs/legacy_home/HIL_COMPLETE_OPERATION_GUIDE.md`
- `docs/legacy_home/HIL_ENVIRONMENT_MANAGEMENT.md`
- `docs/legacy_home/HIL_INTERLOCK_MECHANISM.md`
- `docs/legacy_home/README_HIL_TOOLS.md`
- `tools/legacy_scripts/record_now.sh`

这些旧资料中出现的 `5503`、`/home/wayne/*.sh`、`/home/wayne/*.mcap` 路径不应再作为当前推荐操作入口。
