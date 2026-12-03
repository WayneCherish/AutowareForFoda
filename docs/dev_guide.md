# VS Code 维护与测试指南（Autoware 数据采集回放）

适用工程：`/home/wayne/.cache/awtest/ws/autoware/src/local`（独立 git 仓库，分支 `feature/data-replay`）
运行环境：容器 `aw_dev`（镜像 `autoware:universe-devel-jazzy`，ROS 2 Jazzy），前端在宿主机构建。

---

## 0. 环境事实与分工

| 部分 | 在哪里运行 | 原因 |
|---|---|---|
| `data_replay`（ROS 2 C++） | `aw_dev` 容器，用户 `aw`（uid 1000） | 依赖 ROS Jazzy、yaml-cpp、colcon |
| `spatial_viz_web`（Vite 前端） | 宿主机 | 容器内没有 node/npm |
| 浏览器验证 | 宿主机 Chrome/Edge | 访问 `127.0.0.1:8099` |

**运行身份约定**：容器默认用户是 root，但工程文件在宿主机属于 uid 1000。请统一用容器自带的 `aw` 用户（uid/gid 1000）执行构建与测试，否则产物会变成 root 所有，宿主机上难以清理。下方命令统一带 `--user aw`。

容器挂载关系：宿主机 `/home/wayne/.cache/awtest/ws` ↔ 容器 `/home/aw/ws`。
容器内工程路径统一写 `/home/aw/ws/autoware`。

---

## 1. 前置检查（宿主机）

```bash
docker ps --filter name=aw_dev --format '{{.Names}} {{.Status}}'
```

期望：`aw_dev Up ...`。若未启动，先启动容器。

```bash
node -v
npm -v
python3 -c "import PIL; print(PIL.__version__)"
```

期望：Node 20 以上（推荐 22 LTS）、npm 10 以上、Pillow 已安装（生成演示数据需要）。

wayne\@wayne-NUC:$ docker ps --filter name=aw_dev --format '{{.Names}} {{.Status}}'
> aw_dev Up 46 hours
> wayne@wayne-NUC:~$ node -v
> 找不到命令 “node”，但可以通过以下软件包安装它：
> sudo apt install nodejs
> wayne\@wayne-NUC:$ npm -v
> 找不到命令 “npm”，但可以通过以下软件包安装它：
> sudo apt install npm
> wayne@wayne-NUC:~$ python3 -c "import PIL; print(PIL.**version**)"
> 12.1.1

2026年12月3日-14时17分
wayne@wayne-NUC:~$ npm -v
9.2.0
wayne@wayne-NUC:~$ node -v
v22.22.1

***

## 2. 进入容器

### 2.1 终端方式

```bash
docker exec -it --user aw -w /home/aw/ws/autoware aw_dev bash
```

进入后确认身份与环境：

```bash
id
source /opt/ros/jazzy/setup.bash
echo $ROS_DISTRO
```

期望：`uid=1000(aw)`、输出 `jazzy`。**每个新终端都要 source**，否则 `colcon`、`ros2` 不可用。
2026年12月3日-14时33分
wayne@wayne-NUC:~/.cache/awtest/ws/autoware$ docker exec -it --user aw -w /home/aw/ws/autoware aw_dev bash
aw@wayne-NUC:~/ws/autoware$ id
uid=1000(aw) gid=1000(aw) groups=1000(aw)
aw@wayne-NUC:~/ws/autoware$ source /opt/ros/jazzy/setup.bash
aw@wayne-NUC:~/ws/autoware$ echo $ROS_DISTRO
jazzy

### 2.2 VS Code / Trae 附加方式（可选）

Trae（及 VS Code）基于同一内核，`.vscode/settings.json`、`tasks.json`、快捷键基本通用；差异在于扩展市场与部分命令名称（中文界面）。若使用 Trae 且能安装 `Dev Containers` 扩展：

1. 安装扩展 `Dev Containers`（`ms-vscode-remote.remote-containers`）。
2. `F1` 或 `Ctrl+Shift+P` → 输入 `Attach to Running Container` / `附加到正在运行的容器` → 选择 `aw_dev`。
3. 新窗口中选择 `File > Open Folder`，打开 `/home/aw/ws/autoware/src/local`。
4. 左下角显示 `Dev Container: aw_dev` 即成功。

**若 Trae 搜不到 Dev Containers 相关命令**（扩展不可用或不支持远程）：不要在这上面花时间，直接采用「宿主机 Trae 编辑 + 集成终端 `docker exec`」的方式，功能完全等价，也是推荐路径：

- 用 Trae 打开宿主机目录 `/home/wayne/.cache/awtest/ws/autoware/src/local` 编辑；
- `` Ctrl+` `` 打开集成终端（宿主机 shell），执行第 4、5 节的 `docker exec --user aw ...` 命令；
- 无需任何容器内扩展。

注意：
- 打开的是 `src/local`，不是 `autoware` 根目录。仓库自带的 `.vscode` 配置只对 `src/local` 生效。
- 附加窗口内没有 node/npm，**前端任务不要在这个窗口执行**，请另开一个宿主机窗口打开同一目录。
- 附加窗口的终端默认是 **root**，`tasks.json` 里的 C++ 任务会以 root 身份运行。若在该窗口构建，请先切到 `aw`（见 2.3），或改用宿主机终端执行第 4、5 节的 `docker exec --user aw` 命令。
- 建议在宿主机窗口编辑文件、在容器终端构建测试，这样文件归属始终是 uid 1000。

### 2.3 root 与 uid 1000

现状核对：

```bash
docker inspect aw_dev --format 'ConfigUser={{.Config.User}}'   # 输出 root
docker exec --user aw aw_dev id                               # uid=1000(aw)
stat -c '%u:%g %n' /home/wayne/.cache/awtest/ws/autoware/build
```

如果历史上用 root 构建过，产物会变成 `0:0`。一次性修正：

```bash
docker exec -u 0 aw_dev bash -lc \
 'chown -R aw:aw /home/aw/ws/autoware/build /home/aw/ws/autoware/install \
  /home/aw/ws/autoware/log /home/aw/.ccache'
```

修正后所有命令都带 `--user aw`（或先 `docker exec -u 0 ... bash` 进入，再 `su - aw`）。已实测：以 `aw` 构建 `Summary: 1 package finished`，全部 4 项测试通过。

---

## 3. 工作区配置说明[2026年12月3日14时55分,还没搞清楚这个逻辑]

仓库已提供：

```text
src/local/.vscode/settings.json    # C++ IntelliSense、排除 build/node_modules/dataset
src/local/.vscode/tasks.json       # 构建、测试、前端任务
src/local/.vscode/extensions.json  # 推荐扩展
```

首次打开后：

1. 先执行一次 C++ 构建（第 4 节），生成 `build/data_replay/compile_commands.json`（已完成 2026-12-03）。
2. 让 IntelliSense 重新加载。命令面板（`Ctrl+Shift+P`）中输入：
   - `C/C++: Reset IntelliSense Database`（中文：`C/C++: 重置 IntelliSense 数据库`），或
   - `Developer: Reload Window`（中文：`开发人员: 重新加载窗口`）。
   若命令面板里搜不到 C/C++ 相关命令，说明未安装 C/C++ 扩展；不影响编译和测试，可跳过 IntelliSense。
3. 打开 `data_replay/src/dataset_reader.cpp`，确认能跳转到 ROS/yaml-cpp 头文件。

任务入口：命令面板输入 `Tasks: Run Task`（中文：`任务: 运行任务`）。若 Trae 或当前 IDE 不支持任务面板，直接用集成终端执行第 4、5 节的命令，效果一致。

`settings.json` 中 `compileCommands` 使用相对路径：

```text
${workspaceFolder}/../../build/data_replay/compile_commands.json
```

对应宿主机 `.../autoware/build/data_replay/compile_commands.json`，容器内同一份文件。
**不要**在宿主机窗口做 C++ 跳转：`compile_commands.json` 里是容器绝对路径，宿主机解析不到。

---

## 4. 编译 C++

### 4.1 命令行

```bash
docker exec --user aw -w /home/aw/ws/autoware aw_dev bash -lc \
 'source /opt/ros/jazzy/setup.bash && \
  colcon build --packages-select data_replay \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON'
```

期望最后一行：

```text
Summary: 1 package finished
```
2026年12月3日14时41分
aw@wayne-NUC:~/ws/autoware$ colcon build --packages-select data_replay     --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
Starting >>> data_replay
Finished <<< data_replay [0.17s]

Summary: 1 package finished [1.85s]

### 4.2 IDE 任务（`tasks.json` 的作用与用法）

`.vscode/tasks.json` 的作用：把第 4–6 节的命令注册成 IDE 里的「任务」，用快捷键或菜单触发，省去逐条敲命令。它只负责“替你执行命令”，不改变命令本身；没有任务面板的 IDE 直接忽略它即可。

一条任务的核心字段：

```json
{
  "label": "cpp: 构建 data_replay",
  "type": "shell",
  "command": "bash",
  "args": ["-lc", "source /opt/ros/jazzy/setup.bash && colcon build ..."],
  "options": { "cwd": "${workspaceFolder}/../.." },
  "group": { "kind": "build", "isDefault": true },
  "problemMatcher": ["$gcc"]
}
```

| 字段 | 含义 |
|---|---|
| `label` | 任务名，任务列表里显示 |
| `command` + `args` | 实际执行的程序与参数；这里用 `bash -lc` 以加载登录环境 |
| `options.cwd` | 工作目录；`${workspaceFolder}` 指当前打开的 `src/local`，`../..` 即 `/home/aw/ws/autoware` |
| `group` | 归类；`isDefault: true` 让 `Ctrl+Shift+B` 直接运行 |
| `problemMatcher` | 把编译错误解析到「问题」面板，可点击跳转 |

本仓库注册的任务：

| 任务 | 实际作用 |
|---|---|
| `cpp: 构建 data_replay` | 容器内 `colcon build`，并导出 `compile_commands.json` |
| `cpp: 全部测试` | `colcon test` + `colcon test-result` |
| `cpp: 单项测试（gtest 过滤）` | 直接运行测试二进制，弹框输入过滤表达式（`${input:gtestFilter}`） |
| `web: 安装依赖` / `web: 类型检查与单测` / `web: 构建` | 宿主机 npm 操作 |
| `web: 启动预览（8099）` | 启动静态服务托管 `dist/` |

使用方式：`Ctrl+Shift+B` 运行默认构建任务；或命令面板 `Tasks: Run Task`（中文：`任务: 运行任务`）。

注意：
- 任务在哪个窗口触发，就以该窗口的环境执行：宿主机窗口没有 ROS，容器附加窗口是 root（见 2.3）。
- 若 IDE 不支持任务面板，直接用 4.1、5.2、6 节的终端命令，二者完全等价。

注意：
- 任务的工作目录是 `${workspaceFolder}/../..`，即容器内 `/home/aw/ws/autoware`；不要在 `src/local` 里直接 `colcon build`，会找不到包之外的布局。
- 日常增量编译只重建改动的包，不需要手动清理。
- 仅当 CMake 配置损坏时才清理单个包：

```bash
rm -rf build/data_replay install/data_replay
```

不要删除整个 `build/`，否则会连带清掉其他包的编译缓存。

---

## 5. 测试

### 5.1 准备真实样例数据（容器内）

```bash
docker exec aw_dev mkdir -p /tmp/data_replay_sample/csv
docker cp "/home/wayne/文档/Trae-CN/temp_20261128_01/data-sample/data-sample/manifest.yaml" \
  aw_dev:/tmp/data_replay_sample/manifest.yaml
docker cp "/home/wayne/文档/Trae-CN/temp_20261128_01/data-sample/data-sample/csv/." \
  aw_dev:/tmp/data_replay_sample/csv/
```

该目录只存在容器内，**不需要新建容器**：容器 `restart` 后 `/tmp` 数据仍保留，只有删除并重建容器时才需要重新复制。复制进去的文件默认归 root，`aw` 用户可读，不影响测试；如需写入，再执行：

```bash
docker exec -u 0 aw_dev chown -R aw:aw /tmp/data_replay_sample
```

### 5.2 全部测试

```bash
docker exec --user aw -e DATA_REPLAY_SAMPLE_ROOT=/tmp/data_replay_sample \
  -w /home/aw/ws/autoware aw_dev bash -lc \
 'source /opt/ros/jazzy/setup.bash && \
  colcon test --packages-select data_replay && \
  colcon test-result --verbose'
```

期望：`Summary: 5 tests, 0 errors, 0 failures, 0 skipped`（gtest 用例共 4 个）。

注意：`colcon test` 通过 CTest 执行测试，**不会继承你在终端里临时 export 的变量**，必须像上面这样用 `docker exec -e` 传入，或在容器内命令前加 `DATA_REPLAY_SAMPLE_ROOT=...`。
漏掉该变量时会看到 `2 skipped`——两个 `DataSampleTest` 用例取不到样例路径，主动 `GTEST_SKIP`，其余用例仍然通过，不能算完整验收。

### 5.3 直接运行测试二进制（可看耗时与筛选）

```bash
docker exec --user aw -w /home/aw/ws/autoware aw_dev bash -lc \
 'source /opt/ros/jazzy/setup.bash && \
  DATA_REPLAY_SAMPLE_ROOT=/tmp/data_replay_sample \
  ./build/data_replay/test_dataset_reader'
```

单项筛选：

```bash
docker exec --user aw -w /home/aw/ws/autoware aw_dev bash -lc \
 'DATA_REPLAY_SAMPLE_ROOT=/tmp/data_replay_sample \
  ./build/data_replay/test_dataset_reader \
  --gtest_filter=DatasetReaderTest.*'
```

可用的测试套件：

| 套件 | 用例 |
|---|---|
| `DatasetReaderTest` | `Reads300VehicleStatesInStampOrder`、`RejectsUnknownTimeColumn` |
| `DataSampleTest` | `LoadsActualManifest`、`ReadsPointCloudIndexUnder100Milliseconds` |

VS Code / Trae：`Tasks: Run Task` / `任务: 运行任务` → `cpp: 单项测试（gtest 过滤）`，输入 `*` 或具体表达式。

注意：
- 测试二进制必须在 `/home/aw/ws/autoware` 下运行（相对路径与样例环境变量一起使用）。
- 点云索引用例验收线为 `< 100 ms`，实测约 5–7 ms。

---

## 6. 前端构建与测试（宿主机窗口）

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/spatial_viz_web
npm ci
npm run typecheck
npm test
npm run build
```

期望：

```text
tsc 无输出（通过）
7 tests passed
✓ built in ... ，产物在 dist/
```

VS Code 对应任务：`web: 安装依赖`、`web: 类型检查与单测`、`web: 构建`。

注意：
- 不要用 `npm install` 替代 `npm ci` 提交锁文件变更；依赖变更时才执行 `npm install` 并一并提交 `package-lock.json`。
- 若出现 `esbuild` 安装脚本被拦截（npm 新版本默认拦截 postinstall），执行：

```bash
npm rebuild esbuild
```

- 前端源码在 `src/`，不要修改 `dist/`；`dist/` 与 `node_modules/` 已被 gitignore。

2026年12月3日
wayne@wayne-NUC:~$ cd /home/wayne/.cache/awtest/ws/autoware/src/local/spatial_viz_web
wayne@wayne-NUC:~/.cache/awtest/ws/autoware/src/local/spatial_viz_web$ npm ci

added 50 packages, and audited 51 packages in 9s

13 packages are looking for funding
  run `npm fund` for details

5 vulnerabilities (2 moderate, 1 high, 2 critical)

To address all issues, run:
  npm audit fix --force

Run `npm audit` for details.
wayne@wayne-NUC:~/.cache/awtest/ws/autoware/src/local/spatial_viz_web$ npm run typecheck

> spatial-viz-web@0.1.0 typecheck
> tsc --noEmit

wayne@wayne-NUC:~/.cache/awtest/ws/autoware/src/local/spatial_viz_web$ npm test

> spatial-viz-web@0.1.0 test
> vitest run


 RUN  v2.1.8 /home/wayne/.cache/awtest/ws/autoware/src/local/spatial_viz_web

 ✓ src/protocol.test.ts (7)
   ✓ 二进制帧 (4)
     ✓ 编码解码往返保持字段与 payload
     ✓ 拒绝错误 magic
     ✓ 拒绝不兼容主版本
     ✓ 拒绝被截断的帧
   ✓ 文本控制消息 (3)
     ✓ 接受 hello / subscribe / ack / status 样例
     ✓ 拒绝缺协议版本或未知类型
     ✓ subscribe 必须携带 streams

 Test Files  1 passed (1)
      Tests  7 passed (7)
   Start at  15:05:56
   Duration  605ms (transform 48ms, setup 0ms, collect 43ms, tests 7ms, environment 0ms, prepare 80ms)

wayne@wayne-NUC:~/.cache/awtest/ws/autoware/src/local/spatial_viz_web$ npm run build

> spatial-viz-web@0.1.0 build
> vite build

vite v5.4.11 building for production...
✓ 9 modules transformed.
dist/index.html                   2.78 kB │ gzip:   1.23 kB
dist/assets/index-Dm2Dw5YB.css    4.33 kB │ gzip:   1.40 kB
dist/assets/index-B7PPz3ON.js   499.59 kB │ gzip: 128.69 kB
✓ built in 1.09s

---

## 7. 生成演示数据

宿主机执行（约 1.5 分钟，输出约 45 MB，写入 `spatial_viz_web/public/dataset`）：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local
python3 tools/gen_demo_dataset.py
```

注意：
- 每次生成都会更新 `manifest.json` 的 `generated_at`，浏览器缓存自动失效；
- 数据目录被 gitignore，不要提交。

---

## 8. 整体功能验证

### 8.1 启动服务

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/spatial_viz_web
python3 -m http.server 8099 --bind 127.0.0.1 --directory dist
```

或开发模式（带热更新）：

```bash
npm run dev
```

浏览器打开 `http://127.0.0.1:8099/index.html`。

### 8.2 验收清单

| 检查项 | 期望 |
|---|---|
| 初始帧 | 帧 1 / 48，可见点约 48,536，时间戳 1794900489.368 |
| 播放 | 10 Hz 推进，暂停/继续正常 |
| 拖动到第 20 帧 | 可见点约 56,608，画面无旧帧残留 |
| 拖动到第 48 帧 | 可见点约 58,526 |
| 配色切换 | 按高度（蓝→绿→黄→红）、按传感器、图像融合（RGB）均生效 |
| 图像融合 | 路面灰暗、车道线偏白、车辆/锥桶有颜色 |
| 相机图层 | 勾选 `相机 front` 出现半透明曲面图，取消后消失 |
| 控制台 | 无 JS 报错，Network 无 404 |
| 渲染帧率 | 宿主机本机 50–60 FPS；远程/无头浏览器可能更低 |

修改前端后至少重跑：`npm run typecheck && npm test && npm run build`，再刷新页面。

### 8.3 回归顺序（提交前）

```bash
# 1. C++ 构建与测试
docker exec --user aw -w /home/aw/ws/autoware aw_dev bash -lc \
 'source /opt/ros/jazzy/setup.bash && \
  colcon build --packages-select data_replay --cmake-args -DCMAKE_BUILD_TYPE=Release && \
  colcon test --packages-select data_replay && colcon test-result --verbose'

# 2. 前端检查
cd /home/wayne/.cache/awtest/ws/autoware/src/local/spatial_viz_web
npm run typecheck && npm test && npm run build

# 3. 浏览器冒烟（第 8.2 节清单）

# 4. 空白与冲突检查
cd /home/wayne/.cache/awtest/ws/autoware/src/local
git diff --check
git status --short
```

---

## 9. 常见问题

| 现象 | 处理 |
|---|---|
| `Package 'data_replay' not found` | 命令不在 `/home/aw/ws/autoware` 执行；回到工作区根目录 |
| `colcon: command not found` | 未 `source /opt/ros/jazzy/setup.bash` |
| 测试 SKIP 两项 | 未设置 `DATA_REPLAY_SAMPLE_ROOT` 或容器内没有 `/tmp/data_replay_sample` |
| VS Code 头文件红线 | 先在容器内构建生成 `compile_commands.json`，再重置 IntelliSense |
| `npm ci` 失败 | Node 版本过低；查看 `spatial_viz_web/.nvmrc`（22），切换后重试 |
| `vite` 报 esbuild 缺失 | `npm rebuild esbuild` |
| 8099 被占用 | `ss -ltnp \| grep 8099`，结束旧进程后重启服务 |
| 页面仍是旧点云 | 确认重新生成了数据（`generated_at` 变化），浏览器 `Ctrl+Shift+R` |
| 相机图像与点云不对齐 | 检查是否改动了外参/内参或点云坐标系（PCD 必须是传感器局部坐标） |
| 容器重启后 | 工作区挂载保留，无需重装；重新 `source` ROS 环境即可 |
| 宿主机删不掉 `build/` 里的文件 | 曾用 root 构建，执行 2.3 的 `chown` 命令后恢复 |
| 新建文件显示为 root 所有 | 用 root 的 VS Code 附加窗口编辑过；改在宿主机窗口编辑，或对相关目录执行 `chown -R aw:aw` |

---

## 10. 最短命令序列（复制即用）

容器内 C++：

```bash
docker exec --user aw -w /home/aw/ws/autoware aw_dev bash -lc \
 'source /opt/ros/jazzy/setup.bash && colcon build --packages-select data_replay --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON'

docker exec --user aw -w /home/aw/ws/autoware aw_dev bash -lc \
 'source /opt/ros/jazzy/setup.bash && DATA_REPLAY_SAMPLE_ROOT=/tmp/data_replay_sample ./build/data_replay/test_dataset_reader'
```

宿主机前端与预览：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/spatial_viz_web
npm ci && npm run typecheck && npm test && npm run build
python3 -m http.server 8099 --bind 127.0.0.1 --directory dist
```
