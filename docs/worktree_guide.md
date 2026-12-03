# 多工作区管理（git worktree）操作手册

> 一个 git 仓库、两个独立工作目录、两条并行开发线，互不干扰。

---

## 1. 当前布局

```
宿主机                                          容器内
──────────────────────────────────────────────  ─────────────────────────────
~/.cache/awtest/ws/autoware/src/local    →      /home/aw/ws/autoware/src/local
  分支 feature/data-replay（数据回放 + 键盘 + 文档）

~/.cache/awtest/ws/local-web             →      /home/aw/ws/local-web
  分支 feature/web-viz（点云/视频 Web 可视化）

两者共享同一个 .git：
~/.cache/awtest/ws/autoware/src/local/.git
```

**为什么放在 `ws/` 下**：

| 原因 | 说明 |
|---|---|
| 容器可见 | `ws` 是 bind mount（→ `/home/aw/ws`），容器内两个目录都能访问 |
| 不被 colcon 误扫 | `local-web` 不在 `ws/autoware/src/` 下，colcon 构建时不会把它当 ROS 包 |
| 容器重建不丢 | worktree 是宿主机真实目录，不是容器层 |

---

## 2. 常用命令

| 任务 | 在哪个目录执行 | 命令 |
|---|---|---|
| 查看所有工作区 | 任意 | `git worktree list` |
| 数据/文档开发 | `src/local` | `git add -A && git commit -m "..." && git push` |
| Web 开发 | `ws/local-web` | `git add -A && git commit -m "..." && git push` |
| 拉取本分支最新 | 各自目录 | `git pull --rebase` |
| 新增第三条线 | 任意 | `git worktree add <路径> -b <分支>` |
| 删除工作区 | 任意 | `git worktree remove <路径>` |
| 删除对应分支 | 任意 | `git branch -d <分支>`（远程另 `git push origin --delete`） |

---

## 3. 编译方法

### 3.1 ROS 包（只有 `src/local` 这一侧）

```bash
# 🖥 起开发容器
docker run -d --rm --name aw_dev --network host --entrypoint bash \
  -v $HOME/.cache/awtest/ws:/home/aw/ws \
  -v $HOME/.cache/awtest/ccache-backup/.ccache:/home/aw/.ccache \
  autoware-dev:custom -lc 'sleep infinity'

# 🐳 容器内编译
docker exec -it aw_dev bash
source /opt/ros/jazzy/setup.bash
source /home/aw/ws/autoware/install/setup.bash
cd /home/aw/ws/autoware
colcon build --symlink-install --packages-select keyboard_speed_controller data_replay \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

**注意**：

- `colcon` 的工作目录只能是 `/home/aw/ws/autoware`（含 `src/`、`build/`、`install/` 的工作空间根）
- **不要**在 `/home/aw/ws/local-web` 里跑 colcon——那里没有工作空间结构，会报错或生成垃圾目录
- `--symlink-install` 下改 `.py`/`.launch.py`/`.rviz` 不需要重编；改 `.cpp` 必须重新 build 并重启节点
- 两个工作区**不要同时**跑 colcon（编译产物目录只有一个）

### 3.2 Web 前端（只有 `local-web` 这一侧）

```bash
# 🖥 宿主机（也可在容器内，但宿主机更快）
cd ~/.cache/awtest/ws/local-web/spatial_viz_web
npm ci                      # 首次或依赖变更
npm run dev                 # 开发服务器
npm run build               # 产物到 dist/
```

国内网络可先设镜像：

```bash
npm config set registry https://registry.npmmirror.com
```

### 3.3 两侧都要注意

| 事项 | 说明 |
|---|---|
| 依赖不共享 | 两个工作区各有独立 `node_modules`、各自 `build/install` |
| 协议文件要同步 | `protocol/` 改动后，另一侧需要合并才能拿到新字段 |
| 编译与运行分离 | 编译在 `aw_dev`，运行仿真在 `autoware_sim`，互不影响 |

---

## 4. 分支同步策略

两个工作区**文件独立、历史共享**。默认不自动同步。

| 场景 | 做法 |
|---|---|
| Web 侧需要数据侧新增的 `protocol/` | `cd ws/local-web && git merge feature/data-replay` |
| 数据侧需要 Web 侧改的协议 | `cd src/local && git merge feature/web-viz` |
| 公共改动（协议、README） | **先合入 `master`**，两边再从 `master` 拉 |
| 单向临时取某文件 | `git -C <另一侧> show <分支>:path/to/file > path/to/file` |

**推荐**：公共协议变更走 `master`，避免两条分支互相 merge 形成菊花链。

### 4.1 什么时候需要同步

判断口诀：**“我的改动会不会让另一侧编译失败或运行报错？”** 会 → 立即同步；只是“想用另一侧的新功能” → 按需同步。

| 改动类型 | 是否必须同步 | 时机 | 方式 |
|---|---|---|---|
| `protocol/`（消息 schema、接口字段） | ✅ 必须 | **改完立即** | 先合 `master`，两侧再 `merge master` |
| 共享配置（`docker/`、`requirements-dev.txt`、依赖版本） | ✅ 必须 | 当天 | 合 `master` |
| 公共工具（`tools/` 下脚本） | ⚠️ 需要 | 使用前 | 合 `master` 或直接 merge 对方分支 |
| 数据格式约定（CSV 列名、manifest 字段） | ✅ 必须 | 改完立即 | 合 `master`，并同步更新 `docs/` |
| `docs/` 文档 | 可选 | 每周或查阅前 | merge |
| `README.md` / `TASKS.md` | 可选 | 每周 | merge |
| 各自专属目录（`spatial_viz_web/`、`data_replay/`、`keyboard_*`） | ❌ 不需要 | — | — |
| 未完成的中间状态 | ❌ 不要同步 | — | 等阶段完成再推 |

### 4.2 推荐节奏

| 频率 | 动作 |
|---|---|
| 每天开工 | 各自 `git pull --rebase` |
| 每天收工 | 各自 `git push`，保证远程是最新 |
| 接口/协议变更时 | 立即走 `master` 中转，通知另一侧 |
| 每周一次 | 两侧 `git merge master`，清理分叉 |
| 演示 / 发版前 | 全量对齐 + 回归测试 |

**不要做的事**：

- ❌ 两条功能分支互相直接 merge（会形成菊花链，历史难读）
- ❌ 连续多天只本地提交不推送（丢失风险 + 冲突积累）
- ❌ 在未完成的功能中间态推送（另一侧拉到会编译失败）
- ❌ 两侧同时修改同一个公共文件（必然冲突）

```bash
# 示例：protocol 变更流程
cd ws/local-web && git add protocol/ && git commit -m "feat(protocol): ..."
git checkout master && git merge feature/web-viz && git push
cd ../../autoware/src/local && git checkout feature/data-replay && git merge master
```

---

## 5. 推送与冲突

| 情况 | 处理 |
|---|---|
| `! [rejected] non-fast-forward` | `git pull --rebase origin <分支>` 后重新 push |
| 同文件两边都改（如 README） | rebase 时手工解决冲突，或约定归属方 |
| 想丢弃本地未提交改动 | `git restore .`（工作区内） |
| 不确定当前在哪 | `git status` 第一行会显示分支 |

**纪律**：每次 push 前先 `git pull --rebase`；两边不要在同一时刻修改同一个公共文件。

---

## 6. 常见问题

| 现象 | 原因 | 解决 |
|---|---|---|
| `fatal: 'feature/xxx' is already checked out at ...` | 同一分支已被另一个 worktree 占用 | 换分支，或先 `git worktree remove` 那个目录 |
| 容器里看不到 `local-web` | 目录不在 bind mount 内 | 确认放在 `~/.cache/awtest/ws/` 下 |
| 在 `local-web` 里 `colcon build` 报错 | 没有工作空间结构 | 只在 `/home/aw/ws/autoware` 下编译 |
| 容器重建后 worktree 消失 | 不会消失（宿主机目录） | 重新 `docker run` 后即可访问 |
| `npm install` 很慢 | 未设镜像 | `npm config set registry https://registry.npmmirror.com` |
| 两个窗口互相“抢”文件 | 在同一目录操作 | 确认各窗口工作在各自己的 worktree |
| worktree 目录被误删 | 直接 `rm -rf` | 用 `git worktree prune` 清理记录，再重新 add |

---

## 7. 日常维护清单

- [ ] 开工前 `git worktree list`，确认在正确目录
- [ ] 提交前 `git status`，确认改动只属于本线
- [ ] 推送前 `git pull --rebase`
- [ ] 公共协议改动走 `master`
- [ ] 不用的 worktree 及时 `git worktree remove`
- [ ] 每月检查一次 `git worktree list` 和远程分支列表

---

## 8. 与容器/镜像的关系

| 项 | 是否受容器影响 |
|---|---|
| 两个 worktree 目录 | ❌ 不行，全在宿主机 |
| `node_modules`、`dist/` | ❌ 在宿主机，持久 |
| ROS `build/install/log` | ❌ 在宿主机 `ws/autoware/` 下，持久 |
| 容器内 `/tmp` 日志 | ✅ 容器重建即丢 |
| tmux 会话 | ✅ 容器重建即丢 |
