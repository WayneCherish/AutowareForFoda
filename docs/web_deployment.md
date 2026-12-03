# spatial_viz_web 维护、编译与跨平台部署

适用对象：`src/local/spatial_viz_web`（Vite + Three.js 静态前端）。
C++ 侧维护见 `vscode_maintenance_test_guide.md`；前端内部原理见 `spatial_viz_web_design.md`。

---

## 1. 维护边界

| 内容 | 位置 | 是否入库 |
|---|---|---|
| 前端源码 | `spatial_viz_web/src` | 是 |
| 构建配置 | `package.json`、`package-lock.json`、`vite.config.js`、`tsconfig.json` | 是 |
| 协议与样例 | `protocol/` | 是 |
| 依赖 | `node_modules/` | 否（由锁文件恢复） |
| 构建产物 | `dist/` | 否（CI/镜像生成） |
| 演示数据 | `public/dataset/` | 否（由生成器产出） |

维护原则：

- 依赖锁定：`three` 固定 `0.160.0`，Node 用 `.nvmrc` 的 22；升级需回归图像曲面与融合。
- 数据与代码分离：数据集不提交，改数据只重新生成，不改代码。
- 协议双端共用：改消息字段必须同步更新 `protocol/` 的 schema 与 fixtures，并跑单测。

## 2. 日常维护流程

### 2.1 改代码

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local/spatial_viz_web
npm ci
npm run typecheck
npm test
npm run build
```

然后按第 8 节清单做浏览器冒烟。

### 2.2 改数据

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local
python3 tools/gen_demo_dataset.py
```

`manifest.json` 的 `generated_at` 会变化，浏览器缓存自动失效；不需要改前端代码。

### 2.3 新增图层

1. 数据侧：确认 `DatasetSource` 能按帧返回该数据；
2. `scene.js`：在 `buildLayers()` 建对象，在 `setFrame()` 更新，在 `_clearDynamic()` 清理；
3. `main.js`：在 `buildLayerList()` 注册开关；
4. 图层 ID 必须遵守前缀契约（`lidar:` / `cam:` / 其他固定名）。

### 2.4 升级依赖

```bash
npm install three@<版本>
npm run typecheck && npm test && npm run build
```

提交 `package-lock.json`；Three.js 主版本升级必须人工检查：点云颜色空间、纹理、OrbitControls 路径。

## 3. 编译与产物

```bash
npm run build
```

产物结构：

```text
dist/
├── index.html
├── assets/index-<hash>.js     # Three.js 与业务代码打包
└── dataset/                   # 仅当构建机存在 public/dataset 时被一并拷贝
```

注意：

- 本地构建会把 `public/dataset`（约 46 MB）一起拷进 `dist/`；
- Docker 构建通过 `.dockerignore` 排除了数据集，镜像里**只有界面**，数据需运行时挂载；
- 当前数据路径在 `main.js` 写死为 `./dataset/`。若部署时数据不在同目录，需要改这一处或在后续版本改为可配置（`window.__VIZ_CONFIG__` / 查询参数）。

可复现构建三要素：锁文件、Node 22、CI 中固定的构建命令。

## 4. 跨平台范围

前端产物是纯静态文件，本身与 CPU 架构无关。真正的差异在**运行宿主**与**浏览器**：

| 平台 | 角色 | 说明 |
|---|---|---|
| x86_64 Ubuntu（NUC/服务器） | 开发、托管 | 当前开发环境 |
| ARM64 Orin（JetPack） | 托管或同源提供 | 不要求目标机装 Node，只要能提供静态文件 |
| 任意桌面浏览器 | 渲染端 | Chrome/Edge，需要 WebGL2；Orin 上可用本机或远程浏览器 |

因此“跨平台部署”= 把同一份 `dist/` + 数据集放到目标机，用 HTTP 提供，并确保浏览器可达。

## 5. 三种部署形态

### 5.1 同源静态托管 + ROS 桥（目标形态）

`spatial_viz_bridge` 同时提供 `dist/` 静态文件与 `/ws` WebSocket，天然避免 CORS，减少一个服务。

当前桥未实现，过渡期用 5.2 或 5.3。

### 5.2 Nginx 静态 + 反向代理

```nginx
server {
  listen 8080;
  root /opt/spatial_viz/web;
  index index.html;

  location / { try_files $uri $uri/ =404; }

  location /ws {
    proxy_pass http://127.0.0.1:9090;      # 桥端口待定
    proxy_http_version 1.1;
    proxy_set_header Upgrade $http_upgrade;
    proxy_set_header Connection "upgrade";
  }

  location = /index.html { add_header Cache-Control "no-cache"; }
  location ~* \.(js|css)$ { add_header Cache-Control "public, max-age=31536000, immutable"; }
}
```

### 5.3 容器镜像

已有 [docker/Dockerfile](../../docker/Dockerfile)：Node 构建 → ROS 构建 → 精简 runtime（uid 1000）。

x86_64：

```bash
cd /home/wayne/.cache/awtest/ws/autoware/src/local
docker build -f docker/Dockerfile -t spatial-viz:x86 .
```

ARM64（在 x86 机器上交叉构建，需 buildx）：

```bash
docker buildx build --platform linux/arm64 \
  -f docker/Dockerfile -t spatial-viz:arm64 --load .
```

多架构合一：

```bash
docker buildx build --platform linux/amd64,linux/arm64 \
  -f docker/Dockerfile -t registry.local/spatial-viz:0.1.0 --push .
```

## 6. Orin 部署步骤

前置：Orin 已装 Docker、aarch64；浏览器在另一台机器（或本机桌面）。

### 6.1 镜像方式（界面 + 挂载数据）

```bash
# 1. 镜像内 dist 不含数据，挂载只读数据集
docker run -d --name spatial-viz \
  -p 8080:8080 \
  -v /data/autoware/dataset:/opt/spatial_viz/web/dataset:ro \
  spatial-viz:arm64 \
  python3 -m http.server 8080 --bind 0.0.0.0 \
    --directory /opt/spatial_viz/web
```

说明：

- 镜像自带 `python3` 可直接做静态服务；正式环境建议换成 nginx 镜像或系统 nginx；
- 数据必须挂在 `/opt/spatial_viz/web/dataset`，与前端 `./dataset/` 相对路径一致；
- 端口、只读挂载路径按现场调整；防火墙放行 8080。

### 6.2 纯静态方式（目标机不装 Node）

```bash
# 构建机
rsync -av --delete spatial_viz_web/dist/ orin:/opt/spatial_viz/web/
rsync -av --delete spatial_viz_web/public/dataset/ orin:/opt/spatial_viz/web/dataset/

# Orin
python3 -m http.server 8080 --bind 0.0.0.0 --directory /opt/spatial_viz/web
```

长期运行建议写成 systemd 服务（或以 nginx 托管），并确保运行用户对目录可读。

### 6.3 镜像内不打包数据的原因

数据集 46 MB 且随采集变化，打进镜像会导致每次数据更新都要重建镜像。挂载或独立同步更合适。

## 7. 更新与回滚

- 按版本目录部署：`/opt/spatial_viz/web/releases/<git-sha>/`，用 `current` 软链接切换；
- `index.html` 不缓存、`assets/*` 长缓存，切换后浏览器自动取新入口；
- 数据集更新依赖 `generated_at` 变化，必要时提示用户强刷；
- 回滚只需把 `current` 指回旧目录并重载服务。

## 8. 目标机验收清单

```bash
curl -I http://<orin-ip>:8080/index.html
curl -I http://<orin-ip>:8080/dataset/manifest.json
```

浏览器打开 `http://<orin-ip>:8080/index.html`，确认：

| 项 | 期望 |
|---|---|
| 初始帧 | 1 / 48，可见点约 48,536 |
| 播放/拖动 | 正常推进，跳帧无残留 |
| 配色 | 按高度、按传感器、图像融合均生效 |
| 相机图层 | 勾选后出现半透明曲面图 |
| 控制台 | 无 JS 错误、无 404 |
| 跨机访问 | 用 `0.0.0.0` 监听，端口已放行 |

## 9. 注意事项

- **不要提交** `dist/`、`public/dataset/`、`node_modules/`；
- 目标机只需 HTTP 服务与数据，不需要 Node/colcon；
- Nginx 要正确设置 `.js` 的 MIME；缺失会导致 `type="module"` 加载失败；
- 若页面走 HTTPS，WebSocket 必须用 `wss://`，否则浏览器拦截；
- 跨机访问必须监听 `0.0.0.0`，`127.0.0.1` 只能本机访问；
- Orin 上浏览器需要 WebGL2；无 GPU 时可回退软件渲染但帧率很低；
- 回放时间来自数据时间戳，不依赖目标机系统时钟；
- 数据路径变更记得同步修改 `main.js` 的 `new DatasetSource('./dataset/')`。

## 10. 命令速查

```bash
# 构建（构建机）
cd src/local/spatial_viz_web
npm ci && npm run typecheck && npm test && npm run build

# x86 镜像
docker build -f docker/Dockerfile -t spatial-viz:x86 .

# ARM64 镜像
docker buildx build --platform linux/arm64 -f docker/Dockerfile -t spatial-viz:arm64 --load .

# 目标机静态服务
python3 -m http.server 8080 --bind 0.0.0.0 --directory /opt/spatial_viz/web
```
