# 构建上下文为 src/local（仓库根目录）
# 用法：
#   docker build -f docker/Dockerfile -t spatial-viz:dev .
#   docker run --rm -p 8080:8080 spatial-viz:dev

FROM node:22-bookworm-slim AS web
WORKDIR /build
COPY spatial_viz_web/package.json spatial_viz_web/package-lock.json ./
RUN npm ci
COPY spatial_viz_web/ ./
RUN npm run build

FROM ros:jazzy-ros-base AS cpp
RUN apt-get update \
 && apt-get install -y --no-install-recommends libyaml-cpp-dev \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY data_replay ./data_replay
RUN . /opt/ros/jazzy/setup.sh \
 && colcon build --packages-select data_replay \
      --cmake-args -DCMAKE_BUILD_TYPE=Release

FROM ros:jazzy-ros-base AS runtime
RUN apt-get update \
 && apt-get install -y --no-install-recommends libyaml-cpp0.8 \
 && rm -rf /var/lib/apt/lists/* \
 && useradd -m -u 1000 viz
COPY --from=cpp /ws/install /opt/spatial_viz/install
COPY --from=web /build/dist /opt/spatial_viz/web
ENV SPATIAL_VIZ_WEB_ROOT=/opt/spatial_viz/web
USER viz
EXPOSE 8080
# spatial_viz_bridge 落地后替换为实际节点启动命令
CMD ["bash", "-lc", "source /opt/ros/jazzy/setup.bash && source /opt/spatial_viz/install/setup.bash && exec bash"]
