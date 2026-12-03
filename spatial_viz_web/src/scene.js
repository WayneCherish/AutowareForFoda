import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { parsePCD } from './pcd.js';

const toThree = (x, y, z) => [x, z, -y];

const OBJECT_COLORS = {
  car: 0x4fa3ff,
  truck: 0xd19a66,
  pedestrian: 0xff9f43,
  cone: 0xff6b6b,
  default: 0x9aa7b8,
};

const HEIGHT_STOPS = [
  [0.0, 0x2f6fb5],
  [1.4, 0x35c6a4],
  [2.6, 0xe6c95a],
  [4.2, 0xf0714f],
];

// sRGB → 线性空间查表，用于把图像像素写入顶点色。
const SRGB_TO_LINEAR = new Float32Array(256);
for (let i = 0; i < 256; i++) {
  const c = i / 255;
  SRGB_TO_LINEAR[i] = c <= 0.04045 ? c / 12.92 : Math.pow((c + 0.055) / 1.055, 2.4);
}

function heightColor(z) {
  const t = Math.max(0, Math.min(1, z / 4.2));
  for (let i = 1; i < HEIGHT_STOPS.length; i++) {
    const [z1, c1] = HEIGHT_STOPS[i];
    const [z0, c0] = HEIGHT_STOPS[i - 1];
    if (t <= z1 / 4.2) {
      const k = (t - z0 / 4.2) / (z1 / 4.2 - z0 / 4.2);
      const c = new THREE.Color(c0).lerp(new THREE.Color(c1), Math.max(0, Math.min(1, k)));
      return c;
    }
  }
  return new THREE.Color(HEIGHT_STOPS[HEIGHT_STOPS.length - 1][1]);
}

export class SpatialView {
  constructor(canvas, dataset) {
    this.canvas = canvas;
    this.dataset = dataset;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(window.innerWidth, window.innerHeight, false);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x080c12);
    this.scene.fog = new THREE.Fog(0x080c12, 70, 190);

    this.camera = new THREE.PerspectiveCamera(55, window.innerWidth / window.innerHeight, 0.1, 800);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.maxPolarAngle = Math.PI * 0.495;

    this.grid = new THREE.GridHelper(160, 80, 0x243244, 0x141d29);
    this.grid.position.y = -0.02;
    this.scene.add(this.grid);

    this.root = new THREE.Group();
    this.scene.add(this.root);
    this.egoGroup = new THREE.Group();
    this.objectsGroup = new THREE.Group();
    this.imagesGroup = new THREE.Group();
    this.root.add(this.egoGroup, this.objectsGroup, this.imagesGroup);

    this.lidars = new Map();
    this.cameras = new Map();
    this.objectCache = new Map();
    this.layerState = new Map();
    this.colorMode = 'height';
    this.imageOpacity = 0.3;
    this.pointSize = 0.09;
    this.followEgo = true;
    this._lastTarget = new THREE.Vector3();
    this._frameToken = 0;
    this._fpsAcc = 0;
    this._fpsFrames = 0;
    this.onFps = null;

    this._buildEgo();
    window.addEventListener('resize', () => this.resize());
    this.resize();
    this._animate();
  }

  _buildEgo() {
    const edges = new THREE.EdgesGeometry(new THREE.BoxGeometry(4.6, 1.7, 1.9));
    this.egoBox = new THREE.LineSegments(edges, new THREE.LineBasicMaterial({ color: 0xffffff }));
    this.egoBox.position.y = 0.85;
    this.egoGroup.add(this.egoBox);

    const cone = new THREE.Mesh(
      new THREE.ConeGeometry(0.42, 1.5, 12),
      new THREE.MeshBasicMaterial({ color: 0x3fb6ff })
    );
    cone.rotation.z = -Math.PI / 2;
    cone.position.set(3.4, 1.0, 0);
    this.egoGroup.add(cone);

    this.trailGeometry = new THREE.BufferGeometry();
    this.trailPositions = new Float32Array(4096 * 3);
    this.trailGeometry.setAttribute('position', new THREE.BufferAttribute(this.trailPositions, 3));
    this.trailGeometry.setDrawRange(0, 0);
    this.trail = new THREE.Line(
      this.trailGeometry,
      new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.75 })
    );
    this.root.add(this.trail);

    const planGeometry = new THREE.BufferGeometry();
    planGeometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(64 * 3), 3));
    this.planLine = new THREE.Line(
      planGeometry,
      new THREE.LineBasicMaterial({ color: 0x36e0c0, linewidth: 2 })
    );
    this.planLine.geometry.setDrawRange(0, 0);
    this.root.add(this.planLine);
  }

  buildLayers() {
    for (const sensor of this.dataset.sensors('lidar')) {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
      geometry.setAttribute('color', new THREE.BufferAttribute(new Float32Array(0), 3));
      const material = new THREE.PointsMaterial({
        size: this.pointSize,
        vertexColors: true,
        sizeAttenuation: true,
        transparent: true,
        opacity: 0.95,
        depthWrite: false,
      });
      const points = new THREE.Points(geometry, material);
      points.frustumCulled = false;
      this.root.add(points);
      this.lidars.set(sensor.name, { sensor, points, color: new THREE.Color(sensor.color) });
    }

    for (const cam of this.dataset.sensors('camera')) {
      const mesh = this._buildImageScreen(cam);
      this.imagesGroup.add(mesh);
      this.cameras.set(cam.name, { cam, mesh, texture: null });
    }
  }

  _buildImageScreen(cam) {
    const radius = 6.0;
    const segs = 28;
    const rows = 8;
    const hfov = THREE.MathUtils.degToRad(cam.fov_deg);
    const aspect = (cam.width || 640) / (cam.height || 360);
    const vfov = 2 * Math.atan(Math.tan(hfov / 2) / aspect);
    const yaw = THREE.MathUtils.degToRad(cam.extrinsic.yaw_deg);
    const { x: ex, y: ey, z: ez } = cam.extrinsic;

    const positions = [];
    const uvs = [];
    const indices = [];
    for (let j = 0; j <= rows; j++) {
      const v = j / rows;
      const el = vfov / 2 - v * vfov;
      for (let i = 0; i <= segs; i++) {
        const u = i / segs;
        const ang = yaw + hfov / 2 - u * hfov;
        const lx = ex + radius * Math.cos(ang) * Math.cos(el);
        const ly = ey + radius * Math.sin(ang) * Math.cos(el);
        const lz = ez + radius * Math.sin(el);
        positions.push(lx, lz, -ly);
        uvs.push(u, v);
      }
    }
    for (let j = 0; j < rows; j++) {
      for (let i = 0; i < segs; i++) {
        const a = j * (segs + 1) + i;
        const b = a + 1;
        const c = a + segs + 1;
        const d = c + 1;
        indices.push(a, c, b, b, c, d);
      }
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    geometry.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
    geometry.setIndex(indices);
    const material = new THREE.MeshBasicMaterial({
      transparent: true,
      opacity: this.imageOpacity,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const mesh = new THREE.Mesh(geometry, material);
    mesh.renderOrder = 2;
    return mesh;
  }

  setColorMode(mode) {
    this.colorMode = mode;
    if (this._lastFrame !== undefined) this.setFrame(this._lastFrame, { force: true });
  }

  setPointSize(size) {
    this.pointSize = size;
    for (const { points } of this.lidars.values()) points.material.size = size;
  }

  setImageOpacity(opacity) {
    this.imageOpacity = opacity;
    for (const { mesh } of this.cameras.values()) mesh.material.opacity = opacity;
  }

  setLayerVisible(name, visible) {
    this.layerState.set(name, visible);
    if (name.startsWith('lidar:')) {
      const entry = this.lidars.get(name.slice(6));
      if (entry) entry.points.visible = visible;
      return;
    }
    if (name.startsWith('cam:')) {
      const entry = this.cameras.get(name.slice(4));
      if (entry) {
        entry.mesh.visible = visible;
        entry.pendingVisible = visible;
      }
      return;
    }
    if (name === 'ego-trail') this.trail.visible = visible;
    else if (name === 'ego-box') this.egoGroup.visible = visible;
    else if (name === 'planning') this.planLine.visible = visible;
    else if (name === 'objects') this.objectsGroup.visible = visible;
    else if (name === 'grid') this.grid.visible = visible;
  }

  // 跳帧时先清空上一帧动态内容，避免拖动时间轴时残留旧点云/旧图像。
  _clearDynamic() {
    for (const [name, entry] of this.lidars) {
      const old = entry.points.geometry;
      const empty = new THREE.BufferGeometry();
      empty.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
      empty.setAttribute('color', new THREE.BufferAttribute(new Float32Array(0), 3));
      entry.points.geometry = empty;
      old.dispose();
      entry.lastCount = 0;
      entry.world = null;
      entry.points.visible = this.layerState.get(`lidar:${name}`) !== false;
    }
    for (const [name, entry] of this.cameras) {
      entry.mesh.visible = false;
      if (entry.texture) {
        entry.texture.dispose();
        entry.texture = null;
      }
      entry.mesh.material.map = null;
      entry.mesh.material.needsUpdate = true;
      entry.pendingVisible = this.layerState.get(`cam:${name}`) !== false;
    }
    for (const entry of this.objectCache.values()) {
      entry.line.visible = false;
      entry.label.visible = false;
    }
    this.planLine.geometry.setDrawRange(0, 0);
  }

  async setFrame(index, options = {}) {
    const dataset = this.dataset;
    const token = ++this._frameToken;
    const isSeek = this._lastFrame !== undefined && Math.abs(index - this._lastFrame) > 1;
    this._lastFrame = index;
    if (isSeek) this._clearDynamic();
    const ego = dataset.egoAt(index);
    const yaw = ego.yaw;

    // 自车与轨迹
    const [ex, , ez] = toThree(ego.x, ego.y, 0);
    this.egoGroup.position.set(ex, 0, ez);
    this.egoGroup.rotation.y = yaw;
    this._updateTrail(index);
    this._updatePlanning(index);
    this._updateObjects(index);

    // 相机图像
    const imageTasks = [];
    for (const [name, entry] of this.cameras) {
      imageTasks.push(dataset.image(name, index).then((img) => {
        if (token !== this._frameToken || !img) return;
        const texture = new THREE.Texture(img);
        texture.colorSpace = THREE.SRGBColorSpace;
        texture.needsUpdate = true;
        if (entry.texture) entry.texture.dispose();
        entry.texture = texture;
        entry.mesh.material.map = texture;
        entry.mesh.material.needsUpdate = true;
        entry.mesh.visible = entry.pendingVisible !== false;
      }).catch(() => {}));
    }
    this.imagesGroup.position.set(ex, 0, ez);
    this.imagesGroup.rotation.y = yaw;

    // 点云
    const cloudTasks = [];
    for (const [name, entry] of this.lidars) {
      cloudTasks.push(dataset.pointcloud(name, index).then((buffer) => {
        if (token !== this._frameToken || !buffer) return;
        this._updateCloud(entry, buffer, ego);
        entry.points.visible = this.layerState.get(`lidar:${name}`) !== false;
      }).catch((err) => console.warn(name, err)));
    }

    // 融合用像素（仅图像融合模式需要）
    const pixelData = new Map();
    const pixelTasks = [];
    if (this.colorMode === 'fusion') {
      for (const name of this.cameras.keys()) {
        pixelTasks.push(dataset.pixels(name, index).then((px) => {
          if (token === this._frameToken && px) pixelData.set(name, px);
        }).catch(() => {}));
      }
    }

    if (this.followEgo && this.egoGroup.visible) {
      const target = new THREE.Vector3(ex, 0, ez);
      const delta = target.clone().sub(this._lastTarget);
      this._lastTarget.copy(target);
      this.controls.target.add(delta);
      this.camera.position.add(delta);
    }

    await Promise.all([...cloudTasks, ...imageTasks, ...pixelTasks]);
    if (token === this._frameToken) {
      if (this.colorMode === 'fusion') this._applyFusion(ego, pixelData);
      this._prefetch(index + 1);
    }
  }

  _prefetch(next) {
    if (next >= this.dataset.frameCount) return;
    for (const sensor of this.dataset.sensors('lidar')) {
      this.dataset.pointcloud(sensor.name, next).catch(() => {});
    }
    for (const cam of this.dataset.sensors('camera')) {
      this.dataset.image(cam.name, next).catch(() => {});
    }
  }

  _updateCloud(entry, buffer, ego) {
    const { positions: src, intensity, count } = parsePCD(buffer);
    const { sensor } = entry;
    const tf = sensor.extrinsic;
    const psi = ego.yaw;
    const cpsi = Math.cos(psi);
    const spsi = Math.sin(psi);
    const ox = ego.x + cpsi * tf.x - spsi * tf.y;
    const oy = ego.y + spsi * tf.x + cpsi * tf.y;
    const c = Math.cos(psi + THREE.MathUtils.degToRad(tf.yaw_deg));
    const s = Math.sin(psi + THREE.MathUtils.degToRad(tf.yaw_deg));
    const positions = new Float32Array(count * 3);
    const world = new Float32Array(count * 3);
    const colors = new Float32Array(count * 3);
    const color = new THREE.Color();
    for (let p = 0; p < count; p++) {
      const lx = src[p * 3];
      const ly = src[p * 3 + 1];
      const lz = src[p * 3 + 2];
      const x = ox + c * lx - s * ly;
      const y = oy + s * lx + c * ly;
      const z = tf.z + lz;
      positions[p * 3] = x;
      positions[p * 3 + 1] = z;
      positions[p * 3 + 2] = -y;
      world[p * 3] = x;
      world[p * 3 + 1] = y;
      world[p * 3 + 2] = z;
      if (this.colorMode === 'height') {
        color.copy(heightColor(z));
      } else {
        const k = 0.45 + 0.55 * Math.max(0, Math.min(1, intensity[p] / 220));
        color.copy(entry.color).multiplyScalar(k);
      }
      colors[p * 3] = color.r;
      colors[p * 3 + 1] = color.g;
      colors[p * 3 + 2] = color.b;
    }
    const oldGeometry = entry.points.geometry;
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    geometry.computeBoundingSphere();
    entry.points.geometry = geometry;
    oldGeometry.dispose();
    entry.world = world;
    entry.lastCount = count;
  }

  // 点云-图像空间融合：按针孔模型把每个点投到可见相机，取最优相机的像素颜色。
  // 择优标准为视线与光轴夹角最小（cos 最大）；无相机覆盖的点用暗色保留几何结构。
  _applyFusion(ego, pixelData) {
    const cams = [];
    for (const [name, entry] of this.cameras) {
      const px = pixelData.get(name);
      if (!px) continue;
      const cam = entry.cam;
      const yaw = ego.yaw + THREE.MathUtils.degToRad(cam.extrinsic.yaw_deg);
      const ce = Math.cos(ego.yaw);
      const se = Math.sin(ego.yaw);
      const cx = ego.x + ce * cam.extrinsic.x - se * cam.extrinsic.y;
      const cy = ego.y + se * cam.extrinsic.x + ce * cam.extrinsic.y;
      cams.push({
        cx, cy, cz: cam.extrinsic.z,
        cos: Math.cos(yaw), sin: Math.sin(yaw),
        f: cam.f_px || (px.width / 2) / Math.tan(THREE.MathUtils.degToRad(cam.fov_deg) / 2),
        w: px.width, h: px.height, data: px.data,
      });
    }
    if (!cams.length) return;

    for (const entry of this.lidars.values()) {
      if (!entry.world || !entry.points.geometry.attributes.color) continue;
      const world = entry.world;
      const attr = entry.points.geometry.attributes.color;
      const colors = attr.array;
      const n = world.length / 3;
      let covered = 0;
      for (let p = 0; p < n; p++) {
        const wx = world[p * 3];
        const wy = world[p * 3 + 1];
        const wz = world[p * 3 + 2];
        let best = -1;
        let bestScore = -Infinity;
        let bestU = 0;
        let bestV = 0;
        for (let ci = 0; ci < cams.length; ci++) {
          const c = cams[ci];
          const dx = wx - c.cx;
          const dy = wy - c.cy;
          const depth = c.cos * dx + c.sin * dy;
          if (depth < 0.4) continue;
          const right = c.sin * dx - c.cos * dy;
          const u = c.w / 2 + (c.f * right) / depth;
          const v = c.h / 2 - (c.f * (wz - c.cz)) / depth;
          if (u < 0 || v < 0 || u >= c.w || v >= c.h) continue;
          const score = depth / Math.sqrt(dx * dx + dy * dy + (wz - c.cz) * (wz - c.cz));
          if (score > bestScore) {
            bestScore = score;
            best = ci;
            bestU = u;
            bestV = v;
          }
        }
        if (best < 0) {
          colors[p * 3] = 0.12;
          colors[p * 3 + 1] = 0.15;
          colors[p * 3 + 2] = 0.19;
          continue;
        }
        const cam = cams[best];
        const idx = ((bestV | 0) * cam.w + (bestU | 0)) * 4;
        const gain = 1.35;
        const r = SRGB_TO_LINEAR[cam.data[idx]] * gain;
        const g = SRGB_TO_LINEAR[cam.data[idx + 1]] * gain;
        const b = SRGB_TO_LINEAR[cam.data[idx + 2]] * gain;
        colors[p * 3] = Math.min(1, r);
        colors[p * 3 + 1] = Math.min(1, g);
        colors[p * 3 + 2] = Math.min(1, b);
        covered++;
      }
      attr.needsUpdate = true;
      entry.fusionCoverage = covered / Math.max(1, n);
    }
  }

  _updateTrail(index) {
    const n = Math.min(index + 1, 4096);
    for (let i = 0; i < n; i++) {
      const ego = this.dataset.egoAt(i);
      this.trailPositions[i * 3] = ego.x;
      this.trailPositions[i * 3 + 1] = 0.12;
      this.trailPositions[i * 3 + 2] = -ego.y;
    }
    this.trailGeometry.setDrawRange(0, n);
    this.trailGeometry.attributes.position.needsUpdate = true;
    this.trailGeometry.computeBoundingSphere();
  }

  _updatePlanning(index) {
    const path = this.dataset.planningAt(index);
    const attribute = this.planLine.geometry.attributes.position;
    for (let i = 0; i < path.length && i < attribute.count; i++) {
      attribute.setXYZ(i, path[i][0], path[i][2] + 0.05, -path[i][1]);
    }
    this.planLine.geometry.setDrawRange(0, Math.min(path.length, attribute.count));
    attribute.needsUpdate = true;
    this.planLine.geometry.computeBoundingSphere();
  }

  _updateObjects(index) {
    const objects = this.dataset.objectsAt(index);
    const seen = new Set();
    for (const obj of objects) {
      seen.add(obj.id);
      let entry = this.objectCache.get(obj.id);
      if (!entry) {
        const geometry = new THREE.BoxGeometry(obj.lx, obj.lz, obj.ly);
        const edges = new THREE.EdgesGeometry(geometry);
        const color = OBJECT_COLORS[obj.type] || OBJECT_COLORS.default;
        const line = new THREE.LineSegments(edges, new THREE.LineBasicMaterial({ color }));
        geometry.dispose();
        const label = this._makeLabel(obj);
        this.objectsGroup.add(line, label);
        entry = { line, label };
        this.objectCache.set(obj.id, entry);
      }
      entry.line.position.set(obj.cx, obj.cz, -obj.cy);
      entry.line.rotation.y = obj.yaw;
      entry.label.position.set(obj.cx, obj.cz + obj.lz / 2 + 0.9, -obj.cy);
      entry.line.visible = this.objectsGroup.visible;
      entry.label.visible = this.objectsGroup.visible;
    }
    for (const [id, entry] of this.objectCache) {
      if (!seen.has(id)) {
        entry.line.visible = false;
        entry.label.visible = false;
      }
    }
  }

  _makeLabel(obj) {
    const canvas = document.createElement('canvas');
    canvas.width = 192;
    canvas.height = 56;
    const ctx = canvas.getContext('2d');
    ctx.fillStyle = 'rgba(10, 16, 24, 0.82)';
    ctx.strokeStyle = 'rgba(120, 160, 200, 0.55)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.roundRect(2, 2, 188, 52, 10);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#dbe7f5';
    ctx.font = '20px system-ui, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(`#${obj.id} ${obj.type}`, 96, 28);
    const texture = new THREE.CanvasTexture(canvas);
    texture.colorSpace = THREE.SRGBColorSpace;
    const sprite = new THREE.Sprite(new THREE.SpriteMaterial({
      map: texture, transparent: true, depthTest: false,
    }));
    sprite.scale.set(3.4, 1.0, 1);
    return sprite;
  }

  visiblePoints() {
    let total = 0;
    for (const { points, lastCount } of this.lidars.values()) {
      if (points.visible) total += lastCount || 0;
    }
    return total;
  }

  resize() {
    this.camera.aspect = window.innerWidth / window.innerHeight;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(window.innerWidth, window.innerHeight, false);
  }

  frameEgo() {
    const ego = this.dataset.egoAt(this._lastFrame || 0);
    return new THREE.Vector3(ego.x, 0, -ego.y);
  }

  focusEgo() {
    const target = this.frameEgo();
    this.controls.target.copy(target);
    this._lastTarget.copy(target);
    this.camera.position.set(target.x - 14, 12, target.z + 18);
    this.controls.update();
  }

  _animate() {
    const loop = (now) => {
      requestAnimationFrame(loop);
      this._fpsAcc += 1;
      if (!this._fpsTick) this._fpsTick = now;
      if (now - this._fpsTick > 500) {
        const fps = (this._fpsAcc * 1000) / (now - this._fpsTick);
        this.onFps && this.onFps(fps);
        this._fpsAcc = 0;
        this._fpsTick = now;
      }
      this.controls.update();
      this.renderer.render(this.scene, this.camera);
    };
    requestAnimationFrame(loop);
  }
}
