// 数据集访问层：只认 manifest/index 约定，后续可替换为 ROS 桥的 WebSocket 数据源。
export class DatasetSource {
  constructor(root = './dataset/') {
    this.root = root;
    this.manifest = null;
    this.frames = [];
    this.ego = [];
    this.objects = [];
    this.planning = [];
    this._cache = new Map();
    this._cacheLimit = 80;
  }

  async load() {
    this.manifest = await this._json('manifest.json');
    this.version = this.manifest.generated_at || this.manifest.version || 1;
    const files = this.manifest.files;
    [this.frames, this.ego, this.objects, this.planning] = await Promise.all([
      this._json(files.index),
      this._json(files.ego),
      this._json(files.objects),
      this._json(files.planning),
    ]);
    return this.manifest;
  }

  get frameCount() {
    return this.frames.length;
  }

  get frameRate() {
    return this.manifest.frame_rate_hz || 10;
  }

  get frameDuration() {
    return 1 / this.frameRate;
  }

  get startStamp() {
    return this.manifest.start_stamp;
  }

  frame(i) {
    return this.frames[Math.max(0, Math.min(i, this.frames.length - 1))];
  }

  egoAt(i) {
    return this.ego[Math.max(0, Math.min(i, this.ego.length - 1))];
  }

  objectsAt(i) {
    const entry = this.objects[Math.max(0, Math.min(i, this.objects.length - 1))];
    return entry ? entry.objects : [];
  }

  planningAt(i) {
    const entry = this.planning[Math.max(0, Math.min(i, this.planning.length - 1))];
    return entry ? entry.path : [];
  }

  sensors(type) {
    return (this.manifest.sensors || []).filter((s) => s.type === type);
  }

  async pointcloud(sensor, index) {
    const meta = this.frame(index).pointclouds[sensor];
    if (!meta) return null;
    return this._cached(meta.file, async () => {
      const res = await fetch(this._url(meta.file), { cache: 'force-cache' });
      if (!res.ok) throw new Error(`点云加载失败 ${meta.file}`);
      return res.arrayBuffer();
    });
  }

  async image(cam, index) {
    const file = this.frame(index).images[cam];
    if (!file) return null;
    return this._cached(file, async () => {
      const url = this._url(file);
      return new Promise((resolve, reject) => {
        const img = new Image();
        img.onload = () => resolve(img);
        img.onerror = () => reject(new Error(`图像加载失败 ${file}`));
        img.src = url;
      });
    });
  }

  // 供点云-图像融合采样：把图像解码为 RGBA 像素，按文件做小容量 LRU。
  async pixels(cam, index) {
    const file = this.frame(index).images[cam];
    if (!file) return null;
    if (!this._pixelCache) this._pixelCache = new Map();
    const cached = this._pixelCache.get(file);
    if (cached) {
      this._pixelCache.delete(file);
      this._pixelCache.set(file, cached);
      return cached;
    }
    const img = await this.image(cam, index);
    const canvas = document.createElement('canvas');
    canvas.width = img.width;
    canvas.height = img.height;
    const ctx = canvas.getContext('2d', { willReadFrequently: true });
    ctx.drawImage(img, 0, 0);
    const data = ctx.getImageData(0, 0, img.width, img.height).data;
    const pixels = { data, width: img.width, height: img.height };
    this._pixelCache.set(file, pixels);
    if (this._pixelCache.size > 12) {
      this._pixelCache.delete(this._pixelCache.keys().next().value);
    }
    return pixels;
  }

  _url(path) {
    return `${this.root}${path}?v=${this.version}`;
  }

  async _json(path) {
    const res = await fetch(this._url(path));
    if (!res.ok) throw new Error(`加载失败 ${path} (${res.status})`);
    return res.json();
  }

  async _cached(key, loader) {
    if (this._cache.has(key)) {
      const value = this._cache.get(key);
      this._cache.delete(key);
      this._cache.set(key, value);
      return value;
    }
    const value = await loader();
    this._cache.set(key, value);
    if (this._cache.size > this._cacheLimit) {
      this._cache.delete(this._cache.keys().next().value);
    }
    return value;
  }
}
