import { DatasetSource } from './dataset.js';
import { SpatialView } from './scene.js';

const $ = (id) => document.getElementById(id);
const statusEl = $('status');

function setStatus(text, isError = false) {
  statusEl.textContent = text;
  statusEl.classList.toggle('error', isError);
  statusEl.classList.remove('hidden');
  if (statusEl._timer) clearTimeout(statusEl._timer);
  statusEl._timer = setTimeout(() => statusEl.classList.add('hidden'), 4000);
}

async function main() {
  const dataset = new DatasetSource('./dataset/');
  let manifest;
  try {
    manifest = await dataset.load();
  } catch (err) {
    setStatus(`数据集加载失败：${err.message}`, true);
    console.error(err);
    return;
  }

  const view = new SpatialView($('view'), dataset);
  view.buildLayers();
  view.focusEgo();

  const frameCount = dataset.frameCount;
  const fps = dataset.frameRate;
  $('dataset-meta').textContent =
    `${manifest.dataset} · ${frameCount} 帧 · ${(frameCount / fps).toFixed(2)} s · ` +
    `${manifest.sensors.filter((s) => s.type === 'lidar').length} 激光 / ` +
    `${manifest.sensors.filter((s) => s.type === 'camera').length} 相机`;
  $('scrub').max = String(frameCount - 1);

  buildLayerList(dataset, view);

  const state = { index: -1, playing: false, rate: 1, acc: 0, last: performance.now() };

  async function setIndex(index) {
    const target = Math.max(0, Math.min(index, frameCount - 1));
    if (target === state.index) return;
    const isSeek = state.index >= 0 && Math.abs(target - state.index) > 1;
    state.index = target;
    $('scrub').value = String(target);
    const ego = dataset.egoAt(target);
    $('stat-frame').textContent = `${target + 1} / ${frameCount}`;
    $('stat-stamp').textContent = (dataset.startStamp + target * dataset.frameDuration).toFixed(3);
    $('time-label').textContent =
      `${(target * dataset.frameDuration).toFixed(2)} s  /  ${(frameCount / fps).toFixed(2)} s`;
    if (isSeek) $('stat-points').textContent = '…';
    await view.setFrame(target);
    $('stat-points').textContent = view.visiblePoints().toLocaleString();
  }

  $('btn-play').addEventListener('click', () => {
    state.playing = !state.playing;
    state.last = performance.now();
    state.acc = 0;
    $('btn-play').textContent = state.playing ? '❚❚' : '▶';
    setStatus(state.playing ? '回放中' : '已暂停');
  });

  $('btn-prev').addEventListener('click', () => setIndex(state.index - 1));
  $('btn-next').addEventListener('click', () => setIndex(state.index + 1));
  $('rate').addEventListener('change', (e) => { state.rate = Number(e.target.value); });
  $('scrub').addEventListener('input', (e) => {
    state.acc = 0;
    setIndex(Number(e.target.value));
  });

  $('color-mode').addEventListener('change', (e) => view.setColorMode(e.target.value));
  $('image-opacity').addEventListener('input', (e) => view.setImageOpacity(Number(e.target.value)));
  $('point-size').addEventListener('input', (e) => view.setPointSize(Number(e.target.value)));
  $('follow').addEventListener('change', (e) => { view.followEgo = e.target.checked; });

  view.onFps = (value) => { $('stat-fps').textContent = `${value.toFixed(0)} fps`; };

  window.addEventListener('keydown', (event) => {
    if (event.code === 'Space') {
      event.preventDefault();
      $('btn-play').click();
    } else if (event.code === 'ArrowLeft') {
      setIndex(state.index - 1);
    } else if (event.code === 'ArrowRight') {
      setIndex(state.index + 1);
    }
  });

  await setIndex(0);
  setStatus('已加载：拖动时间轴或按空格播放');

  const tick = (now) => {
    requestAnimationFrame(tick);
    const dt = Math.min((now - state.last) / 1000, 0.5);
    state.last = now;
    if (!state.playing) return;
    state.acc += dt * state.rate;
    const step = 1 / fps;
    while (state.acc >= step) {
      state.acc -= step;
      const next = state.index + 1 >= frameCount ? 0 : state.index + 1;
      setIndex(next);
    }
  };
  requestAnimationFrame(tick);
}

function buildLayerList(dataset, view) {
  const list = $('layer-list');
  const items = [];
  for (const sensor of dataset.sensors('lidar')) {
    const meta = dataset.frame(0).pointclouds[sensor.name];
    items.push({
      id: `lidar:${sensor.name}`,
      label: `激光 ${sensor.name}`,
      color: sensor.color,
      caption: meta ? `${meta.points}` : '',
      on: true,
    });
  }
  for (const cam of dataset.sensors('camera')) {
    items.push({ id: `cam:${cam.name}`, label: `相机 ${cam.name}`, color: '#9fb3c8', caption: `${cam.fov_deg}°`, on: false });
  }
  items.push(
    { id: 'ego-trail', label: '自车轨迹', color: '#ffffff', caption: 'history', on: true },
    { id: 'ego-box', label: '自车模型', color: '#3fb6ff', caption: '4.6 m', on: true },
    { id: 'planning', label: '参考轨迹', color: '#36e0c0', caption: 'planning', on: true },
    { id: 'objects', label: '感知目标', color: '#ff9f43', caption: 'boxes', on: true },
    { id: 'grid', label: '地面网格', color: '#3a4657', caption: '1 m', on: true }
  );

  for (const item of items) {
    const row = document.createElement('label');
    row.className = item.on ? 'layer active' : 'layer';
    row.innerHTML = `
      <input type="checkbox" ${item.on ? 'checked' : ''} />
      <span class="swatch" style="background:${item.color}"></span>
      <span class="name">${item.label}</span>
      <span class="count">${item.caption || ''}</span>`;
    row.querySelector('input').addEventListener('change', (event) => {
      row.classList.toggle('active', event.target.checked);
      view.setLayerVisible(item.id, event.target.checked);
    });
    view.setLayerVisible(item.id, item.on);
    list.appendChild(row);
  }
}

main().catch((err) => {
  console.error(err);
  setStatus(`初始化失败：${err.message}`, true);
});
