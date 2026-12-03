// 极简 PCD 解析：仅支持 binary，FIELDS 含 x/y/z，可选 intensity。
export function parsePCD(buffer) {
  const bytes = new Uint8Array(buffer);
  const probe = new TextDecoder('ascii').decode(bytes.subarray(0, Math.min(bytes.length, 8192)));
  const dataIdx = probe.search(/^DATA\s+\w+/m);
  if (dataIdx < 0) throw new Error('PCD 缺少 DATA 段');
  const headerEnd = probe.indexOf('\n', dataIdx);
  if (headerEnd < 0) throw new Error('PCD 头部不完整');
  const header = probe.slice(0, headerEnd);
  if (!/DATA\s+binary/i.test(header)) throw new Error('仅支持 binary PCD');

  const line = (key) => {
    const m = header.match(new RegExp('^' + key + '\\s+(.+)$', 'm'));
    return m ? m[1].trim().split(/\s+/) : null;
  };
  const fields = line('FIELDS');
  const sizes = (line('SIZE') || []).map(Number);
  const types = line('TYPE');
  const counts = (line('COUNT') || []).map(Number);
  const points = Number((line('POINTS') || ['0'])[0]);

  if (!fields || !sizes.length || !types) throw new Error('PCD 头部字段不完整');
  const offsets = [];
  let pointStep = 0;
  fields.forEach((_, i) => {
    offsets.push(pointStep);
    pointStep += (sizes[i] || 4) * (counts[i] || 1);
  });

  const xi = fields.indexOf('x');
  const yi = fields.indexOf('y');
  const zi = fields.indexOf('z');
  const ii = fields.indexOf('intensity');
  if (xi < 0 || yi < 0 || zi < 0) throw new Error('PCD 缺少 x/y/z 字段');
  for (const idx of [xi, yi, zi, ii]) {
    if (idx >= 0 && (sizes[idx] !== 4 || types[idx] !== 'F')) {
      throw new Error('当前仅支持 float32 的 x/y/z/intensity');
    }
  }

  const start = headerEnd + 1;
  const available = Math.floor((bytes.length - start) / pointStep);
  const n = Math.min(points || available, available);
  const view = new DataView(buffer, start);
  const positions = new Float32Array(n * 3);
  const intensity = new Float32Array(n);

  for (let p = 0; p < n; p++) {
    const base = p * pointStep;
    positions[p * 3] = view.getFloat32(base + offsets[xi], true);
    positions[p * 3 + 1] = view.getFloat32(base + offsets[yi], true);
    positions[p * 3 + 2] = view.getFloat32(base + offsets[zi], true);
    intensity[p] = ii >= 0 ? view.getFloat32(base + offsets[ii], true) : 128;
  }
  return { positions, intensity, count: n, pointStep };
}
