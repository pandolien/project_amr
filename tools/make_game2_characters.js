// game2 캐릭터 모델을 만든다 (간결한 로우폴리, 한 덩어리 정적 모델). 암살자(근접), 창병(중거리).
//   node tools/make_game2_characters.js [출력 폴더]   (기본: Data/Object/game2/chars)
// 좌표는 엔진 좌표(Z-up, m), 발이 z=0, 앞이 +Y. GLB 에는 three.js 좌표(x, z, -y)로 적는다 (make_game2_map.js 와 같은 방식).
// 키 약 1.75 m (game 브랜치 사람 모델과 같은 키). 걷기 동작(마디 인형)은 다음 단계.
'use strict';
const fs = require('fs');
const path = require('path');
const outDir = process.argv[2] || path.join(__dirname, '..', 'Data', 'Object', 'game2', 'chars');
fs.mkdirSync(outDir, { recursive: true });
// ---------------------------------------------------------------- 도형 (make_factory_map.js 와 같다)
const lin = (c) => { const f = (v) => { v /= 255; return v <= 0.04045 ? v / 12.92 : Math.pow((v + 0.055) / 1.055, 2.4); }; return [f((c >> 16) & 255), f((c >> 8) & 255), f(c & 255)]; };
function Mesh() { this.p = []; this.n = []; this.c = []; }
Mesh.prototype.tri = function (a, b, c, col) {
  const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
  let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
  const l = Math.hypot(n[0], n[1], n[2]) || 1; n = n.map((x) => x / l);
  const rgb = lin(col);
  [a, b, c].forEach((q) => { this.p.push(q[0], q[2], -q[1]); this.n.push(n[0], n[2], -n[1]); this.c.push(rgb[0], rgb[1], rgb[2]); });   // 엔진(x,y,z) -> three(x,z,-y)
};
Mesh.prototype.quad = function (a, b, c, d, col) { this.tri(a, b, c, col); this.tri(a, c, d, col); };
Mesh.prototype.box = function (x0, y0, z0, x1, y1, z1, col) {
  if (x1 < x0) { const t = x0; x0 = x1; x1 = t; } if (y1 < y0) { const t = y0; y0 = y1; y1 = t; } if (z1 < z0) { const t = z0; z0 = z1; z1 = t; }
  this.quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1], col);
  this.quad([x0, y0, z1], [x0, y1, z1], [x0, y1, z0], [x0, y0, z0], col);
  this.quad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1], col);
  this.quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1], col);
  this.quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], col);
  this.quad([x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0], col);
};
Mesh.prototype.flat = function (x0, y0, x1, y1, z, col) { this.quad([x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z], col); };   // 위를 보는 면
Mesh.prototype.cyl = function (cx, cy, r, z0, z1, col, n) {   // 세운 원기둥
  n = n || 10;
  for (let i = 0; i < n; i++) {
    const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
    const p = (a, z) => [cx + r * Math.cos(a), cy + r * Math.sin(a), z];
    this.quad(p(a0, z0), p(a1, z0), p(a1, z1), p(a0, z1), col);
    this.tri([cx, cy, z1], p(a0, z1), p(a1, z1), col);
  }
};
Mesh.prototype.cone = function (cx, cy, r, z0, z1, col, n) {
  n = n || 10;
  for (let i = 0; i < n; i++) {
    const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
    this.tri([cx + r * Math.cos(a0), cy + r * Math.sin(a0), z0], [cx + r * Math.cos(a1), cy + r * Math.sin(a1), z0], [cx, cy, z1], col);
  }
};
Mesh.prototype.ball = function (cx, cy, cz, r, col) {
  const W = 8, H = 6, pt = (i, j) => { const th = Math.PI * j / H, ph = 2 * Math.PI * i / W; return [cx + r * Math.sin(th) * Math.cos(ph), cy + r * Math.sin(th) * Math.sin(ph), cz + r * Math.cos(th)]; };
  for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) { const a = pt(i, j), b = pt(i + 1, j), c = pt(i + 1, j + 1), d = pt(i, j + 1); if (j > 0) this.tri(a, b, d, col); if (j < H - 1) this.tri(b, c, d, col); }
};
Mesh.prototype.stairs = function (x0, y0, x1, y1, zA, zB, alongY, col, col2) {   // 층계 모양 (바닥 zA 에서 위로 zB 까지, 밑은 꽉 찬 덩어리)
  const N = 16;
  for (let i = 0; i < N; i++) {
    const t0 = i / N, t1 = (i + 1) / N, tm = (i + 0.5) / N;
    const top = zA + (zB - zA) * tm;
    const lo = Math.min(zA, zB) - 0.02;
    if (alongY) { const ya = y0 + (y1 - y0) * t0, yb = y0 + (y1 - y0) * t1; this.box(x0, ya, lo, x1, yb, top, i % 2 ? col : col2); }
    else { const xa = x0 + (x1 - x0) * t0, xb = x0 + (x1 - x0) * t1; this.box(xa, y0, lo, xb, y1, top, i % 2 ? col : col2); }
  }
};

function writeGlb(file, nodeMap) {
  const names = Object.keys(nodeMap).filter((k) => nodeMap[k].p.length > 0);
  const bins = [], views = [], accs = [], gnodes = [], meshes = [];
  let off = 0;
  const mm = (a) => { const mn = [1e9, 1e9, 1e9], mx = [-1e9, -1e9, -1e9]; for (let i = 0; i < a.length; i += 3) for (let d = 0; d < 3; d++) { mn[d] = Math.min(mn[d], a[i + d]); mx[d] = Math.max(mx[d], a[i + d]); } return { mn, mx }; };
  names.forEach((name, idx) => {
    const m = nodeMap[name], cnt = m.p.length / 3, base = accs.length;
    [m.p, m.n, m.c].forEach((arr, k) => {
      const buf = Buffer.from(new Float32Array(arr).buffer);
      views.push({ buffer: 0, byteOffset: off, byteLength: buf.length, target: 34962, byteStride: 12 });
      const r = mm(arr);
      accs.push({ bufferView: views.length - 1, componentType: 5126, count: cnt, type: 'VEC3', max: r.mx, min: r.mn });
      bins.push(buf); off += buf.length;
    });
    meshes.push({ name, primitives: [{ mode: 4, attributes: { POSITION: base, NORMAL: base + 1, COLOR_0: base + 2 }, material: 0 }] });
    gnodes.push({ name, mesh: idx });
  });
  const json = { asset: { version: '2.0', generator: 'make_game2_map.js' }, scene: 0, scenes: [{ nodes: gnodes.map((_, i) => i) }], nodes: gnodes, meshes, accessors: accs, bufferViews: views, buffers: [{ byteLength: off }], materials: [{ pbrMetallicRoughness: { metallicFactor: 0, roughnessFactor: 0.95 }, doubleSided: true }] };
  let js = Buffer.from(JSON.stringify(json)); while (js.length % 4) js = Buffer.concat([js, Buffer.from(' ')]);
  const bin = Buffer.concat(bins);
  const head = Buffer.alloc(12); head.write('glTF', 0); head.writeUInt32LE(2, 4); head.writeUInt32LE(12 + 8 + js.length + 8 + bin.length, 8);
  const c1 = Buffer.alloc(8); c1.writeUInt32LE(js.length, 0); c1.write('JSON', 4);
  const c2 = Buffer.alloc(8); c2.writeUInt32LE(bin.length, 0); c2.write('BIN\0', 4);
  fs.writeFileSync(file, Buffer.concat([head, c1, js, c2, bin]));
  return names;
}

// 몸을 기울인 원뿔대 (z0 에서 반지름 r0, z1 에서 r1, 가운데 (cx, cy))
Mesh.prototype.frustum = function (cx, cy, r0, r1, z0, z1, col, n, sy) {
  n = n || 10; sy = sy || 1;
  for (let i = 0; i < n; i++) {
    const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
    const p = (a, r, z) => [cx + r * Math.cos(a), cy + r * sy * Math.sin(a), z];
    this.quad(p(a0, r0, z0), p(a1, r0, z0), p(a1, r1, z1), p(a0, r1, z1), col);
    this.tri([cx, cy, z1], p(a0, r1, z1), p(a1, r1, z1), col);
    this.tri([cx, cy, z0], p(a1, r0, z0), p(a0, r0, z0), col);
  }
};
// 두 점 사이 막대 (팔, 다리)
Mesh.prototype.limb = function (a, b, r, col, n) {
  n = n || 8;
  const d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], L = Math.hypot(d[0], d[1], d[2]);
  const w = d.map((v) => v / L), t = Math.abs(w[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  let u = [w[1] * t[2] - w[2] * t[1], w[2] * t[0] - w[0] * t[2], w[0] * t[1] - w[1] * t[0]]; const ul = Math.hypot(...u); u = u.map((v) => v / ul);
  const v2 = [w[1] * u[2] - w[2] * u[1], w[2] * u[0] - w[0] * u[2], w[0] * u[1] - w[1] * u[0]];
  const P = (o, ang) => [0, 1, 2].map((k) => o[k] + r * (Math.cos(ang) * u[k] + Math.sin(ang) * v2[k]));
  for (let i = 0; i < n; i++) { const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n; this.quad(P(a, a0), P(a, a1), P(b, a1), P(b, a0), col); }
  this.ball(b[0], b[1], b[2], r, col);
};

// ---------------------------------------------------------------- 암살자
// 검은 두건과 망토, 붉은 목도리, 얼굴 가리개, 양손에 단검. 몸이 가늘고 날렵하게 (HP 가 낮은 근접 캐릭터)
function assassin() {
  const m = new Mesh();
  const CLOTH = 0x2a2c35, CLOTH2 = 0x3b3350, LEATHER = 0x5a3a28, SKIN = 0xc99a78, STEEL = 0xd5d9e0, SCARF = 0x8e1b1b, BELT = 0x3a2618, EYE = 0xf2c94c;
  // 다리 (살짝 벌린 자세), 장화
  m.limb([0.11, 0, 0.92], [0.13, 0.02, 0.5], 0.075, CLOTH); m.limb([0.13, 0.02, 0.5], [0.13, 0.0, 0.1], 0.065, CLOTH);
  m.limb([-0.11, 0, 0.92], [-0.13, -0.02, 0.5], 0.075, CLOTH); m.limb([-0.13, -0.02, 0.5], [-0.13, 0.0, 0.1], 0.065, CLOTH);
  m.box(0.075, -0.07, 0, 0.185, 0.13, 0.26, LEATHER); m.box(-0.185, -0.07, 0, -0.075, 0.13, 0.26, LEATHER);
  // 몸통 (위로 갈수록 넓은 상체), 허리띠와 주머니
  m.frustum(0, 0, 0.16, 0.21, 0.88, 1.42, CLOTH2, 10, 0.65);
  m.frustum(0, 0, 0.175, 0.175, 0.92, 0.99, BELT, 10, 0.7);
  m.box(0.1, 0.08, 0.86, 0.18, 0.15, 0.97, LEATHER); m.box(-0.18, 0.08, 0.86, -0.1, 0.15, 0.97, LEATHER);
  m.box(-0.03, 0.1, 0.9, 0.03, 0.14, 1.0, STEEL);   // 허리띠 버클
  // 망토 (뒤로 늘어진 천): 어깨에서 무릎까지
  m.quad([-0.24, -0.12, 1.42], [0.24, -0.12, 1.42], [0.34, -0.3, 0.45], [-0.34, -0.3, 0.45], CLOTH);
  m.quad([-0.24, -0.12, 1.42], [-0.34, -0.3, 0.45], [-0.3, 0.02, 0.6], [-0.22, 0.02, 1.38], CLOTH);
  m.quad([0.24, -0.12, 1.42], [0.22, 0.02, 1.38], [0.3, 0.02, 0.6], [0.34, -0.3, 0.45], CLOTH);
  // 목도리 (목에 감고 뒤로 휘날림)
  m.frustum(0, 0, 0.12, 0.1, 1.38, 1.5, SCARF, 10, 0.9);
  m.quad([-0.05, -0.1, 1.46], [0.05, -0.1, 1.46], [0.12, -0.42, 1.18], [0.02, -0.44, 1.2], SCARF);
  // 팔: 앞으로 단검을 쥔 자세
  m.limb([0.23, 0, 1.38], [0.3, 0.1, 1.12], 0.06, CLOTH2); m.limb([0.3, 0.1, 1.12], [0.28, 0.3, 1.02], 0.055, CLOTH);
  m.limb([-0.23, 0, 1.38], [-0.3, 0.06, 1.12], 0.06, CLOTH2); m.limb([-0.3, 0.06, 1.12], [-0.26, 0.26, 1.06], 0.055, CLOTH);
  m.frustum(0.28, 0.26, 0.06, 0.065, 1.0, 1.08, LEATHER, 8); m.frustum(-0.26, 0.22, 0.06, 0.065, 1.03, 1.11, LEATHER, 8);   // 팔목 보호대
  m.ball(0.28, 0.32, 1.01, 0.05, LEATHER); m.ball(-0.26, 0.28, 1.05, 0.05, LEATHER);   // 장갑 낀 손
  // 단검 두 자루 (오른손은 앞으로, 왼손은 거꾸로 쥠)
  m.box(0.265, 0.3, 1.04, 0.295, 0.34, 1.07, LEATHER); m.box(0.25, 0.32, 1.07, 0.31, 0.34, 1.085, STEEL);
  m.quad([0.262, 0.33, 1.085], [0.298, 0.33, 1.085], [0.282, 0.37, 1.3], [0.278, 0.37, 1.3], STEEL); m.quad([0.298, 0.33, 1.085], [0.262, 0.33, 1.085], [0.278, 0.37, 1.3], [0.282, 0.37, 1.3], STEEL);
  m.box(-0.275, 0.26, 1.02, -0.245, 0.3, 1.05, LEATHER); m.box(-0.29, 0.27, 1.005, -0.23, 0.29, 1.02, STEEL);
  m.quad([-0.278, 0.28, 1.005], [-0.242, 0.28, 1.005], [-0.258, 0.3, 0.8], [-0.262, 0.3, 0.8], STEEL); m.quad([-0.242, 0.28, 1.005], [-0.278, 0.28, 1.005], [-0.262, 0.3, 0.8], [-0.258, 0.3, 0.8], STEEL);
  // 머리: 얼굴, 가리개, 둥근 두건 (얼굴만 앞으로 드러난다)
  m.ball(0, 0.035, 1.6, 0.1, SKIN);
  m.frustum(0, 0.05, 0.105, 0.1, 1.5, 1.59, CLOTH, 10, 0.95);             // 코와 입을 가린 천
  m.box(-0.06, 0.122, 1.615, -0.02, 0.135, 1.635, EYE); m.box(0.02, 0.122, 1.615, 0.06, 0.135, 1.635, EYE);   // 그늘 속에서 빛나는 눈
  m.ball(0, -0.04, 1.63, 0.145, CLOTH);                                    // 두건 (뒤로 둥글게)
  m.quad([-0.12, -0.1, 1.6], [0.12, -0.1, 1.6], [0.16, -0.2, 1.38], [-0.16, -0.2, 1.38], CLOTH);   // 두건 자락이 등으로 늘어짐
  // 등 뒤 투척 단검 셋
  for (let k = -1; k <= 1; k++) m.box(0.06 * k - 0.012, -0.2, 1.05 + 0.02 * k, 0.06 * k + 0.012, -0.18, 1.32 + 0.02 * k, STEEL);
  return m;
}
// ---------------------------------------------------------------- 창병 (중거리)
// 사슬 갑옷 위에 푸른 겉옷, 둥근 쇠 투구, 왼팔에 작은 원형 방패, 두 손으로 긴 창(약 2.6 m)을 앞으로 겨눈 자세. 암살자보다 굵고 단단한 몸
function spearman() {
  const m = new Mesh();
  const MAIL = 0x7d838c, TABARD = 0x24508f, TRIM = 0xd4a93a, LEATHER = 0x5a3a28, SKIN = 0xc99a78, STEEL = 0xc8ccd4, WOOD = 0x8a6238, BELT = 0x3a2618, SHIELD = 0x8f2a2a;
  // 다리: 앞뒤로 벌려 버틴 자세, 장화와 정강이 보호대
  m.limb([0.12, 0.02, 0.92], [0.14, 0.16, 0.5], 0.085, MAIL); m.limb([0.14, 0.16, 0.5], [0.14, 0.2, 0.1], 0.075, MAIL);
  m.limb([-0.12, -0.02, 0.92], [-0.14, -0.16, 0.5], 0.085, MAIL); m.limb([-0.14, -0.16, 0.5], [-0.14, -0.22, 0.1], 0.075, MAIL);
  m.box(0.08, 0.1, 0, 0.2, 0.32, 0.24, LEATHER); m.box(-0.2, -0.3, 0, -0.08, -0.08, 0.24, LEATHER);
  m.box(0.09, 0.2, 0.22, 0.19, 0.25, 0.5, STEEL); m.box(-0.19, -0.14, 0.22, -0.09, -0.09, 0.5, STEEL);
  // 몸통: 사슬 갑옷 + 겉옷(앞뒤 천이 무릎까지) + 금색 테두리 + 허리띠
  m.frustum(0, 0, 0.2, 0.25, 0.88, 1.44, MAIL, 10, 0.7);
  m.quad([-0.17, 0.15, 1.4], [0.17, 0.15, 1.4], [0.19, 0.17, 0.55], [-0.19, 0.17, 0.55], TABARD);
  m.quad([0.17, -0.15, 1.4], [-0.17, -0.15, 1.4], [-0.19, -0.17, 0.55], [0.19, -0.17, 0.55], TABARD);
  m.quad([-0.19, 0.172, 0.6], [0.19, 0.172, 0.6], [0.19, 0.172, 0.55], [-0.19, 0.172, 0.55], TRIM);
  m.quad([-0.03, 0.173, 1.3], [0.03, 0.173, 1.3], [0.03, 0.173, 0.9], [-0.03, 0.173, 0.9], TRIM);   // 가슴의 금색 띠
  m.frustum(0, 0, 0.215, 0.215, 0.92, 1.0, BELT, 10, 0.75);
  // 어깨 보호대
  m.ball(0.27, 0, 1.4, 0.1, STEEL); m.ball(-0.27, 0, 1.4, 0.1, STEEL);
  // 팔: 두 손으로 창을 오른쪽 허리 높이에서 앞으로
  m.limb([0.27, 0, 1.38], [0.3, 0.08, 1.12], 0.07, MAIL); m.limb([0.3, 0.08, 1.12], [0.2, 0.05, 1.08], 0.06, MAIL);
  m.limb([-0.27, 0, 1.38], [-0.24, 0.18, 1.18], 0.07, MAIL); m.limb([-0.24, 0.18, 1.18], [0.08, 0.38, 1.16], 0.06, MAIL);
  m.ball(0.2, 0.05, 1.08, 0.055, LEATHER); m.ball(0.08, 0.38, 1.16, 0.055, LEATHER);
  // 창: 뒤(-0.6 m)에서 앞(+2.0 m)까지, 끝에 넓은 창날
  const A = [0.22, -0.55, 1.04], B = [0.06, 1.95, 1.2];
  m.limb(A, B, 0.025, WOOD, 6);
  m.quad([0.06 - 0.05, 1.95, 1.2], [0.06 + 0.05, 1.95, 1.2], [0.05, 2.3, 1.22], [0.05, 2.3, 1.22], STEEL);
  m.quad([0.06 + 0.05, 1.95, 1.2], [0.06 - 0.05, 1.95, 1.2], [0.05, 2.3, 1.22], [0.05, 2.3, 1.22], STEEL);
  m.quad([0.06, 1.95, 1.2 - 0.04], [0.06, 1.95, 1.2 + 0.04], [0.05, 2.3, 1.22], [0.05, 2.3, 1.22], STEEL);
  m.frustum(0.06, 1.93, 0.035, 0.035, 1.18, 1.22, TRIM, 6);   // 날 밑 금속 고리
  m.quad([0.06, 1.88, 1.22], [0.06, 1.9, 1.22], [0.07, 1.86, 1.08], [0.07, 1.82, 1.1], 0xa82020);   // 붉은 술
  // 작은 원형 방패 (왼팔 바깥)
  { const cx = -0.4, cy = 0.1, cz = 1.15, R = 0.26, n = 14;
    for (let i = 0; i < n; i++) { const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
      m.tri([cx - 0.04, cy, cz], [cx, cy + R * Math.cos(a0), cz + R * Math.sin(a0)], [cx, cy + R * Math.cos(a1), cz + R * Math.sin(a1)], SHIELD);
      m.tri([cx, cy + R * Math.cos(a0), cz + R * Math.sin(a0)], [cx + 0.01, cy + R * Math.cos(a1), cz + R * Math.sin(a1)], [cx + 0.01, cy + R * Math.cos(a0), cz + R * Math.sin(a0)], TRIM); }
    m.ball(cx - 0.04, cy, cz, 0.05, STEEL); }
  // 머리: 얼굴 + 둥근 쇠 투구(챙이 있는 케틀 투구) + 턱 끈
  m.ball(0, 0.03, 1.6, 0.1, SKIN);
  m.box(-0.05, 0.12, 1.61, -0.02, 0.13, 1.63, 0x222222); m.box(0.02, 0.12, 1.61, 0.05, 0.13, 1.63, 0x222222);
  m.ball(0, 0.0, 1.66, 0.12, STEEL);
  m.frustum(0, 0.0, 0.2, 0.2, 1.63, 1.65, STEEL, 14);   // 투구 챙
  m.frustum(0, 0.0, 0.215, 0.215, 1.635, 1.645, TRIM, 14);
  m.frustum(0, 0.02, 0.105, 0.1, 1.42, 1.5, MAIL, 10);   // 목을 덮는 사슬
  return m;
}
// ---------------------------------------------------------------- 궁수 (원거리): 연발 석궁 + 특대궁
// 가죽 조끼와 초록 망토, 챙 둥근 모자에 깃털. 오른손에 연발 석궁(평타), 등에 특대궁(약 2.4 m)과 화살통. 갑옷이 없어 가볍게
function archer() {
  const m = new Mesh();
  const TUNIC = 0x4f6b34, CLOAK = 0x2f4a26, LEATHER = 0x6b4628, DARK = 0x3a2618, SKIN = 0xc99a78, BOW = 0x7a5530, STRING = 0xe8e0c8, FEATHER = 0xd8d2c0, RED = 0xa82020, STEEL = 0xc8ccd4, PANTS = 0x5b5148;
  // 다리: 옆으로 서서 버틴 자세, 가죽 장화
  m.limb([0.1, 0.03, 0.9], [0.16, 0.12, 0.5], 0.07, PANTS); m.limb([0.16, 0.12, 0.5], [0.18, 0.14, 0.1], 0.065, PANTS);
  m.limb([-0.1, -0.03, 0.9], [-0.16, -0.12, 0.5], 0.07, PANTS); m.limb([-0.16, -0.12, 0.5], [-0.18, -0.16, 0.1], 0.065, PANTS);
  m.box(0.11, 0.06, 0, 0.25, 0.28, 0.36, LEATHER); m.box(-0.25, -0.26, 0, -0.11, -0.04, 0.36, LEATHER);
  // 몸통: 초록 옷 + 가죽 조끼 + 허리띠, 오른쪽 가슴을 가로지르는 화살통 끈
  m.frustum(0, 0, 0.17, 0.21, 0.86, 1.44, TUNIC, 10, 0.7);
  m.frustum(0, 0, 0.18, 0.215, 1.0, 1.38, LEATHER, 10, 0.72);
  m.frustum(0, 0, 0.2, 0.2, 0.92, 1.0, DARK, 10, 0.75);
  m.box(-0.03, 0.12, 0.93, 0.03, 0.16, 0.99, 0xd4a93a);   // 허리띠 버클
  m.limb([0.17, 0.12, 1.4], [-0.2, 0.13, 0.95], 0.02, DARK, 6);
  m.limb([0.17, -0.12, 1.4], [-0.2, -0.13, 0.95], 0.02, DARK, 6);
  // 짧은 초록 망토 (등 뒤, 허리 아래까지)
  m.quad([0.22, -0.14, 1.44], [-0.22, -0.14, 1.44], [-0.28, -0.26, 0.75], [0.28, -0.26, 0.75], CLOAK);
  m.quad([0.22, -0.14, 1.44], [0.28, -0.26, 0.75], [0.25, 0.0, 0.85], [0.22, 0.02, 1.42], CLOAK);
  m.quad([-0.22, -0.14, 1.44], [-0.22, 0.02, 1.42], [-0.25, 0.0, 0.85], [-0.28, -0.26, 0.75], CLOAK);
  m.frustum(0, 0, 0.2, 0.13, 1.38, 1.48, CLOAK, 10);   // 어깨 덮개
  // 등의 화살통 (오른쪽 어깨 너머로 깃이 보이게 비스듬히)
  { const q0 = [-0.12, -0.3, 0.95], q1 = [0.14, -0.28, 1.5];
    m.limb(q0, q1, 0.07, LEATHER, 8);
    m.limb([q0[0] + 0.01, q0[1], q0[2] + 0.1], [q0[0] + 0.03, q0[1], q0[2] + 0.13], 0.075, DARK, 8);
    for (let k = 0; k < 5; k++) { const ox = 0.035 * Math.cos(k * 1.3), oy = 0.035 * Math.sin(k * 1.3);
      const a = [q1[0] + ox, q1[1] + oy, q1[2]], b = [q1[0] + ox + 0.06, q1[1] + oy, q1[2] + 0.14];
      m.limb(a, b, 0.008, BOW, 4);
      m.quad([b[0] - 0.05, b[1], b[2] - 0.1], b, [b[0] + 0.01, b[1] + 0.02, b[2] + 0.02], [b[0] - 0.04, b[1] + 0.02, b[2] - 0.08], k % 2 ? FEATHER : RED); } }
  // 팔: 오른손은 연발 석궁을 앞으로 겨누고, 왼손은 편하게 내림
  const hand = [0.24, 0.4, 1.2];
  m.limb([0.2, 0, 1.4], [0.3, 0.14, 1.2], 0.06, TUNIC); m.limb([0.3, 0.14, 1.2], hand, 0.05, LEATHER);
  m.limb([-0.2, 0, 1.4], [-0.27, 0.04, 1.12], 0.06, TUNIC); m.limb([-0.27, 0.04, 1.12], [-0.26, 0.1, 0.86], 0.05, LEATHER);
  m.ball(hand[0], hand[1], hand[2], 0.05, LEATHER); m.ball(-0.26, 0.1, 0.86, 0.05, LEATHER);
  // 연발 석궁: 몸통(개머리) + 위에 얹은 화살 상자(탄창) + 작은 쇠 활 + 앞으로 당기는 손잡이
  { const x = 0.24, z = 1.24;
    m.box(x - 0.035, 0.22, z - 0.06, x + 0.035, 0.9, z, BOW);   // 몸통
    m.box(x - 0.03, 0.22, z - 0.16, x + 0.03, 0.34, z - 0.05, BOW);   // 개머리
    m.box(x - 0.045, 0.45, z, x + 0.045, 0.78, z + 0.12, DARK);   // 화살 상자
    m.box(x - 0.05, 0.44, z + 0.12, x + 0.05, 0.79, z + 0.135, STEEL);
    for (let k = 0; k < 3; k++) m.box(x - 0.006, 0.5 + 0.09 * k, z + 0.135, x + 0.006, 0.56 + 0.09 * k, z + 0.15, RED);   // 상자 위 볼트 깃
    m.limb([x, 0.62, z + 0.14], [x, 0.4, z + 0.26], 0.012, STEEL, 6);   // 연사 지렛대
    const tipL = [x - 0.3, 0.8, z - 0.02], tipR = [x + 0.3, 0.8, z - 0.02], mid = [x, 0.88, z - 0.02];
    m.limb(mid, [x - 0.15, 0.86, z - 0.02], 0.016, STEEL, 6); m.limb([x - 0.15, 0.86, z - 0.02], tipL, 0.013, STEEL, 6);
    m.limb(mid, [x + 0.15, 0.86, z - 0.02], 0.016, STEEL, 6); m.limb([x + 0.15, 0.86, z - 0.02], tipR, 0.013, STEEL, 6);
    m.limb(tipL, [x, 0.62, z + 0.01], 0.005, STRING, 4); m.limb(tipR, [x, 0.62, z + 0.01], 0.005, STRING, 4);
    m.limb([x, 0.62, z + 0.02], [x, 0.98, z + 0.02], 0.008, BOW, 4);   // 걸린 볼트
    m.cone(x, 0.98, 0.0001, z + 0.02, z + 0.02, STEEL, 3);
    m.quad([x - 0.012, 0.98, z + 0.02], [x + 0.012, 0.98, z + 0.02], [x, 1.03, z + 0.02], [x, 1.03, z + 0.02], STEEL);
    m.box(x - 0.012, 0.32, z - 0.1, x + 0.012, 0.36, z - 0.06, STEEL); }   // 방아쇠
  // 등에 멘 특대궁 (약 2.4 m, 비스듬히), 끝이 등 쪽으로 휘어짐, 시위는 몸 바깥쪽
  { const c = [0.02, -0.36, 1.12], ax = [Math.sin(0.45), 0, Math.cos(0.45)], H = 1.2, N = 12;
    const bp = (t) => [c[0] + ax[0] * H * t, c[1] - 0.18 * (1 - t * t), c[2] + ax[2] * H * t];
    for (let i = 0; i < N; i++) { const t0 = -1 + 2 * i / N, t1 = -1 + 2 * (i + 1) / N; m.limb(bp(t0), bp(t1), 0.03 - 0.012 * Math.abs((t0 + t1) / 2), BOW, 6); }
    m.limb([c[0] - ax[0] * 0.1, c[1] - 0.18, c[2] - ax[2] * 0.1], [c[0] + ax[0] * 0.1, c[1] - 0.18, c[2] + ax[2] * 0.1], 0.04, DARK, 6);   // 손잡이 가죽
    m.limb(bp(-1), bp(1), 0.006, STRING, 4);
    m.ball(bp(1)[0], bp(1)[1], bp(1)[2], 0.03, STEEL); m.ball(bp(-1)[0], bp(-1)[1], bp(-1)[2], 0.03, STEEL);
    m.limb([0.2, 0.12, 1.42], [-0.22, -0.16, 0.98], 0.02, DARK, 6); }   // 특대궁 멜빵
  // 머리: 얼굴 + 챙 둥근 펠트 모자 + 깃털
  m.ball(0, 0.03, 1.6, 0.1, SKIN);
  m.box(-0.05, 0.12, 1.61, -0.02, 0.13, 1.63, 0x222222); m.box(0.02, 0.12, 1.61, 0.05, 0.13, 1.63, 0x222222);
  m.frustum(0, 0.0, 0.11, 0.1, 1.48, 1.52, SKIN, 8);   // 목
  m.frustum(0, 0.01, 0.2, 0.2, 1.665, 1.68, CLOAK, 14);   // 모자 챙
  m.ball(0, 0.0, 1.7, 0.11, CLOAK);
  m.frustum(0, 0.0, 0.112, 0.112, 1.68, 1.71, DARK, 12);   // 모자 띠
  m.quad([0.1, -0.02, 1.7], [0.11, -0.03, 1.72], [0.2, -0.2, 1.86], [0.18, -0.2, 1.84], RED);   // 깃털
  return m;
}
module.exports = { Mesh, lin, writeGlb };
if (require.main === module) {
const chars = { assassin: assassin(), spearman: spearman(), archer: archer() };
for (const k of Object.keys(chars)) { const one = {}; one[k] = chars[k]; writeGlb(path.join(outDir, k + '.glb'), one); console.log('만든 것: ' + k + '.glb (' + chars[k].p.length / 9 + ' 삼각형)'); }
}
