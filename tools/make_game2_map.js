// game2 맵을 만든다: 기획 좌표 900 x 900 m 로 그리고 내보낼 때 가로·세로를 SIZE / 900 배로 줄인다 (지금 600 x 600 m, 높이는 그대로), 3 x 3 = 9구역 (기획서 4부 맵 v4 기준). 간결한 첫 판: 지형 높이·색, 성터·해자·다리, 간단한 랜드마크만.
//   node tools/make_game2_map.js [출력 폴더]   (기본: Data/Object/game2)
// 만드는 것
//   game2_map.glb   지도 모델 (노드: Terrain, Water, Castle, Bridges, Trees, Houses, Landmarks, Starts)
//   ground.txt      땅 높이 표 (5 m 칸). 물(해자, 강, 늪 웅덩이)은 낮아서 걸을 수 없다
//   obstacles.txt   나무·집 같은 원 장애물 (x y 반지름)
//   zones.txt       구역 이름과 범위 (게임 규칙에서 쓸 자리)
// 좌표는 엔진 좌표(Z-up, m), 맵 가운데(성터)가 원점. 아래 식은 모두 기획 좌표(900 m)이고, 파일에 적을 때만 K 배 한다 (GAME2_MAP_SIZE=900 이면 원래 크기). GLB 에는 three.js 좌표(x, z, -y)로 적는다 (make_factory_map.js 와 같은 방식).
// 구역(열 c, 행 r, 행 0 = 남쪽):  (0,2) 설원 마을  (1,2) 불의 화산  (2,2) 수도원 평원
//                                 (0,1) 안개 늪    (1,1) 잿빛 성터  (2,1) 버려진 광산
//                                 (0,0) 사냥꾼 숲  (1,0) 모래 협곡  (2,0) 강변 어촌
'use strict';
const fs = require('fs');
const path = require('path');
const outDir = process.argv[2] || path.join(__dirname, '..', 'Data', 'Object', 'game2');
fs.mkdirSync(outDir, { recursive: true });

// ---------------------------------------------------------------- 도형 (make_factory_map.js 와 같다)
const lin = (c) => { const f = (v) => { v /= 255; return v <= 0.04045 ? v / 12.92 : Math.pow((v + 0.055) / 1.055, 2.4); }; return [f((c >> 16) & 255), f((c >> 8) & 255), f(c & 255)]; };
// 맵 크기: 900 m 는 걷기·뛰기로 너무 넓어 600 m 로 줄였다 (2026-12-16 사용자). 집·성벽 같은 것도 가로로 같이 줄어든다 (맵은 나중에 다시 그린다)
const SIZE = Number(process.env.GAME2_MAP_SIZE || 600), K = SIZE / 900;
const sc = (q) => [q[0] * K, q[1] * K, q[2]];
function Mesh() { this.p = []; this.n = []; this.c = []; }
Mesh.prototype.tri = function (a, b, c, col) {
  a = sc(a); b = sc(b); c = sc(c);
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

// ---------------------------------------------------------------- 맵 데이터
const S = 900, H2 = S / 2;
let seed = 7; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
const ZONES = [
  ['사냥꾼 숲', 0, 0, 0x5f9a4a], ['모래 협곡', 1, 0, 0xd8b27a], ['강변 어촌', 2, 0, 0x8fbf6a],
  ['안개 늪', 0, 1, 0x5d7f6b], ['잿빛 성터', 1, 1, 0x9c9a8e], ['버려진 광산', 2, 1, 0x8d8b84],
  ['설원 마을', 0, 2, 0xe8eef2], ['불의 화산', 1, 2, 0x6b4a3f], ['수도원 평원', 2, 2, 0xb9c77a],
];
// 맵 좌표 u, v (0..900, 기획 그림과 같다) <-> 엔진 x, y (가운데 0)
const toU = (x) => x + H2, toV = (y) => y + H2;
function zoneAt(x, y) {   // 구불구불한 경계 (기획 그림 make_map4.py 와 같은 식)
  const u = toU(x), v = toV(y);
  const uw = u + 28 * Math.sin(v / 47) + 12 * Math.sin(v / 17), vw = v + 28 * Math.cos(u / 53) + 12 * Math.sin(u / 19);
  const c = Math.max(0, Math.min(2, Math.floor(uw / 300))), r = Math.max(0, Math.min(2, Math.floor(vw / 300)));
  return r * 3 + c;   // ZONES 순서와 같다
}
const R_MOAT = 118, MOAT_W = 9;
const SWAMP_POOLS = []; for (let i = 0; i < 14; i++) SWAMP_POOLS.push([-300 + (rnd() - 0.5) * 180, (rnd() - 0.5) * 180, 6 + rnd() * 9]);
const sig = (t) => 1 / (1 + Math.exp(-t / 12));   // 구역 경계를 20 m 남짓 부드럽게 잇는다 (절벽이 생기지 않게)
function zoneWeights(x, y) {
  const u = toU(x), v = toV(y);
  const uw = u + 28 * Math.sin(v / 47) + 12 * Math.sin(v / 17), vw = v + 28 * Math.cos(u / 53) + 12 * Math.sin(u / 19);
  const a = [1 - sig(uw - 300), sig(uw - 300) * (1 - sig(uw - 600)), sig(uw - 600)];
  const b = [1 - sig(vw - 300), sig(vw - 300) * (1 - sig(vw - 600)), sig(vw - 600)];
  const w = []; for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) w.push(a[c] * b[r]); return w;
}
function heightAt(x, y) {   // 엔진 좌표 -> 땅 높이 (m). 물은 음수
  const u = toU(x), v = toV(y), w = zoneWeights(x, y), d = Math.hypot(x, y);
  let h = 1.6 + 0.8 * Math.sin(u / 41) * Math.cos(v / 53);
  h += w[6] * (6 + 5 * Math.sin(u / 33) * Math.sin(v / 29));                              // 설원: 언덕
  const dv = Math.hypot(u - 450, v - 770); h += 45 * Math.exp(-dv * dv / (2 * 70 * 70)); if (dv < 18) h -= 10 * (1 - dv / 18);   // 화산 + 분화구
  h += w[1] * (4 + 6 * Math.abs(Math.sin(u / 23)) * Math.abs(Math.cos(v / 31)));          // 협곡: 바위 언덕
  h += w[5] * (3 + 3 * Math.sin(u / 19) * Math.cos(v / 23));                              // 광산: 거친 땅
  h -= w[3] * 1.0;                                                                          // 늪: 낮다
  if (w[3] > 0.5) for (const p of SWAMP_POOLS) if (Math.hypot(x - p[0], y - p[1]) < p[2]) h = -1.5;   // 늪 웅덩이
  if (u > 600 && v < 450 && Math.abs(v - (230 - 60 * Math.sin((u - 600) / 95))) < 10) h = -2;   // 어촌: 강
  if (Math.abs(d - R_MOAT) < MOAT_W) h = -2.5;                                             // 해자
  else if (d < R_MOAT - MOAT_W) h = 2;                                                     // 성터 안은 평평
  if (Math.abs(d - R_MOAT) < MOAT_W + 3 && (Math.abs(x) < 6 || Math.abs(y) < 6)) h = 2;    // 다리 4곳 (건널 수 있다)
  return h;
}
const WATER_Z = -0.6;

const nodes = {}; const M = (name) => nodes[name] || (nodes[name] = new Mesh());
const obstacles = [];   // [x, y, r]
const shade = (col, k) => { const f = (s) => Math.max(0, Math.min(255, Math.round(((col >> s) & 255) * k))); return (f(16) << 16) | (f(8) << 8) | f(0); };

// ---- 지형: 10 m 격자, 칸마다 구역 색 (높이에 따라 조금 밝기)
const CELL = 10;
function terrainCell(x, y, cs) {
  const a = [x, y, heightAt(x, y)], b = [x + cs, y, heightAt(x + cs, y)], c = [x + cs, y + cs, heightAt(x + cs, y + cs)], dd = [x, y + cs, heightAt(x, y + cs)];
  const zc = zoneAt(x + cs / 2, y + cs / 2);
  let col = ZONES[zc][3];
  const hm = (a[2] + b[2] + c[2] + dd[2]) / 4;
  if (hm < -0.5) col = 0x7a6a4a;                                // 물 밑 바닥
  else if (zc === 7 && hm > 30) col = 0x3b2a26;                 // 화산 꼭대기
  else {
    if (zc === 4) col = Math.hypot(x, y) < R_MOAT ? 0x9c9a8e : 0x9fa77f;   // 성터 안은 돌, 해자 밖은 마른 풀
    col = shade(col, 0.96 + 0.04 * ((Math.floor(x / CELL) + Math.floor(y / CELL)) & 1) + Math.min(0.15, hm / 200));
  }
  M('Terrain').quad(a, b, c, dd, col);
}
for (let x = -H2; x < H2; x += CELL) for (let y = -H2; y < H2; y += CELL) {
  const dc = Math.hypot(x + CELL / 2, y + CELL / 2);
  if (Math.abs(dc - R_MOAT) < MOAT_W + 12) { const sub = 2.5; for (let i = 0; i < CELL; i += sub) for (let j = 0; j < CELL; j += sub) terrainCell(x + i, y + j, sub); }   // 해자 둘레는 촘촘히
  else terrainCell(x, y, CELL);
}
// ---- 물: 해자(고리), 어촌 강, 늪 웅덩이 = 평평한 판
{
  const n = 72;
  for (let i = 0; i < n; i++) {
    const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
    const p = (a, r) => [r * Math.cos(a), r * Math.sin(a), WATER_Z];
    M('Water').quad(p(a0, R_MOAT - MOAT_W), p(a1, R_MOAT - MOAT_W), p(a1, R_MOAT + MOAT_W), p(a0, R_MOAT + MOAT_W), 0x3d8fc6);
  }
  for (let u = 600; u < 900; u += 5) {
    const yc0 = 230 - 60 * Math.sin((u - 600) / 95) - H2, yc1 = 230 - 60 * Math.sin((u + 5 - 600) / 95) - H2, x0 = u - H2, x1 = u + 5 - H2;
    M('Water').quad([x0, yc0 - 10, WATER_Z], [x1, yc1 - 10, WATER_Z], [x1, yc1 + 10, WATER_Z], [x0, yc0 + 10, WATER_Z], 0x3d8fc6);
  }
  for (const p of SWAMP_POOLS) M('Water').cyl(p[0], p[1], p[2], WATER_Z - 0.01, WATER_Z, 0x4f7f7a, 12);
  M('Water').cyl(0, 320, 12, heightAt(0, 320) + 0.5, heightAt(0, 320) + 1, 0xff6a1a, 10);   // 분화구 용암 (화산 가운데, 맵 u450 v770)
}
// ---- 성터: 무너진 성벽 고리 + 탑 4개 + 가운데 성채
{
  const n = 24, r = 80;
  for (let i = 0; i < n; i++) {
    if (i % 6 === 0 || rnd() < 0.2) continue;   // 문(동서남북)과 무너진 틈
    const a0 = 2 * Math.PI * (i + 0.5) / n, a1 = 2 * Math.PI * (i + 1.5) / n;
    const hgt = 3 + rnd() * 4;
    const p = (a, rr, z) => [rr * Math.cos(a), rr * Math.sin(a), z];
    M('Castle').quad(p(a0, r, 2), p(a1, r, 2), p(a1, r, 2 + hgt), p(a0, r, 2 + hgt), 0x8a8478);
    M('Castle').quad(p(a1, r + 2, 2), p(a0, r + 2, 2), p(a0, r + 2, 2 + hgt), p(a1, r + 2, 2 + hgt), 0x7a7468);
    M('Castle').quad(p(a0, r, 2 + hgt), p(a1, r, 2 + hgt), p(a1, r + 2, 2 + hgt), p(a0, r + 2, 2 + hgt), 0x9a948a);
  }
  [45, 135, 225, 315].forEach((deg, k) => { const a = deg * Math.PI / 180; const h = k === 1 ? 9 : 16; M('Castle').cyl(81 * Math.cos(a), 81 * Math.sin(a), 6, 2, 2 + h, 0x7d776b, 10); obstacles.push([81 * Math.cos(a), 81 * Math.sin(a), 6.5]); });
  M('Castle').box(-14, -14, 2, 14, 14, 12, 0x86806f); M('Castle').cone(0, 0, 13, 12, 22, 0x5b4a6e, 4);   // 가운데 성채
  obstacles.push([0, 0, 20]);
  for (let i = 0; i < 10; i++) { const a = rnd() * Math.PI * 2, rr = 30 + rnd() * 35; M('Castle').box(rr * Math.cos(a) - 3, rr * Math.sin(a) - 1, 2, rr * Math.cos(a) + 3, rr * Math.sin(a) + 1, 2 + 1 + rnd() * 2, 0x8a8478); }   // 엄폐물(무너진 벽 조각)
}
// ---- 다리 4개
[[0, 1], [0, -1], [1, 0], [-1, 0]].forEach(([dx, dy]) => {
  const r0 = R_MOAT - MOAT_W - 3, r1 = R_MOAT + MOAT_W + 3;
  if (dx) M('Bridges').box(dx * r0, -5, 1.6, dx * r1, 5, 2.1, 0x8b5a2b); else M('Bridges').box(-5, dy * r0, 1.6, 5, dy * r1, 2.1, 0x8b5a2b);
});
// ---- 나무: 숲(침엽·활엽), 설원(눈 덮인 침엽), 평원·어촌 몇 그루
function tree(x, y, kind) {
  const z = heightAt(x, y); if (z < 0.2) return;
  if (kind === 'snow') { M('Trees').cyl(x, y, 0.4, z, z + 2, 0x5a4030, 5); M('Trees').cone(x, y, 2.6, z + 1.5, z + 8, 0x2f5a3a, 6); M('Trees').cone(x, y, 1.6, z + 5, z + 8.4, 0xf4f8fa, 6); }
  else if (kind === 'pine') { M('Trees').cyl(x, y, 0.4, z, z + 2, 0x5a4030, 5); M('Trees').cone(x, y, 2.8, z + 1.5, z + 9, 0x2e6b32, 6); }
  else { M('Trees').cyl(x, y, 0.45, z, z + 3, 0x6a4a30, 5); M('Trees').ball(x, y, z + 5, 2.8, 0x4e8f3a); }
  obstacles.push([x, y, 0.8]);
}
const zoneCenter = (c, r) => [c * 300 + 150 - H2, r * 300 + 150 - H2];
function scatter(zone, n, fn) { let k = 0, guard = 0; while (k < n && guard++ < n * 20) { const x = -H2 + rnd() * S, y = -H2 + rnd() * S; if (zoneAt(x, y) === zone && Math.hypot(x, y) > R_MOAT + 20) { fn(x, y); k++; } } }
scatter(0, 260, (x, y) => tree(x, y, rnd() < 0.5 ? 'pine' : 'leaf'));   // 사냥꾼 숲
scatter(6, 90, (x, y) => tree(x, y, 'snow'));                            // 설원
scatter(3, 40, (x, y) => tree(x, y, 'leaf'));                            // 늪
scatter(8, 25, (x, y) => tree(x, y, 'leaf')); scatter(2, 30, (x, y) => tree(x, y, 'leaf'));
// 협곡 바위, 광산 바위
scatter(1, 70, (x, y) => { const z = heightAt(x, y), s = 2 + rnd() * 5; M('Landmarks').box(x - s, y - s * 0.6, z - 0.5, x + s, y + s * 0.6, z + s * (0.6 + rnd()), 0xb98f5a); obstacles.push([x, y, s]); });
scatter(5, 40, (x, y) => { const z = heightAt(x, y), s = 1.5 + rnd() * 3; M('Landmarks').box(x - s, y - s, z - 0.5, x + s, y + s, z + s * 1.2, 0x6f6d68); obstacles.push([x, y, s * 1.3]); });
// ---- 집: 파밍 구역 마을 (상자가 놓일 자리)
function house(x, y, wall, roof, big) {
  const z = heightAt(x, y), w = big ? 6 : 4, d = big ? 5 : 3.5, h = big ? 5 : 3.5;
  M('Houses').box(x - w, y - d, z - 0.5, x + w, y + d, z + h, wall);
  M('Houses').quad([x - w - 0.5, y - d - 0.5, z + h], [x + w + 0.5, y - d - 0.5, z + h], [x + w + 0.5, y, z + h + 3], [x - w - 0.5, y, z + h + 3], roof);
  M('Houses').quad([x + w + 0.5, y + d + 0.5, z + h], [x - w - 0.5, y + d + 0.5, z + h], [x - w - 0.5, y, z + h + 3], [x + w + 0.5, y, z + h + 3], roof);
  M('Houses').tri([x - w, y - d, z + h], [x - w, y, z + h + 3], [x - w, y + d, z + h], wall); M('Houses').tri([x + w, y + d, z + h], [x + w, y, z + h + 3], [x + w, y - d, z + h], wall);
  obstacles.push([x, y, Math.hypot(w, d)]);
}
function village(zone, n, wall, roof) { const [cx, cy] = zoneCenter(ZONES[zone][1], ZONES[zone][2]); for (let i = 0; i < n; i++) { const a = rnd() * Math.PI * 2, r = 25 + rnd() * 70; house(cx + r * Math.cos(a), cy + r * Math.sin(a), wall, roof, rnd() < 0.3); } }
village(6, 7, 0xdcd3c4, 0x8fa3b0);   // 설원 마을 (회청색 지붕)
village(8, 5, 0xe8dcc0, 0xb0533a);   // 수도원 평원
village(2, 7, 0xd9c9a8, 0x4f6f8f);   // 강변 어촌
village(0, 4, 0x9a7a55, 0x5a4a35);   // 사냥꾼 오두막
// ---- 랜드마크
{
  const [mx, my] = zoneCenter(2, 2);   // 수도원 종탑
  M('Landmarks').box(mx - 4, my - 4, heightAt(mx, my) - 0.5, mx + 4, my + 4, heightAt(mx, my) + 22, 0xe0d6c0); M('Landmarks').cone(mx, my, 6, heightAt(mx, my) + 22, heightAt(mx, my) + 30, 0xb0533a, 4); obstacles.push([mx, my, 6]);
  const gx = 290, gy = -20;            // 광산 입구 (동쪽 구역): 바위 문
  const gz = heightAt(gx, gy); M('Landmarks').box(gx - 8, gy - 2, gz - 0.5, gx - 5, gy + 2, gz + 7, 0x4a4844); M('Landmarks').box(gx + 5, gy - 2, gz - 0.5, gx + 8, gy + 2, gz + 7, 0x4a4844); M('Landmarks').box(gx - 8, gy - 2, gz + 7, gx + 8, gy + 2, gz + 9, 0x4a4844);
  // 보스 자리 표시: 강한 보스(화산·협곡) 큰 돌기둥, 쉬운 보스(늪·광산) 작은 돌기둥
  [[0, 250, 14, 0x7b241c], [0, -250, 14, 0x7b241c], [-290, 20, 8, 0xd35400], [290, -20 + 40, 8, 0xd35400]].forEach(([x, y, h, c]) => { const z = heightAt(x, y); M('Landmarks').cyl(x, y, 2.5, z - 0.5, z + h, c, 8); obstacles.push([x, y, 3]); });
}
// ---- 출발 지점 4곳: 깃대
const STARTS = [['A', -410, -410, 0xc0392b], ['B', 410, -410, 0x2e86c1], ['C', 410, 410, 0xf1c40f], ['D', -410, 410, 0x8e44ad]];
STARTS.forEach(([n, x, y, c]) => { const z = heightAt(x, y); M('Starts').cyl(x, y, 0.3, z, z + 10, 0xdddddd, 6); M('Starts').box(x + 0.3, y - 0.1, z + 7, x + 5, y + 0.1, z + 10, c); M('Starts').cyl(x, y, 6, z - 0.4, z + 0.1, c, 16); obstacles.push([x, y, 0.3]); });

// ---------------------------------------------------------------- 파일로 쓴다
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
const names = writeGlb(path.join(outDir, 'game2_map.glb'), nodes);
{
  const GC = 5, n = S / GC + 1;
  let t = '# 땅 높이 표 (엔진 좌표, Z-up, m). tools/make_game2_map.js 가 만든다. 맵 ' + SIZE + ' x ' + SIZE + ' m, 가운데(성터)가 원점. 0 보다 낮은 곳은 물(걸을 수 없음)\n';
  t += 'size ' + n + ' ' + n + '\norigin ' + (-H2 * K) + ' ' + (-H2 * K) + '\ncell ' + (GC * K) + '\n';
  for (let r = 0; r < n; r++) { const row = []; for (let c = 0; c < n; c++) row.push(heightAt(-H2 + c * GC, -H2 + r * GC).toFixed(2)); t += row.join(' ') + '\n'; }
  fs.writeFileSync(path.join(outDir, 'ground.txt'), t);
}
fs.writeFileSync(path.join(outDir, 'obstacles.txt'), '# 원 장애물: x y 반지름 (엔진 좌표, m). tools/make_game2_map.js 가 만든다\n' + obstacles.map((o) => o.map((v) => (v * K).toFixed(2)).join(' ')).join('\n') + '\n');
{
  let t = '# 맵 ' + SIZE + ' m\n# 구역: 번호 이름 열 행 가운데x 가운데y (3x3, 구역 하나 약 ' + Math.round(SIZE / 3) + ' m, 경계는 구불구불). 출발: start 이름 x y\n';
  ZONES.forEach((z, i) => { const [cx, cy] = zoneCenter(z[1], z[2]); t += 'zone ' + i + ' ' + z[0].replace(/ /g, '_') + ' ' + z[1] + ' ' + z[2] + ' ' + +(cx * K).toFixed(2) + ' ' + +(cy * K).toFixed(2) + '\n'; });
  STARTS.forEach(([n, x, y]) => { t += 'start ' + n + ' ' + +(x * K).toFixed(2) + ' ' + +(y * K).toFixed(2) + '\n'; });
  fs.writeFileSync(path.join(outDir, 'zones.txt'), t);
}
console.log('만든 것: game2_map.glb(' + names.join(',') + '), ground.txt, obstacles.txt(' + obstacles.length + '), zones.txt');
