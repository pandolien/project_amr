// game2 맵을 만든다: 600 x 600 m 성곽 도시 (2026-12-16 사용자 참고 그림: 겹겹 성벽, 언덕 위 대성당, 강 협곡과 다리, 빽빽한 집).
//   node tools/make_game2_map.js [출력 폴더]   (기본: Data/Object/game2)
// 만드는 것
//   game2_map.glb   지도 모델: 땅만 (노드: Terrain, Water, Bridges, Trees, Starts). GAME2_BUILDINGS=1 이면 임시 건물(Walls, Cathedral, Houses, Props)도
//   slots.txt       건물 자리 (성벽 변·성문·탑·대성당·집·등불·광장): 따로 그린 건물을 붙일 곳
//   ground.txt      땅 높이 표 (2 m 칸). 강(협곡 바닥)은 낮아서 걸을 수 없다
//   obstacles.txt   성벽·탑·집·나무 같은 원 장애물 (x y 반지름)
//   zones.txt       구역(층) 이름과 출발 자리
// 좌표는 엔진 좌표(Z-up, m), 맵 가운데(대성당)가 원점. GLB 에는 three.js 좌표(x, z, -y)로 적는다 (make_factory_map.js 와 같은 방식).
// 층: 대성당 언덕(반지름 55, 높이 14) / 가운데 시가지(~140, 높이 7) / 바깥 시가지(~238, 높이 2) / 성 밖 들판(가장자리 절벽).
//     성문: 언덕 남쪽 1곳(오르막), 가운데·바깥 성벽은 대각선 4곳. 출발은 네 모서리 밖 야영지.
'use strict';
const fs = require('fs');
const path = require('path');
const outDir = process.argv[2] || path.join(__dirname, '..', 'Data', 'Object', 'game2');
fs.mkdirSync(outDir, { recursive: true });

// ---------------------------------------------------------------- 도형 (make_factory_map.js 와 같다)
const lin = (c) => { const f = (v) => { v /= 255; return v <= 0.04045 ? v / 12.92 : Math.pow((v + 0.055) / 1.055, 2.4); }; return [f((c >> 16) & 255), f((c >> 8) & 255), f(c & 255)]; };
// 맵 크기: 600 m (2026-12-16 사용자: 900 m 는 너무 넓다). 아래 식은 600 m 기준이고, GAME2_MAP_SIZE 를 주면 가로·세로만 그 배율로 늘이거나 줄인다
const S = 600, SIZE = Number(process.env.GAME2_MAP_SIZE || S), K = SIZE / S;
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

Mesh.prototype.triC = function (a, b, c, ca, cb, cc) {   // 꼭짓점마다 색 (지형: 구역 색이 부드럽게 섞인다)
  a = sc(a); b = sc(b); c = sc(c);
  const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
  let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
  const l = Math.hypot(n[0], n[1], n[2]) || 1; n = n.map((x) => x / l);
  [[a, ca], [b, cb], [c, cc]].forEach(([q, col]) => { const rgb = lin(col); this.p.push(q[0], q[2], -q[1]); this.n.push(n[0], n[2], -n[1]); this.c.push(rgb[0], rgb[1], rgb[2]); });
};
// 돌린 상자: 가운데 (cx, cy), 앞뒤 길이 len(축 방향 ang), 폭 wid, 높이 z0..z1
Mesh.prototype.obox = function (cx, cy, ang, len, wid, z0, z1, col, top) {
  const ca = Math.cos(ang), sa = Math.sin(ang), hl = len / 2, hw = wid / 2;
  const P = (s, t, z) => [cx + ca * s - sa * t, cy + sa * s + ca * t, z];
  const c = [P(-hl, -hw), P(hl, -hw), P(hl, hw), P(-hl, hw)].map((p) => [p[0], p[1]]);
  for (let i = 0; i < 4; i++) { const p = c[i], q = c[(i + 1) % 4]; this.quad([p[0], p[1], z0], [q[0], q[1], z0], [q[0], q[1], z1], [p[0], p[1], z1], col); }
  this.quad([c[0][0], c[0][1], z1], [c[1][0], c[1][1], z1], [c[2][0], c[2][1], z1], [c[3][0], c[3][1], z1], top || col);
};
// 돌린 박공지붕: 용마루가 ang 방향
Mesh.prototype.roof = function (cx, cy, ang, len, wid, z0, h, col, wallCol) {
  const ca = Math.cos(ang), sa = Math.sin(ang), hl = len / 2, hw = wid / 2;
  const P = (s, t, z) => [cx + ca * s - sa * t, cy + sa * s + ca * t, z];
  this.quad(P(-hl, -hw, z0), P(hl, -hw, z0), P(hl, 0, z0 + h), P(-hl, 0, z0 + h), col);
  this.quad(P(hl, hw, z0), P(-hl, hw, z0), P(-hl, 0, z0 + h), P(hl, 0, z0 + h), col);
  this.tri(P(hl, -hw, z0), P(hl, hw, z0), P(hl, 0, z0 + h), wallCol || col);
  this.tri(P(-hl, hw, z0), P(-hl, -hw, z0), P(-hl, 0, z0 + h), wallCol || col);
};

// ---------------------------------------------------------------- 맵 데이터 (성곽 도시, 실제 m)
// 한가운데 언덕 위 대성당(높이 14) → 성벽 → 가운데 시가지(높이 7) → 성벽 → 바깥 시가지(높이 2) → 바깥 성벽 → 성 밖 들판·숲·가장자리 절벽.
// 강 협곡이 서쪽·남쪽으로 시가지를 휘감아 흐르고, 길이 강을 건너는 곳마다 다리. 네 모서리 밖 야영지에서 출발해 대각선 성문으로 들어온다.
const H2 = S / 2;
let seed = 7; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
const R_CORE = 55, R_MID = 140, R_OUT = 238;        // 성벽 반지름: 대성당 언덕, 가운데 시가지, 바깥 시가지
const Z_CORE = 20, Z_MID = 9, Z_OUT = 2;            // 각 층 땅 높이
const lerp = (a, b, t) => a + (b - a) * Math.max(0, Math.min(1, t));
const smooth = (e0, e1, x) => { const t = Math.max(0, Math.min(1, (x - e0) / (e1 - e0))); return t * t * (3 - 2 * t); };
// 강 (꺾은선을 부드럽게 다시 뽑는다)
const RIVER_PTS = [[-300, 62], [-258, 55], [-215, 40], [-176, -2], [-160, -62], [-114, -122], [-38, -166], [50, -172], [108, -162], [140, -215], [150, -300]];
const RIVER = (() => { const out = []; for (let i = 0; i < RIVER_PTS.length - 1; i++) { const p0 = RIVER_PTS[Math.max(0, i - 1)], p1 = RIVER_PTS[i], p2 = RIVER_PTS[i + 1], p3 = RIVER_PTS[Math.min(RIVER_PTS.length - 1, i + 2)]; for (let k = 0; k < 12; k++) { const t = k / 12, t2 = t * t, t3 = t2 * t; out.push([0, 1].map((d) => 0.5 * (2 * p1[d] + (-p0[d] + p2[d]) * t + (2 * p0[d] - 5 * p1[d] + 4 * p2[d] - p3[d]) * t2 + (-p0[d] + 3 * p1[d] - 3 * p2[d] + p3[d]) * t3))); } } out.push(RIVER_PTS[RIVER_PTS.length - 1]); return out; })();
const RIVER_W = 7, BANK = 22;                        // 물 반폭(평균), 협곡 벽 끝(가장 넓을 때)
function segDist(x, y, a, b) { const dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy || 1; const t = Math.max(0, Math.min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / l2)); return Math.hypot(x - a[0] - dx * t, y - a[1] - dy * t); }
function riverDist(x, y) { let d = 1e9; for (let i = 0; i < RIVER.length - 1; i++) d = Math.min(d, segDist(x, y, RIVER[i], RIVER[i + 1])); return d; }
// 길: 대각선 큰길 4개(바깥 성문 → 언덕 아래), 고리 길 3개, 남쪽 언덕 오르막
const DIAG = [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(([a, b]) => [a / Math.SQRT2, b / Math.SQRT2]);
const STREET_W = 4.5;
const RINGS = [66, 118, 218];
const ROADS = [];
DIAG.forEach(([ux, uy]) => ROADS.push([[ux * 60, uy * 60], [ux * 275, uy * 275]]));
RINGS.forEach((r) => { const n = Math.round(r / 4); for (let i = 0; i < n; i++) { const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n; ROADS.push([[r * Math.cos(a0), r * Math.sin(a0)], [r * Math.cos(a1), r * Math.sin(a1)]]); } });
ROADS.push([[0, -40], [0, -RINGS[1]]]);   // 남쪽: 언덕 성문 오르막 → 가운데 고리
ROADS.push([[0, RINGS[0]], [0, RINGS[1]]]); ROADS.push([[RINGS[0], 0], [RINGS[1], 0]]); ROADS.push([[-RINGS[0], 0], [-RINGS[1], 0]]);
function roadDist(x, y) { let d = 1e9; for (const s of ROADS) d = Math.min(d, segDist(x, y, s[0], s[1])); return d; }
const PLAZAS = []; DIAG.forEach(([ux, uy]) => [RINGS[1], RINGS[2]].forEach((r) => PLAZAS.push([ux * r, uy * r, 20]))); PLAZAS.push([0, -RINGS[1], 18]);
const inPlaza = (x, y, pad) => PLAZAS.some((p) => Math.hypot(x - p[0], y - p[1]) < p[2] + (pad || 0));
const START_R = 262;
const STARTS = [['A', -START_R, -START_R, 0xc0392b], ['B', START_R, -START_R, 0x2e86c1], ['C', START_R, START_R, 0xf1c40f], ['D', -START_R, START_R, 0x8e44ad]];
// 땅 높이 (물 빼고): 층과 층 사이는 짧은 절벽, 대각선 성문과 남쪽 오르막만 비탈
// ---- 기울기 벡터 노이즈 (Perlin): 격자점마다 무작위 기울기 방향을 두고, 그 점에서 본 거리와 내적해 부드럽게 잇는다.
//      여러 크기를 겹치면(fBm) 언덕, 1 - |노이즈| 를 겹치면(ridged) 날 선 산등성이가 된다. 좌표를 다른 노이즈로 살짝 비틀어(domain warp) 줄무늬를 없앤다.
const PERM = (() => { let sd = 1337; const r = () => { sd = (sd * 16807) % 2147483647; return sd / 2147483647; }; const p = [...Array(256).keys()]; for (let i = 255; i > 0; i--) { const j = Math.floor(r() * (i + 1)); [p[i], p[j]] = [p[j], p[i]]; } return p.concat(p); })();
const GRAD = [...Array(16).keys()].map((i) => [Math.cos(i * Math.PI / 8), Math.sin(i * Math.PI / 8)]);
function perlin(x, y) {
  const xi = Math.floor(x), yi = Math.floor(y), xf = x - xi, yf = y - yi, X = xi & 255, Y = yi & 255;
  const g = (ix, iy, dx, dy) => { const v = GRAD[PERM[PERM[X + ix] + Y + iy] & 15]; return v[0] * dx + v[1] * dy; };
  const f = (t) => t * t * t * (t * (t * 6 - 15) + 10);
  const u = f(xf), v = f(yf);
  return lerp(lerp(g(0, 0, xf, yf), g(1, 0, xf - 1, yf), u), lerp(g(0, 1, xf, yf - 1), g(1, 1, xf - 1, yf - 1), u), v) * 1.41;   // 대략 -1..1
}
function fbm(x, y, oct) { let a = 1, f = 1, s = 0, n = 0; for (let i = 0; i < oct; i++) { s += a * perlin(x * f + i * 17.3, y * f - i * 9.1); n += a; a *= 0.5; f *= 2.03; } return s / n; }
function ridged(x, y, oct) { let a = 1, f = 1, s = 0, n = 0, w = 1; for (let i = 0; i < oct; i++) { let r = 1 - Math.abs(perlin(x * f + 31.7 + i * 5.3, y * f - 12.9 - i * 7.7)); r *= r * w; w = Math.min(1, r * 2); s += a * r; n += a; a *= 0.5; f *= 2.1; } return s / n; }
function warp(x, y) { return [x + 28 * fbm(x / 140 + 3.1, y / 140, 3), y + 28 * fbm(x / 140, y / 140 - 7.4, 3)]; }
// 성 안 굴곡: 층마다 완만하게 (대성당 마당은 평평). 0 아래로는 안 내려간다 (최대 amp m)
function cityBump(x, y) {
  const r = Math.hypot(x, y), amp = r < R_CORE - 6 ? 0 : r < R_MID ? 5 * smooth(R_CORE - 6, R_CORE + 6, r) : 8.0;
  return amp * Math.max(0, Math.min(1, 0.5 + 0.75 * fbm(x / 85, y / 85, 4)));
}
// 성 밖: 언덕(fBm) + 가장자리 산맥(ridged). 출발 야영지·성문 길·강 둘레는 낮게 비워 둔다
function wildHeight(x, y) {
  const [wx, wy] = warp(x, y), r = Math.hypot(x, y), e = Math.max(Math.abs(x), Math.abs(y));
  const hills = 5 + 8 * fbm(wx / 80, wy / 80, 5);
  let m = smooth(R_OUT + 12, 272, Math.max(r * 0.95, e));
  m *= smooth(12, 45, roadDist(x, y)) * smooth(BANK + 4, 60, riverDist(x, y));
  for (const st of STARTS) m *= smooth(24, 70, Math.hypot(x - st[1], y - st[2]));
  const mount = 62 * Math.pow(ridged(wx / 120, wy / 120, 5), 1.3) + 10 * fbm(wx / 40, wy / 40, 3);
  return Math.max(1.2, hills + m * mount + Math.max(0, e - 285) * 2.5);
}
// 층 경계: 둥근 고리가 아니라 방향마다 들쭉날쭉한 언덕 가장자리 (각도를 단위원 위 점으로 바꿔 노이즈를 읽으니 한 바퀴 돌아 이어진다)
function edgeR(R, x, y, k) { const a = Math.atan2(y, x), c = Math.cos(a), s = Math.sin(a); return R * (1 + 0.13 * fbm(c * 1.6 + k * 7.1, s * 1.6 - k * 3.3, 3) + 0.04 * fbm(c * 6 + k, s * 6 - k, 2)); }
function cliffW(x, y, k) { return 4 + 10 * (0.5 + 0.5 * fbm(x / 55 + k * 4.4, y / 55 - k * 2.2, 3)); }   // 가파른 곳은 4 m, 완만한 곳은 14 m 에 걸쳐 내려간다
const soft = (h0, h1, d, w) => lerp(h1, h0, smooth(-w / 2, w / 2, -d));   // d<0 이면 h0 쪽
function terraceAt(x, y) {
  const r = Math.hypot(x, y);
  const eC = edgeR(R_CORE, x, y, 1), eM = edgeR(R_MID, x, y, 2), wC = cliffW(x, y, 1), wM = cliffW(x, y, 2);
  const big = 4 * fbm(x / 260 + 9, y / 260 - 4, 3);                                        // 맵 전체 큰 기울기·골짜기
  const top = Z_CORE + 4 * (1 - Math.min(1, r / eC)) + 2.5 * fbm(x / 35, y / 35, 3);         // 대성당 언덕: 둥그스름한 꼭대기
  const mid = Z_MID + cityBump(x, y) * 0.8, out = Z_OUT + cityBump(x, y);
  let h = soft(top, soft(mid, out, r - eM, wM), r - eC, wC);
  h += 1.6 * fbm(x / 7, y / 7, 2) * (smooth(0, wC, wC / 2 - Math.abs(r - eC)) + smooth(0, wM, wM / 2 - Math.abs(r - eM)));   // 비탈은 바위처럼 울퉁불퉁
  h += big * smooth(R_CORE, R_OUT, r);
  // 오르막 길: 언덕 남쪽, 대각선 성문. 길 가장자리는 부드럽게 섞는다
  { const side = Math.abs(x), t = smooth(10, 5, side) * (y < 0 ? 1 : 0) * smooth(eC - 14, eC - 8, r) * smooth(eC + 42, eC + 34, r);
    const rampH = lerp(top, mid, (r - (eC - 10)) / 44); h = lerp(h, rampH, t); }
  for (const [ux, uy] of DIAG) { const along = x * ux + y * uy, side = Math.abs(-x * uy + y * ux), e = edgeR(R_MID, ux, uy, 2);
    const t = smooth(11, 6, side) * smooth(e - 26, e - 18, along) * smooth(e + 30, e + 22, along); if (t > 0) h = lerp(h, lerp(Z_MID + cityBump(x, y) * 0.8, Z_OUT + cityBump(x, y) + big * smooth(R_CORE, R_OUT, r), (along - (e - 18)) / 40), t); }
  h = Math.max(h, 1.2);
  if (r < R_OUT + 6) return h;
  return lerp(h, wildHeight(x, y), smooth(R_OUT + 6, R_OUT + 26, r));   // 땅은 0.65 m 아래로 내려가면 못 걷는다
}
function onBridge(x, y) { return roadDist(x, y) < STREET_W + 0.5; }
// 강: 폭·깊이·둑이 곳곳에서 다르다
const riverW = (x, y) => RIVER_W * (0.75 + 0.55 * (0.5 + 0.5 * fbm(x / 60, y / 60, 2)));
const bankW = (x, y) => riverW(x, y) + 3 + 9 * (0.5 + 0.5 * fbm(x / 45 + 5, y / 45 - 3, 3));
function heightAt(x, y) {   // 엔진 좌표 -> 땅 높이 (m). 물은 음수
  const h = terraceAt(x, y), dr = riverDist(x, y);
  if (dr > 30) return h;
  const w = riverW(x, y), b = bankW(x, y), bed = -9 + 1.5 * fbm(x / 20, y / 20, 2);
  if (dr < b && onBridge(x, y)) return h;              // 다리 위
  if (dr < w) return bed;
  if (dr < b) { const t = (dr - w) / (b - w), shelf = 0.35 + 0.2 * fbm(x / 30, y / 30, 2); const k = t < shelf ? 0.45 * smooth(0, shelf, t) : 0.45 + 0.55 * smooth(shelf, 1, t); return lerp(bed, h, k) + 0.8 * fbm(x / 5, y / 5, 2) * (1 - Math.abs(2 * t - 1)); }   // 협곡 벽: 중간에 턱이 있는 두 단 비탈
  return h;
}
const WATER_Z = -6.5;

// 건물(성벽·탑·성문·대성당·집·등불·우물)은 사용자가 따로 그려 붙인다 (2026-12-16). 기본은 땅만 내보내고, 건물 자리는 slots.txt 로 적는다.
// GAME2_BUILDINGS=1 이면 예전처럼 임시 건물 모양과 장애물도 같이 넣는다 (자리 확인용)
const BUILD = process.env.GAME2_BUILDINGS === '1';
const BUILDING_NODES = new Set(['Walls', 'Cathedral', 'Houses', 'Props']);
const nodes = {}, sink = new Mesh(); const M = (name) => (!BUILD && BUILDING_NODES.has(name)) ? sink : nodes[name] || (nodes[name] = new Mesh());
const slots = [];   // [종류, x, y, z, 방향(라디안), 길이, 폭, 높이, 덧붙임]
const slot = (kind, x, y, z, ang, len, wid, h, extra) => slots.push([kind, x, y, z, ang || 0, len || 0, wid || 0, h || 0, extra === undefined ? '' : extra]);
const obstacles = [];   // [x, y, r]
const mix = (a, b, t) => { t = Math.max(0, Math.min(1, t)); const f = (s) => Math.round(((a >> s) & 255) * (1 - t) + ((b >> s) & 255) * t); return (f(16) << 16) | (f(8) << 8) | f(0); };
const shade = (col, k) => { const f = (s) => Math.max(0, Math.min(255, Math.round(((col >> s) & 255) * k))); return (f(16) << 16) | (f(8) << 8) | f(0); };

// ---- 지형 색: 꼭짓점마다
function colorAt(x, y, h, slope) {
  const r = Math.hypot(x, y), dr = riverDist(x, y), rd = roadDist(x, y);
  let col;
  if (r > R_OUT + 4) {   // 성 밖: 풀밭 + 성문 앞 밭 + 가장자리 바위
    col = mix(0x4a5838, 0x5c6443, 0.5 + 0.5 * Math.sin(x / 31) * Math.cos(y / 37));
    const fa = Math.atan2(y, x), nearGate = DIAG.some(([ux, uy]) => Math.abs(fa - Math.atan2(uy, ux)) < 0.35);
    if (nearGate && r < R_OUT + 32 && rd > 6) col = (Math.floor((x - y) / 7) & 1) ? 0x706c46 : 0x55663a;
    col = mix(col, 0x3f4a33, smooth(6, 14, h));                      // 언덕 위는 짙은 숲빛
    col = mix(col, 0x67635b, smooth(16, 28, h + 4 * fbm(x / 20, y / 20, 2)));   // 산: 바위
    col = mix(col, 0xe6e9ec, smooth(44, 54, h + 5 * fbm(x / 15, y / 15, 2)));   // 산꼭대기: 눈
  } else {   // 성 안 (건물은 따로 붙인다): 풀밭에 흙 자리가 얼룩덜룩
    col = mix(0x4f6039, 0x66704a, 0.5 + 0.6 * fbm(x / 26, y / 26, 3));
    col = mix(col, 0x6f6450, smooth(0.15, 0.45, fbm(x / 18 + 11, y / 18 - 6, 3)));
  }
  if (r < R_OUT + 4) col = mix(col, 0x7e705a, 0.85 * (1 - smooth(STREET_W - 2, STREET_W + 1, rd + 1.2 * fbm(x / 6, y / 6, 2))));   // 흙길 (가장자리 들쭉날쭉)
  if (r < R_OUT + 4 && inPlaza(x, y, -3)) col = mix(col, 0x7e705a, 0.7);
  if (r > R_OUT + 4 && rd < STREET_W) col = mix(col, 0x8a7a5a, 1 - smooth(STREET_W - 1.5, STREET_W, rd));   // 성 밖 흙길
  if (dr < bankW(x, y) && !onBridge(x, y)) col = mix(0x34322f, 0x5a554d, (h + 9) / 14);   // 협곡 벽·바닥
  if (r < R_OUT + 4 && !(rd < STREET_W)) col = mix(col, mix(0x4e4a44, 0x5f5a52, 0.5 + 0.5 * fbm(x / 9, y / 9, 2)), smooth(0.3, 0.75, slope));   // 비탈: 바위
  return shade(col, 0.97 + 0.03 * Math.sin(x * 1.7 + y * 2.3));
}
{
  const memo = new Map(), corner = (x, y) => { const k = x + ',' + y; let v = memo.get(k); if (!v) { const h = heightAt(x, y), sl = Math.hypot(heightAt(x + 1, y) - heightAt(x - 1, y), heightAt(x, y + 1) - heightAt(x, y - 1)) / 2; v = [[x, y, h], colorAt(x, y, h, sl)]; memo.set(k, v); } return v; };
  const cellQuad = (x, y, cs) => { const a = corner(x, y), b = corner(x + cs, y), c = corner(x + cs, y + cs), d = corner(x, y + cs); M('Terrain').triC(a[0], b[0], c[0], a[1], b[1], c[1]); M('Terrain').triC(a[0], c[0], d[0], a[1], c[1], d[1]); };
  const C = 4;
  for (let x = -H2; x < H2; x += C) for (let y = -H2; y < H2; y += C) {
    const cx = x + C / 2, cy = y + C / 2, r = Math.hypot(cx, cy);
    const fine = riverDist(cx, cy) < BANK + 3 || Math.abs(r - edgeR(R_CORE, cx, cy, 1)) < 12 || Math.abs(r - edgeR(R_MID, cx, cy, 2)) < 14 || roadDist(cx, cy) < STREET_W + 3 || (Math.abs(cx) < 10 && cy < 0 && r < 96);   // 절벽·강·길 가장자리만 촘촘히
    if (fine) for (let i = 0; i < C; i += 2) for (let j = 0; j < C; j += 2) cellQuad(x + i, y + j, 2); else cellQuad(x, y, C);
  }
}
// ---- 강물: 꺾은선 따라 띠
for (let i = 0; i < RIVER.length - 1; i++) {
  const a = RIVER[i], b = RIVER[i + 1], dx = b[0] - a[0], dy = b[1] - a[1], l = Math.hypot(dx, dy) || 1, nx = -dy / l * (RIVER_W * 1.6), ny = dx / l * (RIVER_W * 1.6);
  M('Water').quad([a[0] - nx, a[1] - ny, WATER_Z], [b[0] - nx, b[1] - ny, WATER_Z], [b[0] + nx, b[1] + ny, WATER_Z], [a[0] + nx, a[1] + ny, WATER_Z], 0x2f5566);
}
// ---- 다리: 길이 강을 건너는 곳 (길 위를 1 m 마다 짚어 물 위 구간을 찾는다)
{
  const spans = [];
  for (const s of ROADS) {
    const L = Math.hypot(s[1][0] - s[0][0], s[1][1] - s[0][1]); let cur = null;
    for (let t = 0; t <= L; t += 1) { const x = s[0][0] + (s[1][0] - s[0][0]) * t / L, y = s[0][1] + (s[1][1] - s[0][1]) * t / L, w = riverDist(x, y) < BANK - 1; if (w && !cur) cur = { a: [x, y], s }; if (w) cur.b = [x, y]; if (!w && cur) { spans.push(cur); cur = null; } }
    if (cur) spans.push(cur);
  }
  const done = [];
  for (const sp of spans) {
    const cx = (sp.a[0] + sp.b[0]) / 2, cy = (sp.a[1] + sp.b[1]) / 2; if (done.some((d) => Math.hypot(d[0] - cx, d[1] - cy) < 10)) continue; done.push([cx, cy]);
    const ang = Math.atan2(sp.s[1][1] - sp.s[0][1], sp.s[1][0] - sp.s[0][0]), len = Math.hypot(sp.b[0] - sp.a[0], sp.b[1] - sp.a[1]) + 6, z = terraceAt(cx, cy);
    M('Bridges').obox(cx, cy, ang, len, STREET_W * 2 + 1, z - 1.2, z + 0.05, 0x6f665a, 0x8f8574);
    [-1, 1].forEach((sd) => { const ox = -Math.sin(ang) * sd * (STREET_W + 0.3), oy = Math.cos(ang) * sd * (STREET_W + 0.3); M('Bridges').obox(cx + ox, cy + oy, ang, len, 0.6, z, z + 1.1, 0x5e574d); });
    [-0.3, 0.3].forEach((k) => { const px = cx + Math.cos(ang) * len * k, py = cy + Math.sin(ang) * len * k; M('Bridges').obox(px, py, ang, 3, STREET_W * 2, -9.5, z - 1.2, 0x5a544b); });   // 다리 기둥
  }
}
// ---- 성벽 + 탑: 다각형, 성문 자리는 비운다
const TOWER_COL = 0x55524c, WALL_COL = 0x625e57, WALL_TOP = 0x6e6a62, SPIRE = 0x2c3038;
function tower(x, y, r, z0, z1, spire) { slot('tower', x, y, z0 + 1, 0, r * 2, r * 2, z1 - z0 - 1, spire ? 'spire' : 'flat'); M('Walls').cyl(x, y, r, z0, z1, TOWER_COL, 10); M('Walls').cyl(x, y, r + 0.4, z1 - 0.6, z1 + 0.6, WALL_TOP, 10); if (spire) M('Walls').cone(x, y, r + 0.6, z1 + 0.6, z1 + r * 2.2, SPIRE, 10); obstacles.push([x, y, r + 0.3]); }
function ringWall(R, n, hgt, gates, gateW, ofs) {
  const pts = []; for (let i = 0; i < n; i++) { const a = 2 * Math.PI * i / n + (ofs || 0), c = Math.cos(a), sn = Math.sin(a), rr = R === R_OUT ? R : edgeR(R === R_CORE ? R_CORE : R_MID, c, sn, R === R_CORE ? 1 : 2) + (R - (R === R_CORE ? R_CORE : R_MID)); pts.push([rr * c, rr * sn]); }   // 성벽은 언덕 가장자리를 따라
  const isGate = (x, y) => gates.some((g) => Math.hypot(x - g[0], y - g[1]) < gateW);
  for (let i = 0; i < n; i++) {
    const a = pts[i], b = pts[(i + 1) % n], L = Math.hypot(b[0] - a[0], b[1] - a[1]), ang = Math.atan2(b[1] - a[1], b[0] - a[0]), steps = Math.ceil(L / 3);
    { const mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2; slot('wall', mx, my, terraceAt(mx * 0.97, my * 0.97), ang, L, 3, hgt, 'R' + R); }   // 한 변 (성문 자리는 gate 로 따로)
    for (let k = 0; k < steps; k++) {
      const t0 = k / steps, t1 = (k + 1) / steps, x = a[0] + (b[0] - a[0]) * (t0 + t1) / 2, y = a[1] + (b[1] - a[1]) * (t0 + t1) / 2;
      if (isGate(x, y)) continue;
      const g = Math.min(heightAt(x, y), terraceAt(x, y)), top = Math.max(terraceAt(x * 0.97, y * 0.97), terraceAt(x, y)) + hgt;
      M('Walls').obox(x, y, ang, L / steps + 0.05, 3, g - 1, top, WALL_COL, WALL_TOP);
      if (k % 2 === 0) M('Walls').obox(x + Math.cos(ang + Math.PI / 2) * 1.2, y + Math.sin(ang + Math.PI / 2) * 1.2, ang, 1.3, 0.6, top, top + 1.1, WALL_COL);   // 성가퀴
      obstacles.push([x, y, 1.9]);
    }
    if (!isGate(a[0], a[1])) { const z0 = Math.min(heightAt(a[0], a[1]), terraceAt(a[0], a[1])) - 1, zt = Math.max(terraceAt(a[0] * 0.97, a[1] * 0.97), terraceAt(a[0], a[1])) + hgt + 4; tower(a[0], a[1], 3.4, z0, zt, i % 2 === 0); }
  }
  gates.forEach(([gx, gy]) => {   // 성문: 양쪽 큰 탑 + 위 다리 (지나갈 수 있게 높이 띄운다)
    const ang = Math.atan2(gy, gx) + Math.PI / 2, ox = Math.cos(ang) * (gateW + 1), oy = Math.sin(ang) * (gateW + 1), zt = Math.max(terraceAt(gx * 0.97, gy * 0.97), terraceAt(gx, gy));
    slot('gate', gx, gy, terraceAt(gx, gy), ang, gateW * 2, 4, hgt + 7, 'R' + R);
    tower(gx + ox, gy + oy, 4.6, terraceAt(gx + ox, gy + oy) - 1, zt + hgt + 7, true); tower(gx - ox, gy - oy, 4.6, terraceAt(gx - ox, gy - oy) - 1, zt + hgt + 7, true);
    M('Walls').obox(gx, gy, ang, gateW * 2 + 2, 4, zt + 6.5, zt + hgt + 2, WALL_COL, WALL_TOP);
    M('Walls').obox(gx, gy, ang, gateW * 2, 0.4, zt + 6.0, zt + 6.5, 0x3a2a1c);   // 내린 쇠살문 끝
  });
}
const OBS_BUILD0 = obstacles.length;
ringWall(R_CORE, 12, 7, [[0, -R_CORE]], 6, Math.PI / 12);
ringWall(R_MID + 1, 20, 8, DIAG.map(([ux, uy]) => [ux * (R_MID + 1), uy * (R_MID + 1)]), 6.5, Math.PI / 20);
ringWall(R_OUT, 28, 10, DIAG.map(([ux, uy]) => [ux * R_OUT, uy * R_OUT]), 7, Math.PI / 28);
// ---- 대성당 (언덕 위, 정문이 남쪽)
slot('cathedral', 0, 4, Z_CORE, Math.PI / 2, 56, 36, 62, 'front=south');
{
  const z = Z_CORE, ST = 0x4f4d52, ST2 = 0x5d5a5e, RF = 0x2e333c, GL = 0xf0b860;
  const C = (cx, cy, ang, len, wid, h, roofH) => { M('Cathedral').obox(cx, cy, ang, len, wid, z - 0.5, z + h, ST, ST2); if (roofH) M('Cathedral').roof(cx, cy, ang, len + 1, wid + 1, z + h, roofH, RF, ST); };
  C(0, 4, Math.PI / 2, 44, 26, 11, 4);          // 옆 복도
  C(0, 4, Math.PI / 2, 46, 15, 22, 9);          // 신랑 (가운데 높은 몸채)
  C(0, 12, 0, 36, 12, 22, 9);                   // 가로 날개
  M('Cathedral').cyl(0, 27, 8, z - 0.5, z + 20, ST, 14); M('Cathedral').cone(0, 27, 8.6, z + 20, z + 30, RF, 14);   // 뒤 둥근 끝
  [-1, 1].forEach((sd) => {   // 앞 쌍탑 + 뾰족 지붕
    M('Cathedral').obox(sd * 8.5, -20, 0, 8, 8, z - 0.5, z + 38, ST, ST2); M('Cathedral').cone(sd * 8.5, -20, 5.6, z + 38, z + 62, RF, 8);
    for (let k = 0; k < 4; k++) M('Cathedral').cone(sd * 8.5 + (k & 1 ? 3.4 : -3.4), -20 + (k & 2 ? 3.4 : -3.4), 0.9, z + 38, z + 44, RF, 6);
    obstacles.push([sd * 8.5, -20, 5.2]);
  });
  M('Cathedral').cone(0, 12, 4.5, z + 31, z + 58, RF, 8);   // 가운데 첨탑
  M('Cathedral').obox(0, -24.3, 0, 7, 0.4, z + 12, z + 19, GL); M('Cathedral').obox(0, -24.3, 0, 3.4, 0.5, z, z + 7, 0x2a1d14);   // 장미창 빛, 정문
  for (let k = -2; k <= 2; k++) [-1, 1].forEach((sd) => M('Cathedral').obox(sd * 13.2, 4 + k * 8, Math.PI / 2, 2.2, 0.4, z + 4, z + 9, GL));   // 옆 창
  for (let k = -2; k <= 2; k++) obstacles.push([0, 4 + k * 9, 13.5]);
  obstacles.push([0, 12, 18 * 0.5]); obstacles.push([-12, 12, 6]); obstacles.push([12, 12, 6]); obstacles.push([0, 27, 8.5]);
}
// ---- 집: 고리 줄을 따라 길을 보며 빽빽이
const ROOFS = [0x343a44, 0x3d434d, 0x5a3c30, 0x4a3328, 0x2f343c], WALLS = [0xb8ab90, 0x9f927a, 0x8a7a62, 0xa69a86, 0x6f655a];
function houseOk(x, y, rad) {
  const r = Math.hypot(x, y);
  if (r < edgeR(R_CORE, x, y, 1) + 10 || Math.abs(r - edgeR(R_MID, x, y, 2) - 1) < 10 + rad || r > R_OUT - 7 - rad) return false;
  if (roadDist(x, y) < STREET_W + 2.2 + rad) return false;
  if (riverDist(x, y) < BANK + 3 + rad) return false;
  if (inPlaza(x, y, rad)) return false;
  for (const [ux, uy] of DIAG) { const along = x * ux + y * uy, side = Math.abs(-x * uy + y * ux); if (side < 12 + rad && along > R_MID - 22 && along < R_MID + 26) return false; }
  if (Math.abs(x) < 12 + rad && y < 0 && r < 100) return false;
  return true;
}
function house(x, y, ang, len, wid, floors) {
  const z = Math.min(...[[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]) => terraceAt(x + Math.cos(ang) * len / 2 * a - Math.sin(ang) * wid / 2 * b, y + Math.sin(ang) * len / 2 * a + Math.cos(ang) * wid / 2 * b))), h = 3.2 * floors + 0.6, wc = WALLS[Math.floor(rnd() * WALLS.length)], rc = ROOFS[Math.floor(rnd() * ROOFS.length)];
  slot('house', x, y, z, ang, len, wid, h, floors);
  M('Houses').obox(x, y, ang, len, wid, z - 0.6, z + h, wc);
  if (floors > 1) M('Houses').obox(x, y, ang, len + 0.6, wid + 0.6, z + 3.2, z + 3.5, 0x4a3a2c);   // 층 사이 나무띠
  M('Houses').roof(x, y, ang, len + 0.8, wid + 1, z + h, 2.2 + wid * 0.35, rc, wc);
  if (rnd() < 0.35) M('Houses').obox(x + Math.cos(ang) * len * 0.3, y + Math.sin(ang) * len * 0.3, 0, 0.9, 0.9, z + h, z + h + 3.2, 0x4a4540);   // 굴뚝
  const k = Math.max(0, len / 2 - wid / 2);
  obstacles.push([x + Math.cos(ang) * k, y + Math.sin(ang) * k, wid / 2 + 0.4]); obstacles.push([x - Math.cos(ang) * k, y - Math.sin(ang) * k, wid / 2 + 0.4]); if (k > wid) obstacles.push([x, y, wid / 2 + 0.4]);
}
let houseCount = 0;
[76, 88, 100, 128, 152, 164, 176, 188, 200].forEach((R) => {
  let a = rnd() * 0.2;
  while (a < 2 * Math.PI) {
    const len = 7 + rnd() * 4, wid = 5.5 + rnd() * 1.5, rr = R + (rnd() - 0.5) * 3, x = rr * Math.cos(a), y = rr * Math.sin(a);
    if (houseOk(x, y, len / 2)) { house(x, y, a + Math.PI / 2 + (rnd() - 0.5) * 0.25, len, wid, R < R_MID ? (rnd() < 0.6 ? 3 : 2) : (rnd() < 0.5 ? 2 : 1)); houseCount++; }
    a += (len + 1.2 + rnd() * 2.5) / R;
  }
});
// ---- 길가 횃불 (등불 기둥)
for (const s of ROADS) {
  const L = Math.hypot(s[1][0] - s[0][0], s[1][1] - s[0][1]); if (L < 20) continue;
  const ang = Math.atan2(s[1][1] - s[0][1], s[1][0] - s[0][0]);
  for (let t = 10; t < L; t += 28) { const x = s[0][0] + Math.cos(ang) * t - Math.sin(ang) * (STREET_W + 0.8), y = s[0][1] + Math.sin(ang) * t + Math.cos(ang) * (STREET_W + 0.8); if (riverDist(x, y) < BANK + 1 || Math.hypot(x, y) > R_OUT + 30) continue; const z = terraceAt(x, y); slot('torch', x, y, z, ang); M('Props').cyl(x, y, 0.15, z, z + 3, 0x2b241e, 5); M('Props').obox(x, y, 0, 0.5, 0.5, z + 3, z + 3.6, 0xffa040); }
}
// 광장: 우물
PLAZAS.forEach(([x, y, pr]) => { const z = terraceAt(x, y); slot('plaza', x, y, z, 0, pr * 2, pr * 2, 0, 'well'); M('Props').cyl(x, y, 2.2, z - 0.2, z + 0.9, 0x6a655c, 12); M('Props').cyl(x, y, 1.6, z + 0.9, z + 0.95, 0x2f5566, 12); obstacles.push([x, y, 2.4]); });
if (!BUILD) obstacles.length = OBS_BUILD0;   // 건물 장애물은 건물을 붙일 때 같이 넣는다
// ---- 성 밖: 침엽수 숲, 바위
function pine(x, y) { const z = heightAt(x, y); M('Trees').cyl(x, y, 0.35, z, z + 2, 0x4a3426, 5); M('Trees').cone(x, y, 2.4, z + 1.4, z + 7.5, 0x2c4a30, 6); M('Trees').cone(x, y, 1.7, z + 4.5, z + 9.5, 0x2f5233, 6); obstacles.push([x, y, 0.7]); }
{
  const placed = [], okSpot = (x, y, gap) => placed.every((p) => Math.hypot(p[0] - x, p[1] - y) > gap);
  for (let g = 0; g < 26; g++) {
    const a = rnd() * Math.PI * 2, r = R_OUT + 22 + rnd() * 40, gx = Math.max(-280, Math.min(280, r * Math.cos(a) * 1.15)), gy = Math.max(-280, Math.min(280, r * Math.sin(a) * 1.15));
    for (let k = 0; k < 14; k++) {
      const x = gx + (rnd() - 0.5) * 34, y = gy + (rnd() - 0.5) * 34;
      if (Math.hypot(x, y) < R_OUT + 12 || roadDist(x, y) < 8 || riverDist(x, y) < BANK + 4 || Math.abs(x) > 292 || Math.abs(y) > 292) continue;
      if (STARTS.some((s) => Math.hypot(s[1] - x, s[2] - y) < 22) || !okSpot(x, y, 4.5)) continue;
      placed.push([x, y]); pine(x, y);
    }
  }

}
// ---- 출발 야영지 4곳: 깃대, 천막
STARTS.forEach(([n, x, y, c]) => {
  const z = heightAt(x, y); M('Starts').cyl(x, y, 0.3, z, z + 10, 0xdddddd, 6); M('Starts').obox(x + 2.6, y, 0, 4.6, 0.2, z + 7, z + 10, c); M('Starts').cyl(x, y, 6, z - 0.4, z + 0.1, c, 16); obstacles.push([x, y, 0.4]);
  const gx = -Math.sign(x), gy = -Math.sign(y);
  [[9, 0], [0, 9], [7, 7]].forEach(([dx, dy]) => { const sx = x - gx * dx + gx * 0 + (dx ? 0 : 0), sy = y - gy * dy; M('Starts').roof(sx, sy, Math.atan2(-y, -x), 4, 3.4, heightAt(sx, sy), 2.4, shade(c, 0.7), c); obstacles.push([sx, sy, 2]); });
});
const ZONE_OUT = [['대성당_언덕', 0, 0], ['가운데_시가지', 0, -95], ['바깥_시가지', 0, -190], ['성_밖', 0, -265]];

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
  const GC = 2, n = S / GC + 1;
  let t = '# 땅 높이 표 (엔진 좌표, Z-up, m). tools/make_game2_map.js 가 만든다. 맵 ' + SIZE + ' x ' + SIZE + ' m, 가운데(성터)가 원점. 0 보다 낮은 곳은 물(걸을 수 없음)\n';
  t += 'size ' + n + ' ' + n + '\norigin ' + (-H2 * K) + ' ' + (-H2 * K) + '\ncell ' + (GC * K) + '\n';
  for (let r = 0; r < n; r++) { const row = []; for (let c = 0; c < n; c++) row.push(heightAt(-H2 + c * GC, -H2 + r * GC).toFixed(2)); t += row.join(' ') + '\n'; }
  fs.writeFileSync(path.join(outDir, 'ground.txt'), t);
}
fs.writeFileSync(path.join(outDir, 'obstacles.txt'), '# 원 장애물: x y 반지름 (엔진 좌표, m). tools/make_game2_map.js 가 만든다\n' + obstacles.map((o) => o.map((v) => (v * K).toFixed(2)).join(' ')).join('\n') + '\n');
{
  let t = '# 맵 ' + SIZE + ' m 성곽 도시\n# 구역: 번호 이름 열 행 가운데x 가운데y (층별, 열·행은 0). 출발: start 이름 x y\n';
  ZONE_OUT.forEach(([nm, cx, cy], i) => { t += 'zone ' + i + ' ' + nm + ' 0 0 ' + +(cx * K).toFixed(2) + ' ' + +(cy * K).toFixed(2) + '\n'; });
  STARTS.forEach(([n, x, y]) => { t += 'start ' + n + ' ' + +(x * K).toFixed(2) + ' ' + +(y * K).toFixed(2) + '\n'; });
  fs.writeFileSync(path.join(outDir, 'zones.txt'), t);
}
{
  let t = '# 건물 자리 (엔진 좌표, Z-up, m). tools/make_game2_map.js 가 만든다. 건물 모델을 따로 만들어 이 자리에 붙인다\n';
  t += '# 종류 x y z(바닥 높이) 방향(라디안, 길이 축이 엔진 +x 에서 반시계) 길이 폭 높이 덧붙임\n';
  t += '#   wall: 성벽 한 변(가운데, 길이 방향), 덧붙임 R=성벽 반지름 / gate: 성문(통로 폭=길이) / tower: 탑(덧붙임 spire 뾰족 지붕) / cathedral / house(덧붙임 층수) / torch / plaza(우물 광장, 길이=지름)\n';
  t += slots.map((o) => [o[0], ...o.slice(1, 8).map((v, i) => +(v * (i < 2 || i === 4 || i === 5 ? K : 1)).toFixed(3)), o[8]].join(' ')).join('\n') + '\n';
  fs.writeFileSync(path.join(outDir, 'slots.txt'), t);
}
console.log('만든 것: game2_map.glb(' + names.join(',') + '), ground.txt, obstacles.txt(' + obstacles.length + '), zones.txt, 집 ' + houseCount);
