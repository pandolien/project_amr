// game2 몬스터 디자인 모델 (기획서 6부 몬스터, 디자인 단계용 정적 모델). 캐릭터와 같은 로우폴리 방식.
//   node tools/make_game2_monsters.js [출력 폴더]   (기본: Data/Object/game2/monsters)
// 좌표: 엔진 좌표(Z-up, m), 발이 z=0, 앞이 +Y. 사람 키 약 1.75 m 기준.
// 세 계열: 야수(사냥꾼 숲), 산적(강변 어촌·길목), 언데드(수도원·성터 밤).
'use strict';
const fs = require('fs');
const path = require('path');
const { Mesh, writeGlb } = require('./make_game2_characters.js');
const outDir = process.argv[2] || path.join(__dirname, '..', 'Data', 'Object', 'game2', 'monsters');
fs.mkdirSync(outDir, { recursive: true });

// ---------------------------------------------------------------- 도형 더하기
// 타원체 (가운데, 반지름 x/y/z)
Mesh.prototype.ell = function (cx, cy, cz, rx, ry, rz, col, W, H) {
  W = W || 10; H = H || 7;
  const pt = (i, j) => { const th = Math.PI * j / H, ph = 2 * Math.PI * i / W; return [cx + rx * Math.sin(th) * Math.cos(ph), cy + ry * Math.sin(th) * Math.sin(ph), cz + rz * Math.cos(th)]; };
  for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) { const a = pt(i, j), b = pt(i + 1, j), c = pt(i + 1, j + 1), d = pt(i, j + 1); if (j > 0) this.tri(a, b, d, col); if (j < H - 1) this.tri(b, c, d, col); }
};
// 두 점 사이 굵기가 변하는 막대 (끝 r1, 끝에 공 없음). 뿔·이빨·꼬리·다리
Mesh.prototype.seg = function (a, b, r0, r1, col, n) {
  n = n || 8;
  const d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], L = Math.hypot(d[0], d[1], d[2]);
  const w = d.map((v) => v / L), t = Math.abs(w[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  let u = [w[1] * t[2] - w[2] * t[1], w[2] * t[0] - w[0] * t[2], w[0] * t[1] - w[1] * t[0]]; const ul = Math.hypot(...u); u = u.map((v) => v / ul);
  const v2 = [w[1] * u[2] - w[2] * u[1], w[2] * u[0] - w[0] * u[2], w[0] * u[1] - w[1] * u[0]];
  const P = (o, r, ang) => [0, 1, 2].map((k) => o[k] + r * (Math.cos(ang) * u[k] + Math.sin(ang) * v2[k]));
  for (let i = 0; i < n; i++) {
    const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
    if (r1 > 1e-4) this.quad(P(a, r0, a0), P(a, r0, a1), P(b, r1, a1), P(b, r1, a0), col);
    else this.tri(P(a, r0, a0), P(a, r0, a1), b, col);
  }
};
// 납작한 판 (두께 없이 양면): 날, 천 조각
Mesh.prototype.plate = function (a, b, c, d, col) { this.quad(a, b, c, d, col); this.quad(d, c, b, a, col); };
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const lerp = (a, b, t) => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];

// ---------------------------------------------------------------- 네발 짐승 공통
// spec: 몸통 크기, 다리 위치, 색. 다리는 무릎을 살짝 굽힌 두 마디
function legs4(m, s) {
  const { hx, fy, by, hz, r, col, paw } = s;   // hx 좌우 간격, fy 앞다리 y, by 뒷다리 y, hz 어깨 높이
  [[hx, fy, 1], [-hx, fy, 1], [hx, by, -1], [-hx, by, -1]].forEach(([x, y, f]) => {
    const top = [x, y, hz], knee = [x * 1.02, y - 0.04 * f, hz * 0.48], foot = [x, y + 0.03, 0.04];
    m.seg(top, knee, r, r * 0.75, col); m.ball(...knee, r * 0.75, col); m.seg(knee, foot, r * 0.75, r * 0.6, col);
    m.ell(x, y + 0.04, 0.04, r * 0.85, r * 1.2, 0.045, paw || col, 8, 4);
  });
}

// ---------------------------------------------------------------- 야수 1: 늑대 (잡몹, 무리형 B2)
// 사용자 참고 그림(2026-12-17) 기준: 어깨 0.8 m 회색 늑대. 등은 짙은 회색 안장 무늬, 옆구리는 회갈색, 배·다리 안쪽·주둥이·뺨은 크림색,
// 목과 어깨를 덮는 두꺼운 갈기, 가슴은 깊고 허리는 잘록, 다리는 길고 발이 큼, 숱 많은 꼬리(끝은 검게), 옅게 빛나는 푸른 눈,
// 이마와 옆구리·앞다리에 긁힌 흉터. 귀는 세우고 가장자리가 검다. alpha = 우두머리(더 크고 어둡고 갈기가 큼).
// 몸 단면을 이어 붙이는 loft: secs = [{y, z, rx, rz}], 색은 단면 위치(위/옆/아래)로 고른다
Mesh.prototype.loftY = function (secs, colOf, n) {
  n = n || 14;
  const P = (s, i) => { const a = 2 * Math.PI * i / n; return [s.x || 0 + 0, s.y, s.z].map((v, k) => k === 0 ? (s.x || 0) + s.rx * Math.cos(a) : k === 2 ? s.z + s.rz * Math.sin(a) : (s.y + (s.dy || 0) * Math.sin(a))); };
  for (let j = 0; j + 1 < secs.length; j++) for (let i = 0; i < n; i++) {
    const a = 2 * Math.PI * (i + 0.5) / n, c = colOf(Math.sin(a), Math.cos(a), j);
    this.quad(P(secs[j], i + 1), P(secs[j], i), P(secs[j + 1], i), P(secs[j + 1], i + 1), c);
  }
  const cap = (s, flip, c) => { for (let i = 0; i < n; i++) flip ? this.tri([s.x || 0, s.y, s.z], P(s, i), P(s, i + 1), c) : this.tri([s.x || 0, s.y, s.z], P(s, i + 1), P(s, i), c); };
  cap(secs[0], false, colOf(0, 1, 0)); cap(secs[secs.length - 1], true, colOf(0, 1, secs.length - 2));
};
function wolf(alpha) {
  const m = new Mesh(), K = alpha ? 1.1 : 1;
  const SADDLE = alpha ? 0x2c2d30 : 0x47494d, GRAY = alpha ? 0x55575b : 0x86878a, TAN = alpha ? 0x6e6250 : 0x9c8b70, CREAM = alpha ? 0xa99f8c : 0xd8d0bf,
    DARK = 0x1e1e20, NOSE = 0x111111, EYE = 0x9fd8ff, SCAR = 0x7a3a34, CLAW = 0x2a2522, RUFF = alpha ? 0x6a6b6e : 0xa9a9a6;
  const S = (p) => p.map((v) => v * K);
  // 몸통: 엉덩이 → 잘록한 허리 → 깊은 가슴 → 목 (단면을 이어 붙임). 위는 안장 무늬, 옆은 회색, 아래는 크림
  const furCol = (up, side, j) => up > 0.55 ? SADDLE : up > -0.05 ? (side > 0.85 || side < -0.85 ? GRAY : (j > 3 ? GRAY : TAN)) : up > -0.6 ? TAN : CREAM;
  const body = [
    { y: -0.64, z: 0.69, rx: 0.06, rz: 0.06 }, { y: -0.58, z: 0.69, rx: 0.12, rz: 0.13 }, { y: -0.46, z: 0.69, rx: 0.145, rz: 0.155 },
    { y: -0.3, z: 0.71, rx: 0.135, rz: 0.12 }, { y: -0.12, z: 0.7, rx: 0.15, rz: 0.17 }, { y: 0.06, z: 0.67, rx: 0.17, rz: 0.23 },
    { y: 0.24, z: 0.67, rx: 0.165, rz: 0.25 }, { y: 0.36, z: 0.73, rx: 0.14, rz: 0.21 }, { y: 0.45, z: 0.86, rx: 0.125, rz: 0.15 },
    { y: 0.53, z: 0.98, rx: 0.105, rz: 0.11 }, { y: 0.58, z: 1.04, rx: 0.08, rz: 0.08 },
  ].map((s) => ({ y: s.y * K, z: s.z * K, rx: s.rx * K, rz: s.rz * K }));
  m.loftY(body, furCol, 16);
  // 목·어깨 갈기: 뒤로 눕힌 털 뭉치 (목을 두껍게 덮는다)
  for (let r = 0; r < 3; r++) for (let i = 0; i < 11; i++) {
    const a = -Math.PI * 0.2 + Math.PI * 1.4 * i / 10, y = 0.54 - r * 0.09, z = 0.98 - r * 0.1, rad = 0.1 + r * 0.04;
    const base = [rad * Math.cos(a), y, z + rad * 0.9 * Math.sin(a)], tip = [rad * 1.15 * Math.cos(a), y - 0.12, z + rad * 0.95 * Math.sin(a) - 0.05];
    m.seg(S(base), S(tip), 0.065 * K, 0.01 * K, Math.sin(a) > 0.5 ? SADDLE : (Math.sin(a) < -0.3 ? CREAM : RUFF), 6);
  }
  // 엉덩이·옆구리 털 끝 (실루엣을 거칠게)
  [[0.14, -0.5, 0.6], [-0.14, -0.5, 0.6], [0.16, 0.1, 0.5], [-0.16, 0.1, 0.5], [0.12, -0.25, 0.62], [-0.12, -0.25, 0.62]].forEach((p) => m.seg(S(p), S([p[0] * 1.05, p[1] - 0.1, p[2] - 0.09]), 0.04 * K, 0, TAN, 5));
  // 다리: 앞다리(어깨→팔꿈치→손목→발), 뒷다리(엉덩이→무릎→발목(뒤로 꺾임)→발). 위는 회갈색, 아래는 크림
  const leg = (pts, r0, isFront) => {
    const p = pts.map(S);
    m.seg(p[0], p[1], r0 * K, r0 * 0.75 * K, TAN); m.ball(...p[1], r0 * 0.75 * K, TAN);
    m.seg(p[1], p[2], r0 * 0.75 * K, r0 * 0.5 * K, CREAM); m.ball(...p[2], r0 * 0.5 * K, CREAM);
    m.seg(p[2], p[3], r0 * 0.5 * K, r0 * 0.45 * K, CREAM);
    m.ell(p[3][0], p[3][1] + 0.03 * K, 0.035 * K, 0.045 * K, 0.07 * K, 0.035 * K, CREAM, 8, 4);   // 큰 발
    for (let k = -1; k <= 1; k++) m.seg([p[3][0] + k * 0.022 * K, p[3][1] + 0.08 * K, 0.025 * K], [p[3][0] + k * 0.024 * K, p[3][1] + 0.11 * K, 0.005], 0.008 * K, 0, CLAW, 4);
    if (isFront) m.seg(p[1], [p[1][0], p[1][1] - 0.06, p[1][2] - 0.08], 0.035 * K, 0, CREAM, 5);   // 팔꿈치 뒤 털
  };
  [1, -1].forEach((s) => {
    leg([[0.1 * s, 0.26, 0.62], [0.1 * s, 0.2, 0.4], [0.09 * s, 0.25, 0.14], [0.09 * s, 0.26, 0.04]], 0.075, true);
    leg([[0.11 * s, -0.5, 0.66], [0.13 * s, -0.36, 0.44], [0.11 * s, -0.58, 0.2], [0.1 * s, -0.54, 0.04]], 0.09, false);
  });
  // 꼬리: 숱 많고 아래로 늘어진다, 끝은 검다
  const tail = [{ y: -0.62, z: 0.68, rx: 0.045, rz: 0.045 }, { y: -0.74, z: 0.6, rx: 0.075, rz: 0.08 }, { y: -0.84, z: 0.48, rx: 0.09, rz: 0.095 },
    { y: -0.9, z: 0.36, rx: 0.08, rz: 0.08 }, { y: -0.92, z: 0.27, rx: 0.05, rz: 0.05 }, { y: -0.92, z: 0.21, rx: 0.01, rz: 0.01 }].map((s) => ({ y: s.y * K, z: s.z * K, rx: s.rx * K, rz: s.rz * K }));
  m.loftY(tail, (up, side, j) => j >= 3 ? DARK : up > 0.3 ? SADDLE : GRAY, 10);
  // 머리: 넓은 머리뼈, 크림색 뺨, 길게 좁아지는 주둥이, 검은 코, 세운 귀(가장자리 검게), 빛나는 푸른 눈
  const HS = 1.3, H = (x, y, z) => S([x * HS, 0.66 + (y - 0.62) * HS, 1.08 + (z - 1.0) * HS]);
  m.ell(...H(0, 0.62, 1.0), 0.105 * K * HS, 0.12 * K * HS, 0.095 * K * HS, GRAY, 12, 8);
  m.ell(...H(0, 0.6, 1.05), 0.08 * K * HS, 0.1 * K * HS, 0.06 * K * HS, SADDLE, 10, 6);                     // 이마 위 짙은 털
  [1, -1].forEach((s) => m.ell(...H(0.075 * s, 0.63, 0.95), 0.06 * K * HS, 0.08 * K * HS, 0.055 * K * HS, CREAM, 8, 6));   // 뺨 털
  const muz = [{ y: 0.68, z: 0.975, rx: 0.07, rz: 0.06 }, { y: 0.76, z: 0.96, rx: 0.05, rz: 0.045 }, { y: 0.84, z: 0.945, rx: 0.033, rz: 0.032 }, { y: 0.865, z: 0.943, rx: 0.02, rz: 0.02 }].map((s) => { const q = H(0, s.y, s.z); return { y: q[1], z: q[2], rx: s.rx * K * HS, rz: s.rz * K * HS }; });
  m.loftY(muz, (up) => up > 0.5 ? GRAY : CREAM, 10);
  m.ell(...H(0, 0.865, 0.955), 0.022 * K * HS, 0.02 * K * HS, 0.018 * K * HS, NOSE, 8, 4);
  m.seg(H(0, 0.68, 0.93), H(0, 0.83, 0.915), 0.038 * K * HS, 0.018 * K * HS, CREAM, 8);                // 아래턱
  m.seg(H(0.035, 0.7, 0.935), H(0.028, 0.84, 0.925), 0.006 * K * HS, 0.004 * K * HS, DARK, 4); m.seg(H(-0.035, 0.7, 0.935), H(-0.028, 0.84, 0.925), 0.006 * K * HS, 0.004 * K * HS, DARK, 4);   // 입술 선
  [1, -1].forEach((s) => {
    m.ell(...H(0.047 * s, 0.712, 1.02), 0.02 * K * HS, 0.01 * K * HS, 0.012 * K * HS, EYE, 8, 4);          // 눈 (빛남)
    m.seg(H(0.055 * s, 0.6, 1.07), H(0.075 * s, 0.585, 1.17), 0.036 * K * HS, 0, DARK, 6);            // 귀 바깥(검은 테)
    m.seg(H(0.055 * s, 0.607, 1.07), H(0.073 * s, 0.594, 1.155), 0.026 * K * HS, 0, CREAM, 6);        // 귀 안
  });
  // 흉터: 이마, 옆구리, 앞다리
  m.seg(H(0.055, 0.66, 1.075), H(0.08, 0.6, 1.04), 0.006 * K, 0.006 * K, SCAR, 4);
  m.seg(H(0.158, 0.05, 0.75), H(0.17, -0.1, 0.62), 0.007 * K, 0.007 * K, SCAR, 4); m.seg(H(0.16, 0.12, 0.72), H(0.172, 0.0, 0.58), 0.007 * K, 0.007 * K, SCAR, 4);
  m.seg(H(0.13, 0.23, 0.5), H(0.12, 0.2, 0.42), 0.006 * K, 0.006 * K, SCAR, 4);
  return m;
}
// ---------------------------------------------------------------- 야수 2: 전쟁 멧돼지 (돌진형 B1)
// 사용자 참고 그림(2026-12-17) 기준: 어깨 약 1.2 m 의 거대한 멧돼지. 검갈색 뻣뻣한 털, 등줄기에 솟은 갈기, 위로 크게 휜 엄니(쇠고리 두 개),
// 아래 작은 엄니, 벌린 입, 주황빛 눈, 어깨에 가시 박힌 쇠 어깨갑옷 + 등 판, 가죽 띠·쇠사슬·사슬 갑옷 자락, 등에 박힌 화살과 부러진 창(해진 깃발), 흉터.
Mesh.prototype.shell = function (cx, cy, cz, rx, ry, rz, col, tilt) {   // 위쪽 반 껍데기 (갑옷 판). tilt: 바깥쪽(x)으로 기울임
  const W = 12, H = 4; tilt = tilt || 0;
  const pt = (i, j) => { const th = (Math.PI / 2) * j / H, ph = 2 * Math.PI * i / W; const x = rx * Math.sin(th) * Math.cos(ph), z = rz * Math.cos(th); return [cx + x * Math.cos(tilt) + z * Math.sin(tilt), cy + ry * Math.sin(th) * Math.sin(ph), cz - x * Math.sin(tilt) + z * Math.cos(tilt)]; };
  for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) { const a = pt(i, j), b = pt(i + 1, j), c = pt(i + 1, j + 1), d = pt(i, j + 1); this.quad(a, b, c, d, col); this.quad(d, c, b, a, col); }
  return (u, v) => pt(u * W, v * H);
};
Mesh.prototype.ring = function (y, z, rx, rz, w, col, n) { this.loftY([{ y: y - w / 2, z, rx, rz }, { y: y + w / 2, z, rx, rz }], () => col, n || 16); };
function spike(m, base, dir, len, r, col) { m.seg(base, [base[0] + dir[0] * len, base[1] + dir[1] * len, base[2] + dir[2] * len], r, 0, col, 6); }
function stuckArrow(m, at, dir, len, wood, feath) {
  const tip = [at[0] + dir[0] * len, at[1] + dir[1] * len, at[2] + dir[2] * len];
  m.seg(at, tip, 0.012, 0.012, wood, 5);
  m.plate(tip, [tip[0] + 0.03, tip[1] + dir[1] * 0.08, tip[2] + 0.02], [tip[0], tip[1] + dir[1] * 0.14, tip[2] + 0.06], [tip[0] - 0.03, tip[1] + dir[1] * 0.08, tip[2] + 0.02], feath);
}
function boar() {
  const m = new Mesh();
  const HIDE = 0x3e3026, HIDE2 = 0x52402f, BRISTLE = 0x201812, SNOUT = 0xa86e66, MOUTH = 0x5a1e22, TUSK = 0xe8dcbc, EYE = 0xff9a2a, HOOF = 0x15110e,
    IRON = 0x6f7278, IRON2 = 0x8c9096, RUST = 0x7a5238, LEATHER = 0x5a3a24, MAIL = 0x5c6066, WOOD = 0x7a5a38, FEATH = 0xd0d0d0, SCAR = 0x8a2f2a, CLOTH = 0x8f8a78;
  const hideCol = (up, side, j) => up > 0.6 ? HIDE : up < -0.6 ? HIDE : HIDE2;
  m.loftY([{ y: -0.98, z: 0.8, rx: 0.1, rz: 0.1 }, { y: -0.88, z: 0.82, rx: 0.32, rz: 0.34 }, { y: -0.58, z: 0.85, rx: 0.42, rz: 0.42 }, { y: -0.2, z: 0.9, rx: 0.46, rz: 0.5 },
    { y: 0.15, z: 0.95, rx: 0.48, rz: 0.58 }, { y: 0.45, z: 0.95, rx: 0.43, rz: 0.52 }, { y: 0.68, z: 0.86, rx: 0.33, rz: 0.4 }, { y: 0.82, z: 0.82, rx: 0.25, rz: 0.3 }], hideCol, 16);
  // 다리: 짧고 굵다, 발굽
  [1, -1].forEach((s) => {
    [[[0.26 * s, 0.32, 0.72], [0.27 * s, 0.38, 0.36], [0.26 * s, 0.42, 0.06]], [[0.28 * s, -0.62, 0.78], [0.29 * s, -0.78, 0.42], [0.27 * s, -0.64, 0.06]]].forEach((L) => {
      m.seg(L[0], L[1], 0.16, 0.12, HIDE2); m.ball(...L[1], 0.12, HIDE2); m.seg(L[1], L[2], 0.12, 0.09, HIDE);
      m.seg([L[2][0], L[2][1], 0.08], [L[2][0], L[2][1] + 0.08, 0.0], 0.1, 0.06, HOOF, 6);
    });
  });
  // 머리·주둥이·코
  m.ell(0, 0.92, 0.84, 0.3, 0.36, 0.34, HIDE2, 12, 8); m.ell(0, 0.85, 1.0, 0.24, 0.3, 0.2, BRISTLE, 10, 6);
  m.loftY([{ y: 1.05, z: 0.74, rx: 0.2, rz: 0.2 }, { y: 1.25, z: 0.66, rx: 0.16, rz: 0.15 }, { y: 1.4, z: 0.6, rx: 0.13, rz: 0.12 }], (up) => up > 0 ? HIDE2 : HIDE, 12);
  m.ell(0, 1.41, 0.6, 0.13, 0.03, 0.11, SNOUT, 12, 6);
  [1, -1].forEach((s) => m.ell(0.045 * s, 1.44, 0.6, 0.025, 0.01, 0.035, 0x2a1212, 6, 4));
  m.seg([0, 1.05, 0.58], [0, 1.32, 0.46], 0.13, 0.09, MOUTH); m.seg([0, 1.05, 0.52], [0, 1.3, 0.4], 0.12, 0.08, HIDE);   // 벌린 입과 아래턱
  [1, -1].forEach((s) => {
    // 큰 엄니: 입가에서 옆으로 나와 위로 휜다, 쇠고리 두 개
    const T = [[0.13 * s, 1.2, 0.58], [0.26 * s, 1.27, 0.6], [0.37 * s, 1.27, 0.76], [0.4 * s, 1.17, 0.98], [0.36 * s, 1.06, 1.12]];
    for (let i = 0; i + 1 < T.length; i++) m.seg(T[i], T[i + 1], 0.06 - i * 0.013, i === T.length - 2 ? 0 : 0.06 - (i + 1) * 0.013, TUSK, 8);
    [lerp(T[1], T[2], 0.3), lerp(T[2], T[3], 0.4)].forEach((c) => m.ball(...c, 0.058, IRON2));
    m.seg([0.07 * s, 1.3, 0.44], [0.1 * s, 1.36, 0.58], 0.025, 0, TUSK, 6);   // 아래 작은 엄니
    m.ell(0.16 * s, 1.08, 0.92, 0.035, 0.02, 0.025, EYE, 8, 4);              // 주황빛 눈
    m.seg([0.17 * s, 0.82, 1.02], [0.3 * s, 0.72, 1.2], 0.08, 0, HIDE, 6);    // 귀
    m.seg([0.1 * s, 1.15, 0.86], [0.2 * s, 1.0, 0.98], 0.008, 0.008, SCAR, 4);
  });
  // 등 갈기: 어깨에서 가장 높이 솟음
  for (let i = 0; i < 16; i++) {
    const y = 0.7 - i * 0.1, top = 0.95 + 0.5 * Math.exp(-Math.pow((y - 0.25) / 0.45, 2)) + (y < -0.3 ? -0.05 : 0);
    [-0.12, 0, 0.12].forEach((x) => spike(m, [x, y, top - 0.12], [x * 1.5, -0.45, 1], 0.22 + (x === 0 ? 0.12 : 0) * (1 + Math.sin(i)), 0.06, BRISTLE));
  }
  // 갑옷: 양 어깨 가시 판 3겹, 등 판, 가죽 띠, 쇠사슬, 사슬 자락
  [1, -1].forEach((s) => {
    for (let k = 0; k < 3; k++) {   // 어깨 판: 납작하고 넓게, 아래로 겹쳐 내려감
      const P = m.shell(0.3 * s + 0.09 * k * s, 0.3 - k * 0.03, 1.36 - k * 0.17, 0.27, 0.32, 0.07, k === 1 ? IRON : IRON2, (0.5 + 0.35 * k) * s);
      if (k < 2) [0.15, 0.45, 0.75].forEach((u) => spike(m, P(u, 0.15), [0.6 * s, 0, 1], 0.13, 0.032, IRON2));
      [0.05, 0.3, 0.55, 0.8].forEach((u) => m.ball(...P(u, 0.95), 0.018, LEATHER));   // 리벳
    }
    m.ell(0.47 * s, 0.25, 0.88, 0.05, 0.3, 0.2, MAIL, 10, 6);           // 사슬 갑옷 자락
  });
  const B = m.shell(0, -0.25, 1.37, 0.36, 0.3, 0.1, IRON);
  [0.1, 0.35, 0.6, 0.85].forEach((u) => spike(m, B(u, 0.3), [0, 0, 1], 0.12, 0.03, IRON2));
  m.ring(-0.05, 0.92, 0.49, 0.53, 0.06, LEATHER); m.ring(-0.5, 0.86, 0.43, 0.43, 0.05, LEATHER);
  [[0.5, -0.05, 0.62], [0.45, -0.5, 0.62]].forEach((p) => m.box(p[0] - 0.02, p[1] - 0.06, p[2] - 0.06, p[0] + 0.02, p[1] + 0.06, p[2] + 0.06, IRON2));   // 버클
  for (let i = 0; i < 10; i++) { const c = lerp([-0.3, 0.5, 1.35], [0.42, 0.1, 0.55], i / 9); m.ball(...c, 0.035, i % 2 ? IRON : IRON2); }   // 쇠사슬
  // 등에 박힌 화살들과 부러진 창 + 해진 깃발
  stuckArrow(m, [0.25, -0.35, 1.2], [0.3, -0.5, 0.8], 0.4, WOOD, FEATH); stuckArrow(m, [-0.3, -0.6, 1.1], [-0.4, -0.5, 0.75], 0.35, WOOD, FEATH); stuckArrow(m, [0.45, -0.1, 0.95], [0.9, -0.3, 0.3], 0.35, WOOD, FEATH);
  const sp0 = [-0.1, -0.05, 1.35], sp1 = [-0.25, -0.35, 2.1];
  m.seg(sp0, sp1, 0.02, 0.02, WOOD, 6); spike(m, sp1, [-0.15, -0.3, 0.95], 0.18, 0.03, IRON2);
  m.plate(lerp(sp0, sp1, 0.7), lerp(sp0, sp1, 0.88), [-0.3, -0.7, 1.8], [-0.24, -0.75, 1.62], CLOTH);
  [[0.47, 0.3, 0.75, 0.5, 0.05, 0.55], [-0.47, -0.4, 0.9, -0.48, -0.55, 0.72], [0.44, -0.5, 0.95, 0.45, -0.7, 0.8]].forEach(([a, b, c, d, e, f]) => m.seg([a, b, c], [d, e, f], 0.01, 0.01, SCAR, 4));
  // 꼬리 + 끝 털
  m.seg([0, -0.95, 0.85], [0, -1.15, 0.6], 0.03, 0.02, HIDE); m.seg([0, -1.15, 0.6], [0, -1.22, 0.42], 0.05, 0, BRISTLE, 6);
  return m;
}
// ---------------------------------------------------------------- 야수 3: 갑옷 곰 (정예, 사냥꾼 숲)
// 사용자 참고 그림(2026-12-17) 기준: 어깨 1.4 m 갈색 곰. 왼쪽 어깨에 가시 박힌 쇠 판 여러 겹, 등에 가죽 안장과 가시 판, 버클 달린 띠, 등에 박힌 화살,
// 얼굴·몸통의 붉은 흉터, 이빨을 드러낸 벌린 입, 흐린(다친) 왼눈. 일어서서 내려치기 + 포효(늑대 부름).
function bear() {
  const m = new Mesh();
  const FUR = 0x4e3420, FUR2 = 0x6b4a2e, FUR3 = 0x3a2616, MUZ = 0x9a7a58, NOSE = 0x161210, EYE = 0x1a1410, EYEC = 0xc9c3b8, CLAW = 0xd8d0b8, MOUTH = 0x6a2026, TOOTH = 0xefe6cf,
    IRON = 0x6f7278, IRON2 = 0x8f939a, LEATHER = 0x5e3c22, WOOD = 0x8a6238, FEATH = 0xd8d8d8, SCAR = 0x9a2c2a;
  m.loftY([{ y: -1.02, z: 0.95, rx: 0.15, rz: 0.15 }, { y: -0.9, z: 0.98, rx: 0.42, rz: 0.45 }, { y: -0.55, z: 1.0, rx: 0.5, rz: 0.52 }, { y: -0.1, z: 1.03, rx: 0.52, rz: 0.55 },
    { y: 0.3, z: 1.12, rx: 0.52, rz: 0.6 }, { y: 0.6, z: 1.12, rx: 0.44, rz: 0.48 }, { y: 0.85, z: 1.1, rx: 0.32, rz: 0.34 }], (up) => up > 0.5 ? FUR2 : up < -0.5 ? FUR3 : FUR, 16);
  m.ell(0, 0.35, 1.5, 0.4, 0.4, 0.2, FUR2);   // 어깨 혹
  // 다리: 굵고 털이 덥수룩, 큰 발과 발톱
  [[0.3, 0.5], [-0.3, 0.5], [0.32, -0.7], [-0.32, -0.7]].forEach(([x, y]) => {
    const f = y > 0;
    m.seg([x, y, 0.95], [x * 1.05, y + (f ? 0.05 : -0.1), 0.45], 0.2, 0.16, FUR); m.ball(x * 1.05, y + (f ? 0.05 : -0.1), 0.45, 0.16, FUR);
    m.seg([x * 1.05, y + (f ? 0.05 : -0.1), 0.45], [x, y + 0.05, 0.08], 0.16, 0.14, FUR3);
    m.ell(x, y + 0.12, 0.06, 0.15, 0.2, 0.07, FUR3, 10, 5);
    for (let k = -2; k <= 2; k++) m.seg([x + k * 0.05, y + 0.28, 0.06], [x + k * 0.055, y + 0.38, 0.0], 0.02, 0, CLAW, 5);
  });
  // 머리: 넓은 머리, 둥근 귀, 주둥이, 벌린 입과 송곳니
  m.ell(0, 1.02, 1.18, 0.27, 0.27, 0.25, FUR2, 12, 8);
  m.loftY([{ y: 1.15, z: 1.12, rx: 0.15, rz: 0.13 }, { y: 1.35, z: 1.06, rx: 0.11, rz: 0.09 }, { y: 1.44, z: 1.05, rx: 0.08, rz: 0.07 }], () => MUZ, 12);
  m.ell(0, 1.45, 1.07, 0.065, 0.035, 0.045, NOSE, 8, 5);
  m.seg([0, 1.12, 0.98], [0, 1.36, 0.88], 0.11, 0.07, MOUTH); m.seg([0, 1.12, 0.93], [0, 1.34, 0.82], 0.1, 0.06, MUZ);   // 벌린 입, 아래턱
  [1, -1].forEach((s) => {
    m.seg([0.05 * s, 1.34, 0.99], [0.05 * s, 1.35, 0.91], 0.018, 0, TOOTH, 5); m.seg([0.045 * s, 1.31, 0.84], [0.045 * s, 1.32, 0.91], 0.015, 0, TOOTH, 5);
    m.ball(0.18 * s, 0.98, 1.4, 0.08, FUR); m.ball(0.18 * s, 1.02, 1.4, 0.045, MUZ);
    m.ell(0.11 * s, 1.24, 1.26, 0.03, 0.015, 0.022, s > 0 ? EYE : EYEC, 8, 4);
  });
  m.seg([0.04, 1.12, 1.4], [0.2, 1.24, 1.2], 0.012, 0.012, SCAR, 4); m.seg([0.02, 1.16, 1.38], [0.17, 1.28, 1.17], 0.012, 0.012, SCAR, 4);   // 얼굴 흉터
  // 갑옷: 왼쪽 어깨 가시 판 4겹, 등 가죽 안장 + 가시 판, 띠
  for (let k = 0; k < 4; k++) {
    const P = m.shell(-0.4, 0.42 - k * 0.03, 1.48 - k * 0.15, 0.3, 0.32, 0.12, k % 2 ? IRON : IRON2, -0.75);
    if (k < 2) [0.2, 0.45, 0.7].forEach((u) => spike(m, P(u, 0.25), [-0.6, 0, 1], 0.14, 0.035, IRON2));
  }
  m.shell(0.05, -0.15, 1.5, 0.45, 0.45, 0.12, LEATHER);
  const B2 = m.shell(0.0, 0.1, 1.6, 0.28, 0.22, 0.08, IRON);
  [0.1, 0.35, 0.6, 0.85].forEach((u) => spike(m, B2(u, 0.3), [0, 0, 1], 0.12, 0.03, IRON2));
  m.ring(0.55, 1.12, 0.47, 0.5, 0.08, LEATHER); m.ring(-0.3, 1.02, 0.54, 0.56, 0.08, LEATHER);
  [[0.48, 0.55, 0.95], [0.55, -0.3, 0.85]].forEach((p) => m.box(p[0] - 0.02, p[1] - 0.06, p[2] - 0.06, p[0] + 0.02, p[1] + 0.06, p[2] + 0.06, IRON2));
  // 등에 박힌 화살, 몸통 흉터
  stuckArrow(m, [-0.25, 0.2, 1.62], [-0.2, -0.4, 0.9], 0.55, WOOD, FEATH); stuckArrow(m, [0.3, -0.45, 1.45], [0.5, -0.4, 0.75], 0.45, WOOD, FEATH);
  [[0.52, 0.0, 1.2, 0.54, -0.25, 0.95], [0.5, -0.5, 1.15, 0.52, -0.62, 0.9], [-0.53, -0.4, 1.1, -0.55, -0.15, 0.85]].forEach(([a, b, c, d, e, f]) => m.seg([a, b, c], [d, e, f], 0.012, 0.012, SCAR, 4));
  m.ball(0, -1.02, 1.05, 0.09, FUR);
  return m;
}

// ---------------------------------------------------------------- 사람형 공통 (산적, 언데드)
// o: { sk 피부, top 윗옷, pants, boots, belt, scale, hunch(앞으로 숙임 m), arms: { R: [어깨→팔꿈치→손], L: [...] }, legsWide, thin(뼈) }
function humanoid(m, o) {
  const S = o.scale || 1, P = (p) => [p[0] * S, p[1] * S, p[2] * S];
  const hu = o.hunch || 0, bone = !!o.thin;
  const leg = (x) => {
    const hip = P([x, 0, 0.92]), knee = P([x * 1.15, 0.03, 0.5]), ank = P([x * 1.2, -0.01, 0.1]);
    if (bone) { m.seg(hip, knee, 0.03 * S, 0.025 * S, o.sk); m.ball(...knee, 0.04 * S, o.sk); m.seg(knee, ank, 0.028 * S, 0.022 * S, o.sk); m.box(...P([x * 1.2 - 0.045, -0.05, 0]), ...P([x * 1.2 + 0.045, 0.13, 0.06]), o.sk); return; }
    m.limb(hip, knee, 0.08 * S, o.pants); m.limb(knee, ank, 0.068 * S, o.pants);
    m.box(...P([x * 1.2 - 0.055, -0.07, 0]), ...P([x * 1.2 + 0.055, 0.14, 0.26]), o.boots);
  };
  leg(0.11); leg(-0.11);
  const chestY = hu, chestZ = 1.42 - Math.abs(hu) * 0.3;
  if (bone) {   // 뼈: 골반·척추·갈비뼈
    m.ell(0, 0, 0.95, 0.15, 0.08, 0.06, o.sk);
    m.seg(P([0, -0.02, 0.95]), P([0, chestY - 0.03, chestZ + 0.05]), 0.025 * S, 0.025 * S, o.sk);
    for (let i = 0; i < 4; i++) { const z = 1.12 + i * 0.075, y = hu * (z - 0.95) / 0.5; m.frustum(y * 0 + 0, y, 0.11 + i * 0.012, 0.11 + i * 0.012, z, z + 0.025, o.sk, 10, 0.7); }
    m.frustum(0, chestY, 0.2, 0.06, chestZ - 0.03, chestZ, o.sk, 8, 0.5);   // 빗장뼈
  } else {
    m.frustum(0, 0, 0.165 * S, 0.165 * S, 0.88 * S, 0.98 * S, o.top, 10, 0.68);
    m.seg(P([0, 0, 0.92]), P([0, chestY, chestZ]), 0.17 * S, 0.21 * S, o.top, 10);
    m.ell(...P([0, chestY, chestZ - 0.02]), 0.23 * S, 0.15 * S, 0.1 * S, o.top);
    if (o.belt) m.frustum(0, 0, 0.175 * S, 0.175 * S, 0.9 * S, 0.97 * S, o.belt, 10, 0.7);
  }
  const head = P([0, chestY + 0.04, chestZ + 0.19]);
  const arm = (pts, r) => {
    const sh = P(pts[0]), el = P(pts[1]), ha = P(pts[2]);
    if (bone) { m.seg(sh, el, 0.025 * S, 0.022 * S, o.sk); m.ball(...el, 0.032 * S, o.sk); m.seg(el, ha, 0.022 * S, 0.018 * S, o.sk); m.ball(...ha, 0.035 * S, o.sk); return; }
    m.limb(sh, el, 0.062 * S, o.sleeve || o.top); m.limb(el, ha, 0.055 * S, o.fore || o.sleeve || o.top); m.ball(...ha, 0.052 * S, o.hand || o.sk);
  };
  arm(o.arms.R); arm(o.arms.L);
  return { head, S };
}

// ---------------------------------------------------------------- 산적 4종 (도적 계열)
// 공통: 누빈 가죽 조끼, 갈색 바지, 붉은 두건/천. 플레이어 직업과 같은 무기 → 연습 상대. 죽으면 무기·재료를 떨군다.
const BAND = { sk: 0xc69a74, top: 0x6b4a2e, pants: 0x4a3b2c, boots: 0x2e2118, belt: 0x2a1d12, sleeve: 0x8c7a5c, RED: 0x8e2a22, STEEL: 0xc8ccd4, WOOD: 0x8a6238, DARK: 0x222222 };
function banditHead(m, h, S, kind) {
  const B = BAND, [x, y, z] = h;
  m.ball(x, y, z, 0.1 * S, B.sk);
  m.box(x - 0.05 * S, y + 0.09 * S, z + 0.01 * S, x - 0.02 * S, y + 0.1 * S, z + 0.03 * S, B.DARK); m.box(x + 0.02 * S, y + 0.09 * S, z + 0.01 * S, x + 0.05 * S, y + 0.1 * S, z + 0.03 * S, B.DARK);
  if (kind === 'mask') {   // 붉은 천으로 코·입 가림 + 두건
    m.frustum(x, y + 0.02 * S, 0.105 * S, 0.1 * S, z - 0.1 * S, z - 0.005 * S, B.RED, 10, 0.95);
    m.ball(x, y - 0.03 * S, z + 0.04 * S, 0.12 * S, B.top);
  } else if (kind === 'hood') {   // 녹갈색 두건 (석궁병)
    m.ball(x, y - 0.035 * S, z + 0.03 * S, 0.135 * S, 0x4c5233);
    m.plate([x - 0.12 * S, y - 0.08 * S, z], [x + 0.12 * S, y - 0.08 * S, z], [x + 0.16 * S, y - 0.15 * S, z - 0.22 * S], [x - 0.16 * S, y - 0.15 * S, z - 0.22 * S], 0x4c5233);
  } else if (kind === 'cap') {   // 찌그러진 쇠모자 (방패병)
    m.frustum(x, y, 0.115 * S, 0.105 * S, z + 0.02 * S, z + 0.08 * S, 0x6e7278, 10); m.ball(x, y, z + 0.07 * S, 0.105 * S, 0x6e7278);
    m.frustum(x, y + 0.0, 0.15 * S, 0.15 * S, z + 0.02 * S, z + 0.035 * S, 0x6e7278, 10);
  } else if (kind === 'boss') {   // 두목: 털 달린 투구, 수염
    m.ball(x, y - 0.01 * S, z + 0.05 * S, 0.115 * S, 0x6e7278);
    m.seg([x, y + 0.1 * S, z + 0.08 * S], [x, y + 0.13 * S, z - 0.06 * S], 0.015 * S, 0.012 * S, 0x6e7278);   // 코가리개
    m.ell(x, y + 0.06 * S, z - 0.08 * S, 0.08 * S, 0.06 * S, 0.07 * S, 0x5a3320);   // 수염
    [1, -1].forEach((s) => m.seg([x + 0.1 * s * S, y, z + 0.1 * S], [x + 0.2 * s * S, y, z + 0.24 * S], 0.025 * S, 0, 0xe6dcc0));   // 뿔 장식
  }
}
function banditSword() {
  const m = new Mesh(), B = BAND;
  const { head, S } = humanoid(m, { ...B, arms: { R: [[0.23, 0, 1.38], [0.32, 0.1, 1.14], [0.3, 0.32, 1.12]], L: [[-0.23, 0, 1.38], [-0.3, 0.05, 1.12], [-0.24, 0.12, 0.92]] }, hunch: 0.04 });
  banditHead(m, head, S, 'mask');
  m.box(0.27, 0.3, 1.09, 0.33, 0.36, 1.15, B.DARK); m.box(0.22, 0.33, 1.14, 0.38, 0.35, 1.16, B.STEEL);   // 녹슨 칼 (앞으로 겨눔)
  m.plate([0.29, 0.34, 1.16], [0.31, 0.34, 1.16], [0.31, 0.45, 1.75], [0.29, 0.45, 1.72], 0xa9a294);
  m.box(-0.2, 0.08, 0.84, -0.14, 0.16, 0.96, B.WOOD);   // 허리 주머니
  return m;
}
function banditXbow() {
  const m = new Mesh(), B = BAND;
  const { head, S } = humanoid(m, { ...B, top: 0x5a4a30, arms: { R: [[0.23, 0, 1.38], [0.24, 0.12, 1.2], [0.1, 0.3, 1.3]], L: [[-0.23, 0, 1.38], [-0.22, 0.25, 1.25], [-0.04, 0.48, 1.32]] } });
  banditHead(m, head, S, 'hood');
  m.box(0.03, 0.2, 1.3, 0.07, 0.72, 1.36, B.WOOD);                                // 석궁 몸체
  m.seg([0.05, 0.66, 1.35], [0.36, 0.6, 1.37], 0.016, 0.01, B.DARK); m.seg([0.05, 0.66, 1.35], [-0.26, 0.6, 1.37], 0.016, 0.01, B.DARK);   // 활
  m.seg([0.36, 0.6, 1.37], [0.05, 0.4, 1.37], 0.004, 0.004, 0xdddddd, 4); m.seg([-0.26, 0.6, 1.37], [0.05, 0.4, 1.37], 0.004, 0.004, 0xdddddd, 4);
  m.box(0.14, -0.2, 0.95, 0.24, -0.12, 1.3, B.top);   // 등 화살통
  for (let k = 0; k < 3; k++) m.seg([0.16 + k * 0.03, -0.16, 1.3], [0.16 + k * 0.03, -0.18, 1.42], 0.008, 0.008, B.WOOD, 4);
  return m;
}
function banditShield() {
  const m = new Mesh(), B = BAND;
  const { head, S } = humanoid(m, { ...B, scale: 1.06, top: 0x55504a, sleeve: 0x6e655a, arms: { R: [[0.24, 0, 1.38], [0.36, -0.04, 1.14], [0.34, 0.1, 0.98]], L: [[-0.24, 0, 1.38], [-0.26, 0.2, 1.18], [-0.12, 0.34, 1.12]] } });
  banditHead(m, head, S, 'cap');
  // 문짝 방패 (나무판 세 장을 대충 묶음) 앞을 크게 가림
  for (let k = 0; k < 3; k++) m.box(-0.36 + k * 0.2, 0.38, 0.45, -0.17 + k * 0.2, 0.45, 1.55, k === 1 ? 0x7a5634 : 0x8a6238);
  m.box(-0.38, 0.46, 0.7, 0.24, 0.48, 0.78, 0x3a2a1a); m.box(-0.38, 0.46, 1.2, 0.24, 0.48, 1.28, 0x3a2a1a);
  m.ball(-0.07, 0.48, 0.99, 0.04, B.STEEL);
  // 못 박힌 몽둥이 (오른손)
  m.seg([0.34, 0.1, 0.98], [0.42, 0.42, 1.38], 0.03, 0.065, B.WOOD);
  for (let k = 0; k < 6; k++) { const a = k * Math.PI / 3, c = [0.4 + 0.07 * Math.cos(a), 0.36, 1.3 + 0.07 * Math.sin(a)]; m.seg(c, add(c, [0.05 * Math.cos(a), 0.02, 0.05 * Math.sin(a)]), 0.01, 0, B.STEEL, 4); }
  return m;
}
function banditBoss() {
  const m = new Mesh(), B = BAND, S = 1.18;
  const r = humanoid(m, { ...B, scale: S, top: 0x4a3324, sleeve: 0x6b4a2e, arms: { R: [[0.26, 0, 1.38], [0.36, 0.02, 1.15], [0.3, 0.2, 1.02]], L: [[-0.26, 0, 1.38], [-0.38, 0.04, 1.14], [-0.3, 0.18, 1.04]] } });
  banditHead(m, r.head, S, 'boss');
  m.ell(0, -0.02 * S, 1.42 * S, 0.33 * S, 0.22 * S, 0.12 * S, 0x8b7a62);   // 어깨 털가죽
  m.seg([-0.25 * S, 0.12 * S, 1.38 * S], [0.25 * S, 0.1 * S, 0.95 * S], 0.03 * S, 0.03 * S, B.RED);   // 붉은 띠 (어깨에서 허리로)
  // 양손 큰 도끼 (두 손으로 비스듬히)
  const h0 = [0.4, 0.3, 0.9].map((v) => v * S), h1 = [-0.38, 0.28, 1.95].map((v) => v * S);
  m.seg(h0, h1, 0.03, 0.03, B.WOOD);
  const c = lerp(h0, h1, 0.92);
  m.plate(add(c, [0, 0, -0.08]), add(c, [0, 0, 0.08]), add(c, [-0.2, 0.02, 0.15]), add(c, [-0.22, 0.02, -0.13]), B.STEEL);
  m.plate(add(c, [0, 0, -0.05]), add(c, [0, 0, 0.05]), add(c, [0.12, 0, 0.04]), add(c, [0.12, 0, -0.04]), B.STEEL);
  m.box(-0.2 * S, 0.12 * S, 0.8 * S, -0.08 * S, 0.2 * S, 0.95 * S, 0xc9a03a);   // 금화 주머니
  return m;
}

// ---------------------------------------------------------------- 언데드 4종 (수도원·성터, Day2 밤 몬스터)
const BONE = 0xd9d0b6, RUST = 0x7d5a40, GHOST = 0x7ff0e0;
function skull(m, h, S, eyeCol) {
  const [x, y, z] = h;
  m.ell(x, y, z + 0.01, 0.095 * S, 0.11 * S, 0.105 * S, BONE);
  m.ell(x, y + 0.05 * S, z - 0.075 * S, 0.065 * S, 0.06 * S, 0.035 * S, BONE);   // 턱
  [1, -1].forEach((s) => m.box(x + s * 0.04 * S - 0.022, y + 0.095 * S, z + 0.0, x + s * 0.04 * S + 0.022, y + 0.105 * S, z + 0.035, eyeCol || 0x111111));
  m.box(x - 0.01, y + 0.105 * S, z - 0.04, x + 0.01, y + 0.11 * S, z - 0.015, 0x111111);
}
function skeletonSoldier() {
  const m = new Mesh();
  const { head, S } = humanoid(m, { sk: BONE, thin: true, arms: { R: [[0.2, 0, 1.38], [0.3, 0.08, 1.14], [0.28, 0.3, 1.1]], L: [[-0.2, 0, 1.38], [-0.3, 0.1, 1.15], [-0.22, 0.3, 1.18]] } });
  skull(m, head, S, 0xe05a2a);
  m.frustum(0, 0, 0.17, 0.2, 0.75, 0.97, 0x5a4b3a, 8, 0.7);                 // 해진 허리 천
  m.ball(0, 0, head[2] + 0.05, 0.11, 0x6e7278);                             // 녹슨 투구
  // 녹슨 칼 + 깨진 둥근 방패
  m.box(0.25, 0.28, 1.07, 0.31, 0.34, 1.13, RUST); m.plate([0.27, 0.32, 1.13], [0.29, 0.32, 1.13], [0.3, 0.5, 1.68], [0.27, 0.48, 1.6], 0x9a8f80);
  const sc = [-0.22, 0.36, 1.18];
  for (let k = 0; k < 8; k++) { if (k === 2) continue; const a0 = k * Math.PI / 4, a1 = (k + 1) * Math.PI / 4; m.plate(sc, add(sc, [0.24 * Math.cos(a0), 0, 0.24 * Math.sin(a0)]), add(sc, [0.24 * Math.cos(a1), 0, 0.24 * Math.sin(a1)]), sc, k % 2 ? 0x6a4c30 : 0x5e432a); }
  m.ball(...sc, 0.04, RUST);
  return m;
}
function skeletonArcher() {
  const m = new Mesh();
  const { head, S } = humanoid(m, { sk: BONE, thin: true, arms: { R: [[0.2, 0, 1.38], [0.18, -0.12, 1.36], [0.06, 0.04, 1.4]], L: [[-0.2, 0, 1.38], [-0.12, 0.3, 1.38], [-0.04, 0.58, 1.4]] } });
  skull(m, head, S, 0xe05a2a);
  // 해진 두건 망토 조각
  m.ball(0, -0.02, head[2] + 0.03, 0.125, 0x3e4637);
  m.plate([-0.18, -0.08, 1.44], [0.18, -0.08, 1.44], [0.24, -0.18, 0.9], [-0.22, -0.16, 0.98], 0x3e4637);
  // 활 (휜 막대 다섯 조각) + 시위
  const bp = (t) => [-0.04 + 0.1 * Math.sin(Math.PI * t) * 0, 0.58 + 0.12 * Math.sin(Math.PI * t), 1.4 + 0.65 * (t - 0.5)];
  for (let i = 0; i < 6; i++) m.seg(bp(i / 6), bp((i + 1) / 6), 0.016, 0.016, 0x5a3e26, 6);
  m.seg(bp(0), [0.06, 0.04, 1.4], 0.004, 0.004, 0xdddddd, 4); m.seg([0.06, 0.04, 1.4], bp(1), 0.004, 0.004, 0xdddddd, 4);
  m.seg([0.06, 0.04, 1.4], [-0.04, 0.85, 1.4], 0.007, 0.007, 0x5a3e26, 4);   // 화살
  return m;
}
function zombie() {
  const m = new Mesh();
  const SK = 0x8aa07a, SHIRT = 0x6e6a58, PANTS = 0x4a4438;
  const { head, S } = humanoid(m, { sk: SK, top: SHIRT, pants: PANTS, boots: 0x3a3028, sleeve: SHIRT, fore: SK, hunch: 0.18,
    arms: { R: [[0.22, 0.12, 1.32], [0.26, 0.4, 1.3], [0.22, 0.66, 1.26]], L: [[-0.22, 0.12, 1.32], [-0.28, 0.38, 1.2], [-0.24, 0.62, 1.12]] } });
  m.ball(head[0] + 0.02, head[1] + 0.04, head[2] - 0.04, 0.105, SK);     // 머리 (한쪽으로 기울어짐)
  m.box(head[0] - 0.03, head[1] + 0.13, head[2] - 0.03, head[0] - 0.0, head[1] + 0.145, head[2] - 0.0, 0xd8e070);
  m.box(head[0] + 0.04, head[1] + 0.13, head[2] - 0.02, head[0] + 0.07, head[1] + 0.145, head[2] + 0.01, 0xd8e070);
  m.box(head[0] - 0.04, head[1] + 0.12, head[2] - 0.11, head[0] + 0.05, head[1] + 0.14, head[2] - 0.085, 0x3a1e1e);   // 벌린 입
  m.plate([0.1, 0.17, 1.0], [0.18, 0.15, 1.0], [0.2, 0.16, 0.82], [0.12, 0.18, 0.76], SHIRT);   // 찢어진 옷자락
  m.ell(0.08, 0.2, 1.15, 0.05, 0.02, 0.06, 0x5a2a2a);   // 상처
  return m;
}
function wraithKnight() {
  const m = new Mesh(), S = 1.15;
  const ARM = 0x3a3d44, ARM2 = 0x55595f, CLOTH = 0x2a2530;
  const r = humanoid(m, { sk: ARM, top: ARM, pants: ARM2, boots: ARM, sleeve: ARM2, hand: ARM, scale: S,
    arms: { R: [[0.26, 0, 1.38], [0.34, 0.14, 1.2], [0.12, 0.3, 1.18]], L: [[-0.26, 0, 1.38], [-0.3, 0.16, 1.2], [-0.04, 0.32, 1.2]] } });
  const [hx, hy, hz] = r.head;
  // 투구 (얼굴 가리개 틈으로 푸른 빛), 해진 겉옷, 어깨 갑옷
  m.frustum(hx, hy, 0.12 * S, 0.12 * S, hz - 0.12 * S, hz + 0.09 * S, ARM, 10); m.ball(hx, hy, hz + 0.08 * S, 0.12 * S, ARM);
  m.box(hx - 0.08 * S, hy + 0.11 * S, hz + 0.0, hx + 0.08 * S, hy + 0.125 * S, hz + 0.025 * S, GHOST);
  m.seg([hx, hy, hz + 0.18 * S], [hx, hy - 0.25, hz + 0.08 * S], 0.03, 0, 0x6a1f2a);   // 투구 장식 술
  [1, -1].forEach((s) => m.ell(0.27 * s * S, 0, 1.43 * S, 0.12 * S, 0.12 * S, 0.08 * S, ARM2));
  for (let k = 0; k < 5; k++) { const x0 = -0.17 + k * 0.07; m.plate([x0 * S, 0.17 * S, 1.0 * S], [(x0 + 0.07) * S, 0.17 * S, 1.0 * S], [(x0 + 0.07) * S, 0.18 * S, (0.45 + (k % 2) * 0.12) * S], [x0 * S, 0.18 * S, (0.5 - (k % 2) * 0.06) * S], CLOTH); }   // 해진 겉옷 앞자락
  m.ell(0, 0.2 * S, 1.2 * S, 0.06, 0.01, 0.06, GHOST);   // 가슴의 빛나는 문양
  // 양손 대검 (땅에 꽂듯 앞으로 세움)
  const g0 = [0.04, 0.36, 1.22].map((v) => v * S);
  m.seg(g0, add(g0, [0, 0.02, -0.25]), 0.025, 0.025, 0x2a1d12); m.box(g0[0] - 0.17, g0[1] - 0.03, g0[2] - 0.28, g0[0] + 0.17, g0[1] + 0.03, g0[2] - 0.24, ARM2);
  m.plate([g0[0] - 0.045, g0[1] + 0.02, g0[2] - 0.28], [g0[0] + 0.045, g0[1] + 0.02, g0[2] - 0.28], [g0[0] + 0.01, g0[1] + 0.06, 0.08], [g0[0] - 0.01, g0[1] + 0.06, 0.08], 0x9fb3b8);
  // 발밑에 떠도는 망령 기운
  for (let k = 0; k < 6; k++) { const a = k * Math.PI / 3; m.seg([0.35 * Math.cos(a), 0.35 * Math.sin(a), 0.02], [0.3 * Math.cos(a + 0.4), 0.3 * Math.sin(a + 0.4), 0.3], 0.05, 0, GHOST, 5); }
  return m;
}

module.exports = { wolf, boar, bear, banditSword, banditXbow, banditShield, banditBoss, skeletonSoldier, skeletonArcher, zombie, wraithKnight };
if (require.main === module) {
  const all = {
    wolf: wolf(false), wolf_alpha: wolf(true), boar: boar(), bear: bear(),
    bandit_sword: banditSword(), bandit_xbow: banditXbow(), bandit_shield: banditShield(), bandit_boss: banditBoss(),
    skeleton: skeletonSoldier(), skeleton_archer: skeletonArcher(), zombie: zombie(), wraith_knight: wraithKnight(),
  };
  for (const k of Object.keys(all)) { const one = {}; one[k] = all[k]; writeGlb(path.join(outDir, k + '.glb'), one); console.log('만든 것: ' + k + '.glb (' + all[k].p.length / 9 + ' 삼각형)'); }
}
