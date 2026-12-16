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
// 회색 털, 어깨 높이 약 0.8 m, 긴 주둥이·세운 귀·아래로 늘어진 꼬리. 무리 4~5마리, 대장은 흉터·검은 등.
function wolf(alpha) {
  const m = new Mesh();
  const FUR = alpha ? 0x4d4f55 : 0x7d7f86, BELLY = 0xb9b5aa, DARK = 0x2b2b2f, EYE = 0xf2c94c, TOOTH = 0xf0ece0, NOSE = 0x161616;
  m.ell(0, 0, 0.66, 0.17, 0.48, 0.2, FUR);                  // 몸통
  m.ell(0, 0.22, 0.7, 0.2, 0.28, 0.23, FUR);                // 가슴·어깨 (두껍게)
  m.ell(0, 0.08, 0.55, 0.13, 0.36, 0.1, BELLY);             // 배
  m.ell(0, 0.02, 0.83, 0.08, 0.4, 0.04, DARK);              // 등 줄무늬
  legs4(m, { hx: 0.1, fy: 0.3, by: -0.33, hz: 0.62, r: 0.055, col: FUR, paw: DARK });
  // 목과 머리 (앞으로 숙여 노려봄)
  m.seg([0, 0.32, 0.76], [0, 0.55, 0.8], 0.14, 0.11, FUR);
  m.ell(0, 0.6, 0.8, 0.12, 0.14, 0.11, FUR);
  m.seg([0, 0.68, 0.78], [0, 0.88, 0.74], 0.07, 0.035, FUR);     // 주둥이
  m.ball(0, 0.88, 0.75, 0.028, NOSE);
  m.seg([0, 0.68, 0.73], [0, 0.85, 0.71], 0.05, 0.02, BELLY);    // 아래턱
  [0.03, -0.03].forEach((x) => m.seg([x, 0.8, 0.73], [x, 0.81, 0.69], 0.008, 0, TOOTH));
  [0.06, -0.06].forEach((x) => { m.seg([x, 0.58, 0.88], [x * 1.3, 0.56, 1.0], 0.04, 0, FUR); m.box(x - 0.022, 0.71, 0.82, x + 0.022, 0.72, 0.84, EYE); });
  m.seg([0, -0.45, 0.72], [0, -0.68, 0.5], 0.06, 0.035, FUR); m.seg([0, -0.68, 0.5], [0, -0.76, 0.34], 0.035, 0.01, DARK);  // 꼬리
  if (alpha) {   // 무리 대장: 목 갈기와 흉터
    m.ell(0, 0.42, 0.8, 0.19, 0.14, 0.18, DARK);
    m.box(0.105, 0.6, 0.79, 0.115, 0.62, 0.9, 0xb05050);
  }
  return m;
}
// ---------------------------------------------------------------- 야수 2: 멧돼지 (잡몹, 돌진형 B1)
// 짧은 다리에 무거운 앞몸, 등에 뻣뻣한 갈기, 위로 휜 엄니. 앞발로 땅을 긁다가 일직선 돌진.
function boar() {
  const m = new Mesh();
  const HIDE = 0x5b4232, BRISTLE = 0x2e221a, SNOUT = 0xb07a6a, TUSK = 0xefe6cf, EYE = 0xd23b2a, HOOF = 0x1c1612;
  m.ell(0, 0, 0.58, 0.28, 0.55, 0.3, HIDE);               // 몸통
  m.ell(0, 0.28, 0.64, 0.3, 0.3, 0.34, HIDE);             // 앞몸 (크고 높음)
  for (let i = 0; i < 9; i++) { const y = 0.36 - i * 0.09, z = 0.96 - i * 0.025 - (i > 5 ? (i - 5) * 0.03 : 0); m.seg([0, y, z - 0.08], [0, y - 0.04, z + 0.1], 0.05, 0, BRISTLE, 5); }   // 등 갈기
  legs4(m, { hx: 0.15, fy: 0.3, by: -0.32, hz: 0.42, r: 0.06, col: HIDE, paw: HOOF });
  m.ell(0, 0.6, 0.55, 0.17, 0.22, 0.18, HIDE);            // 머리 (낮게)
  m.seg([0, 0.72, 0.5], [0, 0.9, 0.44], 0.1, 0.075, HIDE);
  m.frustum(0, 0.9, 0.075, 0.075, 0.4, 0.48, SNOUT, 10, 0.4);   // 코 (납작)
  m.ell(0, 0.915, 0.44, 0.075, 0.015, 0.045, 0x3a2420, 8, 4);
  [1, -1].forEach((s) => {
    m.seg([0.08 * s, 0.82, 0.43], [0.15 * s, 0.86, 0.5], 0.025, 0.018, TUSK); m.seg([0.15 * s, 0.86, 0.5], [0.13 * s, 0.82, 0.6], 0.018, 0, TUSK);   // 엄니
    m.box(0.1 * s - 0.02, 0.72, 0.6, 0.1 * s + 0.02, 0.74, 0.62, EYE);
    m.seg([0.1 * s, 0.56, 0.66], [0.16 * s, 0.5, 0.78], 0.05, 0, HIDE, 5);   // 귀
  });
  m.seg([0, -0.52, 0.65], [0, -0.62, 0.52], 0.02, 0.008, BRISTLE);     // 꼬리
  return m;
}
// ---------------------------------------------------------------- 야수 3: 곰 (정예, 사냥꾼 숲)
// 어깨 높이 1.4 m 갈색 곰, 어깨 혹. 등에 부러진 화살(사냥꾼이 놓친 놈). 일어서서 내려치기 + 포효(주변 늑대 부름).
function bear() {
  const m = new Mesh();
  const FUR = 0x5e3d22, FUR2 = 0x7a5233, MUZ = 0xa08060, NOSE = 0x161210, EYE = 0x101010, CLAW = 0xe8e0c8, WOOD = 0x8a6238, FEATH = 0xd8d8d8;
  m.ell(0, -0.1, 1.0, 0.5, 0.85, 0.5, FUR);              // 몸통
  m.ell(0, 0.4, 1.18, 0.46, 0.45, 0.42, FUR2);           // 어깨 혹
  m.ell(0, -0.6, 0.95, 0.42, 0.35, 0.42, FUR);           // 엉덩이
  legs4(m, { hx: 0.3, fy: 0.5, by: -0.68, hz: 0.85, r: 0.15, col: FUR, paw: FUR });
  [[0.3, 0.5], [-0.3, 0.5], [0.3, -0.68], [-0.3, -0.68]].forEach(([x, y]) => { for (let k = -1; k <= 1; k++) m.seg([x + k * 0.06, y + 0.2, 0.06], [x + k * 0.07, y + 0.3, 0.01], 0.022, 0, CLAW, 5); });
  m.seg([0, 0.75, 1.15], [0, 0.95, 1.08], 0.3, 0.24, FUR2);   // 목
  m.ell(0, 1.05, 1.08, 0.26, 0.26, 0.24, FUR2);              // 머리
  m.seg([0, 1.2, 1.02], [0, 1.42, 0.98], 0.13, 0.09, MUZ);    // 주둥이
  m.ell(0, 1.43, 1.0, 0.06, 0.03, 0.045, NOSE);
  [1, -1].forEach((s) => { m.ball(0.17 * s, 0.98, 1.3, 0.08, FUR); m.ball(0.17 * s, 1.03, 1.3, 0.04, MUZ); m.box(0.1 * s - 0.025, 1.25, 1.15, 0.1 * s + 0.025, 1.27, 1.18, EYE); });
  // 등에 박힌 부러진 화살 둘
  [[0.15, 0.1, 1.45, 0.25, -0.15, 1.75], [-0.1, -0.3, 1.42, -0.2, -0.5, 1.68]].forEach(([x0, y0, z0, x1, y1, z1]) => { m.seg([x0, y0, z0], [x1, y1, z1], 0.012, 0.012, WOOD, 5); m.plate([x1, y1, z1], [x1 + 0.04, y1 - 0.06, z1 + 0.03], [x1 + 0.02, y1 - 0.12, z1 + 0.06], [x1 - 0.02, y1 - 0.06, z1 + 0.03], FEATH); });
  m.ball(0, -0.95, 1.05, 0.09, FUR);   // 꼬리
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
