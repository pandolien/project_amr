#!/usr/bin/env node
// game2 캐릭터 3종(암살자, 창병, 궁수)을 '마디 인형'으로 만들고 동작을 붙인다.
//   몸을 20 마디로 나눈다 (골반·배·가슴이 따로, 빗장뼈(어깨) 따로, 발가락 따로):
//     hips belly chest head LClav LArm LFore LHand RClav RArm RFore RHand LUpLeg LLeg LFoot RUpLeg RLeg RFoot LToe RToe  (+ 궁수는 GreatBow)
//   동작 9종: Idle Walk Run Attack Dodge DashAttack Roll RollAttack HeavyAttack
// 출력 (Data/Object/game2/chars/):
//   <이름>_rig.glb            마디가 부모-자식으로 이어진 모델 + glTF 동작 9개 (웹 three.js AnimationMixer 로 바로 재생)
//   <이름>_parts/pN.glb        엔진(Qt)용 마디 모델 (서 있는 자세 그대로의 위치)
//   <이름>_parts/<이름>_anim.txt  엔진용 동작 표 (human_anim.txt 와 같은 형식: 프레임마다 마디별 이동 3 + 회전 사원수 4, GLB 좌표)
// 좌표: 만들 때는 엔진 좌표(x 오른쪽, y 앞, z 위). GLB 로 쓸 때 (x, z, -y) 로 바꾼다 → GLB 에서 위 +Y, 앞 -Z. 발바닥이 0.
// 관절 각도 [x, y, z] (도, 엔진 축): 팔·다리 x+ = 앞으로 들기, 아래팔 x+ = 팔꿈치 굽히기, 종아리 x- = 무릎 굽히기,
//   몸통(spine) x- = 앞으로 숙이기, z+ = 왼쪽으로 비틀기. 왼팔 y+ / 오른팔 y- = 바깥으로 벌리기.
// 사용: node tools/make_game2_rigs.js [출력폴더]
const fs = require('fs');
const path = require('path');
const { Mesh } = require('./make_game2_characters.js');
const outDir = process.argv[2] || path.join(__dirname, '..', 'Data', 'Object', 'game2', 'chars');

// ---------------------------------------------------------------- 사원수 / 자세 계산 (엔진 좌표)
const D2R = Math.PI / 180;
const qAxis = (ax, a) => { const s = Math.sin(a / 2); return [ax[0] * s, ax[1] * s, ax[2] * s, Math.cos(a / 2)]; };
const qMul = (a, b) => [
  a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
  a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
  a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
  a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]];
const qInv = (q) => [-q[0], -q[1], -q[2], q[3]];
const qRot = (q, v) => { const p = qMul(qMul(q, [v[0], v[1], v[2], 0]), qInv(q)); return [p[0], p[1], p[2]]; };
const qEuler = (e) => qMul(qAxis([0, 0, 1], e[2] * D2R), qMul(qAxis([0, 1, 0], e[1] * D2R), qAxis([1, 0, 0], e[0] * D2R)));   // x 먼저, 그다음 y, z
const qNorm = (q) => { const n = Math.hypot(...q) || 1; return q.map((v) => v / n); };
const qSlerpN = (a, b, u) => { const d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3], s = d < 0 ? -1 : 1; return qNorm(a.map((v, k) => v + (b[k] * s - v) * u)); };
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const tMul = (A, B) => ({ t: add(A.t, qRot(A.q, B.t)), q: qMul(A.q, B.q) });   // 자세 곱 (부모 * 자식)
const tInv = (A) => { const qi = qInv(A.q); const t = qRot(qi, A.t); return { t: [-t[0], -t[1], -t[2]], q: qi }; };
// 엔진 좌표 -> GLB 좌표 (x, z, -y): 점과 사원수 모두
const gV = (v) => [v[0], v[2], -v[1]];
const gQ = (q) => [q[0], q[2], -q[1], q[3]];

// ---------------------------------------------------------------- 뼈대 (서 있는 자세에서 부모 기준 위치)
// 몸통을 골반(hips) - 배(belly) - 가슴(chest) 세 마디로 나눴다: 골반은 다리와 함께 돌고 기울고, 배와 가슴이 그 위에서 나눠 돈다
//   (걸을 때 어깨가 골반과 반대로 돌면 배는 그 사이에서 반쯤 돌아, 몸통이 한 덩어리로 돌지 않고 휘어 보인다).
// 발은 발목(Foot)과 발가락(Toe)으로 나눴다: 발끝으로 차고 나갈 때 발가락은 땅에 붙은 채 꺾인다.
const J = ['hips', 'belly', 'chest', 'head', 'LClav', 'LArm', 'LFore', 'LHand', 'RClav', 'RArm', 'RFore', 'RHand', 'LUpLeg', 'LLeg', 'LFoot', 'RUpLeg', 'RLeg', 'RFoot', 'LToe', 'RToe'];
const PARENT = { belly: 'hips', chest: 'belly', head: 'chest', LClav: 'chest', RClav: 'chest', LArm: 'LClav', LFore: 'LArm', LHand: 'LFore', RArm: 'RClav', RFore: 'RArm', RHand: 'RFore', LUpLeg: 'hips', LLeg: 'LUpLeg', LFoot: 'LLeg', RUpLeg: 'hips', RLeg: 'RUpLeg', RFoot: 'RLeg', LToe: 'LFoot', RToe: 'RFoot', GreatBow: 'chest' };
const HIP_Z = 0.95, BELLY_Z = 0.12, CHEST_Z = 0.26;   // 배 관절 = 골반 위 0.12 m (허리), 가슴 관절 = 골반 위 0.26 m (명치)
const BALL = [0, 0.09, -0.08];        // 발볼 (발가락 관절, 발목 기준)
const OFF = {
  hips: [0, 0, HIP_Z], belly: [0, 0, BELLY_Z], chest: [0, 0, CHEST_Z - BELLY_Z], head: [0, 0, 0.53 - CHEST_Z],
  // 빗장뼈(어깨): 목 옆에서 어깨 관절까지. 팔을 들거나 앞으로 뻗으면 어깨도 같이 올라가고 앞으로 나온다
  LClav: [-0.06, 0, 0.42 - CHEST_Z], RClav: [0.06, 0, 0.42 - CHEST_Z],
  LArm: [-0.16, 0, 0.03], LFore: [0, 0, -0.27], LHand: [0, 0, -0.25],
  RArm: [0.16, 0, 0.03], RFore: [0, 0, -0.27], RHand: [0, 0, -0.25],
  LUpLeg: [-0.1, 0, -0.03], LLeg: [0, 0, -0.42], LFoot: [0, 0, -0.42],
  RUpLeg: [0.1, 0, -0.03], RLeg: [0, 0, -0.42], RFoot: [0, 0, -0.42],
  LToe: BALL, RToe: BALL,
  GreatBow: [0, 0, 0],
};
// 골반 메시에 그린 몸통·옷·등짐을 높이로 잘라 세 마디에 나눠 붙인다: 허리 아래 = 골반, 허리~명치 = 배, 그 위 = 가슴
//   (긴 망토나 겉옷도 아랫단은 골반을, 가운데는 배를, 윗부분은 가슴을 따라가 몸통이 한 덩어리로 돌지 않는다)
const BANDS = [['hips', -1e9, BELLY_Z, 0], ['belly', BELLY_Z, CHEST_Z, BELLY_Z], ['chest', CHEST_Z, 1e9, CHEST_Z]];   // 관절 높이에서 딱 자른다 (몸통 조각과 같은 경계)
function clipBand(V, lo, hi) {   // V: 꼭짓점 [{p,n,c}] 다각형을 lo <= z <= hi 로 자른다
  const cut = (poly, keep, at) => {
    const out = [];
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length], ia = keep(a.p[2]), ib = keep(b.p[2]);
      if (ia) out.push(a);
      if (ia !== ib) { const u = (at - a.p[2]) / (b.p[2] - a.p[2]); const L = (x, y) => x.map((v, k) => v + (y[k] - v) * u); out.push({ p: L(a.p, b.p), n: L(a.n, b.n), c: L(a.c, b.c) }); }
    }
    return out;
  };
  let poly = V;
  if (lo > -1e8) poly = cut(poly, (z) => z >= lo, lo);
  if (poly.length && hi < 1e8) poly = cut(poly, (z) => z <= hi, hi);
  return poly;
}
function splitTorso(P) {
  const src = P.hips;
  const out = { hips: new Mesh(), belly: P.belly, chest: P.chest };
  for (let i = 0; i < src.p.length; i += 9) {
    const V = [0, 1, 2].map((v) => ({ p: src.p.slice(i + v * 3, i + v * 3 + 3), n: src.n.slice(i + v * 3, i + v * 3 + 3), c: src.c.slice(i + v * 3, i + v * 3 + 3) }));
    for (const [name, lo, hi, dz] of BANDS) {
      const poly = clipBand(V, lo, hi);
      for (let k = 1; k + 1 < poly.length; k++) for (const q of [poly[0], poly[k], poly[k + 1]]) {
        out[name].p.push(q.p[0], q.p[1], q.p[2] - dz); out[name].n.push(...q.n); out[name].c.push(...q.c);
      }
    }
  }
  P.hips = out.hips;
  return P;
}

// ---------------------------------------------------------------- 사람 모양을 만드는 도형
// 타원체 (가운데, 세 축 반지름): 공보다 잘게 나눠 둥글게
Mesh.prototype.ell = function (cx, cy, cz, rx, ry, rz, col, W, H) {
  W = W || 12; H = H || 8;
  const pt = (i, j) => { const th = Math.PI * j / H, ph = 2 * Math.PI * i / W; return [cx + rx * Math.sin(th) * Math.cos(ph), cy + ry * Math.sin(th) * Math.sin(ph), cz + rz * Math.cos(th)]; };
  for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) { const a = pt(i, j), b = pt(i + 1, j), c = pt(i + 1, j + 1), d = pt(i, j + 1); if (j > 0) this.tri(a, b, d, col); if (j < H - 1) this.tri(b, c, d, col); }
};
// 높이별 타원 단면을 이어 붙인 몸 (몸통, 팔다리): secs = [[z, 가로 반지름, 앞뒤 반지름, 가운데 x, 가운데 y], ...]
//   단면마다 크기가 달라 허리가 잘록하고, 가슴이 나오고, 종아리가 불룩한 모양이 된다
Mesh.prototype.loft = function (secs, col, n) {
  n = n || 14;
  const S = secs.slice().sort((a, b) => a[0] - b[0]);
  const p = (s, a) => [(s[3] || 0) + s[1] * Math.cos(a), (s[4] || 0) + s[2] * Math.sin(a), s[0]];
  for (let k = 0; k + 1 < S.length; k++) for (let i = 0; i < n; i++) {
    const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
    this.quad(p(S[k], a0), p(S[k], a1), p(S[k + 1], a1), p(S[k + 1], a0), col);
  }
  const lo = S[0], hi = S[S.length - 1];
  for (let i = 0; i < n; i++) {
    const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
    this.tri([hi[3] || 0, hi[4] || 0, hi[0]], p(hi, a0), p(hi, a1), col);
    this.tri([lo[3] || 0, lo[4] || 0, lo[0]], p(lo, a1), p(lo, a0), col);
  }
};

// 앞뒤(y) 방향으로 이어 붙인 몸 (발, 장화 앞코): secs = [[y, 가로 반지름, 높이 반지름, 가운데 x, 가운데 z], ...]
Mesh.prototype.loftY = function (secs, col, n) {
  n = n || 14;
  const S = secs.slice().sort((a, b) => a[0] - b[0]);
  const p = (s, a) => [(s[3] || 0) + s[1] * Math.sin(a), s[0], (s[4] || 0) + s[2] * Math.cos(a)];
  for (let k = 0; k + 1 < S.length; k++) for (let i = 0; i < n; i++) {
    const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
    this.quad(p(S[k], a0), p(S[k], a1), p(S[k + 1], a1), p(S[k + 1], a0), col);
  }
  const lo = S[0], hi = S[S.length - 1];
  for (let i = 0; i < n; i++) {
    const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
    this.tri([hi[3] || 0, hi[0], hi[4] || 0], p(hi, a0), p(hi, a1), col);
    this.tri([lo[3] || 0, lo[0], lo[4] || 0], p(lo, a1), p(lo, a0), col);
  }
};
const lighten = (c, k) => ['r', 'g', 'b'].map((_, i) => Math.min(255, Math.round(((c >> (16 - 8 * i)) & 255) * k))).reduce((a, v) => a * 256 + v, 0);

// ---------------------------------------------------------------- 공통 몸 (마디마다 관절이 원점)
// 사람 비율 (키 약 1.75 m): 골반 0.95, 허리 1.07, 가슴 1.25, 어깨 1.40, 목 1.45, 머리 끝 1.75.
//   몸통은 엉덩이 - 잘록한 허리 - 앞으로 나온 가슴 - 비스듬히 내려오는 어깨 - 목으로 이어지고,
//   팔다리는 위가 굵고 아래가 가늘며 (알통, 종아리 불룩), 머리는 갸름한 얼굴에 눈·코·입·귀가 있다.
function body(C) {   // C: 색. 마디 이름 -> Mesh
  const P = {}; J.forEach((j) => { P[j] = new Mesh(); });
  const bw = (C.chestR || 0.21) / 0.21, bd = (C.torsoSy || 0.68) / 0.68, ww = (C.waistR || 0.17) / 0.17;   // 몸집 (가로, 앞뒤, 허리)
  // 몸통: 골반(원점)에서 목 밑까지
  const T = [
    [-0.11, 0.12, 0.085, 0, -0.01],
    [-0.05, 0.158, 0.112, 0, -0.018],   // 엉덩이 (가장 넓은 곳)
    [0.03, 0.152, 0.104, 0, -0.008],
    [0.12, 0.136, 0.094, 0, 0.004],     // 허리 (잘록)
    [0.21, 0.148, 0.104, 0, 0.012],
    [0.30, 0.168, 0.118, 0, 0.02],      // 가슴
    [0.38, 0.174, 0.11, 0, 0.012],
    [0.43, 0.158, 0.092, 0, 0.0],       // 어깨 위
    [0.47, 0.1, 0.07, 0, -0.008],       // 승모근 (어깨에서 목으로 비스듬히)
    [0.49, 0.06, 0.055, 0, -0.005],
  ].map((s) => [s[0], s[1] * (s[0] < 0.17 ? ww : bw), s[2] * bd, s[3], s[4] * bd]);
  // 몸통은 골반·배·가슴 세 오브젝트로 관절 높이에서 딱 자른다 (서로 파고들지 않고, 경계 안쪽에 둥근 마디를 넣어 비틀어도 속이 비어 보이지 않는다)
  //   골반 조각 = 골반 관절 아래 ~ 배 관절(골반 위 12 cm), 배 조각 = 배 관절 ~ 가슴 관절(26 cm), 가슴 조각 = 가슴 관절 ~ 어깨 (목은 머리 조각)
  const secAt = (z) => { for (let k = 0; k + 1 < T.length; k++) if (z <= T[k + 1][0]) { const u = (z - T[k][0]) / (T[k + 1][0] - T[k][0]); return T[k].map((v, q) => v + (T[k + 1][q] - v) * u); } return T[T.length - 1].slice(); };
  const piece = (lo, hi, dz) => { const zs = [lo, ...T.map((t) => t[0]).filter((z) => z > lo && z < hi), hi]; return zs.map((z) => { const q = secAt(z); q[0] = z - dz; return q; }); };
  const SEAM = C.seam || C.belt;
  P.hips.loft(piece(-0.11, BELLY_Z - 0.004, 0), C.torso, 20);
  { const q = secAt(BELLY_Z); P.belly.ell(0, q[4], 0, q[1] * 0.9, q[2] * 0.9, 0.03, SEAM, 20, 8); }   // (골반 조각 쪽 P.hips 는 splitTorso 가 높이로 자르므로 경계 마디는 배 조각에 둔다)
  P.belly.loft(piece(BELLY_Z, CHEST_Z - 0.004, BELLY_Z), C.torso, 20);
  { const q = secAt(CHEST_Z); P.belly.ell(0, q[4], CHEST_Z - BELLY_Z, q[1] * 0.9, q[2] * 0.9, 0.03, SEAM, 20, 8); }
  { const top = piece(CHEST_Z + 0.004, 0.43, CHEST_Z); const q = secAt(0.43); top.push([0.465 - CHEST_Z, q[1] * 0.72, q[2] * 0.8, 0, q[4] - 0.006]); P.chest.loft(top, C.torso, 20); }
  // 허리띠: 골반 위 허리에 두른다
  P.hips.loft([[-0.03, 0.158 * ww + 0.008, 0.106 * bd + 0.008, 0, -0.01 * bd], [0.035, 0.15 * ww + 0.008, 0.102 * bd + 0.008, 0, -0.006 * bd]], C.belt, 16);
  // 목: 머리 조각에 붙인다 (고개를 돌리거나 숙이면 목도 머리와 같이 움직인다). 아래 끝은 가슴 조각 위로 들어가 있어 사이가 벌어지지 않는다
  const NK = C.neck || C.skin;
  P.head.loft([[0.43 - 0.53, 0.058, 0.055, 0, -0.004], [0.49 - 0.53, 0.054, 0.052, 0, 0.002], [0.0, 0.051, 0.049, 0, 0.006], [0.07, 0.05, 0.048, 0, 0.0]], NK, 14);
  // 머리 (목 관절이 원점): 뒤통수, 얼굴, 턱, 코, 귀, 눈, 눈썹, 입
  const H = P.head, SK = C.skin;
  H.ell(0, 0, 0.135, 0.078, 0.092, 0.098, SK);
  H.ell(0, 0.025, 0.085, 0.066, 0.075, 0.075, SK);
  H.ell(0, 0.055, 0.035, 0.038, 0.04, 0.032, SK, 10, 6);
  H.ell(0, 0.098, 0.1, 0.012, 0.016, 0.026, SK, 8, 6);   // 코
  for (const sx of [-1, 1]) {
    H.ell(sx * 0.078, -0.002, 0.115, 0.012, 0.022, 0.03, SK, 8, 6);   // 귀
    if (C.eyes !== false) {
      H.ell(sx * 0.03, 0.079, 0.126, 0.014, 0.008, 0.009, 0xf2efe8, 8, 6);   // 흰자
      H.ell(sx * 0.03, 0.086, 0.126, 0.0055, 0.003, 0.0065, 0x2a1d14, 8, 6);   // 눈동자
      H.box(sx * 0.03 - 0.018, 0.082, 0.14, sx * 0.03 + 0.018, 0.092, 0.148, C.brow || 0x3a2618);   // 눈썹
    }
  }
  if (C.eyes !== false) H.box(-0.018, 0.092, 0.054, 0.018, 0.098, 0.059, 0x8a4f40);   // 입
  if (C.hair) H.ell(0, -0.012, 0.15, 0.083, 0.092, 0.095, C.hair);   // 머리카락 (뒤통수와 정수리)
  // 팔
  const aw = bw;   // 팔 굵기
  for (const s of ['L', 'R']) {
    const sx = s === 'L' ? -0.16 : 0.16, sg = s === 'L' ? -1 : 1;
    // 어깨 (빗장뼈 마디): 목 옆에서 어깨 관절까지 덮는 어깨살. 팔과 같이 움직여 팔이 몸에서 떨어져 보이지 않게
    P[s + 'Clav'].limb([sx * 0.4, 0, 0.022], [sx * 0.85, 0, 0.035], 0.05 * aw, C.torso);   // 목 쪽은 몸통(승모근)이 덮고, 어깨 끝만 팔과 같이 움직인다
    P[s + 'Clav'].ell(sx, 0, 0.02, 0.066 * aw, 0.064 * aw, 0.062 * aw, C.sleeve);   // 어깨 근육 (삼각근)
    // 위팔: 알통이 있고 팔꿈치로 가늘어진다
    P[s + 'Arm'].loft([[0.0, 0.058 * aw, 0.058 * aw], [-0.07, 0.056 * aw, 0.058 * aw, 0, 0.006], [-0.15, 0.05 * aw, 0.052 * aw, 0, 0.006], [-0.24, 0.043 * aw, 0.043 * aw], [-0.27, 0.041 * aw, 0.041 * aw]], C.sleeve, 12);
    P[s + 'Arm'].ell(0, 0, 0, 0.06 * aw, 0.06 * aw, 0.06 * aw, C.sleeve);
    // 아래팔: 팔꿈치 쪽이 불룩하고 손목으로 가늘어진다
    const FC = C.fore || C.sleeve;
    P[s + 'Fore'].loft([[0.0, 0.042 * aw, 0.042 * aw], [-0.06, 0.045 * aw, 0.044 * aw, 0, 0.004], [-0.16, 0.036 * aw, 0.032 * aw], [-0.23, 0.03, 0.026]], FC, 12);
    P[s + 'Fore'].ell(0, 0, 0, 0.044 * aw, 0.044 * aw, 0.044 * aw, FC);   // 팔꿈치: 굽혀도 위팔과 아래팔 사이가 벌어지지 않게
    P[s + 'Fore'].loft([[-0.245, 0.036, 0.032], [-0.15, 0.042 * aw, 0.038 * aw]], C.glove, 12);   // 팔목 보호대
    // 손: 쥔 주먹 (손바닥 + 엄지)
    P[s + 'Hand'].ell(0, 0.004, -0.05, 0.03, 0.045, 0.05, C.glove);
    P[s + 'Hand'].ell(sg * -0.022, 0.03, -0.035, 0.013, 0.018, 0.028, C.glove, 8, 6);   // 엄지
    // 다리: 넓적다리는 위가 굵고 무릎으로 가늘어진다
    const tw = (C.thighR || 0.078) / 0.078;
    P[s + 'UpLeg'].loft([[0.02, 0.082 * tw, 0.085 * tw], [-0.08, 0.08 * tw, 0.08 * tw, 0, 0.004], [-0.22, 0.068 * tw, 0.068 * tw, 0, 0.006], [-0.36, 0.054, 0.054, 0, 0.004], [-0.42, 0.05, 0.05]], C.legs, 14);
    P[s + 'UpLeg'].ell(0, 0, 0, 0.082 * tw, 0.082 * tw, 0.08 * tw, C.legs);
    // 종아리: 뒤쪽이 불룩하고 발목으로 가늘어진다
    const LC = C.legs2 || C.legs;
    P[s + 'Leg'].loft([[0.0, 0.05, 0.05], [-0.1, 0.054, 0.058, 0, -0.012], [-0.2, 0.046, 0.048, 0, -0.008], [-0.38, 0.035, 0.035]], LC, 12);
    P[s + 'Leg'].ell(0, 0.004, 0, 0.052, 0.054, 0.05, LC);   // 무릎: 굽혀도 넓적다리와 종아리 사이가 벌어지지 않게
    // 장화: 접어 내린 목, 발목을 감싼 끈과 고리, 발 모양을 따라 둥근 발등, 테가 있는 밑창과 굽 (앞코는 발가락 마디)
    const BT = C.boot, CUFF = C.cuff || lighten(BT, 1.35), SOLE = C.sole || 0x2a1c14, STRAP = C.strap || 0x2e2018, BUCKLE = 0xc9a64a;
    const F = P[s + 'Foot'], TO = P[s + 'Toe'];
    // 장화 목은 정강이(종아리 마디)에 붙인다: 발목을 굽혀도 목이 다리에서 떨어져 나가지 않는다. 발에는 발목을 감싸는 짧은 테만
    const SH = P[s + 'Leg'];
    SH.loft([[-0.445, 0.046, 0.052, 0, -0.004], [-0.36, 0.047, 0.051, 0, -0.008], [-0.26, 0.05, 0.054, 0, -0.012]], BT, 14);   // 장화 목
    SH.loft([[-0.27, 0.056, 0.06, 0, -0.012], [-0.23, 0.06, 0.064, 0, -0.014], [-0.215, 0.058, 0.062, 0, -0.014]], CUFF, 14);   // 접힌 목
    F.loft([[-0.04, 0.047, 0.052, 0, -0.008], [0.03, 0.045, 0.05, 0, -0.006]], BT, 14);   // 발목
    F.loftY([[-0.072, 0.03, 0.028, 0, -0.046], [-0.06, 0.042, 0.04, 0, -0.04], [-0.03, 0.046, 0.048, 0, -0.03], [0.02, 0.047, 0.044, 0, -0.038], [0.06, 0.049, 0.036, 0, -0.046], [0.095, 0.05, 0.03, 0, -0.05]], BT, 14);   // 발 (뒤꿈치 둥글게, 발등은 낮아지며 앞으로)
    F.loftY([[-0.076, 0.032, 0.01, 0, -0.07], [-0.066, 0.046, 0.011, 0, -0.07], [0.0, 0.05, 0.011, 0, -0.07], [0.095, 0.054, 0.011, 0, -0.07]], SOLE, 14);   // 밑창 (바닥 -0.08)
    F.box(-0.036, -0.07, -0.08, 0.036, -0.02, -0.062, SOLE);   // 굽
    F.loft([[0.005, 0.049, 0.054, 0, -0.008], [0.025, 0.049, 0.054, 0, -0.008]], STRAP, 14);   // 발목 끈
    F.box(sg * 0.046 - 0.006, -0.01, 0.006, sg * 0.046 + 0.006, 0.012, 0.024, BUCKLE);   // 고리 (바깥쪽)
    TO.loftY([[-0.006, 0.05, 0.03, 0, 0.04], [0.035, 0.047, 0.026, 0, 0.034], [0.062, 0.038, 0.02, 0, 0.028], [0.08, 0.02, 0.012, 0, 0.024]], BT, 14);   // 앞코 (둥글게 좁아짐)
    TO.loftY([[-0.006, 0.054, 0.011, 0, 0.01], [0.04, 0.05, 0.011, 0, 0.01], [0.07, 0.04, 0.011, 0, 0.01], [0.086, 0.022, 0.01, 0, 0.01]], SOLE, 14);
  }
  return P;
}
const X = (m, s) => (s === 'L' ? -m : m);   // 왼쪽은 x 를 뒤집는다


// ---------------------------------------------------------------- 새 몸 (처음부터 하나씩 붙여 가는 중): 사용자와 마디마다 어떤 조각을 붙일지 정해 가며 만든다
//   지금 붙인 것: 발 (발목 마디 = 뒤꿈치~발볼, 발볼 마디 = 발가락 쪽 앞부분), 상체 (배 마디 = 허리, 가슴 마디 = 흉곽·어깨)
function baseParts() {
  const P = {}; J.forEach((j) => { P[j] = new Mesh(); });
  const SHOE = 0x7a4a2a, TOEC = 0x9a6438, SOLE = 0x2a1c14;
  for (const s of ['L', 'R']) {
    const F = P[s + 'Foot'], T = P[s + 'Toe'];
    // 발목 마디: 발목(원점, 바닥에서 8 cm)에서 뒤꿈치까지, 앞으로는 발볼(9 cm 앞)까지. 발등은 앞으로 갈수록 낮아진다
    F.loftY([[-0.078, 0.026, 0.026, 0, -0.05], [-0.068, 0.038, 0.038, 0, -0.044], [-0.04, 0.043, 0.048, 0, -0.034], [0.0, 0.044, 0.05, 0, -0.03],
      [0.04, 0.046, 0.042, 0, -0.04], [0.07, 0.048, 0.034, 0, -0.047], [0.092, 0.049, 0.03, 0, -0.05]], SHOE, 16);
    F.loft([[-0.03, 0.04, 0.044, 0, -0.006], [0.035, 0.036, 0.04, 0, -0.008]], SHOE, 16);   // 발목을 감싸는 부분
    F.loftY([[-0.08, 0.028, 0.009, 0, -0.071], [-0.07, 0.042, 0.009, 0, -0.071], [0.0, 0.046, 0.009, 0, -0.071], [0.092, 0.051, 0.009, 0, -0.071]], SOLE, 16);   // 밑창 (바닥 = -0.08)
    // 발볼 마디: 발볼(원점, 바닥 높이)에서 발끝까지 9 cm. 발끝은 둥글게 좁아지고 살짝 들린다
    T.loftY([[-0.004, 0.049, 0.03, 0, 0.03], [0.03, 0.047, 0.026, 0, 0.027], [0.06, 0.04, 0.021, 0, 0.024], [0.08, 0.026, 0.015, 0, 0.022], [0.088, 0.012, 0.009, 0, 0.022]], TOEC, 16);
    T.loftY([[-0.004, 0.051, 0.009, 0, 0.009], [0.05, 0.046, 0.009, 0, 0.009], [0.078, 0.03, 0.009, 0, 0.011], [0.09, 0.014, 0.008, 0, 0.013]], SOLE, 16);
  }
  // 상체: 배(배 마디)와 가슴(가슴 마디)을 따로 된 두 오브젝트로. 경계는 가슴 관절 높이(골반 위 26 cm)에서 딱 자른다.
  //   배 조각은 가슴 관절까지, 가슴 조각은 가슴 관절부터 어깨까지. 둘이 서로 파고들지 않고, 경계 안쪽에는 작은 둥근 마디(배 쪽)를 넣어 비틀어도 속이 비어 보이지 않는다.
  //   목은 가슴 조각에 넣지 않는다 (목은 머리·목 쪽 조각으로 따로 붙일 것)
  const BELLY = 0x6f8fb8, CHEST = 0x3f5f8a, SEAM = 0x2a3f5c;
  const CJ = CHEST_Z - BELLY_Z;   // 배 관절에서 가슴 관절까지 (0.14)
  P.belly.loft([[0.0, 0.136, 0.094, 0, 0.004], [0.07, 0.144, 0.1, 0, 0.009], [CJ - 0.004, 0.152, 0.106, 0, 0.013]], BELLY, 20);   // 원점 = 배 관절 (골반 위 12 cm)
  P.belly.ell(0, 0.012, CJ, 0.135, 0.092, 0.03, SEAM, 20, 8);   // 가슴 관절의 둥근 마디 (경계 안쪽)
  P.chest.loft([[0.004, 0.153, 0.107, 0, 0.013], [0.04, 0.168, 0.118, 0, 0.02], [0.12, 0.174, 0.11, 0, 0.012], [0.17, 0.158, 0.092, 0, 0.0], [0.2, 0.12, 0.075, 0, -0.006]], CHEST, 20);   // 원점 = 가슴 관절, 위는 어깨에서 닫는다
  return P;
}
const BASE_STANCE = { spine: [0, 0, 0], head: [0, 0, 0], LArm: [4, 6, 0], RArm: [4, -6, 0], LFore: [10, 0, 0], RFore: [10, 0, 0] };
// ---------------------------------------------------------------- 암살자
function assassinParts() {
  const C = { eyes: false, torso: 0x3b3350, sleeve: 0x3b3350, fore: 0x2a2c35, belt: 0x3a2618, skin: 0xc99a78, neck: 0x8e1b1b, glove: 0x5a3a28, legs: 0x2a2c35, boot: 0x5a3a28, waistR: 0.16, chestR: 0.2, torsoSy: 0.65 };
  const P = body(C), CLOTH = 0x2a2c35, STEEL = 0xd5d9e0, LEATHER = 0x5a3a28, SCARF = 0x8e1b1b, EYE = 0xf2c94c;
  const h = P.hips;
  h.box(0.1, 0.08, -0.09, 0.18, 0.15, 0.02, LEATHER); h.box(-0.18, 0.08, -0.09, -0.1, 0.15, 0.02, LEATHER);   // 주머니
  h.box(-0.03, 0.1, -0.05, 0.03, 0.14, 0.05, STEEL);   // 버클
  // (망토는 뺐다: 몸 움직임이 잘 보이게)
  // 목도리 꼬리
  h.quad([-0.05, -0.1, 0.51], [0.05, -0.1, 0.51], [0.12, -0.42, 0.23], [0.02, -0.44, 0.25], SCARF);
  // 등 뒤 투척 단검 셋
  for (let k = -1; k <= 1; k++) h.box(0.06 * k - 0.012, -0.2, 0.1 + 0.02 * k, 0.06 * k + 0.012, -0.18, 0.37 + 0.02 * k, STEEL);
  // 머리: 가리개, 빛나는 눈, 둥근 두건
  const H = P.head;
  H.frustum(0, 0.05, 0.105, 0.1, 0.02, 0.11, CLOTH, 10, 0.95);
  H.box(-0.052, 0.098, 0.112, -0.012, 0.108, 0.124, EYE); H.box(0.012, 0.098, 0.112, 0.052, 0.108, 0.124, EYE);
  H.ball(0, -0.04, 0.15, 0.145, CLOTH);
  H.quad([-0.12, -0.1, 0.12], [0.12, -0.1, 0.12], [0.16, -0.2, -0.1], [-0.16, -0.2, -0.1], CLOTH);
  // 단검 하나: 오른손, 날이 손 +y 쪽 (왼손은 빈손). 손잡이 축 = 손 기준 (x 0, z -0.06)
  //   폼멜(붉은 보석) - 가죽 감은 손잡이 - 금빛 날밑(끝이 앞으로 살짝 휜 십자) - 마름모 단면의 잎사귀 모양 날 (가운데 등줄, 끝으로 가늘게)
  { const m = P.RHand, gz = -0.06, GOLD = 0xc9a43a, DGOLD = 0x8f6e22, GRIP = 0x2e1d14, WRAP = 0x5a3a28, GEM = 0xb3202a, BLADE = 0xaab3bf, EDGE = 0xeef2f6, FULLER = 0x5d6672;
    m.ell(0, -0.058, gz, 0.017, 0.014, 0.017, GOLD, 12, 8);                       // 폼멜
    m.ell(0.012, -0.058, gz, 0.007, 0.007, 0.007, GEM, 8, 6); m.ell(-0.012, -0.058, gz, 0.007, 0.007, 0.007, GEM, 8, 6);   // 양쪽 보석
    m.loftY([[-0.048, 0.009, 0.01, 0, gz], [-0.044, 0.011, 0.012, 0, gz]], DGOLD, 10);   // 폼멜 목
    const grip = [];
    for (let k = 0; k <= 8; k++) { const y = -0.044 + 0.0095 * k; grip.push([y, k % 2 ? 0.0125 : 0.0112, k % 2 ? 0.0145 : 0.0132, 0, gz]); }   // 가죽 감김 (볼록·오목)
    m.loftY(grip, GRIP, 10);
    for (let k = 1; k < 8; k += 2) m.loftY([[-0.044 + 0.0095 * k - 0.002, 0.0128, 0.0148, 0, gz], [-0.044 + 0.0095 * k + 0.002, 0.0128, 0.0148, 0, gz]], WRAP, 10);
    m.loftY([[0.032, 0.012, 0.014, 0, gz], [0.036, 0.015, 0.016, 0, gz]], DGOLD, 10);   // 손잡이 쇠고리
    // 날밑: 가운데가 두툼하고 양 끝이 앞(+y)으로 살짝 휘며 가늘어진다, 끝에 작은 구슬
    for (const sx of [-1, 1]) {
      const pts = [[0, 0.04, 0.011, 0.016], [0.022, 0.042, 0.008, 0.012], [0.04, 0.047, 0.006, 0.009], [0.052, 0.055, 0.005, 0.007]];
      for (let k = 0; k + 1 < pts.length; k++) {
        const [x0, y0, a0, c0] = pts[k], [x1, y1, a1, c1] = pts[k + 1];
        m.quad([sx * x0, y0 - a0, gz + c0], [sx * x1, y1 - a1, gz + c1], [sx * x1, y1 + a1, gz + c1], [sx * x0, y0 + a0, gz + c0], GOLD);
        m.quad([sx * x0, y0 + a0, gz - c0], [sx * x1, y1 + a1, gz - c1], [sx * x1, y1 - a1, gz - c1], [sx * x0, y0 - a0, gz - c0], GOLD);
        m.quad([sx * x0, y0 + a0, gz + c0], [sx * x1, y1 + a1, gz + c1], [sx * x1, y1 + a1, gz - c1], [sx * x0, y0 + a0, gz - c0], GOLD);
        m.quad([sx * x0, y0 - a0, gz - c0], [sx * x1, y1 - a1, gz - c1], [sx * x1, y1 - a1, gz + c1], [sx * x0, y0 - a0, gz + c0], GOLD);
      }
      m.ell(sx * 0.055, 0.057, gz, 0.008, 0.008, 0.008, GOLD, 8, 6);
    }
    m.ell(0, 0.041, gz, 0.016, 0.009, 0.018, GOLD, 12, 6);   // 날밑 가운데 덩어리
    // 날: 마름모 단면 (가로 = 날 폭 x, 두께 = z), 날밑에서 조금 좁게 시작해 1/3 지점에서 가장 넓고 끝으로 뾰족
    m.loftY([[0.047, 0.013, 0.0055, 0, gz], [0.062, 0.018, 0.0056, 0, gz], [0.12, 0.022, 0.0051, 0, gz], [0.19, 0.019, 0.0045, 0, gz], [0.25, 0.012, 0.0035, 0, gz], [0.29, 0.005, 0.002, 0, gz], [0.312, 0.0004, 0.0004, 0, gz]], BLADE, 4);
    // 피홈(가운데 등줄을 따라 어두운 줄): 날밑에서 날 2/3 까지
    m.loftY([[0.05, 0.0035, 0.0059, 0, gz], [0.12, 0.0042, 0.0054, 0, gz], [0.19, 0.0033, 0.0048, 0, gz], [0.22, 0.0005, 0.0043, 0, gz]], FULLER, 4);
    // 날 가장자리 빛: 날 옆 끝선을 따라 아주 얇은 밝은 띠
    m.loftY([[0.062, 0.0182, 0.0009, 0, gz], [0.12, 0.0222, 0.0009, 0, gz], [0.19, 0.0192, 0.0008, 0, gz], [0.25, 0.0122, 0.0007, 0, gz], [0.29, 0.0052, 0.0005, 0, gz], [0.31, 0.0008, 0.0003, 0, gz]], EDGE, 4);
  }
  return P;
}
const ASSASSIN_STANCE = {   // 낮게 웅크린 자세, 두 단검을 앞으로
  idleWide: 1.25,   // 서 있을 때 발을 조금 더 넓게
  spine: [-8, 0, 0], head: [6, 0, 0],
  LArm: [27, 0, -168], LFore: [4, 0, 0], LHand: [10, 0, 0],   // 왼손: assassinClips 가 열중쉬어(허리 뒤)로 다시 푼다
  RArm: [30, -10, 0], RFore: [65, 0, 0], RHand: [-70, 0, 0],
  LUpLeg: [12, 4, 0], LLeg: [-22, 0, 0], LFoot: [10, 0, 0],
  RUpLeg: [-4, -4, 0], RLeg: [-18, 0, 0], RFoot: [16, 0, 0],
  rootT: [0, 0, -0.04],
  root: [0, 0, 35],   // 몸을 대각선으로: 단검 쥔 오른쪽 어깨가 앞으로
};

// ---------------------------------------------------------------- 창병
function spearmanParts() {
  const C = { torso: 0x7d838c, sleeve: 0x7d838c, belt: 0x3a2618, skin: 0xc99a78, neck: 0x7d838c, glove: 0x5a3a28, legs: 0x7d838c, boot: 0x5a3a28, waistR: 0.2, chestR: 0.25, torsoSy: 0.7, thighR: 0.088 };
  const P = body(C), TABARD = 0x24508f, TRIM = 0xd4a93a, STEEL = 0xc8ccd4, WOOD = 0x8a6238, SHIELD = 0x8f2a2a;
  const h = P.hips;
  // 겉옷 (앞뒤 천, 무릎 위까지) + 금색 테두리
  h.quad([-0.17, 0.155, 0.45], [0.17, 0.155, 0.45], [0.19, 0.175, -0.38], [-0.19, 0.175, -0.38], TABARD);
  h.quad([0.17, -0.155, 0.45], [-0.17, -0.155, 0.45], [-0.19, -0.175, -0.38], [0.19, -0.175, -0.38], TABARD);
  h.quad([-0.19, 0.177, -0.33], [0.19, 0.177, -0.33], [0.19, 0.177, -0.38], [-0.19, 0.177, -0.38], TRIM);
  h.quad([-0.03, 0.178, 0.35], [0.03, 0.178, 0.35], [0.03, 0.178, -0.05], [-0.03, 0.178, -0.05], TRIM);
  // 어깨 보호대, 정강이 보호대
  P.LArm.ball(0, 0, 0.01, 0.1, STEEL); P.RArm.ball(0, 0, 0.01, 0.1, STEEL);
  for (const L of [P.LLeg, P.RLeg]) { L.loft([[-0.35, 0.044, 0.03, 0, 0.022], [-0.2, 0.054, 0.038, 0, 0.026], [-0.05, 0.056, 0.04, 0, 0.022]], STEEL, 14); L.ell(0, 0.035, -0.01, 0.045, 0.03, 0.045, STEEL, 12, 8); }   // 정강이 보호대 (다리 앞을 둥글게 감쌈) + 무릎 덮개
  // 머리: 눈, 케틀 투구, 목 사슬
  const H = P.head;
  H.ball(0, 0, 0.18, 0.12, STEEL);
  H.frustum(0, 0, 0.2, 0.2, 0.15, 0.17, STEEL, 14); H.frustum(0, 0, 0.215, 0.215, 0.155, 0.165, TRIM, 14);
  // 작은 원형 방패: 왼쪽 아래팔 바깥에 붙임
  { const cx = -0.08, cz = -0.13, R = 0.26, n = 14;
    for (let i = 0; i < n; i++) { const a0 = 2 * Math.PI * i / n, a1 = 2 * Math.PI * (i + 1) / n;
      P.LFore.tri([cx - 0.04, 0, cz], [cx, R * Math.cos(a0), cz + R * Math.sin(a0)], [cx, R * Math.cos(a1), cz + R * Math.sin(a1)], SHIELD);
      P.LFore.tri([cx, R * Math.cos(a0), cz + R * Math.sin(a0)], [cx + 0.01, R * Math.cos(a1), cz + R * Math.sin(a1)], [cx + 0.01, R * Math.cos(a0), cz + R * Math.sin(a0)], TRIM); }
    P.LFore.ball(cx - 0.04, 0, cz, 0.05, STEEL); }
  // 창: 오른손에 쥠. 손 +y 쪽으로 2.0 m, 뒤로 0.6 m
  const m = P.RHand, gz = -0.06;
  m.limb([0, -0.6, gz], [0, 2.0, gz], 0.025, WOOD, 6);
  m.quad([-0.05, 2.0, gz], [0.05, 2.0, gz], [0, 2.35, gz], [0, 2.35, gz], STEEL);
  m.quad([0.05, 2.0, gz], [-0.05, 2.0, gz], [0, 2.35, gz], [0, 2.35, gz], STEEL);
  m.quad([0, 2.0, gz - 0.04], [0, 2.0, gz + 0.04], [0, 2.35, gz], [0, 2.35, gz], STEEL);
  m.frustum(0, 1.98, 0.035, 0.035, gz - 0.02, gz + 0.02, TRIM, 6);
  m.quad([0, 1.93, gz], [0, 1.95, gz], [0.01, 1.91, gz - 0.14], [0.01, 1.87, gz - 0.12], 0xa82020);
  return P;
}
const SPEARMAN_STANCE = {   // 창을 오른쪽 허리에서 앞으로 겨누고, 방패를 앞에
  spine: [-4, 0, 8], head: [0, 0, -8],
  LArm: [40, -10, 0], LFore: [60, 0, 0], LHand: [0, 0, 0],
  RArm: [12, -8, 0], RFore: [62, 0, 0], RHand: [-76, 0, 4],
  LUpLeg: [18, 6, 0], LLeg: [-12, 0, 0], LFoot: [-6, 0, 0],
  RUpLeg: [-14, -6, 0], RLeg: [-8, 0, 0], RFoot: [20, 0, 0],
  levelR: true,
};

// ---------------------------------------------------------------- 궁수
function archerParts() {
  const C = { hair: 0x5a3a22, torso: 0x6b4628, sleeve: 0x4f6b34, belt: 0x3a2618, skin: 0xc99a78, glove: 0x6b4628, legs: 0x5b5148, boot: 0x6b4628, waistR: 0.17, chestR: 0.21, torsoSy: 0.7 };
  const P = body(C), CLOAK = 0x2f4a26, DARK = 0x3a2618, LEATHER = 0x6b4628, BOW = 0x7a5530, STRING = 0xe8e0c8, FEATHER = 0xd8d2c0, RED = 0xa82020, STEEL = 0xc8ccd4;
  const h = P.hips;
  h.box(-0.03, 0.13, -0.03, 0.03, 0.17, 0.03, 0xd4a93a);   // 버클
  // (망토는 뺐다: 몸 움직임이 잘 보이게)
  // 등 화살통 (특대궁 화살)
  { const q0 = [-0.12, -0.3, 0.0], q1 = [0.14, -0.28, 0.55];
    h.limb(q0, q1, 0.07, LEATHER, 8);
    for (let k = 0; k < 5; k++) { const ox = 0.035 * Math.cos(k * 1.3), oy = 0.035 * Math.sin(k * 1.3);
      const a = [q1[0] + ox, q1[1] + oy, q1[2]], b = [q1[0] + ox + 0.06, q1[1] + oy, q1[2] + 0.14];
      h.limb(a, b, 0.008, BOW, 4);
      h.quad([b[0] - 0.05, b[1], b[2] - 0.1], b, [b[0] + 0.01, b[1] + 0.02, b[2] + 0.02], [b[0] - 0.04, b[1] + 0.02, b[2] - 0.08], k % 2 ? FEATHER : RED); } }
  h.limb([0.2, 0.12, 0.47], [-0.22, -0.16, 0.03], 0.02, DARK, 6);   // 활 멜빵
  // 머리: 눈, 펠트 모자, 깃털
  const H = P.head;
  H.frustum(0, 0.01, 0.2, 0.2, 0.185, 0.2, CLOAK, 14);
  H.ball(0, 0, 0.22, 0.11, CLOAK);
  H.frustum(0, 0, 0.112, 0.112, 0.2, 0.23, DARK, 12);
  H.quad([0.1, -0.02, 0.22], [0.11, -0.03, 0.24], [0.2, -0.2, 0.38], [0.18, -0.2, 0.36], RED);
  // 연발 석궁: 오른손, 손 +y 쪽을 향함
  { const m = P.RHand, z = -0.04;
    m.box(-0.035, -0.16, z - 0.06, 0.035, 0.5, z, BOW);
    m.box(-0.03, -0.16, z - 0.16, 0.03, -0.04, z - 0.05, BOW);
    m.box(-0.045, 0.07, z, 0.045, 0.38, z + 0.12, DARK);
    m.box(-0.05, 0.06, z + 0.12, 0.05, 0.39, z + 0.135, STEEL);
    for (let k = 0; k < 3; k++) m.box(-0.006, 0.12 + 0.09 * k, z + 0.135, 0.006, 0.18 + 0.09 * k, z + 0.15, RED);
    m.limb([0, 0.24, z + 0.14], [0, 0.02, z + 0.26], 0.012, STEEL, 6);
    const tipL = [-0.3, 0.4, z - 0.02], tipR = [0.3, 0.4, z - 0.02], mid = [0, 0.48, z - 0.02];
    m.limb(mid, [-0.15, 0.46, z - 0.02], 0.016, STEEL, 6); m.limb([-0.15, 0.46, z - 0.02], tipL, 0.013, STEEL, 6);
    m.limb(mid, [0.15, 0.46, z - 0.02], 0.016, STEEL, 6); m.limb([0.15, 0.46, z - 0.02], tipR, 0.013, STEEL, 6);
    m.limb(tipL, [0, 0.22, z + 0.01], 0.005, STRING, 4); m.limb(tipR, [0, 0.22, z + 0.01], 0.005, STRING, 4);
    m.limb([0, 0.22, z + 0.02], [0, 0.58, z + 0.02], 0.008, BOW, 4);
    m.quad([-0.012, 0.58, z + 0.02], [0.012, 0.58, z + 0.02], [0, 0.63, z + 0.02], [0, 0.63, z + 0.02], STEEL); }
  // 특대궁 (15 번째 마디): 손잡이가 원점, 긴 축이 z, 끝과 시위는 +y 쪽(쏘는 사람 쪽)
  { const m = new Mesh(), N = 12, Hh = 1.2, bp = (t) => [0, 0.17 * t * t, Hh * t];
    for (let i = 0; i < N; i++) { const t0 = -1 + 2 * i / N, t1 = -1 + 2 * (i + 1) / N; m.limb(bp(t0), bp(t1), 0.03 - 0.012 * Math.abs((t0 + t1) / 2), BOW, 6); }
    m.limb([0, 0, -0.1], [0, 0, 0.1], 0.04, DARK, 6);
    m.limb(bp(-1), bp(1), 0.006, STRING, 4);
    m.ball(...bp(1), 0.03, STEEL); m.ball(...bp(-1), 0.03, STEEL);
    P.GreatBow = m; }
  return P;
}
const ARCHER_STANCE = {   // 석궁을 오른쪽 허리에서 앞으로, 왼손은 편하게
  spine: [-2, 0, 0], head: [0, 0, 0],
  LArm: [6, 10, 0], LFore: [18, 0, 0], LHand: [0, 0, 0],
  RArm: [14, -8, 0], RFore: [70, 0, 0], RHand: [-80, 0, 0],
  LUpLeg: [6, 4, 0], LLeg: [-6, 0, 0], LFoot: [0, 0, 0],
  RUpLeg: [-4, -4, 0], RLeg: [-6, 0, 0], RFoot: [4, 0, 0],
  bow: 0, levelR: true,
};
// 특대궁 위치: 등(bow=0) / 왼손(bow=1)
const BOW_BACK = { t: [0.02, -0.5, 0.17 - CHEST_Z], q: qAxis([0, 1, 0], 0.45) };
const BOW_IN_HAND = { t: [0, 0, -0.06], q: [0, Math.SQRT1_2, Math.SQRT1_2, 0] };   // 손 기준: 긴 축 -> 손 +y, 시위 쪽 -> 손 +z

// ---------------------------------------------------------------- 동작 정의
// 키 = [시각(초), {관절: [x,y,z], root: [x,y,z], rootT: [x,y,z], spine: [...], bow: 0~1}]. 키에 없는 관절은 자세(stance) 값.
const lerp = (a, b, u) => a + (b - a) * u;
const ease = (u) => u * u * (3 - 2 * u);
const CH = ['root', 'rootT', 'spine', ...J.slice(1).filter((j) => j !== 'chest' && j !== 'belly' && !/Clav$/.test(j)), 'bow'];   // 가슴은 spine 값으로, 어깨는 팔 각도로 움직인다
function fullPose(stance, key) {
  const p = {};
  for (const c of CH) p[c] = key[c] !== undefined ? key[c] : (stance[c] !== undefined ? stance[c] : (c === 'bow' ? 0 : [0, 0, 0]));
  return p;
}
// 보간: 'ease' (키마다 부드럽게 멈춤, 기본), 'linear' (직선), 'spline' (키를 지나는 곡선, Catmull-Rom). 편집 페이지와 같은 계산
function interpMode(clip) { return clip.interp || (clip.linear ? 'linear' : 'ease'); }
function hermite(p1, p2, m1, m2, h, u) { const u2 = u * u, u3 = u2 * u; return (2 * u3 - 3 * u2 + 1) * p1 + (u3 - 2 * u2 + u) * h * m1 + (-2 * u3 + 3 * u2) * p2 + (u3 - u2) * h * m2; }
function samplePose(clip, stance, t) {
  const K = clip.keys, mode = interpMode(clip);
  let i = 0; while (i < K.length - 2 && t > K[i + 1][0]) i++;
  const P = (k) => fullPose(stance, K[Math.min(K.length - 1, Math.max(0, k))][1]), T = (k) => K[Math.min(K.length - 1, Math.max(0, k))][0];
  const a = P(i), b = P(i + 1), t1 = T(i), t2 = T(i + 1);
  const span = t2 - t1, u0 = span > 0 ? Math.min(1, Math.max(0, (t - t1) / span)) : 0;
  const p = {};
  if (mode === 'spline' && span > 0) {
    const a0 = P(i - 1), b1 = P(i + 2), t0 = T(i - 1), t3 = T(i + 2);
    const tan = (v0, v2, ta, tb) => (tb > ta ? (v2 - v0) / (tb - ta) : 0);
    const endT = (v1, v2) => (clip.loop ? tan(v1, v2, t1, t2) : 0);   // 반복이 아니면 처음과 끝은 멈춰 있다가 출발·도착
    const one = (v0, v1, v2, v3) => hermite(v1, v2, i > 0 ? tan(v0, v2, t0, t2) : endT(v1, v2), i + 2 < K.length ? tan(v1, v3, t1, t3) : endT(v1, v2), span, u0);
    for (const c of CH) p[c] = Array.isArray(a[c]) ? a[c].map((v, k) => one(a0[c][k], v, b[c][k], b1[c][k])) : one(a0[c], a[c], b[c], b1[c]);
    return p;
  }
  const u = mode === 'linear' ? u0 : ease(u0);
  for (const c of CH) p[c] = Array.isArray(a[c]) ? a[c].map((v, k) => lerp(v, b[c][k], u)) : lerp(a[c], b[c], u);
  return p;
}
// 더하기 키: 자세 + 차이
const plus = (stance, d) => { const o = {}; for (const k of Object.keys(d)) { const s = stance[k] !== undefined ? stance[k] : [0, 0, 0]; o[k] = Array.isArray(d[k]) ? d[k].map((v, i) => s[i] + v) : d[k]; } return o; };

// 걷기·뛰기: 발이 땅을 밟는 길을 먼저 정하고(발 궤적), 다리 각도는 그 발 위치에 맞춰 계산한다(2 마디 IK).
//   그래서 딛는 동안 발이 땅에 붙어 미끄러지지 않고, 무릎은 닿을 때 거의 펴졌다가 체중을 받으며 살짝 굽는다.
//   한 걸음: 뒤꿈치 딛기 → 발바닥 전체 → 뒤꿈치 들기 → 발끝으로 차고 나가기 → 무릎 굽혀 앞으로 → 다시 뒤꿈치.
//   골반: 딛는 다리 위에서 가장 높고(걷기), 앞뒤로 조금 돌고(yaw), 들린 다리 쪽으로 살짝 처진다. 몸통·어깨는 반대로 돈다.
// dir: 'F' 앞, 'B' 뒤 (앞 걸음을 거꾸로), 'L'/'R' 옆걸음 (두 발이 엇갈리지 않게 넓게 서서)
const LEG_T = 0.42, LEG_S = 0.42, ANK = 0.08;   // 넓적다리, 종아리, 발목 높이(발바닥에서)
const HEEL = [0, -0.075, -0.08], TOE = BALL;   // 발끝으로 설 때는 발볼이 축 (발가락은 땅에 붙어 꺾인다)
function legIK(v) {   // 골반 기준 엉덩이→발목 벡터 v → [넓적다리 x, 벌림 y, 무릎]
  const r = Math.hypot(v[0], v[2]);
  const b = Math.atan2(-v[0], -v[2]);
  const wy = v[1], wz = -r;
  const d = Math.min(Math.hypot(wy, wz), LEG_T + LEG_S - 1e-4);
  const k = Math.PI - Math.acos(Math.min(1, Math.max(-1, (LEG_T * LEG_T + LEG_S * LEG_S - d * d) / (2 * LEG_T * LEG_S))));
  const phi = Math.atan2(wy, -wz);
  const al = Math.acos(Math.min(1, Math.max(-1, (LEG_T * LEG_T + d * d - LEG_S * LEG_S) / (2 * LEG_T * d))));
  return [phi + al, b, k];
}
const rotX = (p, v) => { const c = Math.cos(p), s = Math.sin(p); return [v[0], v[1] * c - v[2] * s, v[1] * s + v[2] * c]; };
const smooth = (u) => u * u * (3 - 2 * u);
const interpCurve = (pts, x) => {   // [[x, y], ...] 점 사이를 부드럽게 (코사인) 잇는다
  if (x <= pts[0][0]) return pts[0][1];
  for (let i = 0; i + 1 < pts.length; i++) if (x <= pts[i + 1][0]) { const u = (x - pts[i][0]) / (pts[i + 1][0] - pts[i][0]); return lerp(pts[i][1], pts[i + 1][1], smooth(u)); }
  return pts[pts.length - 1][1];
};
function footAt(f, g, m, side) {   // 위상 f(0=뒤꿈치 딛기)에서 발목 위치(땅 기준, 진행 방향 m)와 발 기울기(라디안, + 발끝 들림)
  const D = g.D, roll = g.roll;   // roll: 뒤꿈치·발끝 구르기를 쓸지 (앞뒤 걸음만)
  const c = side === 'L' ? -g.width : g.width;
  // 옆걸음: 발이 엇갈린다. 뒤따르는 발(가는 쪽 반대 발)은 앞쪽 줄로, 앞장서는 발은 뒤쪽 줄로 딛고,
  //   휘두를 때 뒤따르는 발은 앞으로, 앞장서는 발은 뒤로 비켜 지나가서 두 발이 부딪히지 않는다
  const sideStep = m[0] !== 0 && g.cross;
  const trail = sideStep && ((m[0] > 0) === (side === 'L'));
  const crossY = sideStep ? (trail ? g.cross : -g.cross) : 0;
  const P = (u, pitch, pivot) => {   // 진행 방향 좌표 u 의 땅 위 한 점(pivot)을 축으로 발을 pitch 만큼 기울였을 때 발목
    const fb = g.footBack || 0;   // 발 궤적을 골반보다 뒤로 (몸 전체가 앞으로 기운다: 무게중심이 발보다 앞)
    const base = [c + m[0] * (u - fb), m[1] * (u - fb) + crossY, ANK];
    if (!pitch) return { a: base, p: 0 };
    const pv = add(base, pivot), back = rotX(pitch, pivot.map((x) => -x));
    return { a: add(pv, back), p: pitch };
  };
  const hs = roll ? g.heel * D2R : 0, to = roll ? g.toeOff * D2R : 0;
  if (g.backpedal) {   // 뒷걸음질(뒤로 뛰기): 발볼로 딛고 뒤꿈치는 거의 땅에 대지 않는다. 다리를 뒤로 뻗어 발끝부터 닿고, 몸 앞쪽에서 발볼로 밀어낸다
    const ld = g.land * D2R, keep = 0.45;
    const bp = (u, k) => ({ ...P(u, -ld * k, TOE), toe: ld * k });
    if (f < g.beta) { const s = f / g.beta, u = D / 2 - D * s, w = Math.max(0, 1 - s / 0.3); return bp(u, keep + (1 - keep) * w * w); }
    const s = (f - g.beta) / (1 - g.beta), e = smooth(s);
    const A0 = bp(-D / 2, keep), A1 = bp(D / 2, 1);
    const a = A0.a.map((x, k) => lerp(x, A1.a[k], k === 2 ? s : e));
    a[2] += g.lift * Math.sin(Math.PI * Math.pow(s, 0.75)) + g.kick * 0.6 * Math.sin(Math.PI * Math.min(1, s * 1.6));
    return { a, p: lerp(A0.p, A1.p, smooth(s)), toe: lerp(A0.toe, A1.toe, smooth(s)) };
  }
  const stanceStart = () => P(D / 2, hs, HEEL), stanceEnd = () => ({ ...P(-D / 2, -to, TOE), toe: to });
  if (f < g.beta) {
    const s = f / g.beta, u = D / 2 - D * s;
    if (roll && s < 0.18) { const w = 1 - s / 0.18; return P(u, hs * w * w, HEEL); }        // 뒤꿈치로 닿아 발바닥을 내림
    if (roll && s > (g.heelOff || 0.62)) { const h0 = g.heelOff || 0.62, w = Math.pow((s - h0) / (1 - h0), g.heelPow || 2); return { ...P(u, -to * w, TOE), toe: to * w }; }   // 뒤꿈치 들고 발볼로 (발가락은 땅에 수평)
    return P(u, 0, HEEL);
  }
  const s = (f - g.beta) / (1 - g.beta), e = smooth(s);
  const A0 = stanceEnd(), A1 = stanceStart();
  const a = A0.a.map((x, k) => lerp(x, A1.a[k], k === 2 ? s : e));
  const lift = g.lift * Math.sin(Math.PI * Math.pow(s, 0.75));                    // 발을 들어 올렸다가 내린다 (앞쪽에서 일찍 높게)
  const kick = g.kick * Math.sin(Math.PI * Math.min(1, s * 1.6));                // 뛰기: 발뒤꿈치를 엉덩이 쪽으로 차올림
  a[2] += lift + kick * 0.6; a[0] -= m[0] * kick; a[1] -= m[1] * kick;
  if (sideStep) a[1] += (trail ? 1 : -1) * g.crossBow * Math.sin(Math.PI * s);
  const p = lerp(A0.p, A1.p, smooth(Math.min(1, s * 1.25)));
  return { a, p, toe: to * (1 - smooth(Math.min(1, s * 2.5))) };   // 땅을 떠나면 발가락이 펴진다
}
function gait(S, aL, aR, G, dir) {
  dir = dir || 'F';
  const g = G[dir] ? { ...G, ...G[dir] } : { ...G };   // 방향별 값(B·L·R)으로 덮어쓴다
  const N = 32, keys = [], TAU = Math.PI * 2, sideways = dir === 'L' || dir === 'R';
  const m = dir === 'L' ? [-1, 0] : dir === 'R' ? [1, 0] : dir === 'B' && g.backpedal ? [0, -1] : [0, 1];
  const bs = g.backpedal ? -1 : 1;   // 뒷걸음질: 다리 앞뒤가 반대라 골반·어깨 돌림과 팔 흔들기 방향도 반대
  g.D = g.v * g.beta * g.len;
  g.roll = !sideways;
  const hRaw = [], hEnv = [], preSwingEnd = {};
  const hAt = (ph) => { const x = (((ph % 1) + 1) % 1) * N, i0 = Math.floor(x); return lerp(hEnv[i0], hEnv[Math.min(N, i0 + 1)], x - i0); };
  const hipAt = (ph, side) => {   // 위상 ph 에서 엉덩이 관절 위치 (아래 반복문과 같은 계산)
    const c1 = Math.cos(TAU * (ph - g.beta / 2)), yaw = g.pelvisYaw * Math.cos(TAU * ph), rollA = -g.pelvisRoll * c1, sway = -g.sway * c1;
    const qR = qEuler([-(g.bodyLean || 0), rollA, -yaw]);
    return add([sway, 0, hAt(ph)], qRot(qR, OFF[side + 'UpLeg']));
  };
  const preSwing = (ph, side, st, F) => {   // 발끝 밀기: 무릎 각도 곡선 + 발볼 고정으로 발목 자리를 푼다 (두 원의 교점)
    const kd = interpCurve(g.preKnee, st) * D2R, Lk = Math.sqrt(LEG_T * LEG_T + LEG_S * LEG_S + 2 * LEG_T * LEG_S * Math.cos(kd));
    const hip = hipAt(ph, side), fb = g.footBack || 0, u = g.D / 2 - g.D * st;
    let ty = m[1] * (u - fb) + TOE[1], tz = ANK + TOE[2];
    const dx = F.a[0] - hip[0];
    if (Lk * Lk <= dx * dx) return F;
    const R1 = Math.sqrt(Lk * Lk - dx * dx), R2 = Math.hypot(TOE[1], TOE[2]);
    let ey = ty - hip[1], ez = tz - hip[2], d = Math.hypot(ey, ez);
    if (d > (R1 + R2) * 0.995) {   // 발끝을 뗄 무렵 다리가 모자라면 발끝이 땅에서 살짝 끌려 올라오며 떨어진다 (체중이 이미 앞발에 있어 보이지 않는다)
      const dd = (R1 + R2) * 0.995; ty = hip[1] + ey * dd / d; tz = hip[2] + ez * dd / d; ey = ty - hip[1]; ez = tz - hip[2]; d = dd;
    }
    if (d < Math.abs(R1 - R2)) return F;
    const a = (R1 * R1 - R2 * R2 + d * d) / (2 * d), hh = Math.sqrt(Math.max(0, R1 * R1 - a * a));
    const py = hip[1] + a * ey / d, pz = hip[2] + a * ez / d;
    const c1 = [py + hh * ez / d, pz - hh * ey / d], c2 = [py - hh * ez / d, pz + hh * ey / d];
    const A = c1[1] > c2[1] ? c1 : c2;   // 위쪽 교점 (뒤꿈치가 들린 쪽)
    const p = Math.atan2(tz - A[1], ty - A[0]) - Math.atan2(TOE[2], TOE[1]);
    if (p > 0) return F;   // 뒤꿈치가 땅 밑으로 갈 자리면 그대로
    return { a: [F.a[0], A[0], A[1]], p, toe: -p };
  };
  for (let pass = 0; pass < 2; pass++) for (let i = 0; i <= N; i++) {
    const ph = i / N, k = {};
    const fL = ph % 1, fR = (ph + 0.5) % 1;
    let FL = footAt(fL, g, m, 'L'), FR = footAt(fR, g, m, 'R');
    // 골반: 왼발 체중(위상 β/2)일 때 c2 = 1
    const c1 = Math.cos(TAU * (ph - g.beta / 2));                    // +1: 왼다리에 체중
    const yaw = sideways ? 0 : bs * g.pelvisYaw * Math.cos(TAU * ph);      // 왼다리가 앞일 때 골반 오른쪽이 앞으로 (z-)
    const rollA = sideways ? 0 : -g.pelvisRoll * c1;                  // 체중 반대쪽(들린 다리) 골반이 처진다
    const sway = sideways ? 0 : -g.sway * c1;                         // 골반이 체중 다리 쪽으로
    const turnIn = sideways ? (dir === 'R' ? -14 : 14) : 0;   // 옆걸음: 골반은 가는 쪽으로 조금 돌고 가슴은 앞을 본다
    const bodyLean = sideways ? 0 : (g.bodyLean || 0);   // 몸 전체 앞기울기 (골반부터, 도)
    const root = [-bodyLean, rollA, -yaw + turnIn];
    const qR = qEuler(root);
    // 골반 높이: 원하는 높이에서, 두 다리가 발에 닿을 수 있는 높이를 넘지 않게
    let h = g.h + g.bob * Math.cos(TAU * 2 * (ph - g.beta / 2)) * (g.run ? -1 : 1);
    if (g.run) h += g.flightUp * Math.max(0, Math.sin(Math.PI * Math.min(1, Math.max(0, ((ph % 0.5) - g.beta) / (0.5 - g.beta)))));
    // 걷기: 골반 높이는 디딘 다리의 무릎 굽힘으로 정한다 (사람 걸음의 무릎 곡선):
    //   뒤꿈치가 닿으면 무릎이 충격을 받으며 15도쯤 굽었다가(몸이 내려감), 다리 위로 넘어가며 거의 펴지고(몸이 가장 높음), 뒤꿈치를 들 때 다시 굽는다.
    //   그래서 몸은 걸음마다 부드럽게 오르내리고, 디딘 다리가 처음부터 끝까지 막대처럼 펴져 있지 않다.
    const hs = [];
    for (const [side, F, f] of [['L', FL, fL], ['R', FR, fR]]) {
      const hj = qRot(qR, OFF[side + 'UpLeg']);
      const dx = F.a[0] - (sway + hj[0]), dy = F.a[1] - hj[1];
      const reach = (LEG_T + LEG_S) * g.straight;
      if (dx * dx + dy * dy < reach * reach) h = Math.min(h, F.a[2] + Math.sqrt(reach * reach - dx * dx - dy * dy) - hj[2]);
      const st = f / g.beta;
      if (g.kneeCurve && !sideways && st < 0.62) {
        const kd = interpCurve(g.kneeCurve, st) * D2R, Lk = Math.sqrt(LEG_T * LEG_T + LEG_S * LEG_S + 2 * LEG_T * LEG_S * Math.cos(kd));
        if (dx * dx + dy * dy < Lk * Lk) hs.push(F.a[2] + Math.sqrt(Lk * Lk - dx * dx - dy * dy) - hj[2]);
      }
    }
    if (hs.length) h = Math.min(h, Math.min(...hs));
    if (pass === 0) {
      hRaw[i] = h;
      if (i === N) {   // 골반 높이표를 다 구했으면: 너무 빨리 오르내리지 않게 고르고, 발끝 밀기 자세를 미리 구해 둔다
        // 골반 높이는 너무 빨리 오르내리지 않게 한다: 낮아야 하는 곳(발이 닿아야 하는 곳)보다 앞뒤로 미리 천천히 내려간다 (낮추기만 하므로 발은 늘 닿는다)
        for (let a = 0; a <= N; a++) { let hh = Infinity; for (let j = 0; j < N; j++) { let dp = Math.abs(a - j) / N; dp = Math.min(dp, 1 - dp); hh = Math.min(hh, hRaw[j] + (g.hRate || 1e9) * dp * g.len); } hEnv[a] = hh; }
        if (g.preKnee && !sideways) for (const side of ['L', 'R']) {
          const phE = side === 'L' ? g.beta : g.beta - 0.5, Fd = footAt(g.beta - 1e-6, g, m, side), Fo = preSwing(phE, side, 1 - 1e-6, Fd);
          preSwingEnd[side] = { da: [0, 1, 2].map((q) => Fo.a[q] - Fd.a[q]), dp: Fo.p - Fd.p, dt: (Fo.toe || 0) - (Fd.toe || 0) };
        }
      }
      continue;
    }
    // 골반 높이는 너무 빨리 오르내리지 않게 한다: 낮아야 하는 곳(발이 닿아야 하는 곳)보다 앞뒤로 미리 천천히 내려간다.
    //   그래서 디딘 다리가 펴졌다 굽었다 튀지 않고, 뒷다리 무릎도 발끝을 뗄 때까지 고르게 굽는다 (낮추기만 하므로 발은 늘 닿는다)
    if (g.hRate) h = hEnv[i];
    const rootT = [sway, 0, h - HIP_Z];
    // 뒤꿈치를 든 뒤(발끝 밀기): 무릎을 사람 걸음처럼 점점 굽히고(발끝을 뗄 때 40도쯤), 발볼은 땅에 붙인 채 발목 위치와 발 기울기를 거기에 맞춘다.
    //   땅을 떠난 직후에는 그 자세에서 원래 휘두르는 길로 부드럽게 넘어간다
    if (g.preKnee && !sideways) {
      const fix = (side, f, F) => {
        if (f < g.beta) { const st = f / g.beta; if (st > (g.heelOff || 0.62)) return preSwing(ph, side, st, F); return F; }
        const s2 = (f - g.beta) / (1 - g.beta);
        if (s2 < 0.35) { const pe = preSwingEnd[side], w = 1 - smooth(s2 / 0.35); return { a: add(F.a, pe.da.map((x) => x * w)), p: F.p + pe.dp * w, toe: (F.toe || 0) + pe.dt * w }; }
        return F;
      };
      FL = fix('L', fL, FL); FR = fix('R', fR, FR);
    }
    for (const [side, F] of [['L', FL], ['R', FR]]) {
      const hjW = add(add([0, 0, HIP_Z], rootT), qRot(qR, OFF[side + 'UpLeg']));
      const v = qRot(qInv(qR), [F.a[0] - hjW[0], F.a[1] - hjW[1], F.a[2] - hjW[2]]);
      const [a, b, kn] = legIK(v);
      k[side + 'UpLeg'] = [a / D2R, b / D2R, 0];
      k[side + 'Leg'] = [-kn / D2R, 0, 0];
      k[side + 'Foot'] = [(F.p - a + kn) / D2R - root[0], -b / D2R - rollA, -root[2]];   // 발끝은 골반이 돌아도 가는 쪽을 본다
      k[side + 'Toe'] = [(F.toe || 0) / D2R, 0, 0];
    }
    const base = (j) => (S[j] || [0, 0, 0]);
    // 팔: 힘을 빼고 다리와 반대로 (왼발 앞 → 오른팔 앞). 다리보다 조금 늦게, 앞으로 조금 더. 아래팔은 앞으로 갈 때만 살짝 더 굽힌다
    const ca = Math.cos(TAU * (ph - 0.06)), sw = (x) => (x > 0 ? x : x * 0.7);
    const armK = sideways ? 0.3 : dir === 'B' && !g.backpedal ? 0.6 : 1;
    const armL = sw(-bs * g.arm * armK * ca * aL), armR = sw(bs * g.arm * armK * ca * aR);
    k.LArm = [armL + 2, 5, 0]; k.RArm = [armR + 2, -5, 0];
    k.LFore = [g.elbow + Math.max(0, armL) * 0.5, 0, 0]; k.RFore = [g.elbow + Math.max(0, armR) * 0.5, 0, 0];
    k.LHand = [0, 0, 0];
    if (S.restL) { k.LArm = S.LArm.slice(); k.LFore = S.LFore.slice(); k.LHand = S.LHand.slice(); }   // 열중쉬어(왼손 허리 뒤)는 걸을 때도 그대로
    k.RHand = [S.levelR ? -(k.RArm[0] + k.RFore[0]) : 0, 0, 0];   // 창·석궁은 흔들려도 앞으로 수평
    const lean = dir === 'F' ? g.lean : dir === 'B' ? (g.backpedal ? g.lean : -g.lean * 0.3) : g.lean * 0.4;
    // 어깨(가슴)는 골반과 반대로 돈다: 왼발이 앞이면 골반 왼쪽이 앞(root z-), 어깨는 오른쪽이 앞(가슴 z+)
    const twist = sideways ? 0 : bs * g.twist * Math.cos(TAU * (ph - 0.03));
    // 가슴 각도는 골반 기준이라 골반 돌림·기울임을 먼저 되돌리고 그 위에 어깨 돌림·기울임을 얹는다
    //   어깨는 골반이 처진 쪽과 반대로 기울고(골반 왼쪽이 처지면 왼어깨가 올라감), 숨 쉬듯 가슴이 걸음마다 살짝 들린다
    const chestRoll = -rollA * 0.6, sideLean = sideways ? (dir === 'R' ? 3 : -3) : 0;
    const chestUp = g.chestBob * Math.cos(TAU * 2 * (ph - g.beta / 2));
    k.spine = [-lean + chestUp,   // 걷고 뛸 때는 싸움 자세의 숙임을 쓰지 않고 허리를 세운다 (엉덩이가 뒤로 빠지지 않게)
      -rollA + chestRoll + sideLean, yaw + twist - turnIn];
    k.head = [(lean + bodyLean) * 0.7 - chestUp, -chestRoll * 0.8, -twist * 0.85];   // 고개는 앞을 보게 되돌린다
    k.root = root;
    k.rootT = rootT;
    keys.push([ph * g.len, k]);
  }
  if (dir === 'B' && !g.backpedal) {   // 뒤로 걷기: 앞 걸음을 거꾸로 재생 (발이 땅에 붙은 채로 뒤로 간다)
    const rev = keys.map(([t, k]) => [g.len - t, k]).reverse();
    return { len: g.len, loop: true, linear: true, keys: rev };
  }
  return { len: g.len, loop: true, linear: true, keys };
}
function locomotion(S, armSwing) {   // 서기, 걷기, 뛰기 (팔 흔들기 크기는 무기에 따라: [왼팔, 오른팔])
  const [aL, aR] = armSwing;
  // 서 있기 (4 초): 발을 어깨너비로 벌려 왼발은 조금 앞·바깥으로 틀고, 체중은 주로 오른다리에 싣는다 (짝다리).
  //   골반은 체중 다리 쪽으로 밀리고 그쪽이 올라가며, 어깨는 반대로 기운다. 무릎은 다리 IK 가 골반 높이에 맞춰 살짝 굽힌다.
  //   그 위에 숨쉬기(가슴이 오르내림), 체중을 조금씩 옮기기, 고개를 천천히 둘러보기를 얹는다. 발은 plantFeet 가 그 자리에 고정한다.
  const wide = S.idleWide || 1;
  // 몸은 정면: 골반·가슴·고개의 비틀림(z)은 자세 값을 쓰지 않고 0 근처로 둔다 (공격 자세의 대각선은 공격할 때만)
  const pose = (b, w, look) => ({ ...plus(S, {
    rootT: [0.025 * w, 0.0, -0.02 - 0.008 * b],
    LArm: [1.2 * aL * b, 1.5 + 1.5 * b, 0], RArm: [1.2 * aR * b, -1.5 - 1.5 * b, 0], LFore: [2 + 2 * b, 0, 0], RFore: [2 + 2 * b, 0, 0] }),
    root: [0, -3 * w, 0],
    spine: [0.5 - 1.6 * b, 2.5 * w, 0],   // 허리를 세워 선다
    head: [1.0 * b - 1, -1 * w, 5 * look] });
  const idle = { len: 4.0, loop: true, interp: 'spline',
    feet: { L: { a: [-0.13 * wide, 0.02, ANK], yaw: 8 * D2R }, R: { a: [0.13 * wide, -0.02, ANK], yaw: -8 * D2R } },
    keys: [[0, pose(0, 0.5, 0)], [0.9, pose(1, 0.6, 0.3)], [2.0, pose(0, 0.3, 0.5)], [2.9, pose(1, 0.45, 0)], [4.0, pose(0, 0.5, 0)]] };
  // v: 게임 속도(m/s, Players.cpp 와 맞춤), len: 한 주기(초), beta: 한 발이 땅에 있는 비율, h: 골반 높이, straight: 다리를 얼마나 펴나
    //   걷기 한 주기 1.05 초(분당 약 114 걸음), 한 걸음 0.74 m: 보통 사람이 1.4 m/s 로 걸을 때와 같다 (전에는 0.85 초로 종종걸음이었다)
  //   골반·가슴 돌림과 좌우 흔들림은 실제 걸음 크기로 줄였다 (너무 크면 모델 워킹처럼 엉덩이를 흔든다)
  const W = { v: 1.4, len: 0.95, beta: 0.58, width: 0.1, h: 1.0, bob: 0, straight: 0.997, lift: 0.07, kick: 0.03, heel: 18, toeOff: 55, heelOff: 0.55, heelPow: 1.4,
    kneeCurve: [[0, 5], [0.24, 19], [0.42, 8], [0.55, 4], [0.62, 5]], hRate: 0.35, preKnee: [[0.55, 5], [0.8, 12], [1, 38]],
    pelvisYaw: 9, pelvisRoll: 5, sway: 0.024, arm: 20, elbow: 14, lean: 1, bodyLean: 2, footBack: 0.05, twist: 5, chestBob: 1, run: false,
    B: { v: 0.98, bodyLean: -1, footBack: -0.02 }, L: { v: 0.98, len: 0.8, beta: 0.62, width: 0.06, cross: 0.06, crossBow: 0.07, lift: 0.07, h: 0.93 }, R: { v: 0.98, len: 0.8, beta: 0.62, width: 0.06, cross: 0.06, crossBow: 0.07, lift: 0.07, h: 0.93 } };   // 옆걸음 속도는 게임(Players.cpp: 걷기 1.4 x 0.7)과 같다
  // 뒤로 뛰기(B)는 앞 뛰기를 거꾸로 돌린 것이 아니라 따로 만든 뒷걸음질: 발볼로 딛고, 무릎을 굽히고 몸은 조금 앞으로, 보폭 짧고 빠르게
  const R = { v: 5.0, len: 0.66, beta: 0.3, width: 0.08, h: 0.9, bob: 0.02, straight: 0.985, lift: 0.1, kick: 0.22, heel: 8, toeOff: 35, flightUp: 0.03,
    pelvisYaw: 14, pelvisRoll: 6, sway: 0.02, arm: 34, elbow: 80, lean: 4, bodyLean: 11, footBack: 0.13, twist: 16, chestBob: 2, run: true,
    B: { backpedal: true, v: 3.0, len: 0.5, beta: 0.42, h: 0.86, straight: 0.97, lift: 0.07, kick: 0.12, land: 28, bodyLean: 6, lean: 3, footBack: 0, arm: 24, elbow: 85, pelvisYaw: 8, twist: 10, flightUp: 0.015 }, L: { v: 3.0, len: 0.46, beta: 0.4, width: 0.06, cross: 0.07, crossBow: 0.08, lift: 0.1, kick: 0.04, h: 0.88 }, R: { v: 3.0, len: 0.46, beta: 0.4, width: 0.06, cross: 0.07, crossBow: 0.08, lift: 0.1, kick: 0.04, h: 0.88 } };   // 옆으로 뛰기: 발이 엇갈리며 게임 속도(뛰기 5 x 0.6)와 같은 보폭
  // 8 방향: 앞·뒤·왼쪽·오른쪽 네 동작을 만들고, 대각선은 게임이 이웃한 둘을 섞는다 (위상을 맞춰 섞는다)
  const out = { Idle: idle };
  // 팔 층 (드는 자세): 게임은 이 동작들에서 팔 마디(빗장뼈~손)만 가져다 걷기·뛰기 위에 덮어쓴다 (이름 앞: Hold2_ 두 팔, HoldR_ 오른팔, HoldL_ 왼팔).
  //   팔 각도는 싸움 자세와 상관없는 절대값이다. 숨쉬듯 아주 조금 오르내린다
  const holdClip = (arms) => { const k = (b) => { const o = {}; for (const j of Object.keys(arms)) o[j] = arms[j].map((v, i) => v + (i === 0 ? b : 0)); return o; };
    return { len: 2.0, loop: true, interp: 'spline', keys: [[0, k(0)], [1.0, k(2)], [2.0, k(0)]] }; };
  out.Hold2_Box = holdClip({ LArm: [32, -14, 0], RArm: [32, 14, 0], LFore: [72, 0, 0], RFore: [72, 0, 0], LHand: [0, 0, -20], RHand: [0, 0, 20] });   // 상자를 두 팔로 가슴 앞에 안기
  out.HoldR_Torch = holdClip({ RArm: [22, -12, 0], RFore: [88, 0, 0], RHand: [-12, 0, 0] });   // 횃불·등불: 오른손을 앞으로, 아래팔을 세워 쥐기
  out.HoldR_Sack = holdClip({ RArm: [128, -26, 0], RFore: [138, 0, 0], RHand: [10, 0, 0] });   // 자루: 오른 어깨에 메고 손으로 잡기
  for (const [nm, g] of [['Walk', W], ['Run', R]]) for (const d of ['F', 'B', 'L', 'R']) out[nm + (d === 'F' ? '' : d)] = gait(S, aL, aR, g, d);
  return out;
}
// 회피: 몸을 낮추며 옆(왼쪽)으로 비키는 한 걸음 (실제 이동은 게임이 한다)
function dodge(S) {
  return { len: 0.55, keys: [
    [0, {}],
    [0.12, plus(S, { rootT: [-0.05, 0, -0.18], root: [0, 18, 0], spine: [-14, 0, 10], LUpLeg: [10, 30, 0], RUpLeg: [10, -12, 0], LLeg: [-60, 0, 0], RLeg: [-50, 0, 0], LArm: [10, 25, 0], RArm: [10, -25, 0] })],
    [0.32, plus(S, { rootT: [-0.05, 0, -0.14], root: [0, 12, 0], spine: [-10, 0, 8], LUpLeg: [6, 18, 0], RUpLeg: [6, -20, 0], LLeg: [-40, 0, 0], RLeg: [-30, 0, 0] })],
    [0.55, {}]] };
}
// 구르기: 몸을 말고 앞으로 한 바퀴 (root x 가 -360)
const TUCK = { spine: [-30, 0, 0], head: [30, 0, 0], LUpLeg: [110, 0, 0], RUpLeg: [110, 0, 0], LLeg: [-130, 0, 0], RLeg: [-130, 0, 0], LFoot: [20, 0, 0], RFoot: [20, 0, 0], LArm: [60, 20, 0], RArm: [60, -20, 0], LFore: [100, 0, 0], RFore: [100, 0, 0] };
function rollKeys(S, t0, endPose) {
  return [
    [t0 + 0, {}],
    [t0 + 0.1, plus(S, { rootT: [0, 0, -0.3], root: [-40, 0, 0], ...addTo(S, { spine: [-30, 0, 0], LUpLeg: [60, 0, 0], RUpLeg: [60, 0, 0], LLeg: [-80, 0, 0], RLeg: [-80, 0, 0] }) })],
    [t0 + 0.25, { ...TUCK, rootT: [0, 0, -0.42], root: [-170, 0, 0] }],
    [t0 + 0.4, { ...TUCK, rootT: [0, 0, -0.42], root: [-300, 0, 0] }],
    [t0 + 0.55, endPose ? { ...endPose, root: [-360, 0, 0] } : plus(S, { rootT: [0, 0, -0.12], root: [-360, 0, 0], spine: [-12, 0, 0], LLeg: [-40, 0, 0], RLeg: [-40, 0, 0], LUpLeg: [30, 0, 0], RUpLeg: [10, 0, 0] })],
  ];
}
function addTo(S, d) { const o = {}; for (const k of Object.keys(d)) o[k] = d[k]; return o; }   // (절대값 그대로)
function roll(S) {
  const k = rollKeys(S, 0); k.push([0.75, { root: [-360, 0, 0] }]);
  return { len: 0.75, keys: k };
}
// 구르기 공격: 구른 뒤 일어나며 그대로 공격 (캐릭터별 공격 자세를 이어 붙임)
function rollAttack(S, strikeKeys, len) {
  const k = rollKeys(S, 0, { ...strikeKeys[0][1] });
  for (const [t, p] of strikeKeys) k.push([0.55 + t, { ...p, root: [-360, 0, 0] }]);
  return { len: 0.55 + len, keys: k };
}

// ---------------------------------------------------------------- 공격 만들기 (손 궤적 + 팔 IK + 골반→가슴 순서 회전 + 발 디딤)
//   손(손목)이 지나갈 길과 날 방향을 먼저 정하고, 팔 각도는 그 손 위치에 맞춰 2 마디 IK 로 푼다 (팔꿈치 방향은 pole).
//   몸통은 골반이 먼저 돌고 가슴이 조금 늦게 따라온다 (키 시각을 어긋나게 줘서). 발은 땅 기준 자리를 정해 두고 다리 IK 로 딛는다.
//   게임은 공격하는 동안 캐릭터를 앞으로 dist 만큼 밀어 준다 (Players.cpp: 진행 u(2-u)). 그래서 땅에 붙은 발은 동작 안에서 그만큼 뒤로 가야 미끄러지지 않는다.
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const crs = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const nrm = (a) => { const n = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
const scl = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
function qBasis(x, y, z) {   // 열이 x, y, z 인 회전 행렬 → 사원수
  const m00 = x[0], m11 = y[1], m22 = z[2], tr = m00 + m11 + m22;
  let q;
  if (tr > 0) { const s = Math.sqrt(tr + 1) * 2; q = [(y[2] - z[1]) / s, (z[0] - x[2]) / s, (x[1] - y[0]) / s, 0.25 * s]; }
  else if (m00 > m11 && m00 > m22) { const s = Math.sqrt(1 + m00 - m11 - m22) * 2; q = [0.25 * s, (y[0] + x[1]) / s, (z[0] + x[2]) / s, (y[2] - z[1]) / s]; }
  else if (m11 > m22) { const s = Math.sqrt(1 + m11 - m00 - m22) * 2; q = [(y[0] + x[1]) / s, 0.25 * s, (z[1] + y[2]) / s, (z[0] - x[2]) / s]; }
  else { const s = Math.sqrt(1 + m22 - m00 - m11) * 2; q = [(z[0] + x[2]) / s, (z[1] + y[2]) / s, 0.25 * s, (x[1] - y[0]) / s]; }
  return qNorm(q);
}
function qTwo(u1, u2, w1, w2) {   // u1→w1 로 보내고, u2 는 w2 쪽으로 (두 벡터 짝 맞추기)
  const a1 = nrm(u1), a2 = nrm(sub(u2, scl(a1, dot(u2, a1)))), b1 = nrm(w1), b2 = nrm(sub(w2, scl(b1, dot(w2, b1))));
  return qMul(qBasis(b1, b2, crs(b1, b2)), qInv(qBasis(a1, a2, crs(a1, a2))));
}
// 키를 지나는 곡선 (Catmull-Rom, 처음·끝은 멈춤). pts: [[t, 값 또는 배열], ...]
function track(pts, t) {
  const n = pts.length;
  if (t <= pts[0][0]) return pts[0][1];
  if (t >= pts[n - 1][0]) return pts[n - 1][1];
  let i = 0; while (i < n - 2 && t > pts[i + 1][0]) i++;
  const [t1, p1] = pts[i], [t2, p2] = pts[i + 1], h = t2 - t1, u = (t - t1) / h;
  const tan = (k, j) => {
    if (k <= 0 || k >= n - 1) return null;
    const [ta, pa] = pts[k - 1], [tb, pb] = pts[k + 1];
    return (j === undefined ? (pb - pa) : (pb[j] - pa[j])) / (tb - ta);
  };
  const one = (j) => {
    const v1 = j === undefined ? p1 : p1[j], v2 = j === undefined ? p2 : p2[j];
    return hermite(v1, v2, tan(i, j) || 0, tan(i + 1, j) || 0, h, u);
  };
  return Array.isArray(p1) ? p1.map((_, j) => one(j)) : one();
}
// 키마다 멈추는 곡선 (발: 딛고 있는 동안 움직이지 않게). 들림(2번)은 구간 가운데서 가장 높게
function holdTrack(pts, t) {
  if (t <= pts[0][0]) return pts[0][1];
  for (let i = 0; i + 1 < pts.length; i++) if (t <= pts[i + 1][0]) {
    const [t1, a] = pts[i], [t2, b] = pts[i + 1], u = (t - t1) / (t2 - t1), e = smooth(u);
    return a.map((v, k) => (k === 2 ? lerp(v, b[k], e) + (b[4] || 0) * Math.sin(Math.PI * u) : lerp(v, b[k], e)));
  }
  return pts[pts.length - 1][1];
}
const UARM = 0.27, FARM = 0.25;
function solveArm(P, s, H, pole, hasBow) {   // 손목을 땅 기준 H 에 (팔꿈치는 pole 쪽으로)
  for (let it = 0; it < 3; it++) {
    const W = worldPoses(localPoses(P, hasBow), J), Qc = W.chest.q;
    const v = qRot(qInv(Qc), sub(H, W[s + 'Arm'].t));
    const d = Math.max(0.08, Math.min(Math.hypot(v[0], v[1], v[2]), (UARM + FARM) * 0.998));
    const k = Math.acos(Math.max(-1, Math.min(1, (d * d - UARM * UARM - FARM * FARM) / (2 * UARM * FARM))));
    const hl = [0, FARM * Math.sin(k), -UARM - FARM * Math.cos(k)];
    P[s + 'Arm'] = qToEuler(qTwo(hl, [0, -1, 0], v, qRot(qInv(Qc), pole)));
    P[s + 'Fore'] = [k / D2R, 0, 0];
  }
}
function setHand(P, s, blade, edge, hasBow, prevQ) {   // 손 +y = 날 방향, 손 ±x = 날이 나가는 쪽 (부호는 앞 장면과 가까운 쪽)
  const W = worldPoses(localPoses(P, hasBow), J), Qf = W[s + 'Fore'].q;
  const qa = qTwo([0, 1, 0], [1, 0, 0], blade, edge), qb = qTwo([0, 1, 0], [-1, 0, 0], blade, edge);
  const near = (q) => Math.abs(dot4(q, prevQ));
  const q = near(qa) >= near(qb) ? qa : qb;
  P[s + 'Hand'] = qToEuler(qMul(qInv(Qf), q));
  return q;
}
const dot4 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
// spec: len, dist (게임이 밀어 주는 거리), feet: { L: [[t, [x, y, 들림], 방위도]], R: ... } (땅 기준, 시작 자리 0),
//   yaw / twist / lean / bend / drop / shift(골반 앞뒤 y, 좌우 x): [[t, 값]] , hand: [[t, [x, y, z]]] (땅 기준 손목), tilt: [[t, 날 들림]], pole, head
function strikeClip(S, spec, hasBow) {
  const F = 60, n = Math.round(spec.len * F), dt = spec.len / n, keys = [];
  const D = (t) => {   // 게임이 밀어 준 거리 (Players.cpp stepAct 와 같은 식: move 구간이 있으면 그 사이 smoothstep, 없으면 u(2-u))
    if (spec.move) { const u = Math.max(0, Math.min(1, (t - spec.move[0]) / (spec.move[1] - spec.move[0]))); return (spec.dist || 0) * smooth(u); }
    const u = Math.min(1, t / spec.len); return (spec.dist || 0) * u * (2 - u);
  };
  const W0 = worldPoses(localPoses(fullPose(S, {}), hasBow), J);
  let prevQ = qNorm(W0.RHand.q), prevEdge = [1, 0, 0], prevH = null;
  for (let i = 0; i <= n; i++) {
    const t = i * dt, P = fullPose(S, {}), d = D(t);
    const yaw = track(spec.yaw, t), tw = track(spec.twist, t);
    P.root = [0, track(spec.roll || [[0, 0]], t), yaw];
    const sh = track(spec.shift, t);
    P.rootT = [sh[0], sh[1], (S.rootT || [0, 0, 0])[2] + track(spec.drop, t)];
    P.spine = [(S.spine || [0, 0, 0])[0] + track(spec.lean, t), track(spec.bend || [[0, 0]], t), tw];
    P.head = [(S.head || [0, 0, 0])[0] - 0.5 * track(spec.lean, t), 0, -(yaw + tw) * (spec.headFollow === undefined ? 0.75 : spec.headFollow)];
    if (spec.left) { const l = track(spec.left, t); P.LArm = l[0]; P.LFore = l[1]; P.LHand = l[2]; }
    // 발: 땅 기준 자리 - 게임이 밀어 준 거리 (동작 안에서 본 자리)
    const ft = {};
    for (const s of ['L', 'R']) {
      const f = holdTrack(spec.feet[s], t);   // [x, y, 들림, 방위(도)]
      const mv = spec.dir || [0, 1];   // 게임이 미는 방향 (몸 기준, 기본 앞)
      ft[s] = { a: [f[0] - mv[0] * d, f[1] - mv[1] * d, ANK + Math.max(0, f[2])], yaw: f[3] * D2R };
    }
    // 다리가 닿도록 골반을 낮춘다
    for (let it = 0; it < 3; it++) {
      const W = worldPoses(localPoses(P, hasBow), J);
      let drop = 0;
      for (const s of ['L', 'R']) {
        const A = ft[s].a, hj = W[s + 'UpLeg'].t, R = (LEG_T + LEG_S) * 0.99;
        const hx = A[0] - hj[0], hy = A[1] - hj[1], hz2 = R * R - hx * hx - hy * hy;
        const maxZ = A[2] + (hz2 > 0 ? Math.sqrt(hz2) : 0);
        drop = Math.max(drop, hj[2] - maxZ);
      }
      if (drop <= 1e-4) break;
      P.rootT[2] -= drop;
    }
    for (const s of ['L', 'R']) { solveLeg(P, s, ft[s].a, ft[s].yaw, hasBow); P[s + 'Toe'] = [0, 0, 0]; }
    if (spec.noArms) {   // 팔은 IK 없이 자세에 더하기만 (대시처럼 무기를 쓰지 않는 동작)
      for (const [j, tr] of [['RArm', spec.armR], ['LArm', spec.armL], ['RFore', spec.foreR], ['LFore', spec.foreL]]) if (tr && !(S.restL && j[0] === 'L')) {   // (열중쉬어 왼팔은 그대로)
        const d = track(tr, t); P[j] = P[j].map((v, k) => v + d[k]); }
    } else {
      // 손: 땅 기준 궤적도 게임이 밀어 준 만큼 뒤로 (몸과 같이 간다: 손 궤적은 몸 기준으로 쓴다)
      const H = track(spec.hand, t);
      const pole = spec.pole ? track(spec.pole, t) : [0.3, -0.3, -1];
      solveArm(P, 'R', H, pole, hasBow);
      if (spec.lhand) solveArm(P, 'L', track(spec.lhand, t), spec.lpole ? track(spec.lpole, t) : [-0.6, -0.2, -1], hasBow);   // 왼손(방패·석궁 받침)도 궤적으로
      // 날 방향: 가슴 축에서 손 쪽으로 (팔과 같은 방향으로 뻗음) + 들림, 날이 나가는 쪽 = 손이 움직이는 방향
      const Wn = worldPoses(localPoses(P, hasBow), J);
      let blade;
      if (spec.blade) blade = nrm(track(spec.blade, t));
      else if (spec.bladeYaw) { const a = track(spec.bladeYaw, t) * D2R; blade = nrm([-Math.sin(a), Math.cos(a), track(spec.tilt || [[0, 0]], t)]); }   // 날 방향을 각도로 (0 = 앞, + = 왼쪽)
      else { const c = Wn.chest.t, r = nrm([H[0] - c[0], H[1] - c[1], 0]), tl = track(spec.tilt || [[0, 0.2]], t); blade = nrm([r[0], r[1], tl]); }
      const H2 = track(spec.hand, Math.min(spec.len, t + dt));
      let edge = spec.edge ? track(spec.edge, t) : prevH ? sub(H2, prevH) : prevEdge;   // 창·석궁처럼 날 쪽이 없으면 edge 로 손 돌림을 정한다
      if (Math.hypot(edge[0], edge[1], edge[2]) < 1e-3) edge = prevEdge; else edge = nrm(edge);
      if (Math.abs(dot(edge, blade)) > 0.95) edge = prevEdge;
      prevEdge = edge; prevH = H;
      prevQ = setHand(P, 'R', blade, edge, hasBow, prevQ);
      if (spec.twoHand) {   // 양손잡기: 왼손을 창대 위(오른손에서 twoHand m 앞)에 쥐게 한다. 손 방향은 오른손과 같게
        const W = worldPoses(localPoses(P, hasBow), J), qR = W.RHand.q, dir = qRot(qR, [0, 1, 0]);
        const grip = add(W.RHand.t, qRot(qR, [0, 0, -0.06]));
        //   왼손이 닿는 곳: 창대에서 왼 어깨에 가장 가까운 점 쪽으로 미끄러진다 (오른손에서 0.3~twoHand+0.3 m 사이)
        const near = dot(sub(W.LArm.t, grip), dir), sl = Math.max(0.3, Math.min(spec.twoHand + 0.3, 0.5 * (near + spec.twoHand)));
        const pt = add(grip, scl(dir, sl));
        const qL = qTwo([0, 1, 0], [1, 0, 0], dir, qRot(qR, [1, 0, 0]));
        solveArm(P, 'L', sub(pt, qRot(qL, [0, 0, -0.06])), spec.lpole ? track(spec.lpole, t) : [-0.6, -0.4, -1], hasBow);
        const W2 = worldPoses(localPoses(P, hasBow), J);
        P.LHand = qToEuler(qMul(qInv(W2.LFore.q), qL));
      }
    }
    keys.push([t, P]);
  }
  return { len: spec.len, linear: true, solved: true, keys };
}

// 대시 (예전 구르기 자리): 몸은 보던 쪽을 그대로 보고 앞/뒤/왼쪽/오른쪽으로 0.45 초에 튀어 나간다 (게임: Players.cpp 대시, 0.02~0.32 초에 미끄러짐)
//   앞: 몸을 숙이고 왼발부터 크게 / 뒤: 오른발부터 짧게 뒤로 뛰며 몸은 살짝 숙인 채 / 옆: 가는 쪽 발부터, 몸을 그쪽으로 기울인다
const DASH_DIST = 3.2, DASH_K = { F: 1.0, B: 0.7, L: 0.85, R: 0.85 };
function dashClip(S, dir, extra) {   // extra: 손 궤적 등 덧붙일 것 (뒤로 뛰며 쏘기)
  const u = { F: [0, 1], B: [0, -1], L: [-1, 0], R: [1, 0] }[dir], dist = DASH_DIST * DASH_K[dir], M = [0.02, 0.32];
  const Dd = (t) => dist * smooth(Math.max(0, Math.min(1, (t - M[0]) / (M[1] - M[0]))));
  const base = { L: [-0.13, 0.02, 0, 8], R: [0.13, -0.02, 0, -8] };
  const at = (f, d, lift) => [f[0] + u[0] * d, f[1] + u[1] * d, 0, f[3], lift || 0];
  const lead = { F: 'L', B: 'R', L: 'L', R: 'R' }[dir], trail = lead === 'L' ? 'R' : 'L', ahead = dir === 'B' ? 0.18 : 0.3;
  // 한 번 박차고 낮게 뛰는 걸음 (두 발이 몸과 같이 간다: 다리가 벌어지지 않게).
  //   0~0.06 뒷발로 박참 → 앞발이 먼저 떠서 0.28 에 착지 → 뒷발은 0.34 에 따라 붙는다. 땅 위 발 자리 = 몸이 간 거리 + 앞뒤 간격
  const feet = {};
  const T = [0, 0.03, 0.06, 0.1, 0.14, 0.18, 0.22, 0.26, 0.28, 0.31, 0.34, 0.45];
  const hop = (b, t0, t1, gap0, gap1, h) => T.map((t) => {
    if (t <= t0) return [t, at(b, 0)];
    if (t >= t1) return [t, at(b, dist + gap1)];
    const v = (t - t0) / (t1 - t0);
    return [t, at(b, Dd(t) + gap0 + (gap1 - gap0) * v, h * Math.sin(Math.PI * v))];
  });
  feet[lead] = hop(base[lead], 0.04, 0.28, 0.0, ahead * 0.5, 0.11);
  feet[trail] = hop(base[trail], 0.07, 0.34, -0.05, 0, 0.14);
  const lean = { F: -20, B: -7, L: -6, R: -6 }[dir], roll = { F: 0, B: 0, L: -9, R: 9 }[dir];
  const swing = { F: -28, B: 18, L: 0, R: 0 }[dir], out = { F: 0, B: 0, L: 14, R: 14 }[dir], wk = S.levelR ? 0.2 : 1, lk = S.levelR ? 1.0 : 0;   // 창·석궁 든 팔은 조금만 흔들고, 몸을 숙인 만큼 들어 무기를 수평으로
  return strikeClip(S, { len: 0.45, dist, move: M, dir: u, noArms: true, feet,
    drop: [[0, 0], [0.05, -0.08], [0.15, 0.04], [0.24, 0.02], [0.3, -0.06], [0.36, -0.1], [0.45, 0]], lean: [[0, 0], [0.08, lean], [0.28, lean * 0.6], [0.36, lean * 0.3], [0.45, 0]],
    roll: [[0, 0], [0.1, roll], [0.3, roll * 0.6], [0.45, 0]], shift: [[0, [0, 0, 0]], [0.45, [0, 0, 0]]],
    yaw: [[0, 0], [0.45, 0]], twist: [[0, 0], [0.15, dir === 'L' ? 6 : dir === 'R' ? -6 : 0], [0.45, 0]],
    armR: [[0, [0, 0, 0]], [0.08, [swing * 0.6 * wk - lk * lean, -out * wk * 0.5, 0]], [0.14, [swing * wk - lk * lean, -out * wk, 0]], [0.28, [swing * 0.6 * wk - lk * lean * 0.6, -out * 0.6 * wk, 0]], [0.36, [-lk * lean * 0.3, 0, 0]], [0.45, [0, 0, 0]]],
    armL: [[0, [0, 0, 0]], [0.14, [swing * 0.8, out, 0]], [0.32, [swing * 0.4, out * 0.6, 0]], [0.45, [0, 0, 0]]], ...(extra || {}) });
}
// ---- 점프 (Space): 게임이 몸 전체를 띄우므로(0.9 m, 약 1 초) 동작은 제자리에서 다리를 접고 펴는 것만 한다.
//   JumpAir 는 뛰어오른 뒤 지난 시간으로 재생(차고 오름 → 무릎 당김 → 내려올 때 다리를 펴 땅을 찾음), JumpLand 는 내려앉아 무릎으로 받는 0.3 초
function jumpClips(S, hasBow) {
  const L0 = [-0.13, 0.02, 0, 8], R0 = [0.13, -0.02, 0, -8];
  const f = (b, dy, lift) => [b[0], b[1] + dy, lift, b[3]];
  const k = S.levelR ? 0.25 : 1;   // 창·석궁을 든 오른팔은 조금만 (무기가 하늘로 들리지 않게)
  const sc = (tr) => tr.map(([t, v]) => [t, v.map((x) => x * k)]);
  const air = strikeClip(S, { len: 1.0, noArms: true, ...flat0,
    feet: { L: [[0, f(L0, 0, 0)], [0.08, f(L0, 0.02, 0.06)], [0.3, f(L0, 0.12, 0.34)], [0.55, f(L0, 0.1, 0.3)], [0.85, f(L0, 0.04, 0.06)], [1.0, f(L0, 0.02, 0.02)]],
            R: [[0, f(R0, 0, 0)], [0.1, f(R0, -0.04, 0.1)], [0.32, f(R0, -0.08, 0.26)], [0.55, f(R0, -0.06, 0.24)], [0.85, f(R0, -0.02, 0.05)], [1.0, f(R0, -0.02, 0.02)]] },
    lean: [[0, 4], [0.3, 10], [0.6, 6], [1.0, 2]],
    armR: sc([[0, [30, -6, 0]], [0.12, [38, -14, 0]], [0.4, [20, -26, 0]], [0.8, [16, -22, 0]], [1.0, [10, -14, 0]]]),
    armL: [[0, [30, 6, 0]], [0.12, [38, 14, 0]], [0.4, [20, 26, 0]], [0.8, [16, 22, 0]], [1.0, [10, 14, 0]]],
    foreR: sc([[0, [10, 0, 0]], [0.4, [20, 0, 0]], [1.0, [10, 0, 0]]]), foreL: [[0, [10, 0, 0]], [0.4, [20, 0, 0]], [1.0, [10, 0, 0]]] }, hasBow);
  const land = strikeClip(S, { len: 0.3, noArms: true, feet: { L: [[0, L0]], R: [[0, R0]] },
    shift: [[0, [0, 0, 0]]], yaw: [[0, 0]], twist: [[0, 0]],
    drop: [[0, -0.03], [0.08, -0.15], [0.18, -0.1], [0.3, 0]], lean: [[0, 4], [0.08, 14], [0.3, 0]],
    armR: [[0, [10 * k, -14 * k, 0]], [0.08, [24 * k, -24 * k, 0]], [0.3, [0, 0, 0]]], armL: [[0, [10, 14, 0]], [0.08, [24, 24, 0]], [0.3, [0, 0, 0]]] }, hasBow);
  return { JumpAir: air, JumpLand: land };
}
// 기술 동작에서 발을 그 자리에 두는 발 표 (오른발 R, 왼발 L: [x, y, 들림, 방위])
const stay = (L, R) => ({ L: [[0, L]], R: [[0, R]] });
const flat0 = { shift: [[0, [0, 0, 0]]], yaw: [[0, 0]], twist: [[0, 0]], lean: [[0, 0]], drop: [[0, 0]] };
// ---- 캐릭터별 공격
// 열중쉬어: 왼손 손목을 허리 뒤 가운데(골반 기준 aim)에 대고 팔꿈치는 옆뒤로. 자세 값은 IK 로 풀어 stance 에 넣는다
function restBehindBack(S, aim) {
  const P = fullPose(S, {});
  const W = worldPoses(localPoses(P, false), J), Q = W.hips.q;
  solveArm(P, 'L', add(W.hips.t, qRot(Q, aim)), qRot(Q, [-1, -0.7, 0.1]), false);
  S.LArm = P.LArm; S.LFore = P.LFore; S.restL = true;
  S.LHand = process.env.LH ? JSON.parse(process.env.LH) : [0, 0, 0];
}
function assassinClips(S) {
  restBehindBack(S, process.env.LB ? JSON.parse(process.env.LB) : [0.02, -0.2, 0.1]);
  const c = locomotion(S, [1, 1]);
  // 평타 2연타 (엘든링 단검처럼 짧고 빠르게): 준비 동작은 짧게, 골반이 먼저 돌고 가슴·어깨·팔이 차례로 따라오며 손목으로 채찍처럼 벤다.
  //   칠 때마다 오른발이 반 걸음 미끄러져 들어가고 왼발이 따라 붙는다 (게임이 앞으로 0.3 m 밀어 준다). 0.5 초, 0.19 초에 날이 몸 앞을 지난다
  const GUARD = [0.12, 0.36, 1.12];
  const stepIn = { L: [[0, [-0.13, 0, 0, 14]], [0.22, [-0.13, 0, 0, 14]], [0.36, [-0.13, 0.3, 0, 12, 0.05]], [0.5, [-0.13, 0.3, 0, 12]]],
    R: [[0, [0.14, -0.02, 0, -12]], [0.06, [0.14, -0.02, 0, -12]], [0.18, [0.15, 0.3, 0, -8, 0.05]], [0.5, [0.14, 0.28, 0, -12]]] };
  const hitBody = { drop: [[0, 0], [0.08, -0.02], [0.2, -0.07], [0.32, -0.06], [0.5, 0]], lean: [[0, 0], [0.08, -2], [0.2, -12], [0.5, 0]],
    shift: [[0, [0, 0, 0]], [0.08, [0, -0.03, 0]], [0.2, [0.02, 0.05, 0]], [0.5, [0, 0, 0]]] };
  //   1타: 안쪽(왼쪽 어깨 앞)에서 바깥쪽(오른쪽)으로 손등 베기
  c.Attack1 = strikeClip(S, { len: 0.5, dist: 0.3, move: [0.06, 0.3], feet: stepIn, ...hitBody,
    hand: [[0, GUARD], [0.08, [-0.18, 0.3, 1.24]], [0.14, [-0.1, 0.52, 1.2]], [0.19, [0.12, 0.64, 1.15]], [0.24, [0.42, 0.48, 1.08]], [0.3, [0.52, 0.22, 1.02]], [0.5, GUARD]],
    yaw: [[0, 0], [0.08, 22], [0.15, 12], [0.22, -12], [0.3, -20], [0.5, 0]], twist: [[0, 0], [0.08, 14], [0.15, 14], [0.21, -6], [0.3, -18], [0.5, 0]],
    tilt: [[0, 0.3], [0.08, 0.4], [0.19, 0.05], [0.3, -0.1], [0.5, 0.3]],
    pole: [[0, [0.2, -0.2, -1]], [0.08, [0.4, 0.3, -1]], [0.2, [0, -0.2, -1]], [0.5, [0.2, -0.2, -1]]] });
  //   2타: 바깥쪽(오른쪽)에서 안쪽(왼쪽)으로 되돌려 베기
  c.Attack2 = strikeClip(S, { len: 0.5, dist: 0.3, move: [0.06, 0.3], feet: stepIn, ...hitBody,
    hand: [[0, GUARD], [0.08, [0.46, 0.2, 1.22]], [0.14, [0.4, 0.5, 1.18]], [0.19, [0.08, 0.66, 1.12]], [0.24, [-0.24, 0.5, 1.06]], [0.31, [-0.3, 0.25, 1.02]], [0.5, GUARD]],
    yaw: [[0, 0], [0.08, -22], [0.15, -10], [0.22, 16], [0.3, 26], [0.5, 0]], twist: [[0, 0], [0.08, -16], [0.15, -14], [0.21, 8], [0.3, 20], [0.5, 0]],
    tilt: [[0, 0.3], [0.08, 0.45], [0.19, 0.05], [0.3, -0.1], [0.5, 0.3]],
    pole: [[0, [0.2, -0.2, -1]], [0.08, [0.6, -0.2, -0.6]], [0.2, [0.2, -0.3, -1]], [0.3, [-0.2, -0.2, -1]], [0.5, [0.2, -0.2, -1]]] });
  // 구르기 공격 끝 자세: 낮게 뛰어들며 단검으로 찌르기
  const lunge = plus(S, { rootT: [0, 0, -0.18], spine: [-28, 0, 0], head: [-14, 0, 0], LUpLeg: [60, 4, 0], LLeg: [-70, 0, 0], RUpLeg: [-30, -4, 0], RLeg: [-20, 0, 0], RFoot: [30, 0, 0],
    LArm: [100, -10, 0], LFore: [0, 0, 0], LHand: [-30, 0, 0], RArm: [100, 10, 0], RFore: [0, 0, 0], RHand: [-90, 0, 0] });
  // 대시 공격 (0.8 초, 게임이 1.8 m 밀어 줌): 달려오던 힘 그대로 오른발을 멀리 내디디며 낮게 깊이 찌르고, 왼발이 따라와 선다
  c.DashAttack = strikeClip(S, { len: 0.8, dist: 1.8,
    feet: { R: [[0, [0.14, -0.02, 0, -12]], [0.04, [0.14, 0.05, 0, -12]], [0.3, [0.16, 1.45, 0, -6, 0.12]], [0.6, [0.16, 1.45, 0, -6]], [0.8, [0.14, 1.78, 0, -12, 0.05]]],
      L: [[0, [-0.13, 0, 0, 14]], [0.18, [-0.13, 0.2, 0, 14]], [0.42, [-0.14, 1.15, 0, 18, 0.06]], [0.55, [-0.14, 1.15, 0, 18]], [0.74, [-0.13, 1.8, 0, 14, 0.05]], [0.8, [-0.13, 1.8, 0, 14]]] },
    drop: [[0, -0.02], [0.15, -0.06], [0.34, -0.2], [0.55, -0.18], [0.8, 0]], lean: [[0, -10], [0.2, -18], [0.36, -30], [0.55, -24], [0.8, 0]],
    shift: [[0, [0, 0, 0]], [0.36, [0.02, 0.12, 0]], [0.6, [0, 0.05, 0]], [0.8, [0, 0, 0]]],
    yaw: [[0, 0], [0.18, -18], [0.36, 22], [0.55, 18], [0.8, 0]], twist: [[0, 0], [0.2, -12], [0.36, 12], [0.55, 10], [0.8, 0]],
    hand: [[0, GUARD], [0.2, [0.24, 0.02, 1.02]], [0.27, [0.16, 0.45, 1.0]], [0.34, [0.07, 1.0, 0.98]], [0.42, [0.06, 1.0, 0.98]], [0.55, [0.08, 0.8, 1.02]], [0.8, GUARD]],
    blade: [[0, [0, 1, 0.3]], [0.2, [0, 1, 0.05]], [0.36, [0, 1, -0.12]], [0.55, [0, 1, -0.1]], [0.8, [0, 1, 0.3]]],
    pole: [[0, [0.2, -0.2, -1]], [0.2, [0.3, -0.5, -0.6]], [0.36, [0.6, -0.2, -1]], [0.8, [0.2, -0.2, -1]]] });
  // 강공격 (1.0 초, 게임이 1.2 m 밀어 줌): 몸을 낮추고 단검을 오른 허리로 당겼다가(힘 모으기) 크게 한 걸음 뛰어들며 깊게 찌른다. 찌른 채 잠깐 멈췄다 돌아온다
  c.HeavyAttack = strikeClip(S, { len: 1.0, dist: 1.0, move: [0.34, 0.62],
    feet: { R: [[0, [0.14, -0.02, 0, -12]], [0.36, [0.14, -0.02, 0, -12]], [0.54, [0.16, 1.28, 0, -6, 0.1]], [0.78, [0.16, 1.28, 0, -6]], [0.95, [0.14, 0.98, 0, -12, 0.04]], [1.0, [0.14, 0.98, 0, -12]]],
      L: [[0, [-0.13, 0, 0, 14]], [0.12, [-0.15, -0.12, 0, 22, 0.03]], [0.44, [-0.15, -0.12, 0, 22]], [0.62, [-0.14, 0.6, 0, 20, 0.06]], [0.8, [-0.14, 0.6, 0, 20]], [0.97, [-0.13, 1.0, 0, 14, 0.05]], [1.0, [-0.13, 1.0, 0, 14]]] },
    drop: [[0, 0], [0.3, -0.14], [0.42, -0.15], [0.56, -0.2], [0.74, -0.18], [1.0, 0]], lean: [[0, 0], [0.3, -12], [0.42, -10], [0.56, -24], [0.74, -22], [1.0, 0]],
    shift: [[0, [0, 0, 0]], [0.3, [0, -0.06, 0]], [0.56, [0.02, 0.1, 0]], [0.75, [0, 0.08, 0]], [1.0, [0, 0, 0]]],
    yaw: [[0, 0], [0.3, -22], [0.42, -24], [0.56, 20], [0.74, 18], [1.0, 0]], twist: [[0, 0], [0.3, -12], [0.45, -14], [0.57, 14], [0.74, 12], [1.0, 0]],
    hand: [[0, GUARD], [0.3, [0.27, -0.02, 1.04]], [0.42, [0.28, -0.04, 1.02]], [0.5, [0.18, 0.45, 1.06]], [0.56, [0.06, 1.05, 1.08]], [0.64, [0.05, 1.05, 1.08]], [0.76, [0.07, 0.92, 1.1]], [1.0, GUARD]],
    blade: [[0, [0, 1, 0.3]], [0.3, [0.05, 1, 0.1]], [0.42, [0.05, 1, 0.1]], [0.56, [0, 1, -0.04]], [0.76, [0, 1, 0]], [1.0, [0, 1, 0.3]]],
    pole: [[0, [0.2, -0.2, -1]], [0.3, [0.5, -0.5, -0.6]], [0.56, [0.7, -0.2, -0.7]], [1.0, [0.2, -0.2, -1]]] });
  for (const d of ['F', 'B', 'L', 'R']) c['Dash' + d] = dashClip(S, d);   // 대시 4 방향 (구르기·회피·구르기 공격은 뺐다)
  // ---- 기술 (E/C/V)
  const AF = stay([-0.13, 0, 0, 14], [0.14, -0.02, 0, -12]);
  //   은신 (0.5 초): 몸을 낮게 웅크리며 단검을 가슴 앞으로 감추고 고개를 숙인다
  c.Skill_Stealth = strikeClip(S, { len: 0.5, feet: AF, ...flat0,
    drop: [[0, 0], [0.25, -0.26], [0.4, -0.24], [0.5, -0.12]], lean: [[0, 0], [0.25, -24], [0.5, -14]], yaw: [[0, 0], [0.25, 10], [0.5, 0]],
    hand: [[0, GUARD], [0.25, [0.02, 0.2, 0.86]], [0.5, [0.06, 0.28, 0.98]]], blade: [[0, [0, 1, 0.3]], [0.25, [0, 0.3, -1]], [0.5, [0, 0.6, -0.6]]],
    pole: [[0, [0.3, -0.3, -1]], [0.25, [0.8, -0.2, -0.5]]], headFollow: 0.5 });
  //   그림자 도약 (0.35 초): 낮게 웅크렸다가 앞으로 몸을 던진다 (0.12 초에 8 m 앞으로 옮겨진다)
  c.Skill_Blink = strikeClip(S, { len: 0.35, feet: AF, ...flat0, noArms: true,
    drop: [[0, 0], [0.1, -0.2], [0.16, -0.12], [0.35, 0]], lean: [[0, 0], [0.1, -34], [0.18, -20], [0.35, 0]],
    armR: [[0, [0, 0, 0]], [0.1, [-35, -10, 0]], [0.2, [-10, 0, 0]], [0.35, [0, 0, 0]]], armL: [[0, [0, 0, 0]], [0.1, [-10, 0, 0]], [0.35, [0, 0, 0]]] });
  //   투척 단검 (0.45 초): 등 뒤 단검을 왼손으로 뽑아 몸을 틀며 던진다 (0.2 초에 손을 떠남)
  c.Skill_Throw = strikeClip(S, { len: 0.45, feet: AF, ...flat0,
    yaw: [[0, 0], [0.12, 24], [0.22, -18], [0.32, -14], [0.45, 0]], twist: [[0, 0], [0.12, 10], [0.24, -10], [0.45, 0]], lean: [[0, 0], [0.12, 4], [0.24, -10], [0.45, 0]],
    hand: [[0, GUARD], [0.45, GUARD]], blade: [[0, [0, 1, 0.3]]],
    lhand: [[0, [-0.22, -0.12, 0.98]], [0.12, [-0.3, -0.3, 1.38]], [0.21, [-0.08, 0.5, 1.38]], [0.3, [0.02, 0.42, 1.12]], [0.45, [-0.22, -0.12, 0.98]]],
    lpole: [[0, [-1, -0.3, -0.5]], [0.12, [-0.6, -0.4, -0.2]], [0.22, [-0.6, -0.2, -1]]] });
  return c;
}
// 방패(왼 아래팔 바깥, 가운데 [-0.08,0,-0.13], 바깥면 -x)를 가슴 기준 aim 자리에 세워 앞을 보게 하는 팔 각도 (좌표 하강으로 찾음)
//   (팔꿈치는 접히기만 하므로 방패면을 앞으로 돌리려면 아래팔 비틀기(LFore z)가 필요하다)
//   aim: 왼어깨 기준 [안쪽, 앞, 위] (m)
function shieldGuard(S, aim) {
  const foreTw = (v) => qToEuler(qMul(qAxis([1, 0, 0], v[3] * D2R), qAxis([0, 0, 1], v[4] * D2R)));   // 접고 나서 아래팔 축으로 비틀기
  const C = [-0.08, 0, -0.13], N = [-1, 0, 0];
  const cost = (v, dbg) => {
    const P = fullPose(S, { LArm: [v[0], v[1], v[2]], LFore: foreTw(v), LHand: [0, 0, 0] });
    const W = worldPoses(localPoses(P, false), J), ci = tInv(W.chest);
    const loc = (T, p) => { const w = add(T.t, qRot(T.q, p)); return add(ci.t, qRot(ci.q, w)); };
    const sh = loc(W.LArm, [0, 0, 0]), el = loc(W.LFore, [0, 0, 0]), c = loc(W.LFore, C);
    const n = qRot(qMul(ci.q, W.LFore.q), N);
    const tgt = [sh[0] + aim[0], sh[1] + aim[1], sh[2] + aim[2]];
    const e = sub(c, tgt);
    if (dbg) console.error(' c', c.map((x) => x.toFixed(2)).join(','), 'tgt', tgt.map((x) => x.toFixed(2)).join(','), 'n', n.map((x) => x.toFixed(2)).join(','), 'el', el.map((x) => x.toFixed(2)).join(','));
    return dot(e, e) * 60 + (1 - n[1]) * 4 + Math.max(0, el[2] - c[2] - 0.03) * 20 + Math.max(0, 0.12 - (el[1] - sh[1])) * 10;
  };
  let v = null, best = 1e9;
  for (const a of [0, 40, 80]) for (const b of [-40, 0, 40]) for (const c0 of [-120, -60, 0, 60]) for (const f of [60, 100]) for (const tw of [-90, 0, 90]) {
    const w = [a, b, c0, f, tw], cw = cost(w); if (cw < best) { best = cw; v = w; }
  }
  for (let step = 16; step > 0.2; step /= 2)
    for (let it = 0; it < 40; it++) {
      let moved = false;
      for (let k = 0; k < 5; k++) for (const d of [step, -step]) {
        const w = v.slice(); w[k] += d; const c = cost(w);
        if (c < best) { best = c; v = w; moved = true; }
      }
      if (!moved) break;
    }
  if (process.env.BLK_LOG) console.error('shieldGuard', v.map((x) => x.toFixed(1)).join(' '), 'cost', best.toFixed(4)), cost(v, true);
  return { LArm: [v[0], v[1], v[2]], LFore: foreTw(v), LHand: [0, 0, 0] };
}
function spearmanClips(S) {
  const c = locomotion(S, [0.9, 0.6]);
  // 창(오른손, 손 +y 쪽으로 2 m)과 방패(왼 아래팔). 왼발이 앞, 오른발이 뒤인 자세에서 시작한다
  const GUARD = [0.22, 0.12, 1.05], SHIELD = [-0.04, 0.4, 1.18], LPOLE = [-1, -0.2, -0.5], UP = [0, 0, 1];
  const F0 = { L: [-0.17, 0.17, 0, 10], R: [0.17, -0.25, 0, -25] };
  const at = (f, dy, lift) => [f[0], f[1] + dy, 0, f[3], lift || 0];
  // 공격: 허리에서 찌르기 (0.8 초, 게임이 0.3 m 밀어 줌). 오른 어깨를 뒤로 당겼다가 골반·가슴을 틀며 창을 곧게 내지르고, 앞발이 반 걸음 들어간다
  c.Attack = strikeClip(S, { len: 0.8, dist: 0.3, move: [0.1, 0.42],
    feet: { L: [[0, at(F0.L, 0)], [0.1, at(F0.L, 0)], [0.28, at(F0.L, 0.3, 0.05)], [0.8, at(F0.L, 0.3)]], R: [[0, at(F0.R, 0)], [0.3, at(F0.R, 0)], [0.48, at(F0.R, 0.3, 0.04)], [0.8, at(F0.R, 0.3)]] },
    drop: [[0, 0], [0.16, -0.03], [0.32, -0.08], [0.5, -0.07], [0.8, 0]], lean: [[0, 0], [0.16, 2], [0.32, -12], [0.5, -10], [0.8, 0]],
    shift: [[0, [0, 0, 0]], [0.16, [0, -0.05, 0]], [0.32, [0, 0.06, 0]], [0.8, [0, 0, 0]]],
    yaw: [[0, 0], [0.16, -16], [0.3, 22], [0.5, 20], [0.8, 0]], twist: [[0, 0], [0.18, -10], [0.32, 12], [0.5, 10], [0.8, 0]],
    hand: [[0, GUARD], [0.16, [0.25, -0.14, 1.06]], [0.31, [0.1, 0.72, 1.16]], [0.48, [0.1, 0.72, 1.15]], [0.8, GUARD]],
    blade: [[0, [0, 1, 0.12]], [0.16, [0.02, 1, 0.1]], [0.31, [0, 1, 0.02]], [0.48, [0, 1, 0.02]], [0.8, [0, 1, 0.12]]], edge: [[0, UP]],
    pole: [[0, [0.5, -0.3, -1]], [0.16, [0.4, -0.8, -0.4]], [0.31, [0.6, -0.1, -1]], [0.8, [0.5, -0.3, -1]]],
    lhand: [[0, SHIELD], [0.16, [-0.06, 0.44, 1.2]], [0.31, [-0.2, 0.28, 1.14]], [0.5, [-0.2, 0.28, 1.14]], [0.8, SHIELD]], lpole: [[0, LPOLE]] });
  // 대시 공격 (0.9 초, 게임이 2.5 m 밀어 줌): 달려오던 힘으로 뛰어들어 앞발을 멀리 딛고 창을 길게 내지른다
  const DD = (t) => 2.5 * smooth(Math.min(1, t / 0.5));   // 게임이 민 거리 (아래 move 와 같게)
  const dashSpec = { len: 0.9, dist: 2.5, move: [0, 0.5],
    feet: { R: [[0, at(F0.R, 0)], [0.04, at(F0.R, 0)], [0.2, at(F0.R, DD(0.2) + 0.45, 0.08)], [0.28, at(F0.R, DD(0.2) + 0.45)], [0.4, at(F0.R, DD(0.4) - 0.05, 0.16)], [0.52, at(F0.R, 2.5 - 0.3, 0.08)], [0.72, at(F0.R, 2.2)], [0.9, at(F0.R, 2.5, 0.04)]],
      L: [[0, at(F0.L, 0)], [0.14, at(F0.L, DD(0.14) - 0.35)], [0.26, at(F0.L, DD(0.26) - 0.05, 0.16)], [0.42, at(F0.L, DD(0.42) + 0.45, 0.1)], [0.68, at(F0.L, DD(0.42) + 0.45)], [0.88, at(F0.L, 2.5, 0.04)], [0.9, at(F0.L, 2.5)]] },
    drop: [[0, -0.03], [0.15, -0.05], [0.42, -0.14], [0.62, -0.12], [0.9, 0]],
    lean: [[0, -8], [0.15, -10], [0.42, -20], [0.62, -16], [0.9, 0]],
    shift: [[0, [0, 0, 0]], [0.42, [0, 0.1, 0]], [0.9, [0, 0, 0]]],
    yaw: [[0, 0], [0.18, -18], [0.42, 24], [0.62, 20], [0.9, 0]], twist: [[0, 0], [0.2, -10], [0.44, 14], [0.62, 10], [0.9, 0]],
    hand: [[0, GUARD], [0.2, [0.25, -0.14, 1.06]], [0.42, [0.1, 0.8, 1.08]], [0.6, [0.1, 0.78, 1.08]], [0.9, GUARD]],
    blade: [[0, [0, 1, 0.12]], [0.2, [0.02, 1, 0.08]], [0.42, [0, 1, -0.04]], [0.6, [0, 1, -0.03]], [0.9, [0, 1, 0.12]]], edge: [[0, UP]],
    pole: [[0, [0.5, -0.3, -1]], [0.2, [0.4, -0.8, -0.4]], [0.42, [0.6, -0.1, -1]], [0.9, [0.5, -0.3, -1]]],
    lhand: [[0, SHIELD], [0.42, [-0.22, 0.24, 1.1]], [0.62, [-0.22, 0.24, 1.1]], [0.9, SHIELD]], lpole: [[0, LPOLE]] };
  c.DashAttack = strikeClip(S, dashSpec);
  // 강공격 = 쓸어 치기 (1.3 초, 게임이 0.5 m 밀어 줌): 창을 오른쪽 뒤로 크게 당겨 힘을 모았다가, 오른발을 내디디며 골반부터 돌려 앞을 가로로 쓸어낸다
  const heavyFeet = { L: [[0, at(F0.L, 0)], [0.95, at(F0.L, 0)], [1.15, at(F0.L, 0.5, 0.05)], [1.3, at(F0.L, 0.5)]],
      R: [[0, at(F0.R, 0)], [0.52, at(F0.R, 0)], [0.74, [0.14, 0.62, 0, 10, 0.08]], [1.05, [0.14, 0.62, 0, 10]], [1.25, at(F0.R, 0.5, 0.05)], [1.3, at(F0.R, 0.5)]] };
  c.HeavyAttack = strikeClip(S, { len: 1.3, dist: 0.5, move: [0.5, 0.82],
    feet: heavyFeet,
    drop: [[0, 0], [0.4, -0.1], [0.55, -0.1], [0.75, -0.16], [1.0, -0.14], [1.3, 0]], lean: [[0, 0], [0.4, -4], [0.75, -14], [1.0, -12], [1.3, 0]],
    shift: [[0, [0, 0, 0]], [0.4, [0.04, -0.08, 0]], [0.75, [0, 0.08, 0]], [1.3, [0, 0, 0]]],
    yaw: [[0, 0], [0.4, -38], [0.55, -40], [0.74, 30], [1.0, 34], [1.3, 0]], twist: [[0, 0], [0.42, -24], [0.57, -26], [0.76, 22], [1.0, 26], [1.3, 0]],
    hand: [[0, GUARD], [0.4, [0.42, -0.16, 1.18]], [0.55, [0.43, -0.18, 1.18]], [0.66, [0.3, 0.42, 1.14]], [0.76, [-0.18, 0.5, 1.1]], [0.86, [-0.42, 0.2, 1.08]], [1.0, [-0.42, 0.16, 1.08]], [1.3, GUARD]],
    bladeYaw: [[0, 0], [0.4, -95], [0.55, -100], [0.68, -10], [0.78, 45], [1.0, 60], [1.3, 0]], tilt: [[0, 0.1], [0.4, 0.05], [0.76, -0.02], [1.0, 0], [1.3, 0.1]], edge: [[0, UP]],
    pole: [[0, [0.5, -0.3, -1]], [0.4, [0.2, -0.6, -0.8]], [0.76, [0.1, -0.2, -1]], [1.0, [-0.2, -0.4, -1]], [1.3, [0.5, -0.3, -1]]],
    lhand: [[0, SHIELD], [0.4, [-0.12, 0.42, 1.18]], [0.76, [-0.32, -0.05, 1.08]], [1.0, [-0.3, -0.06, 1.08]], [1.3, SHIELD]], lpole: [[0, LPOLE]] });
  // ---- 기술 (E/C/V)
  //   밀쳐내기 (0.7 초): 창대를 오른쪽 뒤로 당겼다가 반 걸음 들어가며 앞을 넓게 쓸어 민다
  c.Skill_Push = strikeClip(S, { len: 0.7, dist: 0.3, move: [0.1, 0.35],
    feet: { L: [[0, at(F0.L, 0)], [0.1, at(F0.L, 0)], [0.3, at(F0.L, 0.3, 0.05)], [0.7, at(F0.L, 0.3)]], R: [[0, at(F0.R, 0)], [0.3, at(F0.R, 0)], [0.5, at(F0.R, 0.3, 0.04)], [0.7, at(F0.R, 0.3)]] },
    drop: [[0, 0], [0.18, -0.06], [0.38, -0.12], [0.5, -0.1], [0.7, 0]], lean: [[0, 0], [0.18, -2], [0.38, -12], [0.7, 0]], shift: [[0, [0, 0, 0]], [0.7, [0, 0, 0]]],
    yaw: [[0, 0], [0.18, -32], [0.38, 26], [0.5, 28], [0.7, 0]], twist: [[0, 0], [0.2, -20], [0.4, 18], [0.5, 18], [0.7, 0]],
    hand: [[0, GUARD], [0.18, [0.4, -0.1, 1.16]], [0.3, [0.24, 0.45, 1.14]], [0.38, [-0.22, 0.42, 1.1]], [0.5, [-0.32, 0.2, 1.08]], [0.7, GUARD]],
    bladeYaw: [[0, 0], [0.18, -85], [0.3, -20], [0.38, 35], [0.5, 50], [0.7, 0]], tilt: [[0, 0.1], [0.3, 0], [0.7, 0.1]], edge: [[0, UP]],
    pole: [[0, [0.5, -0.3, -1]], [0.18, [0.2, -0.6, -0.8]], [0.38, [0.1, -0.2, -1]], [0.7, [0.5, -0.3, -1]]],
    lhand: [[0, SHIELD], [0.18, [-0.06, 0.44, 1.2]], [0.4, [-0.3, -0.02, 1.1]], [0.7, SHIELD]], lpole: [[0, LPOLE]] });
  //   투창 (0.8 초): 창을 어깨 위로 들어 뒤로 젖혔다가 왼발을 내디디며 앞으로 던지듯 내뻗는다 (0.42 초에 손을 떠남)
  c.Skill_Javelin = strikeClip(S, { len: 0.8,
    feet: { L: [[0, at(F0.L, 0)], [0.3, at(F0.L, 0)], [0.44, at(F0.L, 0.25, 0.05)], [0.64, at(F0.L, 0.25)], [0.8, at(F0.L, 0, 0.03)]], R: [[0, at(F0.R, 0)]] },
    drop: [[0, 0], [0.3, -0.02], [0.46, -0.08], [0.8, 0]], lean: [[0, 0], [0.3, 8], [0.46, -16], [0.6, -12], [0.8, 0]], shift: [[0, [0, 0, 0]], [0.3, [0, -0.06, 0]], [0.46, [0, 0.08, 0]], [0.8, [0, 0, 0]]],
    yaw: [[0, 0], [0.3, -34], [0.45, 24], [0.6, 20], [0.8, 0]], twist: [[0, 0], [0.32, -16], [0.46, 14], [0.8, 0]],
    hand: [[0, GUARD], [0.3, [0.3, -0.32, 1.58]], [0.42, [0.14, 0.55, 1.52]], [0.55, [0.06, 0.6, 1.22]], [0.8, GUARD]],
    blade: [[0, [0, 1, 0.12]], [0.3, [0, 1, 0.3]], [0.42, [0, 1, 0.05]], [0.55, [0, 1, -0.3]], [0.8, [0, 1, 0.12]]], edge: [[0, UP]],
    pole: [[0, [0.5, -0.3, -1]], [0.3, [1, -0.3, 0]], [0.45, [0.8, -0.2, -0.6]], [0.8, [0.5, -0.3, -1]]],
    lhand: [[0, SHIELD], [0.3, [-0.1, 0.45, 1.3]], [0.45, [-0.3, -0.05, 1.1]], [0.8, SHIELD]], lpole: [[0, LPOLE]] });
  //   방패 막기 (C, 2 초): 왼팔을 들어 방패를 가슴 앞에 세운다. 팔 층이라 걸으면서 막는다
  //   (방패가 왼 아래팔 바깥에 붙어 있어 자세 값으로 직접 잡는다: 위팔을 앞으로 들고 아래팔을 세워 방패면이 앞을 보게)
  //   방패 막기 자세는 풀어서 찾는다: 방패 가운데가 왼가슴 앞 (가슴 기준), 방패면이 앞을 보고, 팔꿈치는 방패보다 아래
  const blk = shieldGuard(S, process.env.BLK_T ? JSON.parse(process.env.BLK_T) : [0.12, 0.38, 0.02]);
  //   동작 보기용 한 번 막기 (들었다 2 초 버티고 내림). 게임은 위의 팔 층 HoldL_Block 을 쓴다
  { const st = { LArm: S.LArm, LFore: S.LFore, LHand: S.LHand || [0, 0, 0] }, sp = S.spine || [0, 0, 0], lean = { spine: [sp[0] + 6, sp[1], sp[2]] };
    c.Skill_Block = { len: 2.5, interp: 'spline', keys: [[0, st], [0.2, { ...blk, ...lean }], [1.2, { ...blk, ...lean, LArm: [blk.LArm[0] + 2, blk.LArm[1], blk.LArm[2]] }], [2.2, { ...blk, ...lean }], [2.5, st]] }; }
  c.HoldL_Block = { len: 2.0, loop: true, interp: 'spline', keys: [[0, blk], [1.0, { ...blk, LArm: [blk.LArm[0] + 2, blk.LArm[1], blk.LArm[2]] }], [2.0, blk]] };
  // ---- 양손잡기 (G 키): 오른손은 창대 뒤쪽을 허리에, 왼손은 0.45 m 앞을 쥔다. 방패는 왼 아래팔에 그대로
  //   서기·걷기·뛰기는 팔 층(Hold2_Spear2H)으로 두 팔만 이 자세로 덮고, 공격은 따로 만든 _2H 동작을 쓴다
  const G2 = [0.12, 0.0, 1.02], D2 = [-0.32, 1, 0.16], TH = 0.45, LP2 = [-0.5, -0.5, -1];
  const g2 = strikeClip(S, { len: 0.1, feet: { L: [[0, F0.L]], R: [[0, F0.R]] }, drop: [[0, 0]], lean: [[0, 0]], shift: [[0, [0, 0, 0]]], yaw: [[0, 0]], twist: [[0, 0]],
    hand: [[0, G2]], blade: [[0, D2]], edge: [[0, UP]], pole: [[0, [0.5, -0.3, -1]]], twoHand: TH, lpole: [[0, LP2]] }).keys[0][1];
  const arms2 = {}; for (const j of ['LArm', 'LFore', 'LHand', 'RArm', 'RFore', 'RHand']) arms2[j] = g2[j];
  c.Hold2_Spear2H = { len: 2.0, loop: true, interp: 'spline', keys: [[0, arms2], [1.0, { ...arms2, RArm: [arms2.RArm[0] + 1.5, arms2.RArm[1], arms2.RArm[2]] }], [2.0, arms2]] };
  //   양손 찌르기 (0.8 초): 두 손으로 창을 뒤로 당겼다가 몸통 전체로 길게 밀어 넣는다
  c.Attack_2H = strikeClip(S, { len: 0.8, dist: 0.3, move: [0.1, 0.42],
    feet: { L: [[0, at(F0.L, 0)], [0.1, at(F0.L, 0)], [0.28, at(F0.L, 0.3, 0.05)], [0.8, at(F0.L, 0.3)]], R: [[0, at(F0.R, 0)], [0.3, at(F0.R, 0)], [0.48, at(F0.R, 0.3, 0.04)], [0.8, at(F0.R, 0.3)]] },
    drop: [[0, 0], [0.16, -0.04], [0.32, -0.1], [0.5, -0.09], [0.8, 0]], lean: [[0, 0], [0.16, 3], [0.32, -14], [0.5, -12], [0.8, 0]],
    shift: [[0, [0, 0, 0]], [0.16, [0, -0.06, 0]], [0.32, [0, 0.08, 0]], [0.8, [0, 0, 0]]],
    yaw: [[0, 0], [0.16, -14], [0.3, 4], [0.5, 2], [0.8, 0]], twist: [[0, 0], [0.18, -8], [0.32, 2], [0.5, 0], [0.8, 0]],
    hand: [[0, G2], [0.16, [0.16, -0.24, 1.04]], [0.31, [0.04, 0.4, 1.1]], [0.48, [0.04, 0.4, 1.09]], [0.8, G2]],
    blade: [[0, D2], [0.16, [-0.3, 1, 0.12]], [0.31, [-0.3, 1, 0.02]], [0.48, [-0.3, 1, 0.02]], [0.8, D2]], edge: [[0, UP]],
    pole: [[0, [0.5, -0.3, -1]], [0.16, [0.4, -0.8, -0.4]], [0.31, [0.6, -0.2, -1]], [0.8, [0.5, -0.3, -1]]], twoHand: TH, lpole: [[0, LP2]] });
  //   양손 대시 찌르기 (0.9 초): 한손 대시와 같은 발놀림으로 두 손 찌르기
  c.DashAttack_2H = strikeClip(S, { ...dashSpec,
    hand: [[0, G2], [0.2, [0.16, -0.22, 1.04]], [0.42, [0.04, 0.46, 1.06]], [0.6, [0.04, 0.44, 1.06]], [0.9, G2]],
    blade: [[0, D2], [0.2, [-0.3, 1, 0.1]], [0.42, [-0.3, 1, -0.02]], [0.6, [-0.3, 1, -0.02]], [0.9, D2]], yaw: [[0, 0], [0.18, -14], [0.42, 4], [0.62, 2], [0.9, 0]], twoHand: TH, lhand: undefined, lpole: [[0, LP2]] });
  //   양손 강공격 (1.3 초): 창을 머리 위로 들어 올렸다가 오른발을 내디디며 아래로 내리찍듯 앞을 꿰뚫는다
  c.HeavyAttack_2H = strikeClip(S, { len: 1.3, dist: 0.5, move: [0.5, 0.82],
    feet: heavyFeet,
    drop: [[0, 0], [0.4, -0.02], [0.55, -0.02], [0.75, -0.18], [1.0, -0.16], [1.3, 0]], lean: [[0, 0], [0.4, 6], [0.55, 6], [0.75, -20], [1.0, -18], [1.3, 0]],
    shift: [[0, [0, 0, 0]], [0.4, [0, -0.08, 0]], [0.75, [0, 0.1, 0]], [1.3, [0, 0, 0]]],
    yaw: [[0, 0], [0.4, -18], [0.55, -20], [0.74, 12], [1.0, 10], [1.3, 0]], twist: [[0, 0], [0.42, -8], [0.57, -10], [0.76, 6], [1.0, 6], [1.3, 0]],
    hand: [[0, G2], [0.4, [0.16, -0.12, 1.5]], [0.55, [0.16, -0.14, 1.52]], [0.74, [0.04, 0.34, 1.12]], [1.0, [0.04, 0.32, 1.1]], [1.3, G2]],
    blade: [[0, D2], [0.4, [-0.2, 1, 0.05]], [0.55, [-0.2, 1, 0.08]], [0.74, [-0.16, 1, -0.22]], [1.0, [-0.16, 1, -0.2]], [1.3, D2]], edge: [[0, UP]],
    pole: [[0, [0.5, -0.3, -1]], [0.4, [0.8, -0.2, -0.3]], [0.74, [0.6, -0.2, -1]], [1.3, [0.5, -0.3, -1]]], twoHand: TH, lpole: [[0, [-0.8, -0.2, -0.5]]] });
  // 구르기 공격 끝 자세
  const lunge = plus(S, { rootT: [0, 0, -0.2], spine: [-22, 0, -14], LUpLeg: [55, 0, 0], LLeg: [-60, 0, 0], RUpLeg: [-38, 0, 0], RLeg: [-8, 0, 0], RFoot: [40, 0, 0],
    RArm: [72, 12, 0], RFore: [6, 0, 0], RHand: [-78, 0, 0], LArm: [10, 0, 0] });
  for (const d of ['F', 'B', 'L', 'R']) c['Dash' + d] = dashClip(S, d);   // 대시 4 방향 (구르기·회피·구르기 공격은 뺐다)
  return c;
}
function archerClips(S) {
  const c = locomotion(S, [1, 0.8]);
  // 공격 = 연발 석궁: 팔을 들어 겨누고 세 발 (반동)
  const aim = plus(S, { spine: [0, 0, 4], head: [0, 0, -4], RArm: [50, 6, 0], RFore: [-20, 0, 0], RHand: [-30, 0, 0], LArm: [10, 0, 0] });
  const kick = plus(S, { spine: [3, 0, 4], head: [0, 0, -4], RArm: [54, 6, 0], RFore: [-12, 0, 0], RHand: [-30, 0, 0], LArm: [10, 0, 0] });
  c.Attack = { len: 0.9, keys: [[0, {}], [0.15, aim], [0.25, kick], [0.35, aim], [0.45, kick], [0.55, aim], [0.65, kick], [0.9, {}]] };
  // 대시 공격: 미끄러지듯 낮게 들어가며 석궁 쏘기
  const slide = plus(S, { rootT: [0, 0, -0.28], spine: [6, 0, 10], LUpLeg: [70, 6, 0], LLeg: [-20, 0, 0], RUpLeg: [-10, -6, 0], RLeg: [-110, 0, 0], RFoot: [30, 0, 0],
    RArm: [74, 10, 0], RFore: [8, 0, 0], RHand: [-82, 0, 0], LArm: [-30, 40, 0] });
  c.DashAttack = { len: 0.9, keys: [[0, {}], [0.2, slide], [0.35, slide], [0.42, { ...slide, RFore: [88, 0, 0] }], [0.6, slide], [0.9, {}]] };
  // 강공격 = 특대궁: 등에서 꺼내 꽉 당겨 쏘고 다시 멤
  const reach = plus(S, { spine: [0, 0, 0], RArm: [10, -10, 0], LArm: [140, 30, 0], LFore: [100, 0, 0], bow: 0 });
  // 왼쪽 어깨를 과녁 쪽으로 (몸통 오른쪽으로 60도), 왼팔은 과녁을 향해 쭉, 오른팔은 팔꿈치를 옆으로 접어 턱까지 당김
  const side = { spine: [0, 0, -60], head: [0, 0, 55], LArm: [88, 0, 60], LFore: [0, 0, 0], LHand: [0, 0, 0], RHand: [0, 0, 0], LUpLeg: [10, 10, 0], RUpLeg: [-10, -10, 0], bow: 1 };
  const hold = plus(S, { ...side, RArm: [88, -90, 40], RFore: [60, 0, 0] });
  const draw = plus(S, { ...side, RArm: [88, -90, 70], RFore: [150, 0, 0] });
  const release = plus(S, { ...side, LArm: [84, 0, 60], RArm: [80, -90, 100], RFore: [90, 0, 0] });
  c.HeavyAttack = { len: 2.4, keys: [[0, {}], [0.3, reach], [0.4, { ...reach, bow: 1 }], [0.7, hold], [1.4, draw], [1.6, release], [1.9, release], [2.15, { ...reach, bow: 1 }], [2.25, reach], [2.4, {}]] };
  for (const d of ['F', 'B', 'L', 'R']) c['Dash' + d] = dashClip(S, d);   // 대시 4 방향 (구르기·회피·구르기 공격은 뺐다)
  // ---- 기술 (E/C/V)
  const UP = [0, 0, 1];
  //   표식 화살 (1.0 초): 특대궁을 빨리 꺼내 짧게 당겨 쏜다 (강공격을 1 초로 줄인 것)
  c.Skill_Mark = { len: 1.0, keys: JSON.parse(JSON.stringify(c.HeavyAttack.keys)).map(([t, k]) => [t / 2.4, k]) };
  //   덫 놓기 (0.6 초): 무릎을 굽혀 왼손으로 발 앞 땅에 덫을 놓는다
  const AFa = stay([-0.158, 0.044, 0, 4], [0.158, -0.102, 0, -10]);
  c.Skill_Trap = strikeClip(S, { len: 0.6, feet: AFa, ...flat0,
    drop: [[0, 0], [0.3, -0.36], [0.45, -0.36], [0.6, 0]], lean: [[0, 0], [0.3, -40], [0.45, -38], [0.6, 0]],
    hand: [[0, [0.26, 0.3, 1.1]], [0.3, [0.28, 0.2, 0.78]], [0.45, [0.28, 0.2, 0.78]], [0.6, [0.26, 0.3, 1.1]]], blade: [[0, [0, 1, 0.03]], [0.3, [0, 1, -0.3]], [0.6, [0, 1, 0.03]]], edge: [[0, UP]],
    pole: [[0, [0.5, -0.3, -1]]], lhand: [[0, [-0.3, 0.12, 0.9]], [0.3, [-0.06, 0.6, 0.2]], [0.45, [-0.06, 0.62, 0.18]], [0.6, [-0.3, 0.12, 0.9]]], lpole: [[0, [-0.6, -0.4, -0.6]]] });
  //   뒤로 뛰며 쏘기 (0.45 초): 뒤 대시와 같은 발놀림, 석궁은 앞으로 겨눈 채 0.28 초에 한 발 (반동으로 손이 튄다)
  c.Skill_BackShot = dashClip(S, 'B', { noArms: false,
    hand: [[0, [0.26, 0.3, 1.1]], [0.12, [0.2, 0.42, 1.34]], [0.27, [0.2, 0.44, 1.34]], [0.31, [0.21, 0.36, 1.38]], [0.45, [0.26, 0.3, 1.1]]],
    blade: [[0, [0, 1, 0.03]], [0.12, [0, 1, 0.02]], [0.27, [0, 1, 0.02]], [0.31, [0, 1, 0.18]], [0.45, [0, 1, 0.03]]], edge: [[0, UP]], pole: [[0, [0.6, -0.3, -1]]],
    lhand: [[0, [-0.3, 0.12, 0.9]], [0.12, [0.08, 0.32, 1.28]], [0.3, [0.08, 0.3, 1.3]], [0.45, [-0.3, 0.12, 0.9]]], lpole: [[0, [-0.6, -0.4, -0.6]]] });
  return c;
}
const CLIP_ORDER = ['Idle', 'Walk', 'WalkB', 'WalkL', 'WalkR', 'Run', 'RunB', 'RunL', 'RunR', 'Attack', 'DashF', 'DashB', 'DashL', 'DashR', 'DashAttack', 'HeavyAttack', 'JumpAir', 'JumpLand', 'Attack_2H', 'DashAttack_2H', 'HeavyAttack_2H', 'Skill_Stealth', 'Skill_Blink', 'Skill_Throw', 'Skill_Push', 'Skill_Block', 'Skill_Javelin', 'Skill_Mark', 'Skill_Trap', 'Skill_BackShot', 'Hold2_Box', 'HoldR_Torch', 'HoldR_Sack', 'Hold2_Spear2H', 'HoldL_Block'];
const clipNames = (clips) => CLIP_ORDER.flatMap((n) => (n === 'Attack' && clips.Attack1 ? ['Attack1', 'Attack2'] : [n])).filter((n) => clips[n]);

// ---------------------------------------------------------------- 발 고정 (기구학): 공격·서기·회피 동작을 깔끔하게
//   손으로 짠 키 동작을 촘촘히(60 fps) 풀어서 발이 땅에 닿아 있는 구간을 찾고, 그 구간에서는 발을 처음 닿은 자리에 수평으로 고정한다.
//   다리 각도(넓적다리·무릎·발목)는 그 발 위치에 맞춰 2 마디 IK 로 다시 계산하고, 다리가 닿지 않으면 골반을 낮춘다.
//   발이 빨리 움직이거나(내딛기) 들려 있으면 손으로 짠 그대로 두되 땅에 파묻히지 않게 한다. 구간이 바뀔 때는 짧게 섞는다.
const qToEuler = (q) => {   // qEuler 의 반대 (x 먼저, 그다음 y, z) → 도
  const [x, y, z, w] = q;
  const r00 = 1 - 2 * (y * y + z * z), r10 = 2 * (x * y + w * z), r20 = 2 * (x * z - w * y), r21 = 2 * (y * z + w * x), r22 = 1 - 2 * (x * x + y * y);
  return [Math.atan2(r21, r22) / D2R, Math.asin(Math.max(-1, Math.min(1, -r20))) / D2R, Math.atan2(r10, r00) / D2R];
};
const SOLE = { foot: [[0, -0.075, -0.08], [0, 0.09, -0.08]], toe: [[0, 0.07, 0]] };
function footInfo(W, s) {   // 발목 위치, 발 방위(땅에서 본 앞쪽 각도), 발바닥 가장 낮은 높이
  const F = W[s + 'Foot'], T = W[s + 'Toe'];
  let low = 1e9;
  for (const q of SOLE.foot) low = Math.min(low, add(F.t, qRot(F.q, q))[2]);
  for (const q of SOLE.toe) low = Math.min(low, add(T.t, qRot(T.q, q))[2]);
  const fw = qRot(F.q, [0, 1, 0]);
  return { a: F.t.slice(), yaw: Math.atan2(-fw[0], fw[1]), low };
}
function solveLeg(P, s, A, yaw, hasBow) {   // 다리 s 의 발목을 A 에, 발을 방위 yaw 로 수평하게 (P 를 고친다)
  const L = localPoses(P, hasBow), W = worldPoses(L, J);
  const qH = W.hips.q, hj = W[s + 'UpLeg'].t;
  const v = qRot(qInv(qH), [A[0] - hj[0], A[1] - hj[1], A[2] - hj[2]]);
  const [a, b, k] = legIK(v);
  P[s + 'UpLeg'] = [a / D2R, b / D2R, 0];
  P[s + 'Leg'] = [-k / D2R, 0, 0];
  const qLeg = qMul(qH, qMul(qEuler(P[s + 'UpLeg']), qEuler(P[s + 'Leg'])));
  P[s + 'Foot'] = qToEuler(qMul(qInv(qLeg), qAxis([0, 0, 1], yaw)));
}
// 공격할 때 허리만 비틀지 않고 골반이 같이 돌게: 가슴 비틀림(자세 대비)의 45% 를 골반으로 옮긴다 (가슴의 월드 방향은 그대로, 발은 plantFeet 가 고정)
function hipDrive(clip, stance) {
  const s0 = (stance.spine || [0, 0, 0])[2], r0 = stance.root || [0, 0, 0];
  for (const kf of clip.keys) {
    const k = kf[1], sp = k.spine || stance.spine || [0, 0, 0], ro = k.root || r0;
    const dz = (sp[2] - s0) * 0.45;
    if (Math.abs(dz) < 0.5) continue;
    k.root = [ro[0], ro[1], ro[2] + dz];
    k.spine = [sp[0], sp[1], sp[2] - dz];
  }
}
function plantFeet(clip, stance, hasBow) {
  const F = 60, n = Math.max(2, Math.round(clip.len * F)), dt = clip.len / n;
  const poses = [], info = { L: [], R: [] };
  for (let i = 0; i <= n; i++) {
    const P = samplePose(clip, stance, i * dt);
    const W = worldPoses(localPoses(P, hasBow), J);
    poses.push(P);
    const up = qRot(W.hips.q, [0, 0, 1])[2];
    for (const s of ['L', 'R']) { const f = footInfo(W, s); f.upright = up > 0.8; info[s].push(f); }
  }
  for (const s of ['L', 'R']) {   // 닿음: 발바닥이 땅 가까이 있고 발이 천천히 움직인다 (몸이 서 있을 때만)
    const I = info[s];
    for (let i = 0; i <= n; i++) {
      const j = Math.min(n, i + 1), h = Math.max(1, j - i), sp = Math.hypot(I[j].a[0] - I[i].a[0], I[j].a[1] - I[i].a[1]) / (h * dt);
      I[i].contact = clip.feet ? true : I[i].upright && I[i].low < 0.05 && sp < 0.6;
    }
    let anchor = null;
    for (let i = 0; i <= n; i++) {
      if (I[i].contact) {
        if (!anchor) anchor = clip.feet ? clip.feet[s] : { a: [I[i].a[0], I[i].a[1], ANK], yaw: I[i].yaw };   // 동작이 발 자리를 정해 두었으면 거기에
        I[i].tgt = anchor;
      } else anchor = null;
    }
    if (clip.loop && I[0].contact && I[n].contact) { const a0 = I[0].tgt; for (let i = n; i >= 0 && I[i].contact; i--) I[i].tgt = a0; }   // 반복 동작: 끝과 처음 구간은 같은 자리
    // 두 닿음 사이에서 발이 땅 가까이 끌려가면(손으로 짠 디딤) 발을 들었다 놓는 한 걸음으로 바꾼다
    for (let i = 0; i <= n; i++) {
      if (I[i].contact || i === 0 || !I[i - 1].contact) continue;
      let j = i; while (j <= n && !I[j].contact) j++;
      if (j > n) break;
      let maxLow = -1e9; for (let k = i; k < j; k++) maxLow = Math.max(maxLow, I[k].upright ? I[k].low : 1);
      if (maxLow < 0.12) {
        const A0 = I[i - 1].tgt, A1 = I[j].tgt, d = Math.hypot(A1.a[0] - A0.a[0], A1.a[1] - A0.a[1]);
        for (let k = i; k < j; k++) {
          const u = (k - i + 1) / (j - i + 1), e = smooth(u);
          const a = [lerp(A0.a[0], A1.a[0], e), lerp(A0.a[1], A1.a[1], e), ANK + Math.min(0.09, 0.03 + d * 0.4) * Math.sin(Math.PI * u)];
          let dy = A1.yaw - A0.yaw; while (dy > Math.PI) dy -= 2 * Math.PI; while (dy < -Math.PI) dy += 2 * Math.PI;
          I[k].contact = true; I[k].tgt = { a, yaw: A0.yaw + dy * e }; I[k].step = true;
        }
      }
      i = j;
    }
    // 닿음이 시작·끝나는 곳에서 0.08 초 섞기: w = 고정 쪽 무게
    const B = Math.max(1, Math.round(0.08 / dt));
    for (let i = 0; i <= n; i++) {
      let w = 0, tgt = null;
      for (let d = 0; d <= B; d++) {
        for (const j of [i - d, i + d]) {
          if (j < 0 || j > n || !I[j].contact) continue;
          const ww = 1 - d / (B + 1);
          if (ww > w) { w = ww; tgt = I[j].tgt; }
        }
      }
      I[i].w = I[i].contact ? 1 : smooth(w);
      I[i].useTgt = tgt;
    }
  }
  const keys = [];
  for (let i = 0; i <= n; i++) {
    const P = JSON.parse(JSON.stringify(poses[i]));
    // 골반 높이: 고정한 발에 다리가 닿도록 필요하면 낮춘다
    for (let it = 0; it < 2; it++) {
      const W = worldPoses(localPoses(P, hasBow), J);
      let drop = 0;
      for (const s of ['L', 'R']) {
        const f = info[s][i];
        if (!f.useTgt || f.w < 0.5) continue;
        const A = f.useTgt.a, hj = W[s + 'UpLeg'].t, R = (LEG_T + LEG_S) * 0.995;
        const hx = A[0] - hj[0], hy = A[1] - hj[1], hz2 = R * R - hx * hx - hy * hy;
        const maxZ = A[2] + (hz2 > 0 ? Math.sqrt(hz2) : 0);
        if (hj[2] - maxZ > drop) drop = hj[2] - maxZ;
      }
      if (drop <= 1e-4) break;
      P.rootT = [P.rootT[0], P.rootT[1], P.rootT[2] - drop];
    }
    for (const s of ['L', 'R']) {
      const f = info[s][i];
      if (f.useTgt && f.w > 1e-3) {
        const A = f.a.map((x, k) => lerp(x, f.useTgt.a[k], f.w));
        let dy = f.useTgt.yaw - f.yaw; while (dy > Math.PI) dy -= 2 * Math.PI; while (dy < -Math.PI) dy += 2 * Math.PI;
        solveLeg(P, s, A, f.yaw + dy * f.w, hasBow);
        if (f.w > 0.5 && !f.step) P[s + 'Toe'] = [0, 0, 0];
      } else if (f.upright && f.low < 0) {   // 들린 발이 땅에 파묻히면 들어 올린다
        const W = worldPoses(localPoses(P, hasBow), J), g = footInfo(W, s);
        const qLeg = qMul(W.hips.q, qMul(qEuler(P[s + 'UpLeg']), qEuler(P[s + 'Leg'])));
        const fq = qMul(qLeg, qEuler(P[s + 'Foot']));
        solveLeg(P, s, [g.a[0], g.a[1], g.a[2] - g.low], g.yaw, hasBow);
        P[s + 'Foot'] = qToEuler(qMul(qInv(qMul(W.hips.q, qMul(qEuler(P[s + 'UpLeg']), qEuler(P[s + 'Leg'])))), fq));
      }
    }
    keys.push([i * dt, P]);
  }
  return { len: clip.len, loop: !!clip.loop, linear: true, keys };
}

// ---------------------------------------------------------------- 마디 자세 (부모 기준) 계산
function localPoses(pose, hasBow) {
  const L = {};
  const qSpine = qEuler(pose.spine), qRoot = qEuler(pose.root);
  L.hips = { t: add(OFF.hips, pose.rootT), q: qRoot };
  // 몸통 비틀기·숙이기(spine)는 배가 45%, 가슴이 55% 나눠 한다
  L.belly = { t: OFF.belly, q: qEuler(pose.spine.map((v) => v * 0.45)) };
  L.chest = { t: OFF.chest, q: qEuler(pose.spine.map((v) => v * 0.55)) };
  for (const j of J.slice(3)) if (!/Clav$/.test(j)) L[j] = { t: OFF[j], q: qEuler(pose[j]) };
  // 어깨 리듬: 팔을 들면 빗장뼈가 같이 올라가고, 팔을 앞으로 뻗거나 뒤로 젖히면 어깨도 앞뒤로 나온다 (실제 어깨처럼)
  //   팔 값(키의 LArm/RArm)은 가슴 기준 팔 방향 그대로다: 빗장뼈가 돈 만큼 팔 관절은 덜 돈다
  for (const s of ['L', 'R']) {
    const qA = L[s + 'Arm'].q, d = qRot(qA, [0, 0, -1]), sg = s === 'R' ? 1 : -1;
    const ang = Math.acos(Math.max(-1, Math.min(1, -d[2])));          // 팔이 내려온 자세에서 든 각도
    const lift = Math.max(0, ang - 0.35) * 0.16;                       // 어깨 올라감 (팔을 어깨높이 넘게 들수록)
    const fwd = Math.asin(Math.max(-1, Math.min(1, d[1]))) * 0.14;     // 어깨 앞으로(+)/뒤로(-)
    const qC = qMul(qAxis([0, 0, 1], sg * fwd), qAxis([0, 1, 0], -sg * lift));
    L[s + 'Clav'] = { t: OFF[s + 'Clav'], q: qC };
    L[s + 'Arm'] = { t: OFF[s + 'Arm'], q: qMul(qInv(qC), qA) };
  }
  if (hasBow) {
    // 손에 쥔 활의 자세를 가슴 기준으로 구해 등 자세와 섞는다
    const W = { chest: L.chest };
    for (const j of ['LClav', 'LArm', 'LFore', 'LHand']) W[j] = tMul(W[PARENT[j]], L[j]);
    const inHand = tMul(tInv(W.chest), tMul(W.LHand, BOW_IN_HAND));
    const u = Math.min(1, Math.max(0, pose.bow));
    L.GreatBow = { t: BOW_BACK.t.map((v, k) => lerp(v, inHand.t[k], u)), q: qSlerpN(BOW_BACK.q, inHand.q, u) };
  }
  return L;
}
function worldPoses(L, names) {
  const W = {};
  for (const j of names) W[j] = PARENT[j] ? tMul(W[PARENT[j]], L[j]) : L[j];
  return W;
}

// ---------------------------------------------------------------- GLB 쓰기 (마디 계층 + 동작)
function glbFile(file, json, bins) {
  let js = Buffer.from(JSON.stringify(json)); while (js.length % 4) js = Buffer.concat([js, Buffer.from(' ')]);
  const bin = Buffer.concat(bins);
  const head = Buffer.alloc(12); head.write('glTF', 0); head.writeUInt32LE(2, 4); head.writeUInt32LE(12 + 8 + js.length + 8 + bin.length, 8);
  const c1 = Buffer.alloc(8); c1.writeUInt32LE(js.length, 0); c1.write('JSON', 4);
  const c2 = Buffer.alloc(8); c2.writeUInt32LE(bin.length, 0); c2.write('BIN\0', 4);
  fs.writeFileSync(file, Buffer.concat([head, c1, js, c2, bin]));
}
function Packer() { this.bins = []; this.views = []; this.accs = []; this.off = 0; }
Packer.prototype.add = function (arr, type, opt) {
  const buf = Buffer.from(new Float32Array(arr).buffer);
  const v = { buffer: 0, byteOffset: this.off, byteLength: buf.length }; if (opt && opt.target) v.target = opt.target;
  this.views.push(v); this.bins.push(buf); this.off += buf.length;
  const n = { SCALAR: 1, VEC3: 3, VEC4: 4 }[type];
  const a = { bufferView: this.views.length - 1, componentType: 5126, count: arr.length / n, type };
  if (opt && opt.minmax) { const mn = Array(n).fill(1e9), mx = Array(n).fill(-1e9); for (let i = 0; i < arr.length; i += n) for (let d = 0; d < n; d++) { mn[d] = Math.min(mn[d], arr[i + d]); mx[d] = Math.max(mx[d], arr[i + d]); } a.min = mn; a.max = mx; }
  this.accs.push(a); return this.accs.length - 1;
};
const MAT = [{ pbrMetallicRoughness: { metallicFactor: 0, roughnessFactor: 0.95 }, doubleSided: true }];
const FPS = 30;

function buildCharacter(name, parts, stance, clips) {
  const names = parts.GreatBow ? [...J, 'GreatBow'] : J.slice();
  const hasBow = !!parts.GreatBow;
  const pk = new Packer(), nodes = [], meshes = [];
  const rest = localPoses(fullPose(stance, {}), hasBow);   // 노드 기본값 = 자세(Idle 0 초)
  names.forEach((j, i) => {
    const m = parts[j]; let mesh;
    if (m.p.length) {
      const b = pk.add(m.p, 'VEC3', { target: 34962, minmax: true }); pk.add(m.n, 'VEC3', { target: 34962 }); pk.add(m.c, 'VEC3', { target: 34962 });
      meshes.push({ name: j, primitives: [{ mode: 4, attributes: { POSITION: b, NORMAL: b + 1, COLOR_0: b + 2 }, material: 0 }] }); mesh = meshes.length - 1;
    }
    const nd = { name: j, translation: gV(rest[j].t), rotation: gQ(rest[j].q) };
    if (mesh !== undefined) nd.mesh = mesh;
    const kids = names.map((k, ki) => (PARENT[k] === j ? ki : -1)).filter((ki) => ki >= 0);
    if (kids.length) nd.children = kids;
    nodes.push(nd);
  });
  const animations = [], table = ['# ' + name + '_anim.txt: tools/make_game2_rigs.js 가 만든다. 마디 ' + names.length + ' 개 (' + names.join(' ') + '). GLB 좌표(위 +Y, 앞 -Z), 서 있는 자세 기준 이동+회전',
    'parts ' + names.length];
  const restW = worldPoses(rest, names);
  // 엔진이 동작을 섞을 때 마디마다 따로 섞지 않고 부모 기준(관절 각도)으로 섞을 수 있게 뼈대 정보를 같이 적는다
  table.push('parents ' + names.map((j) => (PARENT[j] ? names.indexOf(PARENT[j]) : -1)).join(' '));
  table.push('rest ' + names.map((j) => [...gV(restW[j].t), ...gQ(qNorm(restW[j].q))].map((v) => v.toFixed(5)).join(' ')).join(' '));
  for (const cn of clipNames(clips)) {
    const clip = clips[cn], nf = Math.max(2, Math.round(clip.len * FPS));
    const times = [], rot = {}, tra = {};
    names.forEach((j) => { rot[j] = []; tra[j] = []; });
    table.push('clip ' + cn + ' ' + nf + ' ' + clip.len.toFixed(4));
    for (let f = 0; f <= nf; f++) {
      const t = Math.min(clip.len, f / FPS * (clip.len * FPS / nf));
      times.push(t);
      const P = samplePose(clip, stance, t), L = localPoses(P, hasBow);
      names.forEach((j) => { rot[j].push(...gQ(L[j].q)); tra[j].push(...gV(L[j].t)); });
      if (f < nf) {   // 엔진 표: 마디마다 (지금 월드) * (서 있는 월드)^-1. 앞으로 가는 거리(rootT 의 y)는 빼고 제자리 동작으로 (이동은 게임 서버가 한다)
        const W = worldPoses(P.rootT[1] ? localPoses({ ...P, rootT: [P.rootT[0], 0, P.rootT[2]] }, hasBow) : L, names), row = [];
        for (const j of names) { const R = tMul(W[j], tInv(restW[j])); row.push(...gV(R.t), ...gQ(qNorm(R.q))); }
        table.push(row.map((v) => v.toFixed(4)).join(' '));
      }
    }
    const tin = pk.add(times, 'SCALAR', { minmax: true });
    const samplers = [], channels = [];
    names.forEach((j, ni) => {
      samplers.push({ input: tin, output: pk.add(rot[j], 'VEC4'), interpolation: 'LINEAR' }); channels.push({ sampler: samplers.length - 1, target: { node: ni, path: 'rotation' } });
      if (j === 'hips' || j === 'GreatBow') { samplers.push({ input: tin, output: pk.add(tra[j], 'VEC3'), interpolation: 'LINEAR' }); channels.push({ sampler: samplers.length - 1, target: { node: ni, path: 'translation' } }); }
    });
    animations.push({ name: cn, samplers, channels });
  }
  const json = { asset: { version: '2.0', generator: 'make_game2_rigs.js' }, scene: 0, scenes: [{ nodes: [0] }], nodes, meshes, accessors: pk.accs, bufferViews: pk.views, buffers: [{ byteLength: pk.off }], materials: MAT, animations };
  glbFile(path.join(outDir, name + '_rig.glb'), json, pk.bins);
  // 엔진용 마디 모델: 서 있는 자세의 월드 위치로 구워 낸다
  const pdir = path.join(outDir, name + '_parts'); fs.mkdirSync(pdir, { recursive: true });
  names.forEach((j, i) => {
    const m = parts[j], W = restW[j], pp = [], nn = [];
    if (!m.p.length) m.tri([0, 0, 0], [0, 0, 0], [0, 0, 0], 0);   // 아직 조각을 안 붙인 마디: 보이지 않는 점 하나 (엔진이 마디 오브젝트를 하나씩 올리므로)
    for (let k = 0; k < m.p.length; k += 3) {
      // m.p 는 GLB 좌표 -> 엔진 좌표로 되돌려 자세를 적용하고 다시 GLB 로
      const v = [m.p[k], -m.p[k + 2], m.p[k + 1]], n = [m.n[k], -m.n[k + 2], m.n[k + 1]];
      pp.push(...gV(add(W.t, qRot(W.q, v)))); nn.push(...gV(qRot(W.q, n)));
    }
    const pk2 = new Packer(); const b = pk2.add(pp, 'VEC3', { target: 34962, minmax: true }); pk2.add(nn, 'VEC3', { target: 34962 }); pk2.add(m.c, 'VEC3', { target: 34962 });
    glbFile(path.join(pdir, 'p' + i + '.glb'), { asset: { version: '2.0', generator: 'make_game2_rigs.js' }, scene: 0, scenes: [{ nodes: [0] }], nodes: [{ name: j, mesh: 0 }],
      meshes: [{ name: j, primitives: [{ mode: 4, attributes: { POSITION: b, NORMAL: b + 1, COLOR_0: b + 2 }, material: 0 }] }], accessors: pk2.accs, bufferViews: pk2.views, buffers: [{ byteLength: pk2.off }], materials: MAT }, pk2.bins);
  });
  fs.writeFileSync(path.join(pdir, name + '_anim.txt'), table.join('\n') + '\n');
  console.log('만든 것: ' + name + '_rig.glb, ' + name + '_parts/ (마디 ' + names.length + ', 동작 ' + clipNames(clips).map((c) => c + ' ' + clips[c].len + 's').join(', ') + ')');
}

fs.mkdirSync(outDir, { recursive: true });
// 편집 페이지에서 고친 동작 (있으면 덮어씀): chars/anim_edits.json = { 캐릭터: { 동작: { len, interp, keys: [[시각, 자세], ...] } } }
const EDIT_FILE = path.join(outDir, 'anim_edits.json');
const edits = fs.existsSync(EDIT_FILE) ? JSON.parse(fs.readFileSync(EDIT_FILE, 'utf8')) : {};
const animKeys = { channels: CH, joints: J, parent: PARENT, off: OFF, bowBack: BOW_BACK, bowInHand: BOW_IN_HAND, chars: {} };
function build(name, parts, stance, clips) {
  parts = splitTorso(parts);
  if (name !== 'base') Object.assign(clips, jumpClips(stance, !!parts.GreatBow));
  const ed = edits[name] || {};
  for (const cn of Object.keys(ed)) { clips[cn] = ed[cn]; console.log('  고친 동작 적용: ' + name + ' ' + cn); }
  // 걷기·뛰기 말고는 키 사이를 곡선으로 잇고(뚝뚝 멈추지 않게), 발을 땅에 고정한다 (기구학)
  for (const cn of clipNames(clips)) {
    if (/^(Walk|Run)/.test(cn)) continue;
    const c = clips[cn];
    if (c.solved) continue;   // 이미 다리·팔 IK 로 푼 동작 (strikeClip)
    if (!c.interp && !c.linear && !ed[cn]) c.interp = 'spline';
    if (/^(Attack|HeavyAttack)/.test(cn) && !ed[cn]) hipDrive(c, stance);
    clips[cn] = plantFeet(c, stance, !!parts.GreatBow);
  }
  const out = {};
  for (const cn of clipNames(clips)) { const c = clips[cn]; out[cn] = { len: c.len, interp: interpMode(c), loop: !!c.loop, keys: c.keys.map(([t, k]) => [t, fullPose(stance, k)]) }; }
  animKeys.chars[name] = { bow: !!parts.GreatBow, stance: fullPose(stance, {}), clips: out };
  buildCharacter(name, parts, stance, clips);
}
build('assassin', assassinParts(), ASSASSIN_STANCE, assassinClips(ASSASSIN_STANCE));
build('spearman', spearmanParts(), SPEARMAN_STANCE, spearmanClips(SPEARMAN_STANCE));
build('archer', archerParts(), ARCHER_STANCE, archerClips(ARCHER_STANCE));
build('base', baseParts(), BASE_STANCE, locomotion(BASE_STANCE, [1, 1]));
const r4 = (v) => (Array.isArray(v) ? v.map(r4) : typeof v === 'number' ? Math.round(v * 1e4) / 1e4 : v && typeof v === 'object' ? Object.fromEntries(Object.entries(v).map(([k, x]) => [k, r4(x)])) : v);
fs.writeFileSync(path.join(outDir, 'anim_keys.json'), JSON.stringify(r4(animKeys)));
console.log('만든 것: anim_keys.json (편집 페이지가 읽는 키 데이터)');
