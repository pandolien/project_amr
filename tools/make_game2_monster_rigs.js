// game2 몬스터 동작: 네발 짐승(늑대·멧돼지·곰) 뼈대와 동작을 만들고, 아무 정적 모델(GLB)이나 마디 조각으로 잘라 붙인다.
//   node tools/make_game2_monster_rigs.js [모델 폴더] [출력 폴더]
//     모델 폴더 (기본 Data/Object/game2/monsters): <종>.glb (정적 모델. tools/make_game2_monsters.js 나 Meshy·TRELLIS 로 만든 것)
//     출력 (기본 같은 폴더): <종>_rig.glb (웹 보기용: 마디 계층 + 동작), <종>_parts/ (엔진용: p<i>.glb + <종>_anim.txt, 캐릭터와 같은 형식)
// 뼈대는 모델과 따로 정한다 (SPECIES). 모델이 바뀌면 관절 자리(엔진 좌표: x 오른쪽, y 앞, z 위, m)만 새 모델에 맞게 고치면 된다.
//   fit: 'bbox' 이면 관절 자리를 모델 경계 상자 비율로 다시 맞춘다 (생김새가 비슷한 다른 모델을 받았을 때)
// 자르기: 삼각형마다 가장 가까운 뼈(관절→다음 관절 선분, 굵기 r 만큼 빼고)를 고른다. 턱처럼 좁은 뼈는 r 을 작게.
// 동작(제자리, 이동은 게임이): Idle Walk Run Attack Hit Death (+ 종마다: 늑대 Howl, 멧돼지 Charge, 곰 RearSwipe)
'use strict';
const fs = require('fs');
const path = require('path');
const inDir = process.argv[2] || path.join(__dirname, '..', 'Data', 'Object', 'game2', 'monsters');
const outDir = process.argv[3] || inDir;
const FPS = 30;

// ---------------------------------------------------------------- 수학 (엔진 좌표, 사원수 [x y z w])
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const norm = (a) => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const lerp = (a, b, t) => a + (b - a) * t;
const lerp3 = (a, b, t) => [lerp(a[0], b[0], t), lerp(a[1], b[1], t), lerp(a[2], b[2], t)];
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const smooth = (u) => { u = clamp(u, 0, 1); return u * u * (3 - 2 * u); };
const QI = [0, 0, 0, 1];
const qAxis = (ax, a) => { const n = norm(ax), s = Math.sin(a / 2); return [n[0] * s, n[1] * s, n[2] * s, Math.cos(a / 2)]; };
const qMul = (a, b) => [a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0], a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]];
const qInv = (q) => [-q[0], -q[1], -q[2], q[3]];
const qRot = (q, v) => { const p = qMul(qMul(q, [v[0], v[1], v[2], 0]), qInv(q)); return [p[0], p[1], p[2]]; };
const qNorm = (q) => { const l = Math.hypot(...q) || 1; return q.map((v) => v / l); };
// 오일러: [pitch(x 축: +면 앞이 들림), roll(y 축: +면 오른쪽으로 기움), yaw(z 축: +면 왼쪽으로 돎)]
const qE = (e) => qMul(qAxis([0, 0, 1], e[2] || 0), qMul(qAxis([1, 0, 0], e[0] || 0), qAxis([0, 1, 0], e[1] || 0)));
const qFromTo = (a, b) => {
  a = norm(a); b = norm(b);
  const d = dot(a, b);
  if (d < -0.9999) { const ax = Math.abs(a[0]) < 0.9 ? cross(a, [1, 0, 0]) : cross(a, [0, 1, 0]); return qAxis(ax, Math.PI); }
  const c = cross(a, b); return qNorm([c[0], c[1], c[2], 1 + d]);
};
// 엔진 좌표 -> GLB 좌표 (위 +Y, 앞 -Z)
const gV = (v) => [v[0], v[2], -v[1]];
const gQ = (q) => [q[0], q[2], -q[1], q[3]];

// ---------------------------------------------------------------- 종 (뼈대 자리와 걸음)
// joints: [이름, 부모, 자리, 끝(뼈 선분의 다른 끝: 자르기용), 굵기 r]
// legs: [이름 앞, 위 마디, 아래 마디, 발 마디, 발끝 자리, 무릎 굽는 쪽(+1 앞, -1 뒤)]
const SPECIES = {
  wolf: {
    note: '늑대 (어깨 0.8 m)',
    joints: [
      ['hips', null, [0, -0.46, 0.68], [0, -0.1, 0.7], 0.15],
      ['spine', 'hips', [0, -0.1, 0.7], [0, 0.28, 0.68], 0.17],
      ['chest', 'spine', [0, 0.28, 0.68], [0, 0.46, 0.86], 0.2],
      ['neck', 'chest', [0, 0.46, 0.86], [0, 0.58, 1.0], 0.07],
      ['head', 'neck', [0, 0.58, 1.0], [0, 0.93, 1.02], 0.06],
      ['jaw', 'head', [0, 0.70, 0.975], [0, 0.93, 0.965], 0.05],
      ['tail1', 'hips', [0, -0.62, 0.68], [0, -0.8, 0.54], 0.06],
      ['tail2', 'tail1', [0, -0.8, 0.54], [0, -0.93, 0.2], 0.07],
      ['FLup', 'chest', [0.1, 0.26, 0.62], [0.1, 0.2, 0.4], 0.05], ['FLlow', 'FLup', [0.1, 0.2, 0.4], [0.09, 0.25, 0.14], 0.04], ['FLfoot', 'FLlow', [0.09, 0.25, 0.14], [0.09, 0.32, 0.03], 0.04],
      ['FRup', 'chest', [-0.1, 0.26, 0.62], [-0.1, 0.2, 0.4], 0.05], ['FRlow', 'FRup', [-0.1, 0.2, 0.4], [-0.09, 0.25, 0.14], 0.04], ['FRfoot', 'FRlow', [-0.09, 0.25, 0.14], [-0.09, 0.32, 0.03], 0.04],
      ['HLup', 'hips', [0.11, -0.5, 0.66], [0.13, -0.36, 0.44], 0.06], ['HLlow', 'HLup', [0.13, -0.36, 0.44], [0.11, -0.58, 0.2], 0.04], ['HLfoot', 'HLlow', [0.11, -0.58, 0.2], [0.1, -0.5, 0.03], 0.04],
      ['HRup', 'hips', [-0.11, -0.5, 0.66], [-0.13, -0.36, 0.44], 0.06], ['HRlow', 'HRup', [-0.13, -0.36, 0.44], [-0.11, -0.58, 0.2], 0.04], ['HRfoot', 'HRlow', [-0.11, -0.58, 0.2], [-0.1, -0.5, 0.03], 0.04],
    ],
    // 뼈 고르기 제한: 턱은 머리뼈 아래쪽 삼각형만
    only: { jaw: (c) => c[2] < 0.985 && c[1] > 0.7 },
    gait: { walkV: 1.1, walkT: 0.72, runV: 6.5, runT: 0.42, lift: 0.07, runLift: 0.14 },
    extra: ['Howl'],
  },
  direwolf: {
    note: '다이어 울프 (사용자가 준 Gemini 디자인, 어깨 1.4 m, 갑옷·룬)',
    joints: [
      ['hips', null, [0, -0.88, 1.44], [0, -0.25, 1.44], 0.45],
      ['spine', 'hips', [0, -0.25, 1.44], [0, 0.55, 1.52], 0.42],
      ['chest', 'spine', [0, 0.55, 1.52], [0, 0.85, 1.62], 0.55],
      ['neck', 'chest', [0, 0.85, 1.62], [0, 1.38, 2.08], 0.3],
      ['head', 'neck', [0, 1.4, 2.1], [0, 2.28, 2.12], 0.22],
      ['jaw', 'head', [0, 1.68, 1.96], [0, 2.2, 1.94], 0.12],
      ['tail1', 'hips', [0, -1.25, 1.46], [0, -1.7, 1.21], 0.2],
      ['tail2', 'tail1', [0, -1.7, 1.21], [0, -2.53, 1.24], 0.18],
      ['FLup', 'chest', [0.46, 0.66, 1.42], [0.48, 0.5, 0.86], 0.2], ['FLlow', 'FLup', [0.48, 0.5, 0.86], [0.44, 0.68, 0.16], 0.14], ['FLfoot', 'FLlow', [0.44, 0.68, 0.16], [0.44, 0.87, 0.02], 0.1],
      ['FRup', 'chest', [-0.46, 0.66, 1.42], [-0.48, 0.5, 0.86], 0.2], ['FRlow', 'FRup', [-0.48, 0.5, 0.86], [-0.44, 0.68, 0.16], 0.14], ['FRfoot', 'FRlow', [-0.44, 0.68, 0.16], [-0.44, 0.87, 0.02], 0.1],
      ['HLup', 'hips', [0.45, -0.88, 1.4], [0.46, -0.56, 0.9], 0.22], ['HLlow', 'HLup', [0.46, -0.56, 0.9], [0.42, -1.04, 0.46], 0.15], ['HLfoot', 'HLlow', [0.42, -1.04, 0.46], [0.42, -0.77, 0.02], 0.1],
      ['HRup', 'hips', [-0.45, -0.88, 1.4], [-0.46, -0.56, 0.9], 0.22], ['HRlow', 'HRup', [-0.46, -0.56, 0.9], [-0.42, -1.04, 0.46], 0.15], ['HRfoot', 'HRlow', [-0.42, -1.04, 0.46], [-0.42, -0.77, 0.02], 0.1],
    ],
    only: { jaw: (c) => c[2] < 1.99 && c[1] > 1.7 && Math.abs(c[0]) < 0.2, FLup: (c) => c[2] < 1.4, FRup: (c) => c[2] < 1.4, HLup: (c) => c[2] < 1.35, HRup: (c) => c[2] < 1.35 },
    gait: { walkV: 1.8, walkT: 0.95, runV: 9, runT: 0.55, lift: 0.15, runLift: 0.3 },
    extra: ['Howl'],
  },
  warboar: {
    note: '강철 전투 멧돼지 (사용자가 준 Gemini 디자인, 어깨 1.2 m, 갑옷·엄니·룬)',
    joints: [
      ['hips', null, [0, -0.76, 1.06], [0, -0.22, 1.1], 0.5],
      ['spine', 'hips', [0, -0.22, 1.1], [0, 0.42, 1.18], 0.6],
      ['chest', 'spine', [0, 0.42, 1.18], [0, 0.6, 1.2], 0.65],
      ['neck', 'chest', [0, 0.6, 1.2], [0, 0.98, 1.14], 0.42],
      ['head', 'neck', [0, 0.98, 1.14], [0, 1.86, 1.1], 0.22],
      ['jaw', 'head', [0, 1.22, 0.96], [0, 1.8, 0.94], 0.18],
      ['tail1', 'hips', [0, -1.24, 1.16], [0, -1.42, 1.28], 0.08],
      ['tail2', 'tail1', [0, -1.42, 1.28], [0, -1.64, 1.1], 0.1],
      ['FLup', 'chest', [0.42, 0.56, 0.96], [0.42, 0.48, 0.58], 0.2], ['FLlow', 'FLup', [0.42, 0.48, 0.58], [0.42, 0.56, 0.2], 0.16], ['FLfoot', 'FLlow', [0.42, 0.56, 0.2], [0.42, 0.62, 0], 0.11],
      ['FRup', 'chest', [-0.42, 0.56, 0.96], [-0.42, 0.48, 0.58], 0.2], ['FRlow', 'FRup', [-0.42, 0.48, 0.58], [-0.42, 0.56, 0.2], 0.16], ['FRfoot', 'FRlow', [-0.42, 0.56, 0.2], [-0.42, 0.62, 0], 0.11],
      ['HLup', 'hips', [0.4, -0.78, 0.98], [0.4, -0.62, 0.62], 0.22], ['HLlow', 'HLup', [0.4, -0.62, 0.62], [0.4, -0.86, 0.3], 0.16], ['HLfoot', 'HLlow', [0.4, -0.86, 0.3], [0.4, -0.78, 0], 0.11],
      ['HRup', 'hips', [-0.4, -0.78, 0.98], [-0.4, -0.62, 0.62], 0.22], ['HRlow', 'HRup', [-0.4, -0.62, 0.62], [-0.4, -0.86, 0.3], 0.16], ['HRfoot', 'HRlow', [-0.4, -0.86, 0.3], [-0.4, -0.78, 0], 0.11],
    ],
    only: { jaw: (c) => c[2] < 1.05 && c[1] > 1.15 && Math.abs(c[0]) < 0.25, FLup: (c) => c[2] < 0.95, FRup: (c) => c[2] < 0.95, HLup: (c) => c[2] < 0.95, HRup: (c) => c[2] < 0.95 },
    gait: { walkV: 1.4, walkT: 0.9, runV: 9, runT: 0.5, lift: 0.12, runLift: 0.25 },
    extra: ['Charge', 'Roar'],
  },
  boar: {
    note: '전쟁 멧돼지 (어깨 1.2 m, 돌진형)',
    joints: [
      ['hips', null, [0, -0.62, 0.84], [0, -0.15, 0.9], 0.38],
      ['spine', 'hips', [0, -0.15, 0.9], [0, 0.3, 0.95], 0.42],
      ['chest', 'spine', [0, 0.3, 0.95], [0, 0.7, 0.88], 0.42],
      ['neck', 'chest', [0, 0.7, 0.88], [0, 0.92, 0.84], 0.25],
      ['head', 'neck', [0, 0.92, 0.84], [0, 1.44, 0.62], 0.12],
      ['jaw', 'head', [0, 1.05, 0.52], [0, 1.32, 0.42], 0.1],
      ['tail1', 'hips', [0, -0.95, 0.85], [0, -1.15, 0.6], 0.03],
      ['tail2', 'tail1', [0, -1.15, 0.6], [0, -1.22, 0.42], 0.04],
      ['FLup', 'chest', [0.26, 0.32, 0.72], [0.27, 0.38, 0.36], 0.08], ['FLlow', 'FLup', [0.27, 0.38, 0.36], [0.26, 0.42, 0.08], 0.07], ['FLfoot', 'FLlow', [0.26, 0.42, 0.08], [0.26, 0.5, 0.0], 0.05],
      ['FRup', 'chest', [-0.26, 0.32, 0.72], [-0.27, 0.38, 0.36], 0.08], ['FRlow', 'FRup', [-0.27, 0.38, 0.36], [-0.26, 0.42, 0.08], 0.07], ['FRfoot', 'FRlow', [-0.26, 0.42, 0.08], [-0.26, 0.5, 0.0], 0.05],
      ['HLup', 'hips', [0.28, -0.62, 0.78], [0.29, -0.78, 0.42], 0.08], ['HLlow', 'HLup', [0.29, -0.78, 0.42], [0.27, -0.64, 0.08], 0.07], ['HLfoot', 'HLlow', [0.27, -0.64, 0.08], [0.27, -0.56, 0.0], 0.05],
      ['HRup', 'hips', [-0.28, -0.62, 0.78], [-0.29, -0.78, 0.42], 0.08], ['HRlow', 'HRup', [-0.29, -0.78, 0.42], [-0.27, -0.64, 0.08], 0.07], ['HRfoot', 'HRlow', [-0.27, -0.64, 0.08], [-0.27, -0.56, 0.0], 0.05],
    ],
    only: { jaw: (c) => c[2] < 0.55 && c[1] > 1.0 && Math.abs(c[0]) < 0.12, FLup: (c) => c[2] < 0.7, FRup: (c) => c[2] < 0.7, HLup: (c) => c[2] < 0.72, HRup: (c) => c[2] < 0.72 },
    gait: { walkV: 1.0, walkT: 0.8, runV: 7.5, runT: 0.4, lift: 0.08, runLift: 0.15 },
    extra: ['Charge'],
  },
  gbear: {
    note: '강철 전투 곰 (사용자가 준 Gemini 디자인, 어깨 1.6 m, 판금·황금 룬). 걸음은 발 IK 방식 (사용자: 곰은 이쪽이 낫다)',
    joints: [
      ['hips', null, [0, -0.82, 1.34], [0, -0.22, 1.38], 0.7],
      ['spine', 'hips', [0, -0.22, 1.38], [0, 0.48, 1.48], 0.78],
      ['chest', 'spine', [0, 0.48, 1.48], [0, 0.78, 1.56], 0.86],
      ['neck', 'chest', [0, 0.78, 1.56], [0, 1.24, 1.6], 0.5],
      ['head', 'neck', [0, 1.24, 1.6], [0, 2.08, 1.62], 0.25],
      ['jaw', 'head', [0, 1.48, 1.42], [0, 1.96, 1.4], 0.16],
      ['tail1', 'hips', [0, -1.3, 1.36], [0, -1.6, 1.36], 0.15],
      ['tail2', 'tail1', [0, -1.6, 1.36], [0, -1.65, 1.36], 0.0],
      ['FLup', 'chest', [0.56, 0.65, 1.38], [0.56, 0.55, 0.8], 0.3], ['FLlow', 'FLup', [0.56, 0.55, 0.8], [0.56, 0.67, 0.16], 0.24], ['FLfoot', 'FLlow', [0.56, 0.67, 0.16], [0.56, 0.92, 0.02], 0.18],
      ['FRup', 'chest', [-0.56, 0.65, 1.38], [-0.56, 0.55, 0.8], 0.3], ['FRlow', 'FRup', [-0.56, 0.55, 0.8], [-0.56, 0.67, 0.16], 0.24], ['FRfoot', 'FRlow', [-0.56, 0.67, 0.16], [-0.56, 0.92, 0.02], 0.18],
      ['HLup', 'hips', [0.52, -0.82, 1.32], [0.52, -0.6, 0.78], 0.32], ['HLlow', 'HLup', [0.52, -0.6, 0.78], [0.52, -0.78, 0.16], 0.24], ['HLfoot', 'HLlow', [0.52, -0.78, 0.16], [0.52, -0.47, 0.02], 0.18],
      ['HRup', 'hips', [-0.52, -0.82, 1.32], [-0.52, -0.6, 0.78], 0.32], ['HRlow', 'HRup', [-0.52, -0.6, 0.78], [-0.52, -0.78, 0.16], 0.24], ['HRfoot', 'HRlow', [-0.52, -0.78, 0.16], [-0.52, -0.47, 0.02], 0.18],
    ],
    only: { jaw: (c) => c[2] < 1.5 && c[1] > 1.45 && Math.abs(c[0]) < 0.25, FLup: (c) => c[2] < 1.2, FRup: (c) => c[2] < 1.2, HLup: (c) => c[2] < 1.15, HRup: (c) => c[2] < 1.15 },
    gait: { walkV: 1.2, walkT: 1.15, runV: 6, runT: 0.6, lift: 0.14, runLift: 0.24 },
    ikGait: true,
    extra: ['RearSwipe', 'Roar'],
  },
  bear: {
    note: '갑옷 곰 (어깨 1.4 m, 정예)',
    joints: [
      ['hips', null, [0, -0.7, 0.98], [0, -0.1, 1.03], 0.45],
      ['spine', 'hips', [0, -0.1, 1.03], [0, 0.45, 1.12], 0.5],
      ['chest', 'spine', [0, 0.45, 1.12], [0, 0.85, 1.12], 0.45],
      ['neck', 'chest', [0, 0.85, 1.12], [0, 1.0, 1.16], 0.3],
      ['head', 'neck', [0, 1.0, 1.16], [0, 1.46, 1.06], 0.12],
      ['jaw', 'head', [0, 1.12, 0.94], [0, 1.34, 0.82], 0.1],
      ['tail1', 'hips', [0, -0.98, 1.02], [0, -1.08, 1.04], 0.05],
      ['tail2', 'tail1', [0, -1.08, 1.04], [0, -1.12, 1.04], 0.0],
      ['FLup', 'chest', [0.3, 0.5, 0.95], [0.315, 0.55, 0.45], 0.12], ['FLlow', 'FLup', [0.315, 0.55, 0.45], [0.3, 0.55, 0.1], 0.1], ['FLfoot', 'FLlow', [0.3, 0.55, 0.1], [0.3, 0.85, 0.0], 0.08],
      ['FRup', 'chest', [-0.3, 0.5, 0.95], [-0.315, 0.55, 0.45], 0.12], ['FRlow', 'FRup', [-0.315, 0.55, 0.45], [-0.3, 0.55, 0.1], 0.1], ['FRfoot', 'FRlow', [-0.3, 0.55, 0.1], [-0.3, 0.85, 0.0], 0.08],
      ['HLup', 'hips', [0.32, -0.7, 0.95], [0.336, -0.8, 0.45], 0.12], ['HLlow', 'HLup', [0.336, -0.8, 0.45], [0.32, -0.65, 0.1], 0.1], ['HLfoot', 'HLlow', [0.32, -0.65, 0.1], [0.32, -0.4, 0.0], 0.08],
      ['HRup', 'hips', [-0.32, -0.7, 0.95], [-0.336, -0.8, 0.45], 0.12], ['HRlow', 'HRup', [-0.336, -0.8, 0.45], [-0.32, -0.65, 0.1], 0.1], ['HRfoot', 'HRlow', [-0.32, -0.65, 0.1], [-0.32, -0.4, 0.0], 0.08],
    ],
    only: { jaw: (c) => c[2] < 0.97 && c[1] > 1.1 && Math.abs(c[0]) < 0.12, FLup: (c) => c[2] < 0.85, FRup: (c) => c[2] < 0.85, HLup: (c) => c[2] < 0.85, HRup: (c) => c[2] < 0.85 },
    gait: { walkV: 1.0, walkT: 1.0, runV: 7.0, runT: 0.5, lift: 0.1, runLift: 0.18 },
    ikGait: true,
    extra: ['RearSwipe', 'Roar'],
  },
};
SPECIES.wolf_alpha = Object.assign({}, SPECIES.wolf, { note: '우두머리 늑대 (늑대 x1.1)', scale: 1.1 });
const LEGS = [['FL', 1], ['FR', 1], ['HL', -1], ['HR', -1]];   // 앞다리는 팔꿈치가 뒤로(-1 이면 무릎이 앞으로) : 굽는 쪽은 rest 자세에서 구한다

// ---------------------------------------------------------------- GLB 읽기 (정적 모델: 위치·법선·색, 노드 변환 적용, 텍스처는 꼭짓점 색으로 아직 안 구움)
function readGlb(file) {
  const b = fs.readFileSync(file), jl = b.readUInt32LE(12), J = JSON.parse(b.slice(20, 20 + jl).toString());
  const bo = 20 + jl, bin = b.slice(bo + 8, bo + 8 + b.readUInt32LE(bo));
  const acc = (i) => {
    const a = J.accessors[i], v = J.bufferViews[a.bufferView], n = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4 }[a.type];
    const cs = { 5126: 4, 5123: 2, 5125: 4, 5121: 1, 5122: 2, 5120: 1 }[a.componentType], st = v.byteStride || cs * n, off = (v.byteOffset || 0) + (a.byteOffset || 0), out = [];
    for (let k = 0; k < a.count; k++) for (let d = 0; d < n; d++) {
      const o = off + k * st + d * cs; let x;
      switch (a.componentType) { case 5126: x = bin.readFloatLE(o); break; case 5125: x = bin.readUInt32LE(o); break; case 5123: x = bin.readUInt16LE(o); if (a.normalized) x /= 65535; break; case 5121: x = bin.readUInt8(o); if (a.normalized) x /= 255; break; default: x = 0; }
      out.push(x);
    }
    return { v: out, n };
  };
  const tris = [];   // { p: [[x,y,z]*3] (엔진 좌표), c: [r,g,b] (선형) }
  const visit = (ni, M) => {
    const nd = J.nodes[ni];
    let T = M;
    const t = nd.translation || [0, 0, 0], r = nd.rotation || [0, 0, 0, 1], s = nd.scale || [1, 1, 1];
    const loc = (p) => add(qRot(r, [p[0] * s[0], p[1] * s[1], p[2] * s[2]]), t);
    T = (p) => M(loc(p));
    if (nd.mesh !== undefined) for (const pr of J.meshes[nd.mesh].primitives) {
      const P = acc(pr.attributes.POSITION).v, C = pr.attributes.COLOR_0 !== undefined ? acc(pr.attributes.COLOR_0) : null;
      const I = pr.indices !== undefined ? acc(pr.indices).v : [...Array(P.length / 3).keys()];
      let base = [0.6, 0.6, 0.6];
      if (pr.material !== undefined && J.materials && J.materials[pr.material].pbrMetallicRoughness && J.materials[pr.material].pbrMetallicRoughness.baseColorFactor) base = J.materials[pr.material].pbrMetallicRoughness.baseColorFactor.slice(0, 3);
      for (let k = 0; k + 2 < I.length; k += 3) {
        const ps = [I[k], I[k + 1], I[k + 2]].map((i) => { const g = T([P[i * 3], P[i * 3 + 1], P[i * 3 + 2]]); return [g[0], -g[2], g[1]]; });
        const cc = C ? [0, 1, 2].map((d) => (C.v[I[k] * C.n + d] + C.v[I[k + 1] * C.n + d] + C.v[I[k + 2] * C.n + d]) / 3) : base;
        tris.push({ p: ps, c: cc });
      }
    }
    for (const ch of nd.children || []) visit(ch, T);
  };
  for (const ni of J.scenes[J.scene || 0].nodes) visit(ni, (p) => p);
  return tris;
}

// ---------------------------------------------------------------- 자르기: 삼각형 -> 마디
function segDist(p, a, b) { const ab = sub(b, a), t = clamp(dot(sub(p, a), ab) / (dot(ab, ab) || 1), 0, 1); return len(sub(p, add(a, mul(ab, t)))); }
function splitModel(tris, sp) {
  const parts = sp.joints.map(() => ({ p: [], n: [], c: [] }));
  for (const tr of tris) {
    const c = mul(add(add(tr.p[0], tr.p[1]), tr.p[2]), 1 / 3);
    let best = 0, bd = 1e9;
    sp.joints.forEach((j, i) => {
      if (sp.only && sp.only[j[0]] && !sp.only[j[0]](c)) return;
      const d = segDist(c, j[2], j[3]) - j[4];
      if (d < bd) { bd = d; best = i; }
    });
    const nn = norm(cross(sub(tr.p[1], tr.p[0]), sub(tr.p[2], tr.p[0])));
    const P = parts[best];
    for (const q of tr.p) { P.p.push(...gV(q)); P.n.push(...gV(nn)); P.c.push(...tr.c); }
  }
  return parts;
}

// ---------------------------------------------------------------- 자세 풀기
// 자세 = { root: [dx,dy,dz] (골반 이동), rot: { 마디: [pitch, roll, yaw] } (몸통·머리·꼬리, 부모 기준), feet: { FL: { at: [x,y,z] 발끝 (몸 기준 rest 에서 옮긴 양), pitch } } }
//   feet 가 없는 다리는 rot 로 돌린다 (공격처럼 다리를 휘두를 때 FLup: [..] 등)
function solve(sp, pose) {
  const J = sp.joints, idx = {}; J.forEach((j, i) => (idx[j[0]] = i));
  const W = {};   // 마디 -> { t: 월드 관절 자리, q: 월드 회전 }
  const restOf = (n) => J[idx[n]][2];
  for (const j of J) {
    const [n, par, rp] = j;
    if (/^(F|H)[LR](up|low|foot)$/.test(n) && pose.feet && pose.feet[n.slice(0, 2)]) continue;   // 발 IK 다리는 아래에서
    const e = (pose.rot && pose.rot[n]) || [0, 0, 0];
    if (!par) { W[n] = { t: add(rp, pose.root || [0, 0, 0]), q: qMul(qE(e), pose.rootQ || QI) }; continue; }
    const P = W[par]; if (!P) continue;
    W[n] = { t: add(P.t, qRot(P.q, sub(rp, restOf(par)))), q: qMul(P.q, qE(e)) };
  }
  for (const [L] of LEGS) {
    const f = pose.feet && pose.feet[L]; if (!f) continue;
    const up = L + 'up', low = L + 'low', ft = L + 'foot', par = J[idx[up]][1], P = W[par];
    const S0 = restOf(up), K0 = restOf(low), A0 = restOf(ft), T0 = J[idx[ft]][3];
    const S = add(P.t, qRot(P.q, sub(S0, restOf(par))));
    // 발 회전 (월드): 발끝 기울기 pitch (몸 방향 yaw 는 골반 회전의 z 성분만 따른다)
    const yawQ = qAxis([0, 0, 1], f.yaw || 0), qf = qMul(yawQ, qAxis([1, 0, 0], f.pitch || 0));
    const tip = add(T0, f.at), A = sub(tip, qRot(qf, sub(T0, A0)));   // 발목 목표
    const l1 = len(sub(K0, S0)), l2 = len(sub(A0, K0));
    let d = sub(A, S), dl = len(d);
    const dmax = (l1 + l2) * 0.999; if (dl > dmax) { d = mul(d, dmax / dl); dl = dmax; }
    const u = norm(d);
    // 무릎이 굽는 쪽: rest 에서 무릎이 엉덩이-발목 선 밖으로 나간 쪽 (몸 회전을 따라)
    const r0 = sub(K0, S0), ra = norm(sub(A0, S0)), restBend = norm(sub(r0, mul(ra, dot(r0, ra))));
    let v = qRot(P.q, restBend); v = sub(v, mul(u, dot(v, u))); v = norm(v);
    const ca = clamp((l1 * l1 + dl * dl - l2 * l2) / (2 * l1 * dl), -1, 1), sa = Math.sqrt(1 - ca * ca);
    const K = add(S, add(mul(u, l1 * ca), mul(v, l1 * sa)));
    const qU = qFromTo(sub(K0, S0), sub(K, S)), qL0 = qFromTo(qRot(qU, sub(A0, K0)), sub(add(S, mul(u, dl)), K));
    W[up] = { t: S, q: qU };
    W[low] = { t: K, q: qMul(qL0, qU) };
    W[ft] = { t: add(S, mul(u, dl)), q: qf };
  }
  return W;
}

// ---------------------------------------------------------------- 동작
const wave = (t, T, ph) => Math.sin(2 * Math.PI * (t / T + (ph || 0)));
// 걸음: 다리마다 위상. 디딤(duty) 동안 발이 몸 아래를 앞->뒤로, 나머지는 들어 앞으로
function stepFoot(ph, duty, L, h) {
  ph = ((ph % 1) + 1) % 1;
  if (ph < duty) { const u = ph / duty; return { at: [0, L / 2 - L * u, 0], pitch: 0, swing: 0 }; }
  const u = (ph - duty) / (1 - duty), s = smooth(u);
  return { at: [0, -L / 2 + L * s, h * Math.sin(Math.PI * u)], pitch: 0.9 * Math.sin(Math.PI * Math.min(1, u * 1.2)), swing: u };
}
function gaitPose(sp, t, T, V, duty, offs, h, run) {
  const L = V * T * duty, feet = {};
  for (const [leg, fr] of LEGS) {
    const f = stepFoot(t / T + offs[leg], duty, L, h);
    feet[leg] = { at: f.at, pitch: fr > 0 ? -f.pitch * 0.8 : -f.pitch };   // 앞발은 손목을 접어 발바닥이 뒤를 본다, 뒷발도 발끝을 끈다
  }
  const s2 = wave(t, T / 2), s1 = wave(t, T);
  const bob = run ? 0.035 * s2 - 0.02 : 0.012 * s2;
  const flex = run ? 0.1 * s1 : 0;   // 달릴 때 등이 접혔다 펴짐 (뛰는 짐승)
  return {
    root: [0, 0, bob], feet,
    rot: {
      hips: [flex * 0.6, 0.03 * s1, 0.03 * s1], spine: [-flex * 0.5, 0, -0.03 * s1], chest: [-flex * 0.6, -0.03 * s1, 0.02 * s1],
      neck: [run ? -0.15 + 0.05 * s1 : 0.02 * s2, 0, -0.02 * s1], head: [run ? 0.05 : -0.02 * s2, 0, 0.02 * s1],
      tail1: [run ? 0.3 : 0.05 + 0.04 * s2, 0, 0.15 * s1], tail2: [run ? 0.2 : 0.1, 0, 0.2 * wave(t, T, -0.15)], jaw: [run ? -0.12 : 0, 0, 0],
    },
  };
}

// Gemini 식 걸음 (사용자가 더 예쁘다고 함, 2026-12-17): 발 IK 없이 어깨·팔꿈치·손목(엉덩이·무릎·뒤꿈치) 각을 sin 으로 돌린다.
// 각 부호는 우리 축(+x 회전 = 다리가 앞으로) 기준. phase φ = 2π t/T.
function legFK(front, run, phi) {
  const c = Math.cos(phi), lift = Math.max(0, -Math.sin(phi)), push = Math.max(0, Math.sin(phi));
  if (front) return run ? [0.58 * c, -(0.85 * lift - 0.1 * push), -0.55 * lift] : [0.34 * c, -0.65 * lift, -0.35 * lift];
  return run ? [0.56 * c, -(0.65 * lift - 0.2 * push), 0.55 * lift - 0.25 * push] : [0.32 * c, -0.48 * lift, 0.45 * lift];
}
function fkRaw(sp, t, T, run) {
  const ph = 2 * Math.PI * t / T, rot = {};
  const ang = fkPhases(run, ph);
  for (const L in ang) { const a = legFK(ang[L][0], run, ang[L][1]); rot[L + 'up'] = [a[0], 0, 0]; rot[L + 'low'] = [a[1], 0, 0]; rot[L + 'foot'] = [a[2], 0, 0]; }
  const H = J0(sp, 'hips')[2], k = H / 1.0;   // 위아래 흔들림은 몸 크기에 맞춘다 (Gemini 멧돼지 = 1 m)
  const bounce = run ? (0.04 + 0.06 * Math.sin(ph)) * k : 0.02 * Math.sin(2 * ph) * k;
  const pitch = run ? -0.1 * Math.cos(ph) : -0.025 * Math.sin(2 * ph);
  const roll = run ? 0 : 0.045 * Math.sin(ph);
  // 몸 가운데(골반과 가슴 사이)를 축으로 기울인다
  const hp = J0(sp, 'hips'), ce = lerp3(hp, J0(sp, 'chest'), 0.5), q = qMul(qAxis([1, 0, 0], pitch), qAxis([0, 1, 0], roll));
  const d = sub(hp, ce), off = sub(add(ce, qRot(q, d)), hp);
  rot.head = [run ? -(0.26 + 0.6 * pitch) : -0.05 * Math.sin(2 * ph), 0, 0];
  rot.neck = [run ? -0.05 : 0, 0, run ? 0 : 0.04 * Math.sin(ph)];
  rot.jaw = [run ? -0.14 : -0.04, 0, 0];
  rot.tail1 = [run ? 0.35 : 0.05, 0, run ? 0.08 * Math.sin(ph) : 0.25 * Math.sin(ph)];
  rot.tail2 = [run ? 0.15 : 0.05, 0, 0.15 * Math.sin(ph - 0.6)];
  return { root: add(off, [0, 0, bounce]), rootQ: q, rot };
}
const fkPhases = (run, ph) => { const P = Math.PI; return run ? { FR: [1, ph], FL: [1, ph + 0.55], HR: [0, ph + P], HL: [0, ph + P + 0.5] }
  : { FR: [1, ph + P * 0.5], FL: [1, ph + P * 1.5], HR: [0, ph], HL: [0, ph + P] }; };
function fkTips(sp, pose) {   // FK 자세에서 발끝 월드 자리 - 서 있을 때 발끝 (= IK 의 at)
  const W = solve(sp, pose), out = {};
  for (const [L] of LEGS) { const j = sp.joints.find((x) => x[0] === L + 'foot'); out[L] = sub(add(W[L + 'foot'].t, qRot(W[L + 'foot'].q, sub(j[3], j[2]))), j[3]); }
  return out;
}
// 걸음: Gemini 각도 곡선으로 몸과 다리를 움직이되, 디딤(sin φ >= 0) 동안은 발을 땅에 붙여 일정한 속도로 뒤로 밀고,
// 들 때도 땅 아래로 내려가지 않게 한 뒤 발 IK 로 다시 푼다 (2026-12-17 다듬기: 발 미끄러짐·묻힘)
function fkGait(sp, t, T, run) {
  const key = sp.note + (run ? 'R' : 'W') + T;
  if (!fkGait.cache) fkGait.cache = {};
  let ends = fkGait.cache[key];
  if (!ends) {   // 다리마다 디딤 시작(φ=0)·끝(φ=π) 발 앞뒤 자리
    ends = {};
    for (const [L] of LEGS) {
      const o = fkPhases(run, 0)[L][1], tAt = (phi) => ((((phi - o) / (2 * Math.PI)) % 1 + 1) % 1) * T;
      ends[L] = [fkTips(sp, fkRaw(sp, tAt(0), T, run))[L][1], fkTips(sp, fkRaw(sp, tAt(Math.PI), T, run))[L][1]];
    }
    fkGait.cache[key] = ends;
  }
  const pose = fkRaw(sp, t, T, run), tips = fkTips(sp, pose), ph = 2 * Math.PI * t / T, phs = fkPhases(run, ph), feet = {};
  for (const [L, fr] of LEGS) {
    const phi = ((phs[L][1] % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI), at = tips[L].slice();
    if (phi <= Math.PI) {   // 디딤: 땅에 붙여 곧게 뒤로
      const u = phi / Math.PI; at[1] = lerp(ends[L][0], ends[L][1], u); at[2] = 0;
      feet[L] = { at, pitch: 0 };
    } else {                // 들기: Gemini 궤적, 땅 위로만, 처음·끝은 디딤 자리와 이어지게
      const u = (phi - Math.PI) / Math.PI, e = Math.sin(Math.PI * u);
      at[1] = lerp(lerp(ends[L][1], ends[L][0], smooth(u)), at[1], e); at[2] = Math.max(at[2], 0) * e + (run ? 0.12 : 0.05) * J0(sp, 'hips')[2] * e;
      feet[L] = { at, pitch: (fr > 0 ? -0.8 : -0.9) * e };
    }
  }
  pose.feet = feet;
  return pose;
}
const OFF_WALK = { HL: 0, FL: 0.25, HR: 0.5, FR: 0.75 };   // 옆걸음 순서 (뒷다리 -> 같은 쪽 앞다리)
const OFF_RUN = { HL: 0, HR: 0.1, FL: 0.45, FR: 0.55 };    // 뛰는 짐승의 달리기 (뒷다리 둘이 차고 앞다리 둘이 받음)
const still = () => ({ FL: { at: [0, 0, 0] }, FR: { at: [0, 0, 0] }, HL: { at: [0, 0, 0] }, HR: { at: [0, 0, 0] } });
const ramp = (t, a, b) => smooth((t - a) / (b - a));
const bell = (t, a, m, b) => (t < m ? ramp(t, a, m) : 1 - ramp(t, m, b));

function clipsOf(name, sp) {
  const H = J0(sp, 'hips')[2], G = Object.assign({}, sp.gait);
  G.walkT = 2 * Math.PI / 5 * Math.sqrt(H / 1.0); G.runT = 2 * Math.PI / 12 * Math.sqrt(H / 1.0);
  if (!sp.ikGait) {   // 디딤 보폭 / 반주기 = 실제 속도
    fkGait(sp, 0, G.walkT, false); fkGait(sp, 0, G.runT, true);
    const st = (run, T) => { const e = fkGait.cache[sp.note + (run ? 'R' : 'W') + T]; let a = 0; for (const L in e) a += (e[L][0] - e[L][1]) / 4; return a / (T / 2); };
    G.walkV = st(false, G.walkT); G.runV = st(true, G.runT);
    console.log('  걸음 속도 walk ' + G.walkV.toFixed(2) + ' m/s, run ' + G.runV.toFixed(2) + ' m/s');
  }
  const C = {};
  C.Idle = { len: 3.2, loop: true, f: (t) => {
    const b = wave(t, 1.6), look = Math.sin(2 * Math.PI * t / 3.2);
    return { root: [0, 0, -0.005 + 0.004 * b], feet: still(), rot: { chest: [0.01 * b, 0, 0], neck: [0.03 * b, 0, 0.15 * look], head: [0, 0.05 * look, 0.12 * look], jaw: [-0.05 - 0.04 * (b + 1) / 2, 0, 0], tail1: [0.05, 0, 0.12 * wave(t, 1.6, 0.2)], tail2: [0.05, 0, 0.18 * wave(t, 1.6, 0.05)] } };
  } };
  if (sp.ikGait) {   // 발 IK 걸음 (곰: 사용자가 이쪽이 낫다고 함)
    Object.assign(G, sp.gait);
    C.Walk = { len: G.walkT, loop: true, f: (t) => gaitPose(sp, t, G.walkT, G.walkV, 0.66, OFF_WALK, G.lift, false) };
    C.Run = { len: G.runT, loop: true, f: (t) => gaitPose(sp, t, G.runT, G.runV, 0.32, OFF_RUN, G.runLift, true) };
  } else {
    C.Walk = { len: G.walkT, loop: true, f: (t) => fkGait(sp, t, G.walkT, false) };
    C.Run = { len: G.runT, loop: true, f: (t) => fkGait(sp, t, G.runT, true) };
  }
  // 물기/들이받기: 웅크렸다(0~0.3) 앞으로 뻗으며 물고(0.3~0.5) 돌아온다
  // 물기 (2026-12-17 다듬기): 뒤로 웅크림(0~0.3) -> 앞발을 들며 덮쳐 물기(0.3~0.5, 0.46 에 입 닫힘) -> 물고 머리 흔들기(0.5~0.75) -> 돌아옴
  C.Attack = { len: 1.1, f: (t) => {
    const k = J0(sp, 'hips')[2] / 0.7;   // 늑대 기준 크기 배수
    const c = bell(t, 0, 0.28, 0.4), l = bell(t, 0.28, 0.46, 0.95), up = bell(t, 0.3, 0.4, 0.55);
    const open = bell(t, 0.24, 0.38, 0.47), shake = Math.sin(2 * Math.PI * 7 * t) * bell(t, 0.48, 0.58, 0.78);
    const feet = still();
    feet.FL.at = [0, (-0.06 * c + 0.36 * l) * k, 0.16 * up * k]; feet.FL.pitch = -0.6 * up;
    feet.FR.at = [0, (-0.06 * c + 0.4 * l) * k, 0.2 * bell(t, 0.28, 0.38, 0.52) * k]; feet.FR.pitch = -0.7 * up;
    feet.HL.at = [0, (-0.04 * c + 0.12 * l) * k, 0]; feet.HR.at = [0, (-0.04 * c + 0.14 * l) * k, 0];
    return { root: [0.02 * shake * k, (-0.1 * c + 0.3 * l) * k, (-0.1 * c + 0.05 * up) * k], feet,
      rot: { hips: [0.12 * c - 0.06 * l, 0, 0.04 * shake], spine: [-0.06 * c + 0.05 * up, 0, 0], chest: [-0.14 * c + 0.16 * up, 0, -0.05 * shake],
        neck: [-0.4 * c + 0.25 * l, 0, 0.18 * shake], head: [-0.15 * c - 0.12 * l, 0.25 * shake, 0.12 * shake], jaw: [-0.7 * open - 0.1 * bell(t, 0.5, 0.6, 0.8), 0, 0],
        tail1: [0.45 * c - 0.1 * l, 0, 0.2 * shake], tail2: [0.25 * c, 0, 0.25 * shake] } };
  } };
  C.Hit = { len: 0.45, f: (t) => {
    const h = bell(t, 0, 0.08, 0.45);
    const feet = still(); feet.FL.at = [0, -0.06 * h, 0.06 * bell(t, 0.02, 0.1, 0.25)];
    return { root: [0, -0.06 * h, -0.03 * h], feet, rot: { hips: [0, 0.08 * h, 0], chest: [0.08 * h, -0.1 * h, 0], neck: [0.3 * h, 0, 0.2 * h], head: [0.2 * h, 0.2 * h, 0], jaw: [-0.3 * h, 0, 0], tail1: [-0.3 * h, 0, 0] } };
  } };
  // 쓰러짐: 다리가 풀리며 옆으로 눕는다 (마지막 자세로 멈춤)
  C.Death = { len: 1.6, f: (t) => {
    const k = ramp(t, 0.1, 0.7), r = ramp(t, 0.45, 1.15), hz = J0(sp, 'hips')[2], rad = sp.joints[1][4];   // 누우면 골반 높이 = 몸통 반지름쯤
    const rollA = 1.35 * r, drop = -(hz - rad) * Math.max(k * 0.55, r);
    const legs = {}; for (const [L, fr] of LEGS) legs[L + 'up'] = [fr * 0.5 * r, 0, 0];
    return { root: [0, -0.05 * k, drop], rootQ: qAxis([0, 1, 0], -rollA), rot: Object.assign({ neck: [-0.4 * k + 0.2 * r, 0, 0.3 * r], head: [-0.2 * k, 0.3 * r, 0], jaw: [-0.3 * r, 0, 0], tail1: [-0.3 * r, 0, 0], tail2: [-0.2 * r, 0, 0], FLlow: [-0.6 * k, 0, 0], FRlow: [-0.6 * k, 0, 0], HLlow: [0.5 * k, 0, 0], HRlow: [0.5 * k, 0, 0], FLfoot: [-0.5 * k, 0, 0], FRfoot: [-0.5 * k, 0, 0] }, legs) };
  } };
  if (sp.extra.includes('Howl')) C.Howl = { len: 3.0, f: (t) => {   // 앉아서 고개를 들고 울기 (무리를 부른다)
    const s = bell(t, 0, 0.6, 2.6), up = bell(t, 0.5, 1.0, 2.4), open = bell(t, 0.8, 1.1, 2.3);
    const feet = still(); feet.HL.at = [0, 0.12 * s, 0]; feet.HR.at = [0, 0.12 * s, 0];
    return { root: [0, 0.03 * s, -0.2 * s], feet, rot: { hips: [0.35 * s, 0, 0], spine: [0.15 * s, 0, 0], chest: [0.1 * s, 0, 0], neck: [0.45 * up, 0, 0], head: [0.35 * up, 0, 0.03 * wave(t, 0.5)], jaw: [-0.35 * open, 0, 0], tail1: [-0.2 * s, 0, 0], tail2: [-0.2 * s, 0, 0] } };
  } };
  if (sp.extra.includes('Charge')) C.Charge = { len: 1.2, f: (t) => {   // 돌진 자세: 머리를 낮추고 달리다 0.8 초에 엄니로 위로 쳐올림
    const p = fkGait(sp, t % G.runT, G.runT, true), gore = bell(t, 0.75, 0.88, 1.15);
    p.rot.neck = [-0.25 + 0.45 * gore, 0, 0.2 * gore]; p.rot.head = [-0.15 + 0.35 * gore, 0.15 * gore, 0]; p.rot.chest = [0.12 * gore, 0, 0]; p.root[2] -= 0.04;
    return p;
  } };
  if (sp.extra.includes('RearSwipe')) C.RearSwipe = { len: 1.6, f: (t) => {   // 뒷발로 일어서서 앞발로 내려치기
    const up = bell(t, 0.0, 0.55, 1.35), sw = ramp(t, 0.62, 0.9);
    const feet = { HL: { at: [0, 0.15 * up, 0] }, HR: { at: [0, 0.15 * up, 0] } };
    const rise = 1.05 * up;   // 몸을 세우는 각 (골반 축)
    return { root: [0, 0.1 * up, 0.08 * up], rootQ: qAxis([1, 0, 0], rise), feet,
      rot: { spine: [0.1 * up, 0, 0], neck: [-0.7 * up, 0, 0], head: [-0.3 * up, 0, 0.1 * up], jaw: [-0.5 * bell(t, 0.3, 0.6, 1.0), 0, 0],
        FLup: [0.9 * up - 1.6 * sw * up, 0.2 * up, -0.3 * up], FLlow: [-0.8 * up + 0.6 * sw * up, 0, 0], FLfoot: [-0.4 * up, 0, 0],
        FRup: [0.6 * up, -0.15 * up, 0.2 * up], FRlow: [-1.0 * up, 0, 0], FRfoot: [-0.6 * up, 0, 0], tail1: [-0.3 * up, 0, 0] } };
  } };
  if (sp.extra.includes('Roar') && name === 'warboar') C.Roar = { len: 2.2, f: (t) => {   // Gemini 포효: 고개를 쳐들고 엄니로 좌우를 들이받듯 흔든다
    const p = t / 2.2, c = Math.sin(p * Math.PI), b = 0.014 * Math.sin(t * 2.4);
    return { root: [0, 0, b], feet: still(), rot: { head: [0.45 * c, 0, Math.sin(p * Math.PI * 3) * 0.28 * c], jaw: [-0.04 - 0.42 * c, 0, 0], tail1: [0.2 * c, 0, 0] } };
  } };
  else if (sp.extra.includes('Roar')) C.Roar = { len: 2.0, f: (t) => {   // 포효 (늑대를 부름): 앞으로 머리를 내밀고 입을 크게
    const s = bell(t, 0, 0.4, 1.8), shake = 0.06 * Math.sin(2 * Math.PI * t * 6) * bell(t, 0.4, 0.7, 1.6);
    return { root: [0, 0.05 * s, -0.05 * s], feet: still(), rot: { chest: [-0.08 * s, shake, 0], neck: [-0.15 * s, 0, shake], head: [0.2 * s, shake, 0], jaw: [-0.6 * s, 0, 0] } };
  } };
  return C;
}
const J0 = (sp, n) => sp.joints.find((x) => x[0] === n)[2];

// ---------------------------------------------------------------- GLB 쓰기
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

function scaleSpecies(sp, k) {
  if (!k || k === 1) return sp;
  const o = Object.assign({}, sp);
  o.joints = sp.joints.map(([n, p, a, b, r]) => [n, p, mul(a, k), mul(b, k), r * k]);
  const only = sp.only || {}; o.only = {};
  for (const n of Object.keys(only)) o.only[n] = (c) => only[n](mul(c, 1 / k));
  o.gait = Object.assign({}, sp.gait, { walkV: sp.gait.walkV * k, runV: sp.gait.runV * k, lift: sp.gait.lift * k, runLift: sp.gait.runLift * k });
  return o;
}

function build(name) {
  const sp = scaleSpecies(SPECIES[name], SPECIES[name].scale);
  const model = path.join(inDir, name + '.glb');
  if (!fs.existsSync(model)) { console.log('건너뜀 (모델 없음): ' + model); return; }
  const parts = splitModel(readGlb(model), sp), names = sp.joints.map((j) => j[0]);
  const clips = clipsOf(name, sp), pk = new Packer(), nodes = [], meshes = [];
  const restT = {}; sp.joints.forEach((j) => (restT[j[0]] = j[2]));
  sp.joints.forEach(([n, par, rp], i) => {
    const m = parts[i]; let mesh;
    if (m.p.length) {
      // 웹 보기용 노드는 관절 자리 기준 지역 좌표로
      const lp = []; for (let k = 0; k < m.p.length; k += 3) { const g = gV(rp); lp.push(m.p[k] - g[0], m.p[k + 1] - g[1], m.p[k + 2] - g[2]); }
      const b = pk.add(lp, 'VEC3', { target: 34962, minmax: true }); pk.add(m.n, 'VEC3', { target: 34962 }); pk.add(m.c, 'VEC3', { target: 34962 });
      meshes.push({ name: n, primitives: [{ mode: 4, attributes: { POSITION: b, NORMAL: b + 1, COLOR_0: b + 2 }, material: 0 }] }); mesh = meshes.length - 1;
    }
    const nd = { name: n, translation: gV(par ? sub(rp, restT[par]) : rp) };
    if (mesh !== undefined) nd.mesh = mesh;
    const kids = sp.joints.map((k, ki) => (k[1] === n ? ki : -1)).filter((ki) => ki >= 0);
    if (kids.length) nd.children = kids;
    nodes.push(nd);
  });
  const table = ['# ' + name + '_anim.txt: tools/make_game2_monster_rigs.js 가 만든다 (' + sp.note + '). 마디 ' + names.length + ' 개 (' + names.join(' ') + '). GLB 좌표(위 +Y, 앞 -Z), 서 있는 자세 기준 이동+회전',
    'parts ' + names.length, 'parents ' + sp.joints.map((j) => (j[1] ? names.indexOf(j[1]) : -1)).join(' '),
    'rest ' + sp.joints.map((j) => [...gV(j[2]), 0, 0, 0, 1].map((v) => v.toFixed(5)).join(' ')).join(' ')];
  const animations = [];
  for (const cn of Object.keys(clips)) {
    const clip = clips[cn], nf = Math.max(2, Math.round(clip.len * FPS));
    const times = [], rot = {}, tra = {};
    names.forEach((n) => { rot[n] = []; tra[n] = []; });
    table.push('clip ' + cn + ' ' + nf + ' ' + clip.len.toFixed(4));
    for (let f = 0; f <= nf; f++) {
      const t = clip.len * f / nf;
      times.push(t);
      const W = solve(sp, clip.f(clip.loop ? t % clip.len : Math.min(t, clip.len)));
      sp.joints.forEach(([n, par, rp]) => {
        const w = W[n], lq = par ? qMul(qInv(W[par].q), w.q) : w.q, lt = par ? qRot(qInv(W[par].q), sub(w.t, W[par].t)) : w.t;
        rot[n].push(...gQ(qNorm(lq))); tra[n].push(...gV(lt));
      });
      if (f < nf) {   // 엔진 표: (지금 월드) * (서 있는 월드)^-1, 서 있는 월드 회전은 단위
        const row = [];
        sp.joints.forEach(([n, , rp]) => { const w = W[n]; row.push(...gV(sub(w.t, qRot(w.q, rp))), ...gQ(qNorm(w.q))); });
        table.push(row.map((v) => v.toFixed(4)).join(' '));
      }
    }
    const tin = pk.add(times, 'SCALAR', { minmax: true }), samplers = [], channels = [];
    names.forEach((n, ni) => {
      samplers.push({ input: tin, output: pk.add(rot[n], 'VEC4'), interpolation: 'LINEAR' }); channels.push({ sampler: samplers.length - 1, target: { node: ni, path: 'rotation' } });
      samplers.push({ input: tin, output: pk.add(tra[n], 'VEC3'), interpolation: 'LINEAR' }); channels.push({ sampler: samplers.length - 1, target: { node: ni, path: 'translation' } });
    });
    animations.push({ name: cn, samplers, channels });
  }
  const roots = sp.joints.map((j, i) => (j[1] ? -1 : i)).filter((i) => i >= 0);
  glbFile(path.join(outDir, name + '_rig.glb'), { asset: { version: '2.0', generator: 'make_game2_monster_rigs.js' }, scene: 0, scenes: [{ nodes: roots }], nodes, meshes, accessors: pk.accs, bufferViews: pk.views, buffers: [{ byteLength: pk.off }], materials: MAT, animations }, pk.bins);
  // 엔진용 마디 모델: 서 있는 자세 월드 자리 그대로 (GLB 좌표)
  const pdir = path.join(outDir, name + '_parts'); fs.mkdirSync(pdir, { recursive: true });
  names.forEach((n, i) => {
    const m = parts[i];
    if (!m.p.length) { m.p.push(0, 0, 0, 0, 0, 0, 0, 0, 0); m.n.push(0, 1, 0, 0, 1, 0, 0, 1, 0); m.c.push(0, 0, 0, 0, 0, 0, 0, 0, 0); }
    const pk2 = new Packer(); const b = pk2.add(m.p, 'VEC3', { target: 34962, minmax: true }); pk2.add(m.n, 'VEC3', { target: 34962 }); pk2.add(m.c, 'VEC3', { target: 34962 });
    glbFile(path.join(pdir, 'p' + i + '.glb'), { asset: { version: '2.0', generator: 'make_game2_monster_rigs.js' }, scene: 0, scenes: [{ nodes: [0] }], nodes: [{ name: n, mesh: 0 }],
      meshes: [{ name: n, primitives: [{ mode: 4, attributes: { POSITION: b, NORMAL: b + 1, COLOR_0: b + 2 }, material: 0 }] }], accessors: pk2.accs, bufferViews: pk2.views, buffers: [{ byteLength: pk2.off }], materials: MAT }, pk2.bins);
  });
  fs.writeFileSync(path.join(pdir, name + '_anim.txt'), table.join('\n') + '\n');
  const counts = names.map((n, i) => n + ' ' + parts[i].p.length / 9).join(', ');
  console.log('만든 것: ' + name + '_rig.glb, ' + name + '_parts/ (동작 ' + Object.keys(clips).join(' ') + ')\n  조각 삼각형: ' + counts);
}

fs.mkdirSync(outDir, { recursive: true });
for (const n of (process.env.ONLY ? process.env.ONLY.split(',') : Object.keys(SPECIES))) build(n);
