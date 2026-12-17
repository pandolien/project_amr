// game2 집: 2026-12-17 사용자 그림(비 오는 중세 도시의 반목조 집 단면)을 따라, 들어가서 층마다 다닐 수 있는 집을 만든다.
//   node tools/make_game2_house.js [game2 폴더]   (기본: Data/Object/game2)
// 읽는 것: slots.txt 의 house 줄 (x y z 방향 길이 폭 높이 층수, tools/make_game2_map.js 가 만든다), ground.txt (땅 높이)
// 만드는 것
//   houses.glb           모든 집 (노드: HouseStone, HouseTimber, HouseRoof, HouseInside). 엔진 좌표(Z-up)를 three 좌표(x, z, -y)로 적는다
//   houses_layout.txt    다닐 수 있는 면과 벽: oslab(돌린 바닥판) / oramp(돌린 경사: 계단·문 앞 계단) / wall(벽) / house(집 안: 카메라를 당긴다)
//   house_sample.glb     보기용 집 하나 (원점, 2층 + 다락)
// 집의 생김새 (그림)
//   1층: 돌벽, 둥근 아치 대신 나무 문 (길 쪽과 뒤쪽 두 곳, 문 앞에 돌계단), 화덕과 솥, 식탁과 긴 의자, 통, 그릇 선반
//   2층 이상: 바깥으로 조금 내민(제티) 반목조 벽 (흰 회벽 + 검은 나무 기둥·가로대·빗대), 침대, 책상과 의자, 책장
//   다락: 가파른 슬레이트 박공지붕 아래, 자루·궤짝·통. 돌 굴뚝 (화덕 위로 지붕을 뚫고 올라간다)
//   계단: 층마다 뒷벽을 따라 번갈아 오르고, 다락으로는 가운데 가파른 계단
// 지역 좌표: s = 집 길이 방향(slot 방향), t = 그 왼쪽(폭 방향), z = 높이. 세계 = (cx + cos·s - sin·t, cy + sin·s + cos·t, z)
'use strict';
const fs = require('fs');
const path = require('path');
const dir = process.argv[2] || path.join(__dirname, '..', 'Data', 'Object', 'game2');

// ---------------------------------------------------------------- 땅 높이 (엔진 GroundAt 과 같은 이중선형)
const G = (() => {
  const L = fs.readFileSync(path.join(dir, 'ground.txt'), 'utf8').split('\n');
  let w = 0, h = 0, ox = 0, oy = 0, cell = 1; const v = [];
  for (const l of L) {
    if (!l || l[0] === '#') continue;
    const a = l.trim().split(/\s+/);
    if (a[0] === 'size') { w = +a[1]; h = +a[2]; } else if (a[0] === 'origin') { ox = +a[1]; oy = +a[2]; } else if (a[0] === 'cell') { cell = +a[1]; } else for (const x of a) v.push(+x);
  }
  return (x, y) => {
    const gx = (x - ox) / cell, gy = (y - oy) / cell;
    if (gx < 0 || gy < 0 || gx > w - 1 || gy > h - 1) return 0;
    const ix = Math.min(w - 2, Math.floor(gx)), iy = Math.min(h - 2, Math.floor(gy)), fx = gx - ix, fy = gy - iy, i0 = iy * w + ix;
    return (v[i0] * (1 - fx) + v[i0 + 1] * fx) * (1 - fy) + (v[i0 + w] * (1 - fx) + v[i0 + w + 1] * fx) * fy;
  };
})();

// ---------------------------------------------------------------- 메쉬 (꼭짓점 색, 인덱스)
const lin = (c) => { const f = (v) => { v /= 255; return v <= 0.04045 ? v / 12.92 : Math.pow((v + 0.055) / 1.055, 2.4); }; return [f((c >> 16) & 255), f((c >> 8) & 255), f(c & 255)]; };
function Mesh() { this.p = []; this.n = []; this.c = []; this.i = []; }
Mesh.prototype.poly = function (pts, col) {   // 볼록 다각형 (엔진 좌표)
  const [a, b, c] = pts;
  const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
  let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
  const l = Math.hypot(n[0], n[1], n[2]); if (l < 1e-12) return; n = n.map((x) => x / l);
  const rgb = lin(col), base = this.p.length / 3;
  for (const q of pts) { this.p.push(q[0], q[2], -q[1]); this.n.push(n[0], n[2], -n[1]); this.c.push(rgb[0], rgb[1], rgb[2]); }
  for (let k = 1; k + 1 < pts.length; k++) this.i.push(base, base + k, base + k + 1);
};
const newSet = () => ({ HouseStone: new Mesh(), HouseTimber: new Mesh(), HouseRoof: new Mesh(), HouseInside: new Mesh() });
let M = newSet();

// ---------------------------------------------------------------- 색
const STONE = [0x6f6b64, 0x67635d, 0x75706a], STONE_D = 0x55524c, PLASTER = [0xd9ceb2, 0xd2c6a6, 0xe0d7bf, 0xcdbf9f], BEAM = [0x4a3322, 0x3f2c1e, 0x553a26];
const SLATE = [0x3d444e, 0x454b55, 0x3a4048, 0x4b4f52], MOSS = 0x55603e, UNDER = 0x5a4030, FLOOR = 0x6b4a30, FLOOR2 = 0x5e4129, GLASS = 0x26303c, GLASS_LIT = 0xd9a45a;
const DOOR = 0x5c3b22, IRON = 0x2a2a2a, FIRE = 0xff8a2a, EMBER = 0xc2401a, SOOT = 0x1e1b19, WOOD = 0x7a5232, WOOD_L = 0x8f6a44, CLOTH = 0x8c7b5c, FUR = 0xb9a58a, SACK = 0xb59d72, BOOK = [0x6b2a22, 0x2d4a6b, 0x4f6b2d, 0x7a5a2a, 0x3a2a4a], LAMP = 0xffc060, POT = 0x8a6a4a;

let seed = 11; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
const pick = (a) => a[Math.floor(rnd() * a.length)];
const f3 = (v) => (Math.round(v * 1000) / 1000).toString();

const layout = [];
const FOUND = 3.0;   // 본보기 기초 깊이 (바닥 아래). 비탈이 더 크면 자리마다 따로 더 깊게   // houses_layout.txt 줄
// mode: 'proto' = 원점·방향 0·바닥 높이 0 의 본보기 모양만 (M 에), 'place' = 판정 줄과 땅에 맞춘 것(문 앞 계단, 깊은 기초)만 (OUT 에)
function house(cx, cy, ang, L, W, nF, mode, OUT) {
  const proto = mode === 'proto', REAL = M;
  if (!proto) M = newSet();   // 'place': 본보기와 같은 모양은 버리는 그릇에
  const ca = Math.cos(ang), sa = Math.sin(ang);
  const P = (s, t, z) => [cx + ca * s - sa * t, cy + sa * s + ca * t, z];
  const T0 = 0.38, T1 = 0.2, J = 0.3, HS = 3.0;                                 // 돌벽 두께, 나무벽 두께, 위층 내밈, 층 높이
  const plaster = pick(PLASTER), beam = pick(BEAM), slate = pick(SLATE), stone = pick(STONE);
  // 바닥 높이: 집 자리 안에서 가장 높은 땅 + 0.25 (땅이 바닥을 뚫고 올라오지 않게). 기초는 가장 낮은 땅 아래까지
  let gmax = -1e9, gmin = 1e9;
  for (let i = 0; i <= 4; i++) for (let j = 0; j <= 4; j++) { const g = G(...P(-L / 2 + L * i / 4, -W / 2 + W * j / 4, 0).slice(0, 2)); gmax = Math.max(gmax, g); gmin = Math.min(gmin, g); }
  const f0 = proto ? 0 : gmax + 0.25, base = proto ? -FOUND : gmin - 0.5;
  const fz = []; for (let i = 0; i <= nF; i++) fz.push(f0 + i * HS);   // fz[nF] = 다락 바닥 = 지붕 밑
  const jet = (i) => (i >= 1 ? J : 0);                                  // i 층의 벽 바깥 반폭 = W/2 + jet(i)
  const hw = (i) => W / 2 + jet(i), tin = (i) => hw(i) - (i ? T1 : T0), sin_ = L / 2 - T0;
  // ----- 도형 도우미 (지역 좌표)
  const box = (m, s0, t0, z0, s1, t1, z1, col, noBottom) => {
    const a = P(s0, t0, z0), b = P(s1, t0, z0), c = P(s1, t1, z0), d = P(s0, t1, z0), e = P(s0, t0, z1), f = P(s1, t0, z1), g = P(s1, t1, z1), h = P(s0, t1, z1);
    m.poly([a, b, f, e], col); m.poly([b, c, g, f], col); m.poly([c, d, h, g], col); m.poly([d, a, e, h], col); m.poly([e, f, g, h], col);
    if (!noBottom) m.poly([d, c, b, a], col);
  };
  const cyl = (m, s, t, r, z0, z1, col, n) => { n = n || 8; for (let k = 0; k < n; k++) { const a0 = 2 * Math.PI * k / n, a1 = 2 * Math.PI * (k + 1) / n; const q = (a, z) => P(s + r * Math.cos(a), t + r * Math.sin(a), z); m.poly([q(a0, z0), q(a1, z0), q(a1, z1), q(a0, z1)], col); m.poly([P(s, t, z1), q(a0, z1), q(a1, z1)], col); } };
  // 벽면 위의 띠 (나무 기둥·가로대·빗대, 창): side = 't+' 't-' 's+' 's-', 면 위 좌표 (u, z) 두 점과 폭 w. 면에서 조금 띄운다
  const strip = (m, side, u0, z0, u1, z1, w, col, off) => {
    const du = u1 - u0, dz = z1 - z0, l = Math.hypot(du, dz) || 1, nu = -dz / l * w / 2, nz = du / l * w / 2;
    const q = [[u0 + nu, z0 + nz], [u1 + nu, z1 + nz], [u1 - nu, z1 - nz], [u0 - nu, z0 - nz]];
    m.poly(q.map(([u, z]) => face(side, u, z, off)), col);
  };
  let faceT = {};   // 면 위치 (층마다 바뀐다)
  const face = (side, u, z, off) => {
    const o = off === undefined ? 0.02 : off;
    if (side === 't+') return P(-u, faceT.tp + o, z);   // 바깥에서 볼 때 왼쪽 -> 오른쪽이 u 증가 (면이 바깥을 보게 감는 방향)
    if (side === 't-') return P(u, -faceT.tm - o, z);
    if (side === 's+') return P(faceT.sp + o, u, z);
    return P(-faceT.sm - o, -u, z);
  };
  const rect = (m, side, u0, z0, u1, z1, col, off) => m.poly([face(side, u0, z0, off), face(side, u1, z0, off), face(side, u1, z1, off), face(side, u0, z1, off)], col);
  const window_ = (m, side, u, z, w, h, lit) => {   // 납 격자 창: 유리 + 나무 테 + 격자
    rect(m, side, u - w / 2, z, u + w / 2, z + h, lit ? GLASS_LIT : GLASS, 0.03);
    strip(m, side, u - w / 2, z, u + w / 2, z, 0.08, beam, 0.04); strip(m, side, u - w / 2, z + h, u + w / 2, z + h, 0.08, beam, 0.04);
    strip(m, side, u - w / 2, z, u - w / 2, z + h, 0.08, beam, 0.04); strip(m, side, u + w / 2, z, u + w / 2, z + h, 0.08, beam, 0.04);
    strip(m, side, u, z, u, z + h, 0.04, IRON, 0.045); strip(m, side, u - w / 2, z + h / 2, u + w / 2, z + h / 2, 0.04, IRON, 0.045);
  };
  // ----- 문 자리: 두 긴 벽(t+, t-)의 -s 쪽 끝 가까이
  const d0 = -L / 2 + T0 + 0.25, d1 = d0 + 1.15, DH = 2.15;
  // ===== 1층 돌벽 (기초부터 2층 바닥까지). 문 구멍은 세 덩이(양옆 + 위)로
  const z0w = base, z1w = fz[1] - 0.25;
  const H0 = W / 2;
  // 두 긴 벽(t-, t+): 문 구멍을 남기고 [-L/2,d0] [d1,L/2] 와 문 위 세 덩이로
  for (const sg of [-1, 1]) {
    const ta = sg < 0 ? -H0 : H0 - T0, tb = ta + T0;
    box(M.HouseStone, -L / 2, ta, z0w, d0, tb, z1w, stone);
    box(M.HouseStone, d1, ta, z0w, L / 2, tb, z1w, stone);
    box(M.HouseStone, d0, ta, f0 + DH, d1, tb, z1w, stone);
    box(M.HouseStone, d0, ta, z0w, d1, tb, f0, STONE_D, true);   // 문턱 밑 기초
  }
  box(M.HouseStone, -L / 2, -H0 + T0, z0w, -L / 2 + T0, H0 - T0, z1w, stone);   // s- 벽
  box(M.HouseStone, L / 2 - T0, -H0 + T0, z0w, L / 2, H0 - T0, z1w, stone);     // s+ 벽
  // 돌 쌓은 줄눈 느낌: 모서리 돌(퀸)
  faceT = { tp: H0, tm: H0, sp: L / 2, sm: L / 2 };
  for (const side of ['t+', 't-']) for (const u of [-L / 2 + 0.25, L / 2 - 0.25]) for (let z = base + 0.3, k = 0; z < z1w - 0.3; z += 0.5, k++) rect(M.HouseStone, side, u - (k % 2 ? 0.22 : 0.3), z, u + (k % 2 ? 0.22 : 0.3), z + 0.42, STONE_D, 0.015);
  // 문: 문틀 + 문짝(안쪽으로 열려 벽에 붙어 있다) + 쇠 경첩, 문 앞 등불
  for (const sg of [-1, 1]) {
    const side = sg > 0 ? 't+' : 't-', uc = sg > 0 ? -(d0 + d1) / 2 : (d0 + d1) / 2, uw = (d1 - d0) / 2;
    strip(M.HouseStone, side, uc - uw - 0.08, f0, uc - uw - 0.08, f0 + DH + 0.1, 0.18, STONE_D, 0.03);
    strip(M.HouseStone, side, uc + uw + 0.08, f0, uc + uw + 0.08, f0 + DH + 0.1, 0.18, STONE_D, 0.03);
    strip(M.HouseStone, side, uc - uw - 0.15, f0 + DH + 0.1, uc + uw + 0.15, f0 + DH + 0.1, 0.25, STONE_D, 0.035);
    const ti = sg > 0 ? H0 - T0 : -H0 + T0;   // 문짝: 문 안쪽에서 -s 쪽 벽에 붙도록 열림
    box(M.HouseInside, d0 - 0.06, ti - sg * 1.1, f0 + 0.02, d0, ti, f0 + DH - 0.05, DOOR);
    box(M.HouseInside, d0 - 0.08, ti - sg * 1.0, f0 + 0.4, d0 - 0.06, ti - sg * 0.2, f0 + 0.47, IRON); box(M.HouseInside, d0 - 0.08, ti - sg * 1.0, f0 + 1.6, d0 - 0.06, ti - sg * 0.2, f0 + 1.67, IRON);
    // 등불 (문 옆 벽에 내민 쇠 팔)
    const lt = sg * (H0 + 0.25), ls = d1 + 0.35;
    box(M.HouseStone, ls - 0.03, sg * H0, f0 + 2.35, ls + 0.03, lt, f0 + 2.4, IRON);
    box(M.HouseStone, ls - 0.11, lt - 0.11, f0 + 1.95, ls + 0.11, lt + 0.11, f0 + 2.3, LAMP);
    box(M.HouseStone, ls - 0.13, lt - 0.13, f0 + 2.3, ls + 0.13, lt + 0.13, f0 + 2.36, IRON);
  }
  // 1층 창 (작은 납 격자 창): 문이 없는 쪽에
  for (const side of ['t+', 't-']) { const u = side === 't+' ? -L * 0.18 : L * 0.18; window_(M.HouseStone, side, u, f0 + 1.0, 0.6, 0.9, rnd() < 0.5); }
  window_(M.HouseStone, 's+', 0, f0 + 1.1, 0.5, 0.8, rnd() < 0.5);
  // ===== 위층 (반목조): 바깥으로 J 내밀고, 층 사이 나무 띠와 받침 까치발
  for (let i = 1; i < nF; i++) {
    const zA = fz[i], zB = fz[i + 1] - (i + 1 < nF ? 0.25 : 0), h = hw(i);
    box(M.HouseTimber, -L / 2, -h, zA - 0.25, L / 2, h, zA, beam);               // 층 사이 들보 띠 (내민 바닥)
    for (let s = -L / 2 + 0.5; s <= L / 2 - 0.4; s += 1.1) for (const sg of [-1, 1]) {   // 까치발
      const t0 = sg * (W / 2), t1 = sg * h;
      M.HouseTimber.poly(sg > 0 ? [P(s, t0, zA - 0.75), P(s, t1, zA - 0.25), P(s + 0.12, t1, zA - 0.25), P(s + 0.12, t0, zA - 0.75)] : [P(s + 0.12, t0, zA - 0.75), P(s + 0.12, t1, zA - 0.25), P(s, t1, zA - 0.25), P(s, t0, zA - 0.75)], beam);
    }
    box(M.HouseTimber, -L / 2, -h, zA, L / 2, -h + T1, zB, plaster);
    box(M.HouseTimber, -L / 2, h - T1, zA, L / 2, h, zB, plaster);
    box(M.HouseTimber, -L / 2, -h + T1, zA, -L / 2 + T1, h - T1, zB, plaster);
    box(M.HouseTimber, L / 2 - T1, -h + T1, zA, L / 2, h - T1, zB, plaster);
    faceT = { tp: h, tm: h, sp: L / 2, sm: L / 2 };
    for (const side of ['t+', 't-', 's+', 's-']) {
      const half = side[0] === 't' ? L / 2 : h, n = Math.max(3, Math.round(half * 2 / 1.15));
      strip(M.HouseTimber, side, -half, zA + 0.08, half, zA + 0.08, 0.16, beam); strip(M.HouseTimber, side, -half, zB - 0.08, half, zB - 0.08, 0.16, beam);
      strip(M.HouseTimber, side, -half, zA + 0.9, half, zA + 0.9, 0.1, beam);
      for (let k = 0; k <= n; k++) { const u = -half + 0.08 + (half * 2 - 0.16) * k / n; strip(M.HouseTimber, side, u, zA, u, zB, k === 0 || k === n ? 0.2 : 0.12, beam); }
      const u0 = -half + 0.08, u1 = -half + 0.08 + (half * 2 - 0.16) / n;   // 양 끝 칸에 빗대 (그림처럼 X 와 사선)
      strip(M.HouseTimber, side, u0, zA + 0.9, u1, zB - 0.1, 0.1, beam); strip(M.HouseTimber, side, -u0, zA + 0.9, -u1, zB - 0.1, 0.1, beam);
      if (side[0] === 't') { strip(M.HouseTimber, side, u0, zA + 0.1, u1, zA + 0.85, 0.08, beam); strip(M.HouseTimber, side, u1, zA + 0.1, u0, zA + 0.85, 0.08, beam); }
      // 창: 긴 벽에 둘, 짧은 벽에 하나
      const ws = side[0] === 't' ? [-half * 0.35, half * 0.45] : [0];
      for (const u of ws) window_(M.HouseTimber, side, u, zA + 1.05, 0.7, 1.15, rnd() < 0.45);
    }
  }
  // ===== 다락 바닥 위 지붕: 가파른 박공 (용마루가 s 방향), 처마는 벽 밖으로 나온다
  const ht = hw(nF - 1), zr = fz[nF], pitch = 52 * Math.PI / 180, eave = ht + 0.45, rise = (ht + 0.45) * Math.tan(pitch), zt = zr - 0.45 * Math.tan(pitch) + rise;
  const ridge = zr + ht * Math.tan(pitch), sl = L / 2 + 0.35, th = 0.12;
  box(M.HouseTimber, -L / 2, -ht, zr - 0.25, L / 2, ht, zr, beam);   // 다락 바닥 들보 띠
  for (const sg of [-1, 1]) {   // 지붕 두 쪽: 윗면 슬레이트(이끼 조각 몇 개), 아랫면 나무
    const e0 = sg * eave, zl = zr - 0.45 * Math.tan(pitch);
    const top = sg > 0 ? [P(-sl, e0, zl + th), P(sl, e0, zl + th), P(sl, 0, ridge + th), P(-sl, 0, ridge + th)] : [P(sl, e0, zl + th), P(-sl, e0, zl + th), P(-sl, 0, ridge + th), P(sl, 0, ridge + th)];
    M.HouseRoof.poly(top, slate);
    const bot = top.map((q) => [q[0], q[1], q[2] - th]).reverse();
    M.HouseRoof.poly(bot, UNDER);
    M.HouseRoof.poly(sg > 0 ? [P(-sl, e0, zl), P(sl, e0, zl), P(sl, e0, zl + th), P(-sl, e0, zl + th)] : [P(sl, e0, zl), P(-sl, e0, zl), P(-sl, e0, zl + th), P(sl, e0, zl + th)], beam);
    for (let k = 0; k < 4; k++) {   // 슬레이트 줄 (가로 띠)과 이끼
      const u = 0.18 + 0.2 * k, tq = e0 * (1 - u), zq = zl + th + (ridge - zl) * u + 0.01;
      M.HouseRoof.poly(sg > 0 ? [P(-sl, tq, zq), P(sl, tq, zq), P(sl, tq - sg * 0.05, zq + 0.05 * Math.tan(pitch)), P(-sl, tq - sg * 0.05, zq + 0.05 * Math.tan(pitch))] : [P(sl, tq, zq), P(-sl, tq, zq), P(-sl, tq - sg * 0.05, zq + 0.05 * Math.tan(pitch)), P(sl, tq - sg * 0.05, zq + 0.05 * Math.tan(pitch))], 0x2f353c);
      if (rnd() < 0.5) { const sm = (rnd() - 0.5) * L * 0.7, wm = 0.4 + rnd() * 0.6, u2 = u + 0.08; const tq2 = e0 * (1 - u2), zq2 = zl + th + (ridge - zl) * u2 + 0.012; M.HouseRoof.poly(sg > 0 ? [P(sm - wm, tq, zq + 0.002), P(sm + wm, tq, zq + 0.002), P(sm + wm, tq2, zq2), P(sm - wm, tq2, zq2)] : [P(sm + wm, tq, zq + 0.002), P(sm - wm, tq, zq + 0.002), P(sm - wm, tq2, zq2), P(sm + wm, tq2, zq2)], MOSS); }
    }
  }
  box(M.HouseRoof, -sl, -0.09, ridge + th - 0.02, sl, 0.09, ridge + th + 0.1, 0x2f353c);   // 용마루
  // 박공 벽 (회벽 세모 + 나무: 가운데 기둥, 가로 보, 빗대, 작은 창)
  for (const sg of [-1, 1]) {
    const s = sg * (L / 2 - T1 / 2);
    M.HouseTimber.poly(sg > 0 ? [P(s + T1 / 2, -ht, zr), P(s + T1 / 2, ht, zr), P(s + T1 / 2, 0, ridge)] : [P(s - T1 / 2, ht, zr), P(s - T1 / 2, -ht, zr), P(s - T1 / 2, 0, ridge)], plaster);
    M.HouseInside.poly(sg > 0 ? [P(s - T1 / 2, ht, zr), P(s - T1 / 2, -ht, zr), P(s - T1 / 2, 0, ridge)] : [P(s + T1 / 2, -ht, zr), P(s + T1 / 2, ht, zr), P(s + T1 / 2, 0, ridge)], plaster);
    faceT = { tp: ht, tm: ht, sp: L / 2, sm: L / 2 };
    const side = sg > 0 ? 's+' : 's-';
    strip(M.HouseTimber, side, 0, zr, 0, ridge, 0.18, beam); strip(M.HouseTimber, side, -ht, zr + 0.06, ht, zr + 0.06, 0.16, beam);
    strip(M.HouseTimber, side, -ht, zr, 0, ridge, 0.18, beam); strip(M.HouseTimber, side, ht, zr, 0, ridge, 0.18, beam);
    const zc = zr + (ridge - zr) * 0.45, wc = ht * 0.55;
    strip(M.HouseTimber, side, -wc, zc, wc, zc, 0.14, beam);
    strip(M.HouseTimber, side, -wc * 0.9, zr + 0.1, -0.15, zc, 0.1, beam); strip(M.HouseTimber, side, wc * 0.9, zr + 0.1, 0.15, zc, 0.1, beam);
    window_(M.HouseTimber, side, 0, zc + 0.25, 0.5, 0.7, rnd() < 0.3);
  }
  // 굴뚝: 화덕(-s 벽 가운데) 위로 지붕을 뚫고. 안쪽은 층마다 벽에 붙은 굴뚝 몸통
  const cs0 = -L / 2 + T0, cs1 = cs0 + 0.55;
  box(M.HouseStone, cs0 - 0.05, -0.45, fz[1] - 0.25, cs1, 0.45, ridge + 1.3, stone);
  box(M.HouseStone, cs0 - 0.12, -0.52, ridge + 1.15, cs1 + 0.07, 0.52, ridge + 1.3, STONE_D);
  box(M.HouseStone, cs0 + 0.08, -0.3, ridge + 1.3, cs1 - 0.12, 0.3, ridge + 1.32, SOOT, true);
  // ===== 바닥 (층마다, 계단 구멍 빼고) + 계단
  const R = HS * 1.2, SW = 0.95, s1 = L / 2 - T0 - 1.0, s0 = s1 - R;
  const bandOf = (i) => {   // i 층에서 i+1 층으로 가는 계단 자리 [t0, t1] 과 방향(+1 이면 s 가 커지는 쪽으로 오른다)
    if (i + 1 === nF) return { t0: -0.5, t1: 0.45, dir: -1, s0: s1 - HS * 1.0, s1 };   // 다락: 가운데, 가파르게
    const ti = tin(i);
    return i % 2 === 0 ? { t0: ti - SW, t1: ti, dir: 1, s0, s1 } : { t0: ti - 2 * SW, t1: ti - SW, dir: -1, s0, s1 };
  };
  const slab = (s0_, t0_, s1_, t1_, z) => { if (s1_ - s0_ > 0.05 && t1_ - t0_ > 0.05) layout.push(`oslab ${f3(cx)} ${f3(cy)} ${f3(ang)} ${f3(s0_)} ${f3(t0_)} ${f3(s1_)} ${f3(t1_)} ${f3(z)}`); };
  for (let i = 0; i <= nF; i++) {
    const zf = fz[i], ti = i === nF ? 1.7 : tin(Math.min(i, nF - 1)), sa0 = -sin_ + (i ? T1 - T0 : 0), sa1 = -sa0;
    const hole = i > 0 ? bandOf(i - 1) : null;
    const parts = hole ? [[sa0, -ti, hole.s0, ti], [hole.s1, -ti, sa1, ti], [hole.s0, -ti, hole.s1, hole.t0], [hole.s0, hole.t1, hole.s1, ti]] : [[sa0, -ti, sa1, ti]];
    for (const [a0, b0, a1, b1] of parts) {
      if (a1 - a0 < 0.05 || b1 - b0 < 0.05) continue;
      slab(a0, b0, a1, b1, zf);
      const ta = i === nF ? Math.max(b0, -ht + 0.1) : b0, tb = i === nF ? Math.min(b1, ht - 0.1) : b1;
      box(M.HouseInside, a0, i === nF ? (b0 <= -ti + 1e-6 ? -ht + 0.1 : b0) : ta, zf - 0.22, a1, i === nF ? (b1 >= ti - 1e-6 ? ht - 0.1 : b1) : tb, zf, i % 2 ? FLOOR : FLOOR2);
    }
    if (i === 0) { slab(d0, -H0, d1, -H0 + T0 + 0.01, f0); slab(d0, H0 - T0 - 0.01, d1, H0, f0); }   // 문턱
    if (i < nF) {   // 계단 (판정: 경사, 그림: 디딤판 + 챌판 + 옆판)
      const b = bandOf(i), zA = fz[i], zB = fz[i + 1], n = Math.round((zB - zA) / 0.2);
      const zs0 = b.dir > 0 ? zA : zB, zs1 = b.dir > 0 ? zB : zA;
      layout.push(`oramp ${f3(cx)} ${f3(cy)} ${f3(ang)} ${f3(b.s0)} ${f3(b.t0)} ${f3(b.s1)} ${f3(b.t1)} ${f3(zs0)} ${f3(zs1)} s`);
      for (let k = 0; k < n; k++) {
        const u0 = k / n, u1 = (k + 1) / n, z = zA + (zB - zA) * (k + 1) / n;
        const sa = b.dir > 0 ? b.s0 + (b.s1 - b.s0) * u0 : b.s1 - (b.s1 - b.s0) * u1, sb = b.dir > 0 ? b.s0 + (b.s1 - b.s0) * u1 : b.s1 - (b.s1 - b.s0) * u0;
        box(M.HouseInside, sa, b.t0 + 0.05, z - 0.05, sb, b.t1 - 0.05, z, WOOD_L, true);
        const sr = b.dir > 0 ? sa : sb;
        M.HouseInside.poly(b.dir > 0 ? [P(sr, b.t1 - 0.05, z - 0.2), P(sr, b.t0 + 0.05, z - 0.2), P(sr, b.t0 + 0.05, z - 0.05), P(sr, b.t1 - 0.05, z - 0.05)] : [P(sr, b.t0 + 0.05, z - 0.2), P(sr, b.t1 - 0.05, z - 0.2), P(sr, b.t1 - 0.05, z - 0.05), P(sr, b.t0 + 0.05, z - 0.05)], WOOD);
      }
      for (const tt of [b.t0, b.t1 - 0.05]) {   // 옆판 (비스듬한 나무판)
        const lo = b.dir > 0 ? [P(b.s0, tt, zA), P(b.s1, tt, zB - 0.25), P(b.s1, tt, zB + 0.05), P(b.s0, tt, zA + 0.3)] : [P(b.s1, tt, zA), P(b.s0, tt, zB - 0.25), P(b.s0, tt, zB + 0.05), P(b.s1, tt, zA + 0.3)];
        M.HouseInside.poly(lo, WOOD); M.HouseInside.poly(lo.slice().reverse().map((q) => [q[0] + 0, q[1], q[2]]), WOOD);
      }
      // 난간 (위층 구멍의 열린 쪽): 기둥 몇 개 + 손잡이
      const zt2 = zB + 0.95, tr = b.t0 > -0.6 && b.t0 < 0 ? b.t0 : b.t0;
      for (let k = 0; k <= 3; k++) { const s = b.s0 + (b.s1 - b.s0) * k / 3; box(M.HouseInside, s - 0.03, tr - 0.03, zB, s + 0.03, tr + 0.03, zt2, WOOD); }
      box(M.HouseInside, b.s0, tr - 0.04, zt2 - 0.05, b.s1, tr + 0.04, zt2, WOOD);
    }
  }
  // ===== 가구
  const I = M.HouseInside, tw = tin(0);
  // 1층: 화덕(-s 벽 가운데) + 솥 + 불, 식탁·긴 의자(-t 쪽), 통(+s,-t 구석), 그릇 선반(-t 벽 위)
  box(I, cs0, -0.95, f0, cs0 + 0.7, 0.95, f0 + 1.35, stone); box(I, cs0 + 0.69, -0.6, f0 + 0.05, cs0 + 0.71, 0.6, f0 + 0.95, SOOT);
  box(I, cs0 + 0.6, -1.05, f0 + 1.3, cs0 + 0.85, 1.05, f0 + 1.42, WOOD);   // 화덕 위 선반
  box(I, cs0 + 0.72, -0.35, f0 + 0.02, cs0 + 0.98, 0.35, f0 + 0.1, EMBER, true); box(I, cs0 + 0.76, -0.22, f0 + 0.1, cs0 + 0.92, 0.22, f0 + 0.35, FIRE, true);
  cyl(I, cs0 + 0.84, 0, 0.2, f0 + 0.35, f0 + 0.68, IRON, 8); box(I, cs0 + 0.83, -0.01, f0 + 0.68, cs0 + 0.85, 0.01, f0 + 0.95, IRON);
  const tbS = 0.2, tbT = -tw + 1.05;
  box(I, tbS - 0.75, tbT - 0.4, f0 + 0.72, tbS + 0.75, tbT + 0.4, f0 + 0.8, WOOD_L);
  for (const [a, b2] of [[-0.6, -0.3], [0.6, -0.3], [-0.6, 0.3], [0.6, 0.3]]) box(I, tbS + a - 0.05, tbT + b2 - 0.05, f0, tbS + a + 0.05, tbT + b2 + 0.05, f0 + 0.72, WOOD, true);
  for (const b2 of [-0.68, 0.68]) { box(I, tbS - 0.7, tbT + b2 - 0.14, f0 + 0.42, tbS + 0.7, tbT + b2 + 0.14, f0 + 0.48, WOOD); box(I, tbS - 0.6, tbT + b2 - 0.04, f0, tbS - 0.52, tbT + b2 + 0.04, f0 + 0.42, WOOD, true); box(I, tbS + 0.52, tbT + b2 - 0.04, f0, tbS + 0.6, tbT + b2 + 0.04, f0 + 0.42, WOOD, true); }
  box(I, tbS - 0.35, tbT - 0.1, f0 + 0.8, tbS - 0.15, tbT + 0.1, f0 + 0.95, POT); box(I, tbS + 0.1, tbT - 0.15, f0 + 0.8, tbS + 0.4, tbT, f0 + 0.88, 0xc9a26a);   // 잔, 빵
  for (const [a, b2] of [[L / 2 - T0 - 0.4, -tw + 0.4], [L / 2 - T0 - 1.05, -tw + 0.4], [L / 2 - T0 - 0.4, -tw + 1.05]]) { cyl(I, a, b2, 0.3, f0, f0 + 0.85, WOOD, 8); cyl(I, a, b2, 0.31, f0 + 0.15, f0 + 0.2, IRON, 8); cyl(I, a, b2, 0.31, f0 + 0.65, f0 + 0.7, IRON, 8); }
  box(I, tbS - 0.8, -tw, f0 + 1.6, tbS + 0.8, -tw + 0.25, f0 + 1.65, WOOD);
  for (let k = 0; k < 4; k++) cyl(I, tbS - 0.6 + k * 0.4, -tw + 0.13, 0.08, f0 + 1.65, f0 + 1.85, k % 2 ? POT : 0x9a9a90, 6);
  // 위층: 침대(-s,-t 구석, 모피 이불), 책장, 책상·의자·촛불
  for (let i = 1; i < nF; i++) {
    const z = fz[i], t2 = tin(i), bs0 = cs1 + 0.1;
    box(I, bs0, -t2, z, bs0 + 2.0, -t2 + 1.15, z + 0.45, WOOD); box(I, bs0 + 0.05, -t2 + 0.05, z + 0.45, bs0 + 1.95, -t2 + 1.1, z + 0.6, CLOTH, true);
    box(I, bs0 + 0.6, -t2 + 0.03, z + 0.6, bs0 + 1.97, -t2 + 1.12, z + 0.67, FUR, true); box(I, bs0 + 0.1, -t2 + 0.2, z + 0.6, bs0 + 0.5, -t2 + 0.95, z + 0.72, 0xe8e0cc, true);
    box(I, bs0 - 0.05, -t2, z, bs0 + 0.05, -t2 + 1.15, z + 1.0, WOOD);
    const ks = bs0 + 2.25;   // 책장
    box(I, ks, -t2, z, ks + 0.85, -t2 + 0.35, z + 1.9, WOOD);
    for (let r = 0; r < 4; r++) for (let k = 0; k < 6; k++) box(I, ks + 0.07 + k * 0.12, -t2 + 0.36, z + 0.15 + r * 0.45, ks + 0.17 + k * 0.12, -t2 + 0.37, z + 0.45 + r * 0.45 - (k % 3) * 0.04, pick(BOOK), true);
    const ds = ks + 1.15;   // 책상
    if (ds + 1.2 < L / 2 - T1) {
      box(I, ds, -t2, z + 0.74, ds + 1.2, -t2 + 0.65, z + 0.8, WOOD_L);
      for (const [a, b2] of [[0.06, 0.06], [1.14, 0.06], [0.06, 0.59], [1.14, 0.59]]) box(I, ds + a - 0.04, -t2 + b2 - 0.04, z, ds + a + 0.04, -t2 + b2 + 0.04, z + 0.74, WOOD, true);
      box(I, ds + 0.3, -t2 + 0.15, z + 0.8, ds + 0.6, -t2 + 0.38, z + 0.83, 0xe6dcc0, true); box(I, ds + 0.9, -t2 + 0.2, z + 0.8, ds + 0.94, -t2 + 0.24, z + 0.98, 0xf2ead0, true); box(I, ds + 0.89, -t2 + 0.19, z + 0.98, ds + 0.95, -t2 + 0.25, z + 1.04, LAMP, true);
      box(I, ds + 0.4, -t2 + 0.8, z + 0.45, ds + 0.85, -t2 + 1.2, z + 0.5, WOOD); box(I, ds + 0.4, -t2 + 1.16, z + 0.5, ds + 0.85, -t2 + 1.2, z + 1.0, WOOD);
      for (const [a, b2] of [[0.42, 0.82], [0.83, 0.82], [0.42, 1.18], [0.83, 1.18]]) box(I, ds + a - 0.02, -t2 + b2 - 0.02, z, ds + a + 0.02, -t2 + b2 + 0.02, z + 0.45, WOOD, true);
    }
  }
  // 다락: 자루, 궤짝, 통 (가운데 계단을 비켜 -t 쪽에)
  { const z = fz[nF];
    for (let k = 0; k < 3; k++) { const s = -L / 2 + 1.2 + k * 0.7; box(I, s - 0.25, -1.55, z, s + 0.25, -1.1, z + 0.55, SACK); box(I, s - 0.12, -1.42, z + 0.55, s + 0.12, -1.23, z + 0.65, SACK); }
    box(I, -0.3, -1.6, z, 0.5, -1.05, z + 0.5, WOOD); box(I, -0.32, -1.62, z + 0.45, 0.52, -1.03, z + 0.52, IRON);
    cyl(I, L / 2 - 1.2, -1.25, 0.3, z, z + 0.8, WOOD, 8); cyl(I, L / 2 - 1.2, -1.25, 0.31, z + 0.6, z + 0.65, IRON, 8);
    box(I, -L / 2 + 1.0, 0.9, z, -L / 2 + 1.7, 1.5, z + 0.45, WOOD); box(I, -L / 2 + 0.98, 0.88, z + 0.4, -L / 2 + 1.72, 1.52, z + 0.48, IRON); }
  // ===== 판정: 벽 (1층은 문 구멍), 위층·다락 벽, 다락 지붕 밑 낮은 곳, 집 안 표시
  const wall = (sA, tA, sB, tB, th2, za, zb) => { const a = P(sA, tA, 0), b = P(sB, tB, 0); layout.push(`wall ${f3(a[0])} ${f3(a[1])} ${f3(b[0])} ${f3(b[1])} ${f3(th2)} ${f3(za)} ${f3(zb)}`); };
  const zg = gmin - 1.5, zA1 = fz[Math.min(1, nF)];
  for (const sg of [-1, 1]) {
    const tc = sg * (H0 - T0 / 2);
    wall(-L / 2, tc, d0, tc, T0, zg, zA1); wall(d1, tc, L / 2, tc, T0, zg, zA1);
    wall(d0, tc, d1, tc, T0, f0 + DH, zA1);   // 문 위
    wall(sg * (L / 2 - T0 / 2), -H0, sg * (L / 2 - T0 / 2), H0, T0, zg, zA1);
  }
  if (nF > 1) for (const sg of [-1, 1]) { const tc = sg * (hw(1) - T1 / 2); wall(-L / 2, tc, L / 2, tc, T1, fz[1], fz[nF]); wall(sg * (L / 2 - T1 / 2), -hw(1), sg * (L / 2 - T1 / 2), hw(1), T1, fz[1], fz[nF]); }
  for (const sg of [-1, 1]) { wall(-L / 2, sg * 1.8, L / 2, sg * 1.8, 0.2, fz[nF], ridge + 1); wall(sg * (L / 2 - T1 / 2), -ht, sg * (L / 2 - T1 / 2), ht, T1, fz[nF], ridge + 1); }
  layout.push(`house ${f3(cx)} ${f3(cy)} ${f3(ang)} ${f3(L / 2)} ${f3(ht)} ${f3(f0 - 0.6)} ${f3(ridge)}`);
  if (proto) return f0;
  M = REAL;
  if (base < f0 - FOUND + 0.05) box(OUT.HouseStone, -L / 2, -W / 2, base, L / 2, W / 2, f0 - FOUND + 0.05, stone, true);   // 비탈이 커서 본보기 기초가 모자라면 더 깊게
  // ===== 문 앞 돌계단: 문턱(f0)에서 문 밖 땅까지 (높이 차가 크면 길게)
  for (const sg of [-1, 1]) {
    const sm = (d0 + d1) / 2, out = P(sm, sg * (H0 + 0.6), 0), g = G(out[0], out[1]), dz = f0 - g;
    if (dz < 0.08) continue;
    const run = Math.max(0.6, dz / 0.55), ta = sg * H0, tb = sg * (H0 + run), n = Math.max(1, Math.round(dz / 0.18));
    const lo = Math.min(ta, tb), hi = Math.max(ta, tb);
    layout.push(`oramp ${f3(cx)} ${f3(cy)} ${f3(ang)} ${f3(d0 - 0.1)} ${f3(lo)} ${f3(d1 + 0.1)} ${f3(hi)} ${f3(sg > 0 ? f0 : g)} ${f3(sg > 0 ? g : f0)} t`);
    for (let k = 0; k < n; k++) {
      const zt3 = f0 - dz * k / n, u0 = run * k / n, u1 = run * (k + 1) / n;
      box(OUT.HouseStone, d0 - 0.15, sg > 0 ? H0 + u0 : -H0 - u1, g - 0.3, d1 + 0.15, sg > 0 ? H0 + u1 : -H0 - u0, zt3, k % 2 ? STONE_D : stone, true);
    }
  }
  return f0;
}

// ---------------------------------------------------------------- GLB (인덱스, 꼭짓점 색)
// meshes: [{ name, set }]  set = 네 그릇 (HouseStone/Timber/Roof/Inside) -> 한 메쉬에 프리미티브 넷
// nodes:  [{ name, mesh, t: [x,y,z] (엔진 좌표), ang }]  같은 메쉬를 여러 노드가 쓴다 (glTF 인스턴스: 파일이 작다)
function writeGlb(file, meshList, nodeList) {
  const bins = [], views = [], accs = [], meshes = [];
  let off = 0;
  const pad = () => { const r = off % 4; if (r) { bins.push(Buffer.alloc(4 - r)); off += 4 - r; } };
  const mm = (a) => { const mn = [1e9, 1e9, 1e9], mx = [-1e9, -1e9, -1e9]; for (let i = 0; i < a.length; i += 3) for (let d = 0; d < 3; d++) { mn[d] = Math.min(mn[d], a[i + d]); mx[d] = Math.max(mx[d], a[i + d]); } return { mn, mx }; };
  for (const ml of meshList) {
    const prims = [];
    for (const key of Object.keys(ml.set)) {
      const m = ml.set[key]; if (!m.p.length) continue;
      const cnt = m.p.length / 3, base = accs.length;
      [m.p, m.n].forEach((arr) => {
        const buf = Buffer.from(new Float32Array(arr).buffer);
        views.push({ buffer: 0, byteOffset: off, byteLength: buf.length, target: 34962, byteStride: 12 });
        const r = mm(arr);
        accs.push({ bufferView: views.length - 1, componentType: 5126, count: cnt, type: 'VEC3', max: r.mx, min: r.mn });
        bins.push(buf); off += buf.length;
      });
      { const u8 = new Uint8Array(cnt * 4); for (let v = 0; v < cnt; v++) { for (let d = 0; d < 3; d++) u8[v * 4 + d] = Math.round(Math.min(1, m.c[v * 3 + d]) * 255); u8[v * 4 + 3] = 255; }   // 색은 바이트 (파일 크기)
        const buf = Buffer.from(u8.buffer);
        views.push({ buffer: 0, byteOffset: off, byteLength: buf.length, target: 34962, byteStride: 4 });
        accs.push({ bufferView: views.length - 1, componentType: 5121, normalized: true, count: cnt, type: 'VEC4' });
        bins.push(buf); off += buf.length; }
      const big = cnt > 65535, ib = big ? Buffer.from(new Uint32Array(m.i).buffer) : Buffer.from(new Uint16Array(m.i).buffer);
      views.push({ buffer: 0, byteOffset: off, byteLength: ib.length, target: 34963 });
      accs.push({ bufferView: views.length - 1, componentType: big ? 5125 : 5123, count: m.i.length, type: 'SCALAR' });
      bins.push(ib); off += ib.length; pad();
      prims.push({ mode: 4, attributes: { POSITION: base, NORMAL: base + 1, COLOR_0: base + 2 }, indices: base + 3, material: 0 });
    }
    meshes.push({ name: ml.name, primitives: prims });
  }
  const gnodes = nodeList.map((n) => ({ name: n.name, mesh: n.mesh, translation: [n.t[0], n.t[2], -n.t[1]], rotation: [0, Math.sin(n.ang / 2), 0, Math.cos(n.ang / 2)] }));
  const json = { asset: { version: '2.0', generator: 'make_game2_house.js' }, scene: 0, scenes: [{ nodes: gnodes.map((_, i) => i) }], nodes: gnodes, meshes, accessors: accs, bufferViews: views, buffers: [{ byteLength: off }], materials: [{ pbrMetallicRoughness: { metallicFactor: 0, roughnessFactor: 0.9, baseColorFactor: [1, 1, 1, 1] }, doubleSided: true }] };
  let js = Buffer.from(JSON.stringify(json)); while (js.length % 4) js = Buffer.concat([js, Buffer.from(' ')]);
  const bin = Buffer.concat(bins);
  const head = Buffer.alloc(12); head.write('glTF', 0); head.writeUInt32LE(2, 4); head.writeUInt32LE(12 + 8 + js.length + 8 + bin.length, 8);
  const c1 = Buffer.alloc(8); c1.writeUInt32LE(js.length, 0); c1.write('JSON', 4);
  const c2 = Buffer.alloc(8); c2.writeUInt32LE(bin.length, 0); c2.write('BIN\0', 4);
  fs.writeFileSync(file, Buffer.concat([head, c1, js, c2, bin]));
}
const tris = (set) => Object.values(set).reduce((a, m) => a + m.i.length / 3, 0);

// 본보기: 길이 1 m, 폭 0.75 m 단위로 맞춘 (길이, 폭, 층수) 마다 한 채. 맵의 집은 가장 가까운 본보기를 돌려 놓는다
const qL = (v) => Math.round(v), qW = (v) => Math.round(v / 0.75) * 0.75;
const protos = new Map(), meshList = [];
const protoOf = (L, W, nF) => {
  const key = `${L}_${W}_${nF}`;
  if (!protos.has(key)) { M = newSet(); house(0, 0, 0, L, W, nF, 'proto'); protos.set(key, meshList.length); meshList.push({ name: `House_${key}`, set: M }); }
  return protos.get(key);
};

// 보기용 집 하나 (길이 9, 폭 6, 2층 + 다락)
protoOf(9, 6, 2);
writeGlb(path.join(dir, 'house_sample.glb'), meshList, [{ name: 'House', mesh: 0, t: [0, 0, 0], ang: 0 }]);
console.log('house_sample.glb 삼각형', tris(meshList[0].set));

// 맵의 모든 집 자리
const slots = fs.readFileSync(path.join(dir, 'slots.txt'), 'utf8').split('\n').filter((l) => l.startsWith('house ')).map((l) => l.split(/\s+/));
const nodes = [], ground = newSet();
const want = slots.map((a) => ({ x: +a[1], y: +a[2], ang: +a[4], L: qL(+a[5]), W: qW(+a[6]), nF: Math.max(1, Math.min(3, +a[8] || 1)) }));
for (const h of want) h.mesh = protoOf(h.L, h.W, h.nF);
layout.length = 0;   // 본보기 판정 줄은 버린다
want.forEach((h, k) => {
  M = newSet(); h.f0 = house(h.x, h.y, h.ang, h.L, h.W, h.nF, 'place', ground);
  nodes.push({ name: `House${k}`, mesh: h.mesh, t: [h.x, h.y, h.f0], ang: h.ang });
});
const gi = meshList.length; meshList.push({ name: 'HouseGround', set: ground }); nodes.push({ name: 'HouseGround', mesh: gi, t: [0, 0, 0], ang: 0 });
writeGlb(path.join(dir, 'houses.glb'), meshList, nodes);
fs.writeFileSync(path.join(dir, 'houses_layout.txt'), ['# game2 집 판정 (tools/make_game2_house.js 가 만든다). oslab cx cy ang s0 t0 s1 t1 z / oramp cx cy ang s0 t0 s1 t1 z0 z1 s|t / wall x0 y0 x1 y1 두께 zmin zmax / house cx cy ang 반길이 반폭 z0 z1', ...layout].join('\n') + '\n');
const total = want.reduce((a, h) => a + tris(meshList[h.mesh].set), 0) + tris(ground);
console.log('집', slots.length, '채 (본보기', protos.size, '), 그리는 삼각형', total, ', layout 줄', layout.length, ', houses.glb', (fs.statSync(path.join(dir, 'houses.glb')).size / 1e6).toFixed(2), 'MB');
