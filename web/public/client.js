// 공장/사무동 웹 클라이언트: 내 캐릭터를 뒤에서 따라가는 3인칭으로 걷고, 다른 접속자는 주민 모델로 보인다.
// 위치/충돌은 서버(village_server)가 정한다. 여기서는 입력을 보내고, 받은 위치를 부드럽게 이어서 그린다.
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { clone as cloneSkinned } from 'three/addons/utils/SkeletonUtils.js';

const $ = (id) => document.getElementById(id);
const EYE = 0.78, EYE_FORWARD = 0.22, NAME_HEIGHT = 2.05, HUMAN_H = 1.75;

// ---- 장면 ----
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xbfe6ff);
scene.fog = new THREE.Fog(0xbfe6ff, 60, 220);
const hemi = new THREE.HemisphereLight(0xffffff, 0x88a070, 1.0);
scene.add(hemi);
const sun = new THREE.DirectionalLight(0xfff2d8, 1.6);
sun.position.set(30, 60, 20);
scene.add(sun);
const camera = new THREE.PerspectiveCamera(75, window.innerWidth / window.innerHeight, 0.05, 600);
window.addEventListener('resize', () => {
  renderer.setSize(window.innerWidth, window.innerHeight);
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
});

const loader = new GLTFLoader();
function load(url) { return new Promise((res, rej) => loader.load(url, res, undefined, rej)); }
const villagerTemplates = [];
let mapRoot = null;
const camBlockers = [];   // 카메라가 뚫고 들어가면 안 되는 지도의 덩어리들 (건물, 차, 나무, 가구, 선반...)
const mapReady = load('/assets/factory_map.glb').then((g) => {
  mapRoot = g.scene; scene.add(g.scene); setupLamps(g.scene);
  g.scene.traverse((o) => { if (o.isMesh) { let n = o, lantern = false; while (n) { if (n.name === 'Lanterns') lantern = true; n = n.parent; } if (!lantern) camBlockers.push(o); } });
}).catch((e) => console.warn('지도를 못 읽었습니다', e));
// 여러 층 건물: layout.txt (서버와 같은 파일). 벽은 카메라가 벽 뒤로 넘어가지 않게, hide 는 내 층 위쪽을 숨기는 데 쓴다.
const layoutWalls = [];   // { x0, y0, x1, y1, half, zmin, zmax }
const layoutHides = [];   // { name, x0, y0, x1, y1, zlim }
const layoutPacks = [];   // 치료 상자 { x, y, z, kind, group, ready }
function buildPacks() {   // 바닥의 치료 상자: 하얀 상자에 초록 십자, 천천히 돌며 둥실거린다. 쓰이면 사라지고 바닥에 흐린 원만 남는다
  const white = new THREE.MeshStandardMaterial({ color: 0xf2f4f2, roughness: 0.5, emissive: 0x335533, emissiveIntensity: 0.5 });
  const green = new THREE.MeshStandardMaterial({ color: 0x35d06a, roughness: 0.4, emissive: 0x1d9a48, emissiveIntensity: 0.9 });
  const ringMat = new THREE.MeshBasicMaterial({ color: 0x35d06a, transparent: true, opacity: 0.28, side: THREE.DoubleSide, depthWrite: false });
  for (const k of layoutPacks) {
    const big = k.kind === 1, sz = big ? 0.7 : 0.45;
    const g = new THREE.Group();
    g.add(new THREE.Mesh(new THREE.BoxGeometry(sz, sz, sz), white));
    const bar = sz * 0.22, len = sz * 0.62, o = sz / 2 + 0.005;
    for (const [w, h] of [[len, bar], [bar, len]]) for (const sgn of [1, -1]) {
      const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, 0.02), green); m.position.z = sgn * o; g.add(m);
      const m2 = new THREE.Mesh(new THREE.BoxGeometry(0.02, h, w), green); m2.position.x = sgn * o; g.add(m2);
    }
    g.position.set(k.x, k.z + (big ? 0.85 : 0.65), -k.y);
    scene.add(g);
    const ring = new THREE.Mesh(new THREE.RingGeometry(big ? 0.55 : 0.4, big ? 0.72 : 0.52, 32), ringMat);
    ring.rotation.x = -Math.PI / 2; ring.position.set(k.x, k.z + 0.03, -k.y); scene.add(ring);
    k.group = g; k.ring = ring; k.ready = true; k.baseY = g.position.y;
  }
}
function updatePacks(t, zFoot) {
  for (const k of layoutPacks) {
    const near = k.z <= zFoot + 2.5;   // 내 층보다 위층에 있는 건 숨긴다 (바닥판 아래로 비쳐 보이지 않게)
    k.group.visible = k.ready && near;
    k.ring.visible = near;
    k.group.rotation.y = t * 1.2;
    k.group.position.y = k.baseY + Math.sin(t * 2 + k.x) * 0.06;
  }
}
const layoutReady = fetch('/assets/layout.txt').then((r) => (r.ok ? r.text() : '')).then((txt) => {
  for (const line of txt.split('\n')) {
    const t = line.trim().split(/\s+/), n = (i) => parseFloat(t[i]);
    if (t[0] === 'wall') layoutWalls.push({ x0: n(1), y0: n(2), x1: n(3), y1: n(4), half: n(5) / 2, zmin: n(6), zmax: n(7) });
    else if (t[0] === 'pack') layoutPacks.push({ x: n(1), y: n(2), z: n(3), kind: n(4) });
    else if (t[0] === 'hide') layoutHides.push({ name: t[1], x0: n(2), y0: n(3), x1: n(4), y1: n(5), zlim: n(6) });
  }
  buildPacks();
}).catch((e) => console.warn('층 정보를 못 읽었습니다', e));
function applyFloors(x, y, zb) {   // 건물 안에서는 내 층보다 위(바닥판, 지붕)를 숨긴다. 반환: 지붕 있는 곳(실내)에 있는가
  let indoor = false;
  for (const h of layoutHides) {
    const inside = x >= h.x0 && x <= h.x1 && y >= h.y0 && y <= h.y1;
    const node = mapRoot && mapRoot.getObjectByName(h.name);
    if (node) node.visible = !(inside && zb < h.zlim);
    if (inside && /Roof$/.test(h.name)) indoor = true;
  }
  return indoor;
}
function camBack(x, y, zb, dx, dy, want) {   // (x, y) 에서 (dx, dy) 방향으로 want m 뒤에 카메라를 두되, 벽(내 층에서 막는 것)을 만나면 그 앞에서 멈춘다
  const act = layoutWalls.filter((w) => zb >= w.zmin - 0.35 && zb < w.zmax - 0.35 && w.half <= 0.3 && w.zmax - w.zmin > 1.5);   // 난간과 가구, 선반처럼 낮거나 두꺼운 것은 카메라를 막지 않는다
  let s = 0.5;
  for (; s <= want; s += 0.15) {
    const px = x + dx * s, py = y + dy * s;
    let hit = false;
    for (const w of act) {
      const ex = w.x1 - w.x0, ey = w.y1 - w.y0, l2 = ex * ex + ey * ey;
      let t = l2 < 1e-9 ? 0 : ((px - w.x0) * ex + (py - w.y0) * ey) / l2;
      t = Math.max(0, Math.min(1, t));
      if (Math.hypot(px - (w.x0 + ex * t), py - (w.y0 + ey * t)) < w.half + 0.3) { hit = true; break; }
    }
    if (hit) return Math.max(0.5, s - 0.3);
  }
  return want;
}
// 사람 모델(human.glb: 뼈대가 있고 Idle/Walk/Run 동작이 들어 있다). 못 읽으면 예전 주민 모델로 대신한다.
let humanTpl = null;
const humanTpls = [];
// 사람 모델(human.glb: 군인, 뼈대와 Idle/Walk/Run 동작이 들어 있다). 모든 접속자와 주민이 이 모델이다.
const humanReady = load('/assets/human.glb').then((g) => {
  g.scene.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(g.scene);
  const clips = {};
  for (const c of g.animations) clips[c.name] = c;
  humanTpls.push({ scene: g.scene, flip: Math.PI, scale: HUMAN_H / Math.max(0.1, box.max.y - box.min.y), clips });   // 이 모델은 -Z 쪽을 본다
  humanTpl = g.scene;
}).catch((e) => console.warn('사람 모델을 못 읽었습니다', e));
function makeHuman(id, enemy) {
  const root = new THREE.Group();   // 몸 방향(yaw)은 이 그룹을 돌린다
  const T = humanTpls[(((id > 0 ? id : 7 - id) % humanTpls.length) + humanTpls.length) % humanTpls.length];   // 홀수/짝수 번호가 다른 모델
  const inner = cloneSkinned(T.scene);
  inner.scale.multiplyScalar(T.scale);
  inner.rotation.y = T.flip;
  root.add(inner);
  const hue = (((id > 0 ? id : 40 - id) * 0.173) % 1 + 1) % 1;   // 사람마다 옷 빛깔을 조금씩 다르게
  inner.traverse((o) => {
    if (!o.isMesh) return;
    o.frustumCulled = false;
    o.material = o.material.clone();
    if (enemy && o.material.color) o.material.color.setRGB(1.0, 0.38, 0.34);   // 적은 붉게
    else if (T.flip && o.material.color) o.material.color.setHSL(hue, 0.35, 0.75);   // 군인 모델일 때만 옷 빛깔을 바꾼다
  });
  const mixer = new THREE.AnimationMixer(inner);
  const acts = {};
  for (const n of ['Idle', 'Walk', 'Run']) if (T.clips[n]) acts[n] = mixer.clipAction(T.clips[n]);
  if (acts.Idle) { acts.Idle.play(); mixer.update(Math.random()); }
  root.updateMatrixWorld(true);
  const handBone = inner.getObjectByName('mixamorigRightHand');
  const armBone = inner.getObjectByName('mixamorigRightArm');
  const anchor = new THREE.Group();   // 무기를 쥐는 자리 (손뼈에 붙어 팔 동작을 따라간다)
  if (handBone) {
    handBone.add(anchor);
    const ws = new THREE.Vector3(); handBone.getWorldScale(ws);
    anchor.scale.setScalar(1 / ws.x);   // 뼈대가 센티미터 단위라 줄어든 만큼 되돌린다
    anchor.position.set(0, 8, 0);
  }
  return { handBone, root, inner, flip: T.flip, phi: 0, mixer, acts, cur: '', anchor, armBone };
}
const modelsReady = Promise.all([humanReady, ...[1, 2, 3, 4].map((n) => load('/assets/villager_' + n + '.glb').then((g) => { villagerTemplates[n - 1] = g.scene; }).catch(() => {}))]);

// ---- 가로등 불 + 낮/노을/밤 ----
// 가로등 전구(지도의 Lanterns 메쉬 꼭대기)마다 빛무리와 실제 조명을 단다. 낮에는 은은하게, 밤에는 환하게 켜진다.
const lamps = [];   // { x, y, z, glow }
const lampPool = [];   // 가까운 가로등으로 옮겨 다니는 조명
function glowTexture() {
  const c = document.createElement('canvas');
  c.width = c.height = 128;
  const g = c.getContext('2d');
  const grad = g.createRadialGradient(64, 64, 0, 64, 64, 64);
  grad.addColorStop(0, 'rgba(255,236,170,1)'); grad.addColorStop(0.25, 'rgba(255,214,120,0.55)'); grad.addColorStop(1, 'rgba(255,200,90,0)');
  g.fillStyle = grad; g.fillRect(0, 0, 128, 128);
  return new THREE.CanvasTexture(c);
}
function setupLamps(root) {
  const node = root.getObjectByName('Lanterns');
  if (!node) return;
  node.updateWorldMatrix(true, true);
  const clusters = [];   // 가로등 한 개 = 가까운 꼭짓점 무리 (xz 0.6 m 안)
  const v = new THREE.Vector3();
  node.traverse((o) => {
    if (!o.isMesh) return;
    const pos = o.geometry.getAttribute('position');
    for (let i = 0; i < pos.count; i++) {
      v.fromBufferAttribute(pos, i).applyMatrix4(o.matrixWorld);
      let c = clusters.find((k) => Math.hypot(k.x - v.x, k.z - v.z) < 0.6);
      if (!c) { c = { x: v.x, z: v.z, top: -1e9 }; clusters.push(c); }
      if (v.y > c.top) c.top = v.y;
    }
  });
  const tex = glowTexture();
  for (const c of clusters) {
    const y = c.top - 0.2;   // 전구 중심 (전구 반지름 0.22 m)
    const glow = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending }));
    glow.position.set(c.x, y, c.z);
    glow.scale.set(1.9, 1.9, 1);
    const bulb = new THREE.Mesh(new THREE.SphereGeometry(0.23, 12, 10), new THREE.MeshBasicMaterial({ color: 0xffe9a8 }));   // 조명과 상관없이 늘 밝은 전구
    bulb.position.set(c.x, y, c.z);
    scene.add(bulb);
    scene.add(glow);
    lamps.push({ x: c.x, y, z: c.z, glow });
  }
  // 실제 조명은 내 가까이의 가로등 3개만 켠다 (조명이 많으면 모든 화면 픽셀이 느려진다)
  for (let i = 0; i < 3; i++) { const l = new THREE.PointLight(0xffd27a, 1, 11, 1.6); l.position.set(0, -100, 0); scene.add(l); lampPool.push(l); }
  applyTime();
}
const TIMES = [
  { name: '낮',   sky: 0xbfe6ff, hemi: [0xffffff, 0x88a070, 1.0], sun: [0xfff2d8, 1.6], sunPos: [30, 60, 20], lamp: 0.5, glow: 0.45 },
  { name: '노을', sky: 0xf2a98f, hemi: [0xffd6c0, 0x7b6a9a, 0.8], sun: [0xff9a6a, 1.0], sunPos: [60, 20, 10], lamp: 1.4, glow: 0.85 },
  { name: '밤',   sky: 0x0d1330, hemi: [0x8fa0d8, 0x2a2f4a, 0.45], sun: [0x8fa6ff, 0.25], sunPos: [-30, 50, 20], lamp: 2.4, glow: 1.0 },
];
let timeIdx = 0;
function applyTime() {
  const t = TIMES[timeIdx];
  scene.background.set(t.sky); scene.fog.color.set(t.sky);
  hemi.color.set(t.hemi[0]); hemi.groundColor.set(t.hemi[1]); hemi.intensity = t.hemi[2];
  sun.color.set(t.sun[0]); sun.intensity = t.sun[1]; sun.position.set(...t.sunPos);
  for (const l of lamps) l.glow.material.opacity = t.glow;
  for (const l of lampPool) l.intensity = t.lamp;
  document.body.style.background = '#' + t.sky.toString(16).padStart(6, '0');
}
let lampTick = 0;
function updateLampLights(px, pz) {
  if (++lampTick % 15) return;
  const near = lamps.map((l) => ({ l, d: Math.hypot(l.x - px, l.z - pz) })).sort((a, b) => a.d - b.d);
  lampPool.forEach((p, i) => { if (near[i]) p.position.set(near[i].l.x, near[i].l.y, near[i].l.z); });
}
function nextTime() { timeIdx = (timeIdx + 1) % TIMES.length; applyTime(); }

// ---- 접속자 ----
const players = new Map();   // id -> { group, model, label, tx, ty, tz, x, y, z, yaw, name }
let myId = 0, third = true, myZoneInit = false, lastZone = -1;
let lastState = null;

function makeLabel(text) {
  const c = document.createElement('canvas');
  c.width = 256; c.height = 64;
  const g = c.getContext('2d');
  g.font = 'bold 30px system-ui, "Noto Sans KR", sans-serif';
  const w = Math.min(244, g.measureText(text).width + 28);
  g.fillStyle = 'rgba(20,24,32,0.72)';
  g.beginPath(); g.roundRect((256 - w) / 2, 8, w, 48, 20); g.fill();
  g.fillStyle = '#fff'; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText(text, 128, 33, 232);
  const tex = new THREE.CanvasTexture(c);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
  s.scale.set(1.1, 0.275, 1);
  s.renderOrder = 10;
  return s;
}
// 말풍선: 글을 줄바꿈해서 그린 스프라이트 (캐릭터 이름표 위)
function makeBubble(text) {
  const c = document.createElement('canvas');
  c.width = 512; c.height = 192;
  const g = c.getContext('2d');
  g.font = 'bold 34px system-ui, "Noto Sans KR", sans-serif';
  const lines = [];
  let cur = '';
  for (const ch of Array.from(text)) {
    if (g.measureText(cur + ch).width > 420) { lines.push(cur); cur = ch; } else cur += ch;
  }
  if (cur) lines.push(cur);
  const shown = lines.slice(0, 3);
  const w = Math.min(480, Math.max(...shown.map((l) => g.measureText(l).width)) + 44);
  const h = shown.length * 44 + 28;
  const x = (512 - w) / 2, y = 168 - h;   // 아래쪽을 기준으로 쌓는다 (꼬리가 이름표 쪽)
  g.fillStyle = '#fff'; g.strokeStyle = '#7a63ff'; g.lineWidth = 5;
  g.beginPath(); g.roundRect(x, y, w, h, 24); g.fill(); g.stroke();
  g.beginPath(); g.moveTo(236, y + h); g.lineTo(256, y + h + 20); g.lineTo(276, y + h); g.closePath(); g.fillStyle = '#fff'; g.fill();
  g.fillStyle = '#2b2b3a'; g.textAlign = 'center'; g.textBaseline = 'middle';
  shown.forEach((l, i) => g.fillText(l, 256, y + 14 + 22 + i * 44));
  const tex = new THREE.CanvasTexture(c);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
  s.scale.set(2.0, 0.75, 1);
  s.center.set(0.5, 0.0);
  s.renderOrder = 11;
  return s;
}
function addLog(name, text) {
  const d = document.createElement('div');
  d.textContent = name + ': ' + text;
  const log = $('log');
  log.appendChild(d);
  while (log.children.length > 6) log.removeChild(log.firstChild);
  setTimeout(() => d.remove(), 15000);
}
// ---- 무기: 0 검, 1 창, 2 도끼 (손에 든 모양. 휘두르면 앞으로 내려친다/찌른다) ----
const WEAPON_NAMES = ['검', '창', '도끼', '유탄 발사기', '테이저건'];
function makeWeapon(w) {
  const g = new THREE.Group();
  const wood = new THREE.MeshLambertMaterial({ color: 0x8a5a3c }), steel = new THREE.MeshLambertMaterial({ color: 0xd5dbe3 }), gold = new THREE.MeshLambertMaterial({ color: 0xe0b440 });
  const add = (geo, mat, x, y, z) => { const m = new THREE.Mesh(geo, mat); m.position.set(x, y, z); g.add(m); return m; };
  if (w === 0) {          // 검: 손잡이, 날밑, 칼날 (위로 세워 든다)
    add(new THREE.BoxGeometry(0.05, 0.2, 0.05), wood, 0, 0, 0);
    add(new THREE.BoxGeometry(0.22, 0.04, 0.07), gold, 0, 0.12, 0);
    add(new THREE.BoxGeometry(0.07, 0.75, 0.02), steel, 0, 0.52, 0);
  } else if (w === 1) {   // 창: 긴 자루와 뾰족한 끝 (앞으로 겨눈다)
    const shaft = add(new THREE.CylinderGeometry(0.025, 0.025, 1.9, 6), wood, 0, 0, 0.3); shaft.rotation.x = Math.PI / 2;
    const tip = add(new THREE.ConeGeometry(0.07, 0.3, 6), steel, 0, 0, 1.4); tip.rotation.x = Math.PI / 2;
  } else if (w === 3) {   // 유탄 발사기: 굵은 총신, 탄창, 개머리판, 손잡이 (앞이 +Z)
    const dark = new THREE.MeshLambertMaterial({ color: 0x2b2f36 }), metal = new THREE.MeshLambertMaterial({ color: 0x59606b }), olive = new THREE.MeshLambertMaterial({ color: 0x5a6b3a });
    const tube = add(new THREE.CylinderGeometry(0.06, 0.06, 0.6, 10), olive, 0, 0.03, 0.45); tube.rotation.x = Math.PI / 2;
    const muzzle = add(new THREE.CylinderGeometry(0.075, 0.075, 0.06, 10), dark, 0, 0.03, 0.78); muzzle.rotation.x = Math.PI / 2;
    add(new THREE.BoxGeometry(0.09, 0.12, 0.3), dark, 0, 0.0, 0.05);
    add(new THREE.BoxGeometry(0.06, 0.12, 0.26), wood, 0, -0.01, -0.22);
    add(new THREE.BoxGeometry(0.045, 0.14, 0.06), dark, 0, -0.1, 0.05);
    add(new THREE.BoxGeometry(0.03, 0.05, 0.1), metal, 0, 0.11, 0.2);
  } else if (w === 4) {   // 테이저건: 권총 모양 몸통과 앞의 전극 두 개
    const dark = new THREE.MeshLambertMaterial({ color: 0x23272e }), yel = new THREE.MeshLambertMaterial({ color: 0xf2c230 }), metal = new THREE.MeshLambertMaterial({ color: 0x8b93a1 });
    add(new THREE.BoxGeometry(0.06, 0.1, 0.3), yel, 0, 0.03, 0.12);
    add(new THREE.BoxGeometry(0.055, 0.16, 0.07), dark, 0, -0.08, 0.0);
    add(new THREE.BoxGeometry(0.015, 0.015, 0.1), metal, -0.02, 0.03, 0.32);
    add(new THREE.BoxGeometry(0.015, 0.015, 0.1), metal, 0.02, 0.03, 0.32);
  } else {                // 도끼: 자루와 넓은 날 (위로 세워 든다)
    add(new THREE.CylinderGeometry(0.03, 0.03, 0.9, 6), wood, 0, 0.25, 0);
    add(new THREE.BoxGeometry(0.04, 0.28, 0.32), steel, 0, 0.62, 0.14);
    add(new THREE.BoxGeometry(0.06, 0.32, 0.06), steel, 0, 0.62, 0);
  }
  return g;
}
function setWeapon(e, w) {   // 손(hand)에 든 무기를 바꾼다
  if (e.weaponId === w) return;
  const first = e.weaponId === -1;
  e.weaponId = w;
  if (e.human && !first) e.swap = 0.4;   // 무기를 바꾸는 동작
  if (e.weaponMesh) e.weaponMesh.removeFromParent();
  e.weaponMesh = makeWeapon(w);
  (e.human && w > 0 ? e.group : e.hand).add(e.weaponMesh);   // 사람 모델의 창/도끼는 두 손이 따라오도록 몸 밖(그룹)에서 자세를 정한다
  e.rigS = null;
  e.weaponMesh.position.set(0, 0, 0);   // 손(주먹) 자리가 무기를 쥐는 곳 (창은 이 안에서 미끄러진다)
}
const SWING = 0.32, SWINGS = [0.4, 0.5, 0.62, 0.3, 0.2];   // SWING: 서버 기준, SWINGS: 화면에서 무기별로 휘두르는 시간 (검, 창, 도끼)
function drawHp(e, hp) {   // 머리 위 체력 바
  if (e.hp === hp) return;
  e.hp = hp;
  const g = e.hpCanvas.getContext('2d');
  g.clearRect(0, 0, 128, 16);
  g.fillStyle = 'rgba(30,30,40,.75)'; g.fillRect(0, 0, 128, 16);
  g.fillStyle = hp > 50 ? '#5fd068' : (hp > 25 ? '#f2c14e' : '#ee5a5a');
  g.fillRect(2, 2, Math.max(0, 124 * hp / 100), 12);
  e.hpTex.needsUpdate = true;
}
// 주민 모델은 한 덩어리라 팔을 따로 움직일 수 없다. 오른팔(삼각형 76~147: 소매 76~93, 손 94~147) 만 빼고, 그 자리에 무기를 쥔 팔을 따로 그린다.
const ARM_TRIS = [76, 147], armlessCache = new Map();
function armlessCopy(tpl) {
  const model = tpl.clone(true);
  model.traverse((o) => {
    if (!o.isMesh || o.geometry.index || o.geometry.getAttribute('position').count !== 544 * 3) return;   // 예상한 모양(544 삼각형)일 때만
    let g = armlessCache.get(o.geometry);
    if (!g) {
      g = new THREE.BufferGeometry();
      for (const name of ['position', 'normal', 'color']) {
        const a = o.geometry.getAttribute(name);
        if (!a) continue;
        const n = a.itemSize, out = [];
        for (let t = 0; t < 544; t++) if (t < ARM_TRIS[0] || t > ARM_TRIS[1]) for (let i = 0; i < 9 * n / 3; i++) out.push(a.array[t * 3 * n + i]);
        g.setAttribute(name, new THREE.BufferAttribute(new Float32Array(out), n));
      }
      armlessCache.set(o.geometry, g);
    }
    o.geometry = g;
  });
  return model;
}
function makePlayer(p) {
  const group = new THREE.Group();
  const tpl = villagerTemplates[(p.id > 0 ? p.id - 1 : -p.id - 1) % 4];   // NPC 는 id 가 음수 (-k = k 번째 주민)
  const fighter = p.hp !== undefined;   // 접속자는 무기를 쥘 오른팔을 따로 그리므로 모델의 원래 오른팔은 뺀다 (NPC 는 그대로)
  let model, human = null;
  if (humanTpl) { human = makeHuman(p.id, !!p.E); model = human.root; }
  else if (tpl) model = fighter ? armlessCopy(tpl) : tpl.clone(true);
  else { model = new THREE.Mesh(new THREE.CapsuleGeometry(0.25, 0.6, 4, 8), new THREE.MeshLambertMaterial({ color: 0xe8a0a0 })); model.position.y = 0.55; }
  group.add(model);
  const label = makeLabel(p.n);
  label.position.y = NAME_HEIGHT;
  group.add(label);
  let hpSprite = null, hpCanvas = null, hpTex = null;
  if (p.hp !== undefined) {
    hpCanvas = document.createElement('canvas'); hpCanvas.width = 128; hpCanvas.height = 16;
    hpTex = new THREE.CanvasTexture(hpCanvas);
    hpSprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: hpTex, transparent: true, depthTest: false }));
    hpSprite.scale.set(0.64, 0.08, 1); hpSprite.position.y = NAME_HEIGHT - 0.2; hpSprite.renderOrder = 998;
    group.add(hpSprite);
  }
  const shadow = new THREE.Mesh(new THREE.CircleGeometry(0.28, 14), new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.28, depthWrite: false }));   // 발밑 그림자: 점프하면 땅에 남아 높이가 보인다
  shadow.rotation.x = -Math.PI / 2; shadow.renderOrder = 1;
  scene.add(shadow);
  const hand = human ? human.anchor : new THREE.Group();   // 오른손 자리 (사람 모델은 손뼈, 아니면 몸 방향을 따라 도는 그룹)
  hand.position.set(-0.3, 0.45, 0.12);
  if (human) hand.position.set(0, 8, 0); else group.add(hand);
  const sleeve = new THREE.Mesh(new THREE.CylinderGeometry(0.062, 0.055, 1, 8), new THREE.MeshLambertMaterial({ color: 0xb5473f }));   // 어깨에서 손까지 이어지는 팔
  const fist = new THREE.Mesh(new THREE.SphereGeometry(0.07, 8, 6), new THREE.MeshLambertMaterial({ color: 0xf0c9a0 }));
  hand.add(fist);   // 무기를 쥔 손은 hand 에 붙어 같이 움직인다
  const shoulder = new THREE.Mesh(new THREE.SphereGeometry(0.075, 8, 6), sleeve.material);   // 어깨 관절: 몸과 팔 사이가 벌어져 보이지 않게
  if (!human) { group.add(sleeve); group.add(shoulder); }
  scene.add(group);
  const e = { human, spd: 0, shadow, jh: 0, hand, sleeve, shoulder, weaponId: -1, weaponMesh: null, swing: 0, lastAk: p.ak || 0, hpSprite, hpCanvas, hpTex, hp: -1, group, model, label, bubble: null, bubbleText: '', lastSid: p.sid || 0, x: p.x, y: p.y, z: p.z, tx: p.x, ty: p.y, tz: p.z, yaw: p.yaw, tyaw: p.yaw, name: p.n };
  players.set(p.id, e);
  return e;
}
const tracers = [];
const tracerMat = new THREE.LineBasicMaterial({ color: 0x7fd4ff, transparent: true });
function addTracer(e, tx, ty) {   // 총구에서 총알이 닿은 자리까지 노란 선이 잠깐 보인다
  const y = e.z + 1.25, fx = Math.sin(e.yaw), fz = Math.cos(e.yaw);
  const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(e.x + fx * 0.9, y, -e.y + fz * 0.9), new THREE.Vector3(tx, y, -ty)]);
  const m = tracerMat.clone();
  const line = new THREE.Line(geo, m);
  scene.add(line);
  tracers.push({ line, life: 0.14 });
}
function updateTracers(dt) {
  for (let i = tracers.length - 1; i >= 0; i--) {
    const t = tracers[i];
    t.life -= dt;
    t.line.material.opacity = Math.max(0, t.life / 0.14);
    if (t.life <= 0) { scene.remove(t.line); t.line.geometry.dispose(); tracers.splice(i, 1); }
  }
}
function showToast(text) {
  const d = document.createElement('div');
  d.textContent = text;
  d.style.cssText = 'position:fixed;left:50%;top:18%;transform:translateX(-50%);background:rgba(20,30,40,.85);color:#ffe28a;padding:10px 18px;border-radius:10px;font:600 20px sans-serif;z-index:6;pointer-events:none;transition:opacity .8s';
  document.body.appendChild(d);
  setTimeout(() => { d.style.opacity = 0; }, 2600);
  setTimeout(() => d.remove(), 3500);
}
// ---- 유탄과 연막/기절, 테이저 ----
let aim = null;                       // 내가 유탄 발사기를 들었을 때 떨어질 자리 [x, y, z] (엔진 좌표)
const fx = { shots: [], at: 0, zones: new Map() };
const shotMeshes = [];
const arcMat = new THREE.LineBasicMaterial({ color: 0xffd34a, transparent: true, opacity: 0.9 });
const arcLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints(Array.from({ length: 24 }, () => new THREE.Vector3())), arcMat);
arcLine.frustumCulled = false; arcLine.visible = false; scene.add(arcLine);
const ringOut = new THREE.Mesh(new THREE.RingGeometry(4.4, 4.5, 48), new THREE.MeshBasicMaterial({ color: 0xbfc5cf, transparent: true, opacity: 0.55, side: THREE.DoubleSide, depthWrite: false }));
[ringOut].forEach((r) => { r.rotation.x = -Math.PI / 2; r.visible = false; scene.add(r); });
const SMOKE_SEEDS = Array.from({ length: 16 }, (_, i) => { const a = i * 2.399, r = Math.sqrt((i + 0.5) / 16); return [Math.cos(a) * r, Math.sin(a) * r, (i % 4) * 0.35]; });
function arcPoint(h, u) {   // 유탄이 그리는 곡선 (손 높이에서 던져 올렸다가 땅에 떨어진다)
  return [h.x0 + (h.x1 - h.x0) * u, h.z + 1.3 - 1.3 * u + 3.2 * 4 * u * (1 - u), h.y0 + (h.y1 - h.y0) * u];
}
function setFx(s) {
  fx.at = performance.now() / 1000;
  fx.shots = (s.g || []).map((a) => ({ x0: a[0], y0: a[1], x1: a[2], y1: a[3], z: a[4], t: a[5], T: a[6], kind: a[7] }));
  const seen = new Set();
  (s.z || []).forEach((a) => {
    const key = a[0].toFixed(1) + ',' + a[1].toFixed(1) + ',' + a[4];
    seen.add(key);
    let g = fx.zones.get(key);
    if (!g) {
      const grp = new THREE.Group();
      grp.position.set(a[0], a[2], -a[1]);
      const puffs = [];
      if (a[4] === 1) {   // 연막: 회색 연기 덩어리
        SMOKE_SEEDS.forEach((sd) => {
          const m = new THREE.Mesh(new THREE.SphereGeometry(1, 10, 8), new THREE.MeshBasicMaterial({ color: 0xc9ccd2, transparent: true, opacity: 0.5, depthWrite: false }));
          m.position.set(sd[0] * a[3] * 0.75, 1.0 + sd[2], sd[1] * a[3] * 0.75);
          m.userData = { base: 1.4 + sd[2] * 0.8, off: sd[0] * 5 };
          grp.add(m); puffs.push(m);
        });
      } else {   // 기절탄: 번쩍이는 구와 퍼지는 고리
        const m = new THREE.Mesh(new THREE.SphereGeometry(1, 16, 12), new THREE.MeshBasicMaterial({ color: 0xfff1a0, transparent: true, opacity: 0.8, depthWrite: false }));
        m.position.y = 1.0; grp.add(m); puffs.push(m);
        const rg = new THREE.Mesh(new THREE.RingGeometry(0.9, 1, 40), new THREE.MeshBasicMaterial({ color: 0xffd34a, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthWrite: false }));
        rg.rotation.x = -Math.PI / 2; rg.position.y = 0.08; grp.add(rg); puffs.push(rg);
      }
      scene.add(grp);
      g = { grp, puffs, kind: a[4], r: a[3], age: 0, left: a[5] };
      fx.zones.set(key, g);
    }
    g.left = a[5];
  });
  fx.zones.forEach((g, key) => { if (!seen.has(key)) { scene.remove(g.grp); fx.zones.delete(key); } });
}
function updateFx(dt, me) {
  const now = performance.now() / 1000, dl = now - fx.at;
  while (shotMeshes.length < fx.shots.length) {
    const m = new THREE.Mesh(new THREE.SphereGeometry(0.16, 10, 8), new THREE.MeshBasicMaterial({ color: 0xffffff }));
    scene.add(m); shotMeshes.push(m);
  }
  shotMeshes.forEach((m, i) => {
    const h = fx.shots[i];
    m.visible = !!h;
    if (!h) return;
    const u = Math.min(1, (h.t + dl) / h.T), q = arcPoint(h, u);
    m.position.set(q[0], q[1], -q[2]);
    m.material.color.setHex(h.kind === 1 ? 0x9aa0aa : 0xffd34a);
    m.rotation.y += dt * 8;
  });
  fx.zones.forEach((g) => {
    g.age += dt;
    const grow = Math.min(1, g.age / 0.35);
    if (g.kind === 1) {
      const fade = Math.min(1, g.left / 1.5);
      g.puffs.forEach((m, i) => {
        const r = (1.9 + m.userData.base) * (g.r / 4.5) * grow * (1 + 0.06 * Math.sin(now * 1.5 + m.userData.off));
        m.scale.setScalar(r);
        m.material.opacity = 0.5 * fade;
      });
    } else {
      const k = Math.min(1, g.age / 0.7);
      g.puffs[0].scale.setScalar(0.3 + g.r * 0.5 * k); g.puffs[0].material.opacity = 0.8 * (1 - k);
      g.puffs[1].scale.setScalar(Math.max(0.1, g.r * k)); g.puffs[1].material.opacity = 0.9 * (1 - k);
    }
  });
  // 겨눈 자리: 곡선과 연막 범위 고리
  const show = !!aim && me;
  arcLine.visible = ringOut.visible = show;
  if (show) {
    const h = { x0: me.x, y0: me.y, x1: aim[0], y1: aim[1], z: aim[2] };
    const pos = arcLine.geometry.attributes.position;
    for (let i = 0; i < 24; i++) { const q = arcPoint(h, i / 23); pos.setXYZ(i, q[0], q[1], -q[2]); }
    pos.needsUpdate = true;
    ringOut.position.set(aim[0], aim[2] + 0.06, -aim[1]);
  }
  // 기절한 사람 머리 위에서 도는 노란 고리
  players.forEach((e) => {
    if (e.stunned && !e.dead) {
      if (!e.stunRing) { e.stunRing = new THREE.Mesh(new THREE.TorusGeometry(0.28, 0.035, 8, 20), new THREE.MeshBasicMaterial({ color: 0xffd34a })); e.stunRing.rotation.x = Math.PI / 2; e.group.add(e.stunRing); }
      e.stunRing.visible = true; e.stunRing.position.y = 2.0 + 0.04 * Math.sin(now * 8); e.stunRing.rotation.z += dt * 7;
    } else if (e.stunRing) e.stunRing.visible = false;
  });
}
let smokeEl = null, stunEl = null;
function setSmoke(on) {   // 연막 안: 화면이 뿌옇고 흐려진다
  if (!smokeEl) {
    smokeEl = document.createElement('div');
    smokeEl.style.cssText = 'position:fixed;inset:0;z-index:4;pointer-events:none;opacity:0;transition:opacity .5s;background:rgba(205,208,214,.62);backdrop-filter:blur(7px);-webkit-backdrop-filter:blur(7px)';
    document.body.appendChild(smokeEl);
  }
  smokeEl.style.opacity = on ? 1 : 0;
}
function setStunHud(on) {
  if (!stunEl) {
    stunEl = document.createElement('div');
    stunEl.textContent = '기절! 움직일 수 없습니다';
    stunEl.style.cssText = 'position:fixed;inset:0;z-index:5;pointer-events:none;display:none;align-items:flex-start;justify-content:center;padding-top:22%;font:700 30px sans-serif;color:#ffe28a;text-shadow:0 2px 8px #000;background:radial-gradient(transparent 45%,rgba(255,220,80,.35))';
    document.body.appendChild(stunEl);
  }
  stunEl.style.display = on ? 'flex' : 'none';
}
function healFlash(n) {   // 체력이 올랐을 때: 화면이 초록으로 번쩍이고 +체력이 뜬다
  const f = $('flash');
  f.style.background = 'radial-gradient(transparent 40%, rgba(40,200,100,.5))'; f.style.opacity = 1;
  setTimeout(() => { f.style.opacity = 0; setTimeout(() => { f.style.background = ''; }, 200); }, 260);
  const d = document.createElement('div');
  d.textContent = '+' + n + ' 치료';
  d.style.cssText = 'position:fixed;left:50%;bottom:32%;transform:translateX(-50%);color:#7dffa8;font:700 26px sans-serif;text-shadow:0 2px 6px #000;z-index:6;pointer-events:none;transition:all .9s;opacity:1';
  document.body.appendChild(d);
  requestAnimationFrame(() => { d.style.bottom = '38%'; d.style.opacity = 0; });
  setTimeout(() => d.remove(), 1000);
}
let deadEl = null;
function showDead(left) {   // 내가 쓰러져 있는 동안 화면 가운데에 남은 시간을 보여 준다 (left < 0 이면 없앤다)
  if (left < 0) { if (deadEl) deadEl.style.display = 'none'; return; }
  if (!deadEl) {
    deadEl = document.createElement('div');
    deadEl.style.cssText = 'position:fixed;inset:0;display:flex;align-items:center;justify-content:center;flex-direction:column;background:rgba(80,0,0,.35);color:#fff;font:700 34px sans-serif;text-shadow:0 2px 8px #000;z-index:5;pointer-events:none';
    document.body.appendChild(deadEl);
  }
  deadEl.style.display = 'flex';
  deadEl.innerHTML = '쓰러졌습니다<div style="font-size:22px;margin-top:8px;font-weight:500">' + Math.max(1, Math.ceil(left)) + '초 뒤 다른 곳에서 다시 일어납니다</div>';
}
function onState(s) {
  setFx(s);
  lastState = s;
  if (typeof s.k === 'string') for (let i = 0; i < layoutPacks.length; i++) layoutPacks[i].ready = s.k[i] !== '0';   // 상자가 놓여 있는지
  const seen = new Set();
  for (const p of s.p) {
    seen.add(p.id);
    const e = players.get(p.id) || makePlayer(p);
    if (Math.hypot(p.x - e.x, p.y - e.y) > 15) { e.x = p.x; e.y = p.y; e.z = p.z; e.yaw = p.yaw; }   // 건물 안팎으로 옮겨졌다: 미끄러지지 않고 바로
    e.tx = p.x; e.ty = p.y; e.tz = p.z; e.tyaw = p.yaw;
    e.zone = zoneAt(p.x, p.y);
    e.jh = p.jh || 0;   // 땅에서 떠 있는 높이 (점프)
    const wasDead = !!e.dead;
    e.dead = p.d !== undefined;   // 쓰러져 있다 (p.d: 다시 나타나기까지 0.1 초 단위)
    if (wasDead && !e.dead) { e.x = p.x; e.y = p.y; e.z = p.z; camZ = null; }   // 다시 나타날 때는 미끄러지지 않고 바로
    if (p.id === myId) showDead(e.dead ? p.d / 10 : -1);
    if (e.hpSprite && p.w !== undefined) {
      setWeapon(e, p.w);
      if (p.ak !== e.lastAk && p.w === 4 && !p.mk && p.tx !== undefined) addTracer(e, p.tx, p.ty);   // 테이저건: 전기침이 닿은 자리까지 파란 선
      if (p.id === myId && p.rg && !e.rg) { if (e.rg === false) showToast('유탄 발사기(4번)와 테이저건(5번)을 얻었습니다!'); }
      if (p.id === myId) e.rg = !!p.rg;
      if (p.ak !== e.lastAk) { e.lastAk = p.ak; e.swingLen = e.swing = (p.mk ? SWINGS[0] : SWINGS[e.weaponId]) || SWING; e.slashDir = -(e.slashDir || -1); }   // 검은 번갈아 가로로 벤다: 1타 오른쪽→왼쪽, 2타 왼쪽→오른쪽
      if (p.id === myId) { setSmoke(!!p.sm); setStunHud(!!p.st); aim = p.w === 3 && !e.dead && p.tx !== undefined ? [p.tx, p.ty, p.z - (p.jh || 0)] : null; }
      e.stunned = !!p.st;
      if (p.id === myId) $('wpn').textContent = IS_TOUCH ? '무기: ' + WEAPON_NAMES[p.w] + (p.gr > 0 ? '  · 유탄 ' + p.gr + '발' : '') : '무기: ' + WEAPON_NAMES[p.w] + '  (1 검 · 2 창 · 3 도끼' + (p.gr > 0 ? ' · 4 유탄 ' + p.gr + '발' : '') + (p.rg ? ' · 5 테이저' : '') + ')' + (p.w >= 3 ? '  · V/우클릭 평타' : '');
    }
    if (e.hpSprite && p.hp !== undefined) {
      drawHp(e, p.hp);
      if (p.id === myId) {   // 내 체력: 화면 아래 바, 맞으면 붉게 번쩍
        $('hpfill').style.width = p.hp + '%'; $('hptext').textContent = 'HP ' + p.hp;
        if (e.lastHp !== undefined && p.hp < e.lastHp) { $('flash').style.opacity = 1; setTimeout(() => { $('flash').style.opacity = 0; }, 160); }
        if (e.lastHp !== undefined && e.lastHp > 0 && p.hp > e.lastHp) healFlash(p.hp - e.lastHp);   // 치료 상자를 먹었다
        e.lastHp = p.hp;
      }
    }
    if (p.s) {
      if (p.s !== e.bubbleText) {   // 새 말이면 풍선을 다시 그린다
        if (e.bubble) { e.group.remove(e.bubble); e.bubble.material.map.dispose(); e.bubble.material.dispose(); }
        e.bubble = makeBubble(p.s);
        e.bubble.position.y = NAME_HEIGHT + 0.2;
        e.group.add(e.bubble);
        e.bubbleText = p.s;
      }
      if (p.sid !== e.lastSid) { addLog(p.n, p.s); e.lastSid = p.sid; }
    } else if (e.bubble) {
      e.group.remove(e.bubble); e.bubble.material.map.dispose(); e.bubble.material.dispose();
      e.bubble = null; e.bubbleText = '';
    }
  }
  for (const [id, e] of players) if (!seen.has(id)) { scene.remove(e.group); scene.remove(e.shadow); players.delete(id); }
  const me = players.get(myId);
  if (me && me.zone !== myZone) {   // 건물에 들어가거나 나왔다: 방을 보이게 하고 바라보는 방향을 맞춘다
    const entering = me.zone >= 0;
    setZone(me.zone);
    if (myZoneInit) { yaw = entering ? Math.PI : (rooms.find((r, i) => i === lastZone) || { outYaw: yaw }).outYaw; pitch = 0; sendInput(true); }
    lastZone = me.zone;
  }
  myZoneInit = true;
  const dp = doorPrompt(me);
  $('prompt').hidden = !dp;
  if (dp) $('prompt').textContent = dp;
  $('hud').textContent = (me ? me.name : '') + ' · 접속 ' + s.p.filter((q) => !q.E).length + '명' + (IS_TOUCH ? '' : ' | WASD 이동 · Shift 달리기 · 마우스 시점 · B 문 앞에서 들어가기/나가기 · Space 점프 · F/클릭 공격 · 1·2·3 무기 · 4 유탄 · 5 테이저(적을 잡으면) · N 낮/노을/밤 · Enter 채팅 · Esc 마우스 풀기');
}


// ---- 건물 내부 ----
// 방은 지도 밖(x=200~)에 따로 놓여 있다. portals.txt (서버와 같은 파일)로 그리고, 문 앞에서 B 를 누르면 서버가 방 안으로 옮겨 준다.
const rooms = [];   // { name, kind, outX, outY, outYaw, cx, cy, hw, hd, ceil, floorZ, group }
const roomLight = new THREE.PointLight(0xffe2b0, 2.6, 18, 1.2);   // 지금 내가 들어 있는 방으로 옮겨 다닌다 (조명 개수는 늘 같게)
roomLight.position.set(0, -100, 0);
scene.add(roomLight);
function hexColor(s) { return new THREE.Color(parseInt(s, 16)); }
function buildRooms(text) {
  const furn = [];
  for (const raw of text.split('\n')) {
    const t = raw.trim().split(/\s+/);
    if (t[0] === 'room' && t.length >= 14) {
      const n = (i) => parseFloat(t[i]);
      rooms.push({ name: t[1], kind: t[2], outX: n(3), outY: n(4), outYaw: n(5), cx: n(6), cy: n(7), hw: n(8), hd: n(9), ceil: n(10), floorZ: n(11), wall: t[12], floor: t[13], group: null });
    } else if (t[0] === 'furn' && t.length >= 10) furn.push(t);
  }
  for (const r of rooms) {
    const g = new THREE.Group();
    g.position.set(r.cx, 0, -r.cy);   // 방 중심 (엔진 x, y -> three x, -y)
    const shell = new THREE.Mesh(new THREE.BoxGeometry(r.hw * 2, r.ceil, r.hd * 2), new THREE.MeshLambertMaterial({ color: hexColor(r.wall), side: THREE.BackSide }));
    shell.position.y = r.floorZ + r.ceil / 2;
    g.add(shell);
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(r.hw * 2, r.hd * 2), new THREE.MeshLambertMaterial({ color: hexColor(r.floor) }));
    floor.rotation.x = -Math.PI / 2; floor.position.y = r.floorZ + 0.005;
    g.add(floor);
    // 문: 남쪽 벽(엔진 y 가 작은 쪽 = three +z)
    const door = new THREE.Mesh(new THREE.BoxGeometry(1.2, 2.1, 0.08), new THREE.MeshLambertMaterial({ color: 0x7a4f35 }));
    door.position.set(0, r.floorZ + 1.05, r.hd - 0.05);
    g.add(door);
    const frame = new THREE.Mesh(new THREE.BoxGeometry(1.4, 2.25, 0.05), new THREE.MeshLambertMaterial({ color: 0xe9dcc3 }));
    frame.position.set(0, r.floorZ + 1.125, r.hd - 0.03);
    g.add(frame);
    const knob = new THREE.Mesh(new THREE.SphereGeometry(0.06, 8, 6), new THREE.MeshBasicMaterial({ color: 0xffd35c }));
    knob.position.set(0.42, r.floorZ + 1.0, r.hd - 0.12);
    g.add(knob);
    // 벽 장식: 천장 쪽 굵은 띠(몰딩)와 바닥 걸레받이로 방이 덜 밋밋하게
    for (const [y, hgt, col] of [[r.floorZ + 0.07, 0.14, 0x9a7a58], [r.floorZ + r.ceil - 0.07, 0.12, 0xffffff]]) {
      const band = new THREE.Mesh(new THREE.BoxGeometry(r.hw * 2 - 0.02, hgt, r.hd * 2 - 0.02), (col === 0xffffff ? new THREE.MeshBasicMaterial({ color: 0xfff6e6, side: THREE.BackSide }) : new THREE.MeshLambertMaterial({ color: col, side: THREE.BackSide })));   // 천장은 시간대와 상관없이 밝은 크림색
      band.position.y = y; g.add(band);
    }
    g.visible = false;
    scene.add(g);
    r.group = g;
  }
  for (const t of furn) {
    const r = rooms.find((q) => q.name === t[1]);
    if (!r) continue;
    const [x, y, w, d, h] = [2, 3, 4, 5, 6].map((i) => parseFloat(t[i]));
    const glow = t[9] === '1';
    const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), glow ? new THREE.MeshBasicMaterial({ color: hexColor(t[7]) }) : new THREE.MeshLambertMaterial({ color: hexColor(t[7]) }));
    m.position.set(x - r.cx, r.floorZ + h / 2, -(y - r.cy));
    r.group.add(m);
  }
}
const roomsReady = fetch('/assets/portals.txt').then((r) => (r.ok ? r.text() : '')).then(buildRooms).catch((e) => console.warn('건물 내부를 못 읽었습니다', e));
function zoneAt(x, y) {   // 이 자리가 들어 있는 방 번호, 밖이면 -1
  for (let i = 0; i < rooms.length; i++) { const r = rooms[i]; if (Math.abs(x - r.cx) <= r.hw && Math.abs(y - r.cy) <= r.hd) return i; }
  return -1;
}
let myZone = -1;
function setZone(z) {
  myZone = z;
  rooms.forEach((r, i) => { r.group.visible = i === z; });
  if (z >= 0) { const r = rooms[z]; roomLight.position.set(r.cx, r.floorZ + r.ceil - 0.5, -r.cy); }
  else roomLight.position.set(0, -100, 0);
}
// 문 앞이면 어떤 안내를 보일지: { text, zone }
function doorPrompt(me) {
  if (!me) return null;
  const z = zoneAt(me.tx, me.ty);
  if (z >= 0) {
    const r = rooms[z];
    return Math.hypot(me.tx - r.cx, me.ty - (r.cy - r.hd)) <= 2.2 ? '문 앞 — B 키: 밖으로 나가기' : null;
  }
  for (const r of rooms) if (Math.hypot(me.tx - r.outX, me.ty - r.outY) <= 2.2) return 'B 키: ' + (r.kind === 'castle' ? '성' : '집') + ' 안으로 들어가기';
  return null;
}

// ---- 입력 ----
const keys = new Set();
const IS_TOUCH = (window.matchMedia && matchMedia('(pointer: coarse)').matches) || 'ontouchstart' in window;   // 핸드폰/태블릿
let yaw = 0, pitch = 0, locked = false, sentKey = '';
const chatbox = $('chatbox'), chatinput = $('chatinput');
let typing = false;
function openChat() {
  typing = true; keys.clear();
  chatbox.style.display = 'block';
  if (document.exitPointerLock) document.exitPointerLock();
  chatinput.value = ''; chatinput.focus();
}
function closeChat() { typing = false; chatbox.style.display = 'none'; chatinput.blur(); }
chatinput.addEventListener('keydown', (e) => {
  e.stopPropagation();
  if (e.key === 'Enter') {
    const t = chatinput.value.trim();
    if (t && ws && ws.readyState === 1) ws.send(JSON.stringify({ type: 'chat', text: t }));
    closeChat();
  } else if (e.key === 'Escape') closeChat();
});
window.addEventListener('keydown', (e) => {
  if ($('join').style.display !== 'none') return;
  if (typing) return;
  if (e.code === 'Enter' && myId) { e.preventDefault(); openChat(); return; }
  if (e.code === 'KeyN' && !e.repeat) { nextTime(); return; }
  if (/^Digit[12345]$/.test(e.code) && !e.repeat) { if (ws && ws.readyState === 1 && myId) ws.send(JSON.stringify({ type: 'weapon', w: Number(e.code.slice(5)) - 1 })); return; }
  if (e.code === 'Space' && !e.repeat) { e.preventDefault(); if (ws && ws.readyState === 1 && myId) ws.send(JSON.stringify({ type: 'jump' })); return; }
  if (e.code === 'KeyF' && !e.repeat) { attack(); return; }
  if (e.code === 'KeyV' && !e.repeat) { meleeAttack(); return; }
  if (e.code === 'KeyB' && !e.repeat) { if (ws && ws.readyState === 1 && myId) ws.send(JSON.stringify({ type: 'enter' })); return; }
  keys.add(e.code);
  if (['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', 'Space'].includes(e.code)) e.preventDefault();
});
window.addEventListener('keyup', (e) => keys.delete(e.code));
window.addEventListener('blur', () => keys.clear());
function attack() { if (ws && ws.readyState === 1 && myId) ws.send(JSON.stringify({ type: 'attack' })); }
function meleeAttack() { if (ws && ws.readyState === 1 && myId) ws.send(JSON.stringify({ type: 'attack', melee: true })); }   // 총을 든 채로도 치는 평타
renderer.domElement.addEventListener('mousedown', (e) => { if (!locked) return; if (e.button === 0) attack(); else if (e.button === 2) meleeAttack(); });   // 왼쪽 클릭: 든 무기, 오른쪽 클릭: 평타
renderer.domElement.addEventListener('contextmenu', (e) => e.preventDefault());
document.addEventListener('pointerlockchange', () => { locked = document.pointerLockElement === renderer.domElement; $('hint').hidden = locked || !myId || IS_TOUCH; });
renderer.domElement.addEventListener('click', () => { if (myId && !IS_TOUCH && !locked && renderer.domElement.requestPointerLock) renderer.domElement.requestPointerLock(); });
document.addEventListener('mousemove', (e) => {
  if (!locked) return;
  yaw -= e.movementX * 0.0025;
  pitch = Math.max(-1.2, Math.min(1.2, pitch - e.movementY * 0.0025));
});
// 화면을 누른 채 끌어도 돌아간다 (포인터 잠금이 안 되는 환경용)
let dragging = false;
renderer.domElement.addEventListener('pointerdown', () => { dragging = true; });
window.addEventListener('pointerup', () => { dragging = false; });
window.addEventListener('pointermove', (e) => {
  if (!dragging || locked || e.pointerType === 'touch') return;
  yaw -= e.movementX * 0.004;
  pitch = Math.max(-1.2, Math.min(1.2, pitch - e.movementY * 0.004));
});

let ws = null;
// ---- 핸드폰/태블릿: 화면 조작 (왼쪽 조이스틱, 오른쪽 화면 끌어서 시점, 버튼) ----
function startTouch() {
  if (document.getElementById('touchui')) return;
  const css = document.createElement('style');
  css.textContent = `
    html, body, canvas { touch-action: none; -webkit-user-select: none; user-select: none; -webkit-touch-callout: none; }
    #touchui { position: fixed; inset: 0; z-index: 7; pointer-events: none; font-family: inherit; }
    #touchui .tb { position: absolute; pointer-events: auto; touch-action: none; border-radius: 50%; background: rgba(30,40,60,.45); border: 2px solid rgba(255,255,255,.55); color: #fff; font-weight: 700; display: flex; align-items: center; justify-content: center; -webkit-user-select: none; user-select: none; }
    #touchui .tb.on { background: rgba(91,124,255,.75); }
    #stick { left: calc(22px + env(safe-area-inset-left)); bottom: calc(70px + env(safe-area-inset-bottom)); width: 132px; height: 132px; }
    #stick i { position: absolute; width: 58px; height: 58px; border-radius: 50%; background: rgba(255,255,255,.7); left: 37px; top: 37px; pointer-events: none; }
    #tAtk { right: calc(26px + env(safe-area-inset-right)); bottom: calc(60px + env(safe-area-inset-bottom)); width: 92px; height: 92px; font-size: 18px; background: rgba(200,50,50,.6); }
    #tMelee { right: calc(130px + env(safe-area-inset-right)); bottom: calc(112px + env(safe-area-inset-bottom)); width: 56px; height: 56px; font-size: 13px; background: rgba(230,150,40,.6); }
    #tJump { right: calc(130px + env(safe-area-inset-right)); bottom: calc(40px + env(safe-area-inset-bottom)); width: 66px; height: 66px; font-size: 14px; }
    #tEnter { right: calc(26px + env(safe-area-inset-right)); bottom: calc(170px + env(safe-area-inset-bottom)); width: 56px; height: 56px; font-size: 13px; border-radius: 14px; }
    #tChat { right: calc(96px + env(safe-area-inset-right)); bottom: calc(170px + env(safe-area-inset-bottom)); width: 56px; height: 56px; font-size: 13px; border-radius: 14px; }
    #tWeapons { position: absolute; right: calc(10px + env(safe-area-inset-right)); top: calc(10px + env(safe-area-inset-top)); display: flex; gap: 6px; pointer-events: none; }
    #tWeapons .tb { position: static; width: 52px; height: 40px; border-radius: 10px; font-size: 12px; }
    #tWeapons .tb.sel { background: rgba(255,200,60,.8); color: #222; }
    #hud { max-width: 46vw; } #hpbar { width: 150px; } #wpn { bottom: 44px; } #log { display: none; }
  `;
  document.head.appendChild(css);
  const ui = document.createElement('div'); ui.id = 'touchui'; document.body.appendChild(ui);
  const mk = (id, text, parent) => { const b = document.createElement('div'); b.className = 'tb'; b.id = id; b.textContent = text; (parent || ui).appendChild(b); return b; };
  const send = (o) => { if (ws && ws.readyState === 1 && myId) ws.send(JSON.stringify(o)); };
  // 조이스틱: 밀린 방향으로 걷고, 끝까지 밀면 달린다
  const stick = mk('stick', '', ui), knob = document.createElement('i'); stick.appendChild(knob);
  let stickId = null;
  const setStick = (dx, dy) => {
    const R = 52, m = Math.hypot(dx, dy), k = m > R ? R / m : 1;
    knob.style.transform = 'translate(' + (dx * k) + 'px,' + (dy * k) + 'px)';
    const nx = dx / R, ny = dy / R;
    const f = (c, on) => { if (on) keys.add(c); else keys.delete(c); };
    f('KeyW', ny < -0.35); f('KeyS', ny > 0.35); f('KeyA', nx < -0.35); f('KeyD', nx > 0.35);
    f('ShiftLeft', m / R > 0.92);
  };
  const stickMove = (e) => { const r = stick.getBoundingClientRect(); setStick(e.clientX - (r.left + r.width / 2), e.clientY - (r.top + r.height / 2)); };
  stick.addEventListener('pointerdown', (e) => { e.preventDefault(); stickId = e.pointerId; stick.setPointerCapture(e.pointerId); stickMove(e); });
  stick.addEventListener('pointermove', (e) => { if (e.pointerId === stickId) stickMove(e); });
  const stickEnd = (e) => { if (e.pointerId !== stickId) return; stickId = null; setStick(0, 0); };
  stick.addEventListener('pointerup', stickEnd); stick.addEventListener('pointercancel', stickEnd);
  // 버튼
  const press = (b, fn, repeatMs) => {
    let timer = null;
    b.addEventListener('pointerdown', (e) => { e.preventDefault(); b.classList.add('on'); fn(); if (repeatMs) timer = setInterval(fn, repeatMs); });
    const up = () => { b.classList.remove('on'); if (timer) { clearInterval(timer); timer = null; } };
    b.addEventListener('pointerup', up); b.addEventListener('pointercancel', up); b.addEventListener('pointerleave', up);
  };
  press(mk('tAtk', '공격'), attack, 140);
  press(mk('tMelee', '평타'), meleeAttack, 300);
  press(mk('tJump', '점프'), () => send({ type: 'jump' }));
  press(mk('tEnter', '들어가기'), () => send({ type: 'enter' }));
  press(mk('tChat', '말하기'), () => { const t = window.prompt('말하기 (60자까지)'); if (t && t.trim()) send({ type: 'chat', text: t.trim().slice(0, 60) }); });
  const wrow = document.createElement('div'); wrow.id = 'tWeapons'; ui.appendChild(wrow);
  ['검', '창', '도끼', '유탄', '테이저'].forEach((n, i) => { const b = mk('tW' + i, n, wrow); b.style.pointerEvents = 'auto'; press(b, () => send({ type: 'weapon', w: i })); });
  setInterval(() => { const m = players.get(myId); if (m) for (let i = 0; i < 5; i++) { const b = document.getElementById('tW' + i); if (b) b.classList.toggle('sel', m.weaponId === i); } }, 300);
  // 시점: 조이스틱과 버튼이 아닌 화면을 끌면 돈다
  let lookId = null, lx = 0, ly = 0;
  renderer.domElement.addEventListener('pointerdown', (e) => { if (e.pointerType !== 'touch' || lookId !== null) return; lookId = e.pointerId; lx = e.clientX; ly = e.clientY; });
  window.addEventListener('pointermove', (e) => {
    if (e.pointerId !== lookId) return;
    yaw -= (e.clientX - lx) * 0.006; pitch = Math.max(-1.2, Math.min(1.2, pitch - (e.clientY - ly) * 0.005));
    lx = e.clientX; ly = e.clientY;
  });
  const lookEnd = (e) => { if (e.pointerId === lookId) lookId = null; };
  window.addEventListener('pointerup', lookEnd); window.addEventListener('pointercancel', lookEnd);
  // 전체 화면 (가능하면)
  try { const el = document.documentElement; (el.requestFullscreen || el.webkitRequestFullscreen || function () {}).call(el); if (screen.orientation && screen.orientation.lock) screen.orientation.lock('landscape').catch(() => {}); } catch (e) { /* 지원 안 하면 그대로 */ }
  document.addEventListener('contextmenu', (e) => e.preventDefault());
}
function sendInput(force) {
  if (!ws || ws.readyState !== 1 || !myId) return;
  const fwd = (keys.has('KeyW') || keys.has('ArrowUp') ? 1 : 0) - (keys.has('KeyS') || keys.has('ArrowDown') ? 1 : 0);
  const side = (keys.has('KeyD') ? 1 : 0) - (keys.has('KeyA') ? 1 : 0);
  const run = keys.has('ShiftLeft') || keys.has('ShiftRight') ? 1 : 0;
  const k = fwd + ',' + side + ',' + run + ',' + yaw.toFixed(2);
  if (!force && k === sentKey) return;
  sentKey = k;
  ws.send(JSON.stringify({ type: 'input', fwd, side, run, yaw: Number(yaw.toFixed(4)) }));
}
setInterval(() => sendInput(false), 50);
setInterval(() => sendInput(true), 500);   // 상태가 어긋나도 곧 맞춰지게

// ---- 접속 ----
async function join() {
  const name = $('name').value.trim() || '손님';
  $('msg').textContent = '접속하는 중…';
  await Promise.all([mapReady, modelsReady, roomsReady, layoutReady]);
  ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host);
  ws.onopen = () => ws.send(JSON.stringify({ type: 'join', name }));
  ws.onmessage = (ev) => {
    const m = JSON.parse(ev.data);
    if (m.type === 'welcome') {
      myId = m.id;
      $('join').style.display = 'none';
      $('hud').hidden = false; $('hpbar').hidden = false; $('wpn').hidden = false; $('hint').hidden = IS_TOUCH; $('cross').hidden = true;
      if (IS_TOUCH) startTouch();
    } else if (m.type === 'full') {
      $('msg').textContent = '지금은 가득 찼어요 (최대 ' + m.max + '명). 조금 뒤에 다시 와 주세요.';
    } else if (m.p) onState(m);
  };
  ws.onclose = () => {
    if (myId) { myId = 0; $('join').style.display = 'flex'; }
    if (!$('msg').textContent.startsWith('지금은')) $('msg').textContent = '연결이 끊겼어요. 다시 들어와 주세요.';
  };
  ws.onerror = () => { $('msg').textContent = '서버에 연결할 수 없어요.'; };
}
$('go').addEventListener('click', join);
$('name').addEventListener('keydown', (e) => { if (e.key === 'Enter') join(); });

// ---- 그리기 ----
const _q2 = new THREE.Quaternion(), _up = new THREE.Vector3(0, 1, 0), _pq = new THREE.Quaternion(), _rw = new THREE.Quaternion(), _ax = new THREE.Vector3();
function rotWorld(b, axis, a) {   // 뼈를 월드 축으로 돌린다 (부모 뼈의 좌표로 옮겨서)
  b.parent.getWorldQuaternion(_pq);
  _rw.setFromAxisAngle(axis, a);
  _rw.premultiply(_pq.clone().invert()).multiply(_pq);
  b.quaternion.premultiply(_rw);
}
// 창/도끼 동작의 핵심 자세 [시간 0..1, 오른팔 든 각도, 상체 비틀기(+는 왼쪽), 상체 숙이기(+는 앞)]
// 창/도끼는 무기의 자세(손 자리, 자루 방향, 날 방향)를 직접 정하고 두 손이 거기에 맞춰 따라온다 (두 팔 역운동학).
// 자세는 어깨를 기준으로 한 몸 좌표: 오른쪽 r, 위 u, 앞 f (m). el/az: 자루가 가리키는 방향의 고도/좌우 각 (도, az + 는 왼쪽). E: 날(또는 창 윗면)이 향하는 쪽.
// [시간, 손r, 손u, 손f, el, az, 날r, 날u, 날f, 상체 비틀기(+왼쪽), 상체 숙이기(+앞)]
const RIG = {
  1: [   // 창: 겨눈 자세에서 뒤로 당겼다가, 몸을 실어 앞으로 곧게 찌르고, 거두어 돌아온다
    [0, 0.16, -0.35, 0.32, 32, 0, 0, 1, 0, 0, 0],
    [0.28, 0.2, -0.24, -0.12, 10, -12, 0, 1, 0, -0.5, -0.05],
    [0.5, 0.12, -0.12, 0.66, 3, 0, 0, 1, 0, 0.4, 0.22],
    [0.72, 0.12, -0.14, 0.58, 3, 0, 0, 1, 0, 0.3, 0.16],
    [1, 0.16, -0.35, 0.32, 32, 0, 0, 1, 0, 0, 0]],
  3: [   // 유탄 발사기, 테이저건: 두 손으로 겨누고, 쏘면 총구가 위로 튀었다가 돌아온다
    [0, 0.14, -0.36, 0.3, 6, 0, 0, 1, 0, 0, 0],
    [0.12, 0.14, -0.34, 0.2, 14, 0, 0, 1, 0, 0.05, -0.03],
    [1, 0.14, -0.36, 0.3, 6, 0, 0, 1, 0, 0, 0]],
  2: [   // 도끼: 오른쪽 위로 크게 들어 올렸다가 왼쪽 아래로 비스듬히 내려친다 (날이 가는 쪽을 향한다)
    [0, 0.2, -0.32, 0.42, 58, -14, 0, -0.5, 0.85, 0, 0],
    [0.36, 0.3, 0.26, -0.06, 78, -70, -0.6, -0.35, 0.5, -0.5, -0.32],
    [0.46, 0.3, 0.3, -0.08, 80, -78, -0.6, -0.3, 0.5, -0.55, -0.36],
    [0.64, 0.0, -0.06, 0.55, 8, 18, 0.55, -0.7, 0.2, 0.15, 0.42],
    [0.82, -0.26, -0.5, 0.5, -52, 38, 0.5, -0.8, 0.1, 0.42, 0.36],
    [1, 0.2, -0.32, 0.42, 58, -14, 0, -0.5, 0.85, 0, 0]],
};
RIG[4] = RIG[3];
function sampleRig(keys, t) {   // 핵심 자세 사이를 매끄럽게 이어 붙인다 (자세와 속도가 모두 끊기지 않는 곡선)
  const n = keys.length;
  let i = 1;
  while (i < n - 1 && t > keys[i][0]) i++;
  const k0 = keys[i - 1], k1 = keys[i], dtk = k1[0] - k0[0], u = Math.max(0, Math.min(1, (t - k0[0]) / dtk));
  const kp = keys[Math.max(0, i - 2)], kn = keys[Math.min(n - 1, i + 1)];
  const h00 = 2 * u * u * u - 3 * u * u + 1, h10 = u * u * u - 2 * u * u + u, h01 = -2 * u * u * u + 3 * u * u, h11 = u * u * u - u * u;
  const out = [];
  for (let j = 1; j < k0.length; j++) {
    const m0 = i - 2 < 0 ? 0 : (k1[j] - kp[j]) / (k1[0] - kp[0]), m1 = i + 1 > n - 1 ? 0 : (kn[j] - k0[j]) / (kn[0] - k0[0]);
    out.push(h00 * k0[j] + h10 * dtk * m0 + h01 * k1[j] + h11 * dtk * m1);
  }
  return out;
}
const _v1 = new THREE.Vector3(), _v2 = new THREE.Vector3(), _v3 = new THREE.Vector3(), _v4 = new THREE.Vector3(), _q3 = new THREE.Quaternion();
function aimBone(b, cur, des) {   // 뼈를 돌려 cur 방향이 des 방향을 향하게 한다 (월드 방향)
  b.parent.getWorldQuaternion(_pq);
  _q3.setFromUnitVectors(cur, des);
  _q3.premultiply(_pq.clone().invert()).multiply(_pq);
  b.quaternion.premultiply(_q3);
}
function ikArm(e, H, side, target, ry) {   // 손(side: 'Left'/'Right')을 target 자리로: 두 뼈 역운동학 (팔꿈치는 아래·몸 바깥쪽으로 꺾인다)
  H.lb = H.lb || {};
  if (!H.lb[side]) H.lb[side] = [side + 'Arm', side + 'ForeArm', side + 'Hand'].map((n) => e.model.getObjectByName('mixamorig' + n));
  const [arm, fore, hand] = H.lb[side];
  if (!arm || !fore || !hand) return;
  e.model.updateMatrixWorld(true);
  const S = arm.getWorldPosition(_v1.clone()), E = fore.getWorldPosition(_v2.clone()), Hd = hand.getWorldPosition(_v3.clone());
  const l1 = S.distanceTo(E), l2 = E.distanceTo(Hd);
  const d = _v4.copy(target).sub(S), dist = Math.min(d.length(), (l1 + l2) * 0.995);
  if (dist < 0.05) return;
  const dir = d.normalize(), T = S.clone().addScaledVector(dir, dist);
  const a = (l1 * l1 - l2 * l2 + dist * dist) / (2 * dist), h = Math.sqrt(Math.max(0, l1 * l1 - a * a));
  const sg = side === 'Left' ? 1 : -1;
  const pole = new THREE.Vector3(Math.cos(ry) * 0.6 * sg, -1, -Math.sin(ry) * 0.6 * sg);   // 아래쪽과 몸 바깥쪽
  pole.addScaledVector(dir, -pole.dot(dir)).normalize();
  const Ep = S.clone().addScaledVector(dir, a).addScaledVector(pole, h);
  aimBone(arm, E.clone().sub(S).normalize(), Ep.clone().sub(S).normalize());
  e.model.updateMatrixWorld(true);
  const E2 = fore.getWorldPosition(new THREE.Vector3()), H2 = hand.getWorldPosition(new THREE.Vector3());
  aimBone(fore, H2.sub(E2).normalize(), T.clone().sub(E2).normalize());
}
function bendBone(b, a, ry) {   // 뼈를 몸의 오른쪽 축으로 돌린다 (양수는 앞으로)
  b.parent.getWorldQuaternion(_pq);
  _ax.set(-Math.cos(ry), 0, Math.sin(ry));
  _rw.setFromAxisAngle(_ax, a);
  _rw.premultiply(_pq.clone().invert()).multiply(_pq);
  b.quaternion.premultiply(_rw);
}
function animateHuman(e, id, dt, inst, vx, vz, ry0) {   // 걷는/달리는 속도에 맞춰 동작을 고르고, 휘두를 때는 오른팔을 들어 올린다
  const H = e.human;
  e.spd += (inst - e.spd) * Math.min(1, dt * 10);
  const want = e.spd < 0.4 ? 'Idle' : (e.spd < 3.6 ? 'Walk' : 'Run');
  if (want !== H.cur && H.acts[want]) {
    const a = H.acts[want], old = H.acts[H.cur];
    a.reset().play();
    if (old) a.crossFadeFrom(old, 0.2, false);
    H.cur = want;
  }
  // 이동 방향을 몸 기준(앞/오른쪽)으로 나눈다: 뒤로 가면 걷기를 거꾸로 틀고, 옆으로 가면 몸을 옆으로 틀어 게걸음처럼 보이게 한다
  const fw = vx * Math.sin(ry0) + vz * Math.cos(ry0), rt = vx * -Math.cos(ry0) + vz * Math.sin(ry0);
  e.vf = (e.vf || 0) + (fw - (e.vf || 0)) * Math.min(1, dt * 10); e.vr = (e.vr || 0) + (rt - (e.vr || 0)) * Math.min(1, dt * 10);
  let ang0 = Math.atan2(e.vr, e.vf), dir = 1;   // 0 앞, ±π/2 옆, ±π 뒤
  if (Math.abs(ang0) > Math.PI / 2) { ang0 -= Math.sign(ang0) * Math.PI; dir = -1; }   // 뒤쪽이면 거꾸로 걷는다
  const moving = e.spd > 0.4, air = (e.jh || 0) > 0.08;
  H.phi += ((moving ? -ang0 * 0.6 : 0) - H.phi) * Math.min(1, dt * 10);
  H.inner.rotation.y = H.flip + H.phi;
  const a = H.acts[H.cur];
  if (a) a.timeScale = air ? 0 : dir * (H.cur === 'Walk' ? Math.max(0.6, Math.min(1.7, e.spd / 1.6)) : (H.cur === 'Run' ? Math.max(0.8, Math.min(1.5, e.spd / 4)) : 1));   // 공중에서는 다리 동작을 멈추고 아래에서 접는다
  H.mixer.update(dt);
  if (e.swing > 0 && window.__swingFreeze === undefined) e.swing = Math.max(0, e.swing - dt);
  const tt = e.swing > 0 ? 1 - e.swing / (e.swingLen || SWING) : 0, ry = ry0;
  const rigged = e.weaponId > 0 && RIG[e.weaponId] && e.weaponMesh;   // 창, 도끼: 무기 자세를 정하고 두 손이 따라온다
  let yawOff = 0, ang = 0.45, twist = 0, lean = 0, S = null;
  if (rigged) {
    const v = sampleRig(RIG[e.weaponId], tt);
    S = e.rigS || (e.rigS = v.slice());
    const kk = 1 - Math.exp(-34 * dt);
    for (let i = 0; i < v.length; i++) S[i] += (v[i] - S[i]) * kk;
    twist = S[8]; lean = S[9];
  } else if (tt > 0 && e.weaponId === 0) {   // 검: 팔을 앞으로 뻗은 채 가로로 벤다 (slashDir 1 이면 오른쪽→왼쪽, -1 이면 왼쪽→오른쪽)
    const env = Math.min(1, tt / 0.15, (1 - tt) / 0.2), sw = Math.max(0, Math.min(1, (tt - 0.15) / 0.6));
    ang += 0.9 * env;
    yawOff = (e.slashDir || 1) * (-1.1 + 2.2 * sw * sw * (3 - 2 * sw)) * env;
    twist = yawOff * 0.4;   // 몸통도 같이 돈다
  }
  if (!rigged) {   // 검: 목표값을 부드럽게 따라가게 해서 동작이 뚝뚝 끊기지 않는다
    const sm = e.swS || (e.swS = [ang, yawOff, twist]), kk = 1 - Math.exp(-30 * dt);
    sm[0] += (ang - sm[0]) * kk; sm[1] += (yawOff - sm[1]) * kk; sm[2] += (twist - sm[2]) * kk;
    ang = sm[0]; yawOff = sm[1]; twist = sm[2];
  }
  if (e.swap > 0) {   // 무기 교체: 팔을 들어 올리고 새 무기가 손에서 커진다
    e.swap = Math.max(0, e.swap - dt);
    const u = 1 - e.swap / 0.4;
    if (!rigged) ang += 1.4 * Math.sin(Math.PI * u);
    if (e.weaponMesh) e.weaponMesh.scale.setScalar(Math.max(0.02, u < 0.4 ? 0.02 : (u - 0.4) / 0.6));
  } else if (e.weaponMesh && e.weaponMesh.scale.x !== 1) e.weaponMesh.scale.setScalar(1);
  if (!rigged) ang += Math.min(1, (e.jh || 0) * 2) * 0.9;   // 점프하면 팔을 든다
  const jf = Math.min(1, (e.jh || 0) * 3);   // 점프 자세: 무릎을 앞으로 들어 다리를 접고 두 팔을 든다
  if (jf > 0.01) {
    _ax.set(-Math.cos(ry0), 0, Math.sin(ry0));
    if (!H.jb) H.jb = ['LeftUpLeg', 'RightUpLeg', 'LeftLeg', 'RightLeg', 'LeftArm'].map((n) => e.model.getObjectByName('mixamorig' + n));
    const amt = [0.95, 0.45, -1.2, -0.6, 1.2];
    H.jb.forEach((b, i) => { if (b && b.parent && !(rigged && i === 4)) bendBone(b, amt[i] * jf, ry0); });
  }
  if (twist || lean) {   // 상체(등뼈 두 마디)를 나눠서 비틀고 숙인다
    _ax.set(-Math.cos(ry0), 0, Math.sin(ry0));
    if (!H.sb) H.sb = ['Spine1', 'Spine2'].map((n) => e.model.getObjectByName('mixamorig' + n));
    H.sb.forEach((b) => { if (b && b.parent) { rotWorld(b, _up, twist * 0.5); rotWorld(b, _ax, -lean * 0.5); } });
  }
  if (rigged) {
    e.model.updateMatrixWorld(true);
    const R = new THREE.Vector3(-Math.cos(ry0), 0, Math.sin(ry0)), F = new THREE.Vector3(Math.sin(ry0), 0, Math.cos(ry0)), Uv = _up;
    const sh = H.armBone.getWorldPosition(new THREE.Vector3());
    const G = sh.clone().addScaledVector(R, S[0]).addScaledVector(Uv, S[1]).addScaledVector(F, S[2]);
    const el = S[3] * Math.PI / 180, az = S[4] * Math.PI / 180;
    const D = F.clone().multiplyScalar(Math.cos(el) * Math.cos(az)).addScaledVector(Uv, Math.sin(el)).addScaledVector(R, -Math.cos(el) * Math.sin(az)).normalize();
    const E = R.clone().multiplyScalar(S[5]).addScaledVector(Uv, S[6]).addScaledVector(F, S[7]);
    E.addScaledVector(D, -E.dot(D));
    if (E.lengthSq() < 1e-6) E.copy(Uv).addScaledVector(D, -Uv.dot(D));
    E.normalize();
    const X = new THREE.Vector3();
    const m = new THREE.Matrix4();
    if (e.weaponId === 1 || e.weaponId >= 3) { X.crossVectors(E, D).normalize(); m.makeBasis(X, E, D); }   // 창: 자루가 Z 축 (끝이 +Z)
    else { X.crossVectors(D, E).normalize(); m.makeBasis(X, D, E); }                       // 도끼: 자루가 Y 축, 날이 +Z
    e.weaponMesh.quaternion.setFromRotationMatrix(m);
    e.weaponMesh.position.copy(G).sub(e.group.position);
    ikArm(e, H, 'Right', G, ry0);
    ikArm(e, H, 'Left', G.clone().addScaledVector(D, e.weaponId === 1 ? 0.55 : (e.weaponId >= 3 ? 0.42 : 0.34)), ry0);
    return;
  }
  if (H.armBone && H.armBone.parent) {
    H.armBone.parent.getWorldQuaternion(_pq);
    _ax.set(-Math.cos(ry), 0, Math.sin(ry));   // 몸의 오른쪽 축 (three)
    _rw.setFromAxisAngle(_ax, ang);
    if (yawOff) _rw.premultiply(_q2.setFromAxisAngle(_up, yawOff));   // 위쪽 축으로 좌우로 휘두른다
    _rw.premultiply(_pq.clone().invert()).multiply(_pq);   // 몸 기준 회전을 팔 부모 뼈의 좌표로 옮긴다
    H.armBone.quaternion.premultiply(_rw);
  }
}
let camZ = null, camLen = 0;
const camRay = new THREE.Raycaster();
function camClear(head, des) {   // 머리에서 카메라 자리까지 지도(건물·차·나무·가구·바닥)에 막히지 않는 길이. 막히면 그 앞에서 멈춘다
  const dir = des.clone().sub(head), L = dir.length();
  dir.divideScalar(L);
  camRay.set(head, dir); camRay.near = 0; camRay.far = L + 0.3;
  const list = camBlockers.filter((o) => { for (let n = o; n; n = n.parent) if (!n.visible) return false; return true; });
  const hits = camRay.intersectObjects(list, false);
  return { dir, L, allowed: hits.length ? Math.max(0.7, hits[0].distance - 0.3) : L };
}
   // 카메라가 보는 높이 (캐릭터 높이를 천천히 따라간다)
const clock = new THREE.Clock();
function frame() {
  requestAnimationFrame(frame);
  const dt = Math.min(clock.getDelta(), 0.1);
  const k = 1 - Math.exp(-16 * dt);
  if (keys.has('KeyQ') || keys.has('ArrowLeft')) yaw += 1.8 * dt;     // 마우스가 없어도 돌 수 있게
  if (keys.has('KeyE') || keys.has('ArrowRight')) yaw -= 1.8 * dt;
  for (const [id, e] of players) {
    const ox = e.x, oy = e.y;
    e.x += (e.tx - e.x) * k; e.y += (e.ty - e.y) * k; e.z += (e.tz - e.z) * k;
    let d = e.tyaw - e.yaw;
    while (d > Math.PI) d -= 2 * Math.PI;
    while (d < -Math.PI) d += 2 * Math.PI;
    e.yaw += d * k;
    e.group.visible = id === myId || e.zone === myZone;   // 다른 건물 안/밖에 있는 사람은 안 보인다
    e.shadow.visible = e.group.visible && e.hpSprite !== null;
    e.shadow.position.set(e.x, e.z - (e.jh || 0) + 0.04, -e.y);
    e.shadow.scale.setScalar(Math.max(0.5, 1 - (e.jh || 0) * 0.5));
    e.group.position.set(e.x, e.z, -e.y);   // 엔진(x, y, 높이 z) -> three(x, 높이, -y)
    e.model.rotation.y = id === myId ? yaw : e.yaw;
    if (e.human && e.dead) {   // 쓰러진 모습: 등을 대고 눕는다 (무기와 체력 바는 숨긴다)
      e.model.rotation.order = 'YXZ';
      e.model.rotation.x += (-Math.PI / 2 - e.model.rotation.x) * Math.min(1, dt * 7);
      e.model.position.y += (0.22 - e.model.position.y) * Math.min(1, dt * 7);
      e.model.rotation.y = e.yaw;
      if (e.weaponMesh) e.weaponMesh.visible = false;
      if (e.human.cur !== 'Idle' && e.human.acts.Idle) { e.human.acts.Idle.reset().play(); e.human.cur = 'Idle'; }
      e.human.mixer.update(dt);
    } else if (e.human && (e.model.rotation.x !== 0 || (e.weaponMesh && !e.weaponMesh.visible))) {   // 다시 일어선다
      e.model.rotation.x = 0; e.model.position.y = 0;
      if (e.weaponMesh) e.weaponMesh.visible = true;
    }
    if (e.human && !e.dead) animateHuman(e, id, dt, Math.min(12, Math.hypot(e.x - ox, e.y - oy) / Math.max(dt, 1e-3)), (e.x - ox) / Math.max(dt, 1e-3), -(e.y - oy) / Math.max(dt, 1e-3), id === myId ? yaw : e.yaw);
    else if (e.hand) {   // 무기를 쥔 손: 어깨에서 팔이 뻗어 나가고, 휘두르는 동안 손이 앞으로 나가며 내려친다/찌른다
      if (e.swing > 0 && window.__swingFreeze === undefined) e.swing = Math.max(0, e.swing - dt);   // (__swingFreeze: 시험용으로 휘두르는 동작을 멈춰 두는 스위치)
      const tt = e.swing > 0 ? 1 - e.swing / (e.swingLen || SWING) : 0, ry = id === myId ? yaw : e.yaw;
      const fxh = Math.sin(ry), fzh = Math.cos(ry), rxh = -Math.cos(ry), rzh = Math.sin(ry);   // 몸 앞 / 오른쪽 (three)
      // 팔은 어깨에 붙은 채 길이가 일정하게 돈다. phi: 0 아래 .. 1.57 앞 .. 3.14 위 (처음엔 비스듬히 앞-아래)
      let phi = 1.0, rx = 0, slide = 0;
      if (e.weaponId === 1) {                       // 창: 팔을 앞으로 뻗으며 찌른다
        const s = Math.sin(Math.PI * tt);
        phi = 1.0 + 0.5 * s; slide = 0.55 * s;
      } else if (tt > 0) {                          // 검/도끼: 머리 위로 들었다가 앞으로 내려친다
        if (tt < 0.4) { phi = 1.0 + 1.3 * (tt / 0.4); rx = -(phi - 1.0); }
        else { const u = (tt - 0.4) / 0.6; phi = 2.3 - 1.3 * u - 0.9 * Math.sin(Math.PI * u); rx = -(phi - 1.0) + (e.weaponId === 2 ? 1.9 : 1.6) * Math.sin(Math.PI * u); }
      }
      const SH = 0.57, ARM = 0.36, SIDE = 0.17;    // 어깨 높이, 팔 길이, 어깨의 옆 거리
      const sx = rxh * SIDE, sz = rzh * SIDE;       // 어깨 (몸 기준 오른쪽)
      const hx = sx + fxh * ARM * Math.sin(phi), hy = SH - ARM * Math.cos(phi), hz = sz + fzh * ARM * Math.sin(phi);
      e.hand.rotation.set(rx, ry, 0, 'YXZ');
      e.hand.position.set(hx, hy, hz);
      if (e.weaponMesh) e.weaponMesh.position.z = slide;   // 창은 쥔 손 사이로 앞으로 미끄러진다
      e.shoulder.position.set(sx, SH, sz);
      const dx = hx - sx, dy = hy - SH, dz = hz - sz, len = Math.hypot(dx, dy, dz);
      e.sleeve.scale.set(1, len, 1);
      e.sleeve.position.set(sx + dx / 2, SH + dy / 2, sz + dz / 2);
      e.sleeve.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(dx / len, dy / len, dz / len));
    }
    e.label.visible = id !== myId;
    if (e.hpSprite) e.hpSprite.visible = id !== myId && !e.dead;
  }
  const me = players.get(myId);
  if (me) {
    updateLampLights(me.x, -me.y);
    updateTracers(dt);
    updateFx(dt, me);
    updatePacks(performance.now() / 1000, me.z - (me.jh || 0));
    const indoor = applyFloors(me.x, me.y, me.z - (me.jh || 0));
    if (indoor) roomLight.position.set(me.x, me.z + 2.4, -me.y);   // 지붕 아래: 내 머리 위에서 비춘다
    else if (myZone < 0) roomLight.position.set(0, -100, 0);
    const fx = Math.sin(yaw), fz = Math.cos(yaw);   // 내가 보는 방향 (three 좌표)
    if (!third) {
      camera.position.set(me.x + fx * EYE_FORWARD, me.z + EYE, -me.y + fz * EYE_FORWARD);
      camera.rotation.set(pitch, yaw + Math.PI, 0, 'YXZ');
    } else {
      let back = 3.2;
      // 점프하면 캐릭터가 화면에서 위로 올라갔다 내려와야 한다 (카메라가 같이 뛰면 안 뛰는 것처럼 보인다)
      const groundZ = me.z - (me.jh || 0);   // 카메라는 점프를 따라 오르지 않고 발밑 땅 높이만 따라간다
      if (camZ === null || Math.abs(groundZ - camZ) > 5) camZ = groundZ;
      camZ += (groundZ - camZ) * (1 - Math.exp(-8 * dt));
      back = camBack(me.x, me.y, groundZ, -fx, fz, back);   // 엔진 y = -three z: 카메라는 몸 뒤(-fx, +fz 방향이 엔진 좌표의 뒤쪽)
      const head = new THREE.Vector3(me.x, camZ + 1.5, -me.y);
      const des = new THREE.Vector3(me.x - fx * back, camZ + 2.4 + pitch * -1.5 + (3.2 - back) * 0.45, -me.y - fz * back);   // 좁은 곳에서는 카메라가 가까워지는 만큼 높이 올라가 내려다본다
      const hor = Math.hypot(des.x - head.x, des.z - head.z), maxRise = hor * 1.4 + 0.2;   // 벽에 바짝 붙어 카메라가 가까워져도 거의 수직으로 솟지 않게: 머리 위로 넘어가면 앞뒤가 뒤집혀 보인다
      if (des.y - head.y > maxRise) des.y = head.y + maxRise;
      const cc = camClear(head, des);   // 물체에 막히면 그 앞까지만 물러난다 (막히면 바로 당기고, 트이면 천천히 풀어 준다)
      if (!camLen || cc.allowed < camLen) camLen = cc.allowed; else camLen += (cc.allowed - camLen) * (1 - Math.exp(-5 * dt));
      camLen = Math.min(camLen, cc.L);
      camera.position.copy(head).addScaledVector(cc.dir, camLen);
      me.group.visible = camera.position.distanceTo(head) > 0.9;   // 카메라가 머리에 너무 붙으면 내 몸이 화면을 가리지 않게 숨긴다
      if (myZone >= 0) {   // 방 안에서는 카메라가 벽/천장을 뚫지 않게
        const r = rooms[myZone];
        camera.position.x = Math.max(r.cx - r.hw + 0.3, Math.min(r.cx + r.hw - 0.3, camera.position.x));
        camera.position.z = Math.max(-r.cy - r.hd + 0.3, Math.min(-r.cy + r.hd - 0.3, camera.position.z));
        camera.position.y = Math.min(camera.position.y, r.floorZ + r.ceil - 0.2);
      }
      camera.lookAt(me.x, camZ + 1.15, -me.y);
    }
  } else {   // 접속 전: 부지를 천천히 돈다
    const t = performance.now() / 20000;
    camera.position.set(Math.cos(t) * 62, 40, Math.sin(t) * 62 - 6);
    camera.lookAt(0, 0, 0);
  }
  renderer.render(scene, camera);
}
frame();
window.__game = { renderer, project: (x, y, z) => new THREE.Vector3(x, y, z).project(camera).y, players, rooms, get zone() { return myZone; }, enter: () => ws.send(JSON.stringify({ type: 'enter' })), look: (y, p) => { yaw = y; pitch = p || 0; }, setTime: (i) => { timeIdx = i; applyTime(); }, lamps, get myId() { return myId; }, get state() { return lastState; }, get camera() { return camera; }, get yaw() { return yaw; } };   // 시험용
