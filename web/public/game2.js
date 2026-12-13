// game2 (PvP 파밍 게임) 테스트 클라이언트: game2 맵을 3인칭으로 다니며 직업 캐릭터(암살자/창병/궁수)의 동작을 쓴다.
// 위치, 충돌, 동작 판정은 서버(simul_main --game2 --serve 또는 village_server Data/Object/game2)가 정한다.
// 여기서는 입력을 보내고, 받은 상태대로 캐릭터를 그리고 동작(glTF 애니메이션)을 재생한다.
//
// 조작: WASD 이동, Shift 달리기, 마우스 시점, 좌클릭/F 평타 (달리면서 = 대시 공격, 구르는 중 = 구르기 공격),
//       우클릭/R 강공격, Space 구르기, Q 회피, 1·2·3 직업 바꾸기
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const $ = (id) => document.getElementById(id);
const CLASSES = [
  { key: 'assassin', name: '암살자' },
  { key: 'spearman', name: '창병' },
  { key: 'archer', name: '궁수' },
];
const ACT = { ATTACK: 1, HEAVY: 2, DODGE: 3, ROLL: 4, DASH: 5, ROLL_ATTACK: 6 };
function actClip(c, ac, cb) {   // 서버 Players.cpp 의 ActClip 과 같다
  switch (ac) {
    case ACT.ATTACK: return c === 0 ? (cb % 2 ? 'Attack2' : 'Attack1') : 'Attack';
    case ACT.HEAVY: return 'HeavyAttack';
    case ACT.DODGE: return 'Dodge';
    case ACT.ROLL: return 'Roll';
    case ACT.DASH: return 'DashAttack';
    case ACT.ROLL_ATTACK: return 'RollAttack';
    default: return '';
  }
}
const ZONES = ['사냥꾼 숲', '모래 협곡', '강변 어촌', '안개 늪', '잿빛 성터', '버려진 광산', '설원 마을', '불의 화산', '수도원 평원'];
function zoneName(x, y) {   // 3x3 구역 (구역 하나 300 m, 원점이 가운데)
  const cx = Math.max(0, Math.min(2, Math.floor((x + 450) / 300))), cy = Math.max(0, Math.min(2, Math.floor((y + 450) / 300)));
  return ZONES[cy * 3 + cx];
}

// ---- 장면 ----
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xa9c8e0);
scene.fog = new THREE.Fog(0xa9c8e0, 120, 700);
scene.add(new THREE.HemisphereLight(0xffffff, 0x7a8a60, 1.1));
const sun = new THREE.DirectionalLight(0xfff0d8, 1.6);
sun.position.set(200, 400, 120);
scene.add(sun);
const camera = new THREE.PerspectiveCamera(70, window.innerWidth / window.innerHeight, 0.1, 1600);
window.addEventListener('resize', () => {
  renderer.setSize(window.innerWidth, window.innerHeight);
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
});

const loader = new GLTFLoader();
const load = (url) => new Promise((res, rej) => loader.load(url, res, undefined, rej));
let terrain = null;   // 카메라가 땅을 뚫지 않게 높이를 재는 데 쓴다
const camBlockers = [];   // 카메라가 뚫고 들어가면 안 되는 것 (성벽, 집, 나무, 바위, 시작 탑 ...)
const mapReady = load('/assets/game2_map.glb').then((g) => {
  scene.add(g.scene);
  g.scene.traverse((o) => { if (o.name === 'Terrain') terrain = o; });
  for (const top of g.scene.children) {
    if (top.name === 'Terrain' || top.name === 'Water') continue;
    top.traverse((o) => { if (o.isMesh) camBlockers.push(o); });
  }
}).catch((e) => console.warn('지도를 못 읽었습니다', e));

// 직업 캐릭터: 마디 계층 + 동작. 대시 공격은 생성기가 앞으로 가는 거리를 몸(hips)에 담아 두었는데,
// 게임에서는 서버가 캐릭터를 옮기므로 hips 의 앞쪽(GLB -Z) 이동을 빼서 제자리 동작으로 만든다.
const templates = [];
const charsReady = Promise.all(CLASSES.map((c, i) => load('/assets/chars/' + c.key + '_rig.glb').then((g) => {
  let hips = null;
  g.scene.traverse((o) => { if (o.name === 'hips') hips = o; });
  const restZ = hips ? hips.position.z : 0;
  for (const clip of g.animations) {
    for (const tr of clip.tracks) {
      if (tr.name === 'hips.position') for (let k = 2; k < tr.values.length; k += 3) tr.values[k] = restZ;
    }
  }
  templates[i] = { scene: g.scene, clips: g.animations };
})));

function makeLabel(text, color) {
  const cv = document.createElement('canvas');
  cv.width = 256; cv.height = 64;
  const g = cv.getContext('2d');
  g.font = 'bold 30px system-ui, sans-serif';
  g.textAlign = 'center'; g.textBaseline = 'middle';
  g.lineWidth = 6; g.strokeStyle = 'rgba(0,0,0,.65)'; g.strokeText(text, 128, 32);
  g.fillStyle = color || '#fff'; g.fillText(text, 128, 32);
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(cv), depthTest: false, transparent: true }));
  sp.scale.set(1.6, 0.4, 1);
  sp.renderOrder = 10;
  return sp;
}
function makeHp() {
  const cv = document.createElement('canvas');
  cv.width = 128; cv.height = 16;
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(cv), depthTest: false, transparent: true }));
  sp.scale.set(1.0, 0.125, 1);
  sp.renderOrder = 10;
  sp.userData.cv = cv;
  return sp;
}
function drawHp(sp, hp) {
  const g = sp.userData.cv.getContext('2d');
  g.clearRect(0, 0, 128, 16);
  g.fillStyle = 'rgba(0,0,0,.6)'; g.fillRect(0, 0, 128, 16);
  g.fillStyle = hp > 50 ? '#6fd36f' : hp > 25 ? '#f0c040' : '#e04848';
  g.fillRect(2, 2, 124 * hp / 100, 12);
  sp.material.map.needsUpdate = true;
}

// ---- 접속자 ----
const players = new Map();   // id -> 그리는 데 필요한 것
let myId = 0;
function setBody(e, c) {   // 직업 모델을 (다시) 올린다
  if (e.model) { e.group.remove(e.model); e.mixer.stopAllAction(); }
  const t = templates[c] || templates[0];
  e.cls = c;
  e.model = t.scene.clone(true);
  e.group.add(e.model);
  e.mixer = new THREE.AnimationMixer(e.model);
  e.acts = {};
  for (const clip of t.clips) e.acts[clip.name] = e.mixer.clipAction(clip);
  for (const n of ['Idle', 'Walk', 'Run']) if (e.acts[n]) { e.acts[n].play(); e.acts[n].setEffectiveWeight(n === 'Idle' ? 1 : 0); }
  e.loco = 'Idle';
  e.oneShot = null;
}
function makePlayer(p) {
  const e = { id: p.id, x: p.x, y: p.y, z: p.z, yaw: p.yaw, tx: p.x, ty: p.y, tz: p.z, tyaw: p.yaw, name: p.n, model: null, ai: p.ai || 0 };
  e.group = new THREE.Group();
  scene.add(e.group);
  e.label = makeLabel(p.n, p.id === myId ? '#ffd08a' : '#fff');
  e.label.position.y = 2.25;
  e.group.add(e.label);
  e.hp = makeHp();
  e.hp.position.y = 2.0;
  e.group.add(e.hp);
  drawHp(e.hp, 100);
  setBody(e, p.c >= 0 ? p.c : 0);
  players.set(p.id, e);
  return e;
}
function setLoco(e, name) {   // 서기/걷기/뛰기: 무게를 천천히 옮겨 이어 붙인다
  if (e.loco === name || !e.acts[name]) return;
  e.loco = name;
}
function playOneShot(e, name, at) {   // 한 번만 하는 동작: 서버가 알려 준 진행 시간(at)부터
  const a = e.acts[name];
  if (!a) return;
  if (e.oneShot && e.oneShot !== a) e.oneShot.fadeOut(0.06);
  a.reset();
  a.setLoop(THREE.LoopOnce, 1);
  a.clampWhenFinished = true;
  a.time = Math.min(at || 0, a.getClip().duration - 0.01);
  a.setEffectiveWeight(1);
  a.fadeIn(0.06).play();
  e.oneShot = a;
}

// ---- 상태 ----
function addLog(text) {
  const d = document.createElement('div');
  d.textContent = text;
  $('log').appendChild(d);
  while ($('log').children.length > 5) $('log').firstChild.remove();
  setTimeout(() => d.remove(), 6000);
}
let lastState = null;
function onState(s) {
  lastState = s;
  const seen = new Set();
  for (const p of s.p) {
    if (p.E || p.id < 0) continue;   // game2 에는 적/주민이 아직 없다
    seen.add(p.id);
    const e = players.get(p.id) || makePlayer(p);
    if (Math.hypot(p.x - e.x, p.y - e.y) > 15) { e.x = p.x; e.y = p.y; e.z = p.z; e.yaw = p.yaw; }   // 다시 나타났다: 미끄러지지 않고 바로
    e.tx = p.x; e.ty = p.y; e.tz = p.z; e.tyaw = p.yaw;
    const c = p.c >= 0 ? p.c : 0;
    if (c !== e.cls) setBody(e, c);
    e.dead = p.d !== undefined;
    e.ac = p.ac || 0;
    if (p.ai !== undefined && p.ai !== e.ai) {   // 새 동작
      e.ai = p.ai;
      if (e.ac) playOneShot(e, actClip(c, e.ac, p.cb || 0), p.at);
    }
    if (!e.ac && e.oneShot) { e.oneShot.fadeOut(0.15); e.oneShot = null; }
    if (p.hp !== undefined && p.hp !== e.lastHp) {
      drawHp(e.hp, p.hp);
      if (e.lastHp !== undefined && p.hp < e.lastHp) {
        if (p.id === myId) { $('flash').style.opacity = 1; setTimeout(() => { $('flash').style.opacity = 0; }, 160); }
        else addLog(p.n + ' 에게 ' + (e.lastHp - p.hp) + ' 피해' + (p.hp <= 0 ? ' · 쓰러짐!' : ''));
      }
      if (p.id === myId) { $('hpfill').style.width = p.hp + '%'; $('hptext').textContent = 'HP ' + p.hp; }
      e.lastHp = p.hp;
    }
    if (p.id === myId) {
      $('dead').hidden = !e.dead;
      if (e.dead) $('dead').textContent = '쓰러졌습니다 · ' + (p.d / 10).toFixed(1) + '초 뒤 시작 자리에서 다시';
    }
  }
  for (const [id, e] of players) if (!seen.has(id)) { scene.remove(e.group); players.delete(id); }
  const me = players.get(myId);
  if (me) {
    $('hud').innerHTML = '<b>' + me.name + '</b> · ' + CLASSES[me.cls].name + ' · ' + zoneName(me.x, me.y) + ' · 접속 ' + players.size + '명<br>' +
      'WASD 이동 · Shift 달리기 · 좌클릭/F 평타 (달리며 = 대시 공격, 구르며 = 구르기 공격) · 우클릭/R 강공격 · Space 구르기 · Q 회피 · 1 암살자 2 창병 3 궁수 · Esc 마우스 풀기';
  }
}

// ---- 입력 ----
const keys = new Set();
let yaw = 0, pitch = 0.25, locked = false, sentKey = '', ws = null, chosen = 0;
const send = (m) => { if (ws && ws.readyState === 1 && myId) ws.send(JSON.stringify(m)); };
const act = (k) => send({ type: 'act', k });
window.addEventListener('keydown', (e) => {
  if ($('join').style.display !== 'none') return;
  if (!e.repeat) {
    if (e.code === 'KeyF') { act(ACT.ATTACK); return; }
    if (e.code === 'KeyR') { act(ACT.HEAVY); return; }
    if (e.code === 'Space') { e.preventDefault(); act(ACT.ROLL); return; }
    if (e.code === 'KeyQ') { act(ACT.DODGE); return; }
    if (/^Digit[123]$/.test(e.code)) { send({ type: 'class', c: Number(e.code.slice(5)) - 1 }); return; }
  }
  keys.add(e.code);
});
window.addEventListener('keyup', (e) => keys.delete(e.code));
window.addEventListener('blur', () => keys.clear());
renderer.domElement.addEventListener('mousedown', (e) => { if (!locked) return; if (e.button === 0) act(ACT.ATTACK); else if (e.button === 2) act(ACT.HEAVY); });
renderer.domElement.addEventListener('contextmenu', (e) => e.preventDefault());
document.addEventListener('pointerlockchange', () => { locked = document.pointerLockElement === renderer.domElement; $('hint').hidden = locked || !myId; });
renderer.domElement.addEventListener('click', () => { if (myId && !locked && renderer.domElement.requestPointerLock) renderer.domElement.requestPointerLock(); });
document.addEventListener('mousemove', (e) => {
  if (!locked) return;
  yaw -= e.movementX * 0.0025;
  pitch = Math.max(-0.5, Math.min(1.2, pitch + e.movementY * 0.0025));
});
function sendInput(force) {
  if (!ws || ws.readyState !== 1 || !myId) return;
  const fwd = (keys.has('KeyW') ? 1 : 0) - (keys.has('KeyS') ? 1 : 0);
  const side = (keys.has('KeyD') ? 1 : 0) - (keys.has('KeyA') ? 1 : 0);
  const run = keys.has('ShiftLeft') || keys.has('ShiftRight') ? 1 : 0;
  const k = fwd + ',' + side + ',' + run + ',' + yaw.toFixed(2);
  if (!force && k === sentKey) return;
  sentKey = k;
  ws.send(JSON.stringify({ type: 'input', fwd, side, run, yaw: Number(yaw.toFixed(4)) }));
}
setInterval(() => sendInput(false), 50);
setInterval(() => sendInput(true), 500);

// ---- 접속 ----
for (const b of document.querySelectorAll('#classes button')) {
  b.addEventListener('click', () => {
    chosen = Number(b.dataset.c);
    for (const o of document.querySelectorAll('#classes button')) o.classList.toggle('on', o === b);
  });
}
async function join() {
  const name = $('name').value.trim() || '손님';
  $('msg').textContent = '불러오는 중…';
  await Promise.all([mapReady, charsReady]);
  ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host);
  ws.onopen = () => ws.send(JSON.stringify({ type: 'join', name }));
  ws.onmessage = (ev) => {
    const m = JSON.parse(ev.data);
    if (m.type === 'welcome') {
      myId = m.id;
      send({ type: 'class', c: chosen });
      $('join').style.display = 'none';
      $('hud').hidden = false; $('hpbar').hidden = false; $('map').hidden = false; $('hint').hidden = false;
    } else if (m.type === 'full') {
      $('msg').textContent = '가득 찼어요 (최대 ' + m.max + '명).';
    } else if (m.p) onState(m);
  };
  ws.onclose = () => {
    if (myId) { myId = 0; $('join').style.display = 'flex'; }
    $('msg').textContent = '연결이 끊겼어요. 다시 들어와 주세요.';
  };
  ws.onerror = () => { $('msg').textContent = '서버에 연결할 수 없어요.'; };
}
$('go').addEventListener('click', join);
$('name').addEventListener('keydown', (e) => { if (e.key === 'Enter') join(); });

// ---- 작은 지도 ----
const mapCv = $('map'), mg = mapCv.getContext('2d');
const ZONE_COLORS = ['#4f7a45', '#c8a56a', '#5f8fb0', '#55705f', '#8a8a8a', '#7a6a5a', '#dfe8ef', '#a5523a', '#9fb070'];
function drawMap() {
  const S = 180, k = S / 900;
  for (let i = 0; i < 9; i++) { mg.fillStyle = ZONE_COLORS[i]; mg.fillRect((i % 3) * 60, S - (Math.floor(i / 3) + 1) * 60, 60, 60); }
  mg.strokeStyle = 'rgba(0,0,0,.35)';
  mg.strokeRect(0.5, 0.5, S - 1, S - 1);
  for (const [id, e] of players) {
    const px = (e.x + 450) * k, py = S - (e.y + 450) * k;
    mg.fillStyle = id === myId ? '#ffd040' : (e.dead ? '#555' : '#ff4040');
    mg.beginPath(); mg.arc(px, py, id === myId ? 4 : 3, 0, Math.PI * 2); mg.fill();
    if (id === myId) {   // 보는 방향
      mg.strokeStyle = '#ffd040'; mg.beginPath(); mg.moveTo(px, py); mg.lineTo(px + Math.sin(yaw) * 10, py + Math.cos(yaw) * 10); mg.stroke();
    }
  }
}

// ---- 그리기 ----
const ray = new THREE.Raycaster(), DOWN = new THREE.Vector3(0, -1, 0);
function groundUnder(x, z) {   // three 좌표 (x, z) 의 땅 높이 (지도 Terrain)
  if (!terrain) return null;
  ray.set(new THREE.Vector3(x, 500, z), DOWN);
  ray.far = 1000;
  const h = ray.intersectObject(terrain, true);
  return h.length ? h[0].point.y : null;
}
const clock = new THREE.Clock();
let mapTick = 0;
function frame() {
  requestAnimationFrame(frame);
  const dt = Math.min(clock.getDelta(), 0.1);
  const k = 1 - Math.exp(-14 * dt);
  for (const [id, e] of players) {
    const ox = e.x, oy = e.y;
    e.x += (e.tx - e.x) * k; e.y += (e.ty - e.y) * k; e.z += (e.tz - e.z) * k;
    let d = e.tyaw - e.yaw;
    while (d > Math.PI) d -= 2 * Math.PI;
    while (d < -Math.PI) d += 2 * Math.PI;
    e.yaw += d * k;
    e.group.position.set(e.x, e.z, -e.y);   // 엔진(x, y, 높이 z) -> three(x, 높이, -y)
    // 캐릭터는 앞이 -Z 로 만들어져 반 바퀴 돌린다. 내 캐릭터는 동작 중이 아니면 내가 보는 방향을 바로 따른다
    const ry = (id === myId && !e.ac ? yaw : e.yaw) + Math.PI;
    e.model.rotation.set(e.dead ? -Math.PI / 2 : 0, ry, 0, 'YXZ');
    e.model.position.y = e.dead ? 0.25 : 0;
    // 서기/걷기/뛰기: 움직이는 빠르기로 고르고 무게를 천천히 옮긴다
    const speed = Math.hypot(e.x - ox, e.y - oy) / Math.max(dt, 1e-3);
    setLoco(e, e.dead || speed < 0.4 ? 'Idle' : speed < 3.6 ? 'Walk' : 'Run');
    const oneShot = e.oneShot && e.oneShot.isRunning() ? 1 : 0;
    for (const n of ['Idle', 'Walk', 'Run']) {
      const a = e.acts[n];
      if (!a) continue;
      const want = (n === e.loco ? 1 : 0) * (1 - oneShot);
      a.setEffectiveWeight(a.getEffectiveWeight() + (want - a.getEffectiveWeight()) * Math.min(1, dt * 10));
    }
    if (e.acts.Walk) e.acts.Walk.timeScale = Math.max(0.6, Math.min(1.6, speed / 2.5));
    e.mixer.update(dt);
    e.label.visible = id !== myId;
    e.hp.visible = id !== myId && !e.dead;
  }
  const me = players.get(myId);
  if (me) {
    const fx = Math.sin(yaw), fz = Math.cos(yaw);   // 내가 보는 방향 (three)
    let back = 4.6;
    const head = new THREE.Vector3(me.x, me.z + 1.5, -me.y);
    const dir = new THREE.Vector3(-fx * Math.cos(pitch), Math.sin(pitch), -fz * Math.cos(pitch)).normalize();
    ray.set(head, dir); ray.far = back + 0.3;
    const hit = ray.intersectObjects(camBlockers, false);   // 뒤에 벽/나무가 있으면 그 앞까지만 물러난다
    if (hit.length) back = Math.max(0.8, hit[0].distance - 0.3);
    const cx = head.x + dir.x * back, cz = head.z + dir.z * back;
    let cy = head.y + dir.y * back + 0.1;
    const g = groundUnder(cx, cz);
    if (g !== null && cy < g + 0.6) cy = g + 0.6;
    camera.position.set(cx, cy, cz);
    camera.lookAt(me.x, me.z + 1.4, -me.y);
    if ((mapTick += dt) > 0.1) { mapTick = 0; drawMap(); }
  } else {   // 접속 전: 성터 위를 천천히 돈다
    const t = performance.now() / 30000;
    camera.position.set(Math.cos(t) * 260, 160, Math.sin(t) * 260);
    camera.lookAt(0, 0, 0);
  }
  renderer.render(scene, camera);
}
frame();
window.__game2 = { players, get myId() { return myId; }, get state() { return lastState; }, look: (y, p) => { yaw = y; if (p !== undefined) pitch = p; }, act, send, keys };   // 시험용
