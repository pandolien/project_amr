#!/usr/bin/env python3
"""human.glb (뼈대가 있는 군인) 를 엔진(Qt) 뷰어용 '마디 인형'으로 구워 낸다.
엔진은 뼈대 애니메이션을 못 그리므로, 몸을 14 마디(몸통, 머리, 좌우 위팔/아래팔/손, 좌우 허벅지/종아리/발)로 나눠 마디마다 모델 하나로 내보내고,
Idle/Walk/Run 동작에서 마디마다 프레임별 자세(이동 + 회전)를 적은 표(human_anim.txt)를 함께 낸다. 엔진이 매 틱 이 표대로 마디들을 움직인다.
사용: python3 tools/bake_human_parts.py Data/Object/villagers/human.glb Data/Object/villagers/human_parts
      (미리보기) ... human.glb 출력폴더 --preview Walk 10 /tmp/pose.glb   # 그 프레임의 자세를 하나의 glb 로 합쳐 낸다
모든 좌표는 GLB 좌표(위 +Y, 앞 +Z), 키 1.75 m, 발이 y=0."""
import json, struct, sys, os, math
import numpy as np

src, outdir = sys.argv[1], sys.argv[2]
preview = None
if '--preview' in sys.argv:
    i = sys.argv.index('--preview'); preview = (sys.argv[i + 1], int(sys.argv[i + 2]), sys.argv[i + 3])
d = open(src, 'rb').read()
jl = struct.unpack('<I', d[12:16])[0]
j = json.loads(d[20:20 + jl])
bin_ = bytearray(d[20 + jl + 8:])
CT = {5126: ('<f4', 4), 5125: ('<u4', 4), 5123: ('<u2', 2), 5121: ('<u1', 1)}
NC = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4, 'MAT4': 16}

def acc(i):
    a = j['accessors'][i]; bv = j['bufferViews'][a['bufferView']]
    dt, sz = CT[a['componentType']]; n = NC[a['type']]
    off = bv.get('byteOffset', 0) + a.get('byteOffset', 0); stride = bv.get('byteStride', 0) or n * sz
    return np.ndarray((a['count'], n), dtype=np.dtype(dt), buffer=bin_, offset=off, strides=(stride, sz))

nodes = j['nodes']
parent = {}
for i, n in enumerate(nodes):
    for c in n.get('children', []): parent[c] = i

def qmat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

def trs_mat(t, q, s):
    M = np.eye(4); M[:3, :3] = qmat(q) * np.array(s); M[:3, 3] = t
    return M

def mat_quat(R):   # 회전 행렬 -> (x, y, z, w)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1) * 2; return np.array([(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s])
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2; return np.array([0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s])
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2; return np.array([(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s])
    s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2; return np.array([(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s])

def slerp(a, b, t):
    dot = float(np.dot(a, b))
    if dot < 0: b = -b; dot = -dot
    if dot > 0.9995:
        r = a + (b - a) * t; return r / np.linalg.norm(r)
    th = math.acos(dot); return (a * math.sin((1 - t) * th) + b * math.sin(t * th)) / math.sin(th)

base_local = [(np.array(n.get('translation', [0, 0, 0]), float), np.array(n.get('rotation', [0, 0, 0, 1]), float), np.array(n.get('scale', [1, 1, 1]), float)) for n in nodes]
def clip_world(clip, t):   # 시각 t 의 모든 노드 월드 행렬
    local = list(base_local)
    for ch in clip['channels']:
        tg = ch['target']; sm = clip['samplers'][ch['sampler']]
        if tg['path'] not in ('translation', 'rotation', 'scale'): continue
        ts = acc(sm['input'])[:, 0].astype(float); vs = acc(sm['output']).astype(float)
        k = int(np.searchsorted(ts, t, side='right')) - 1
        if k < 0: v = vs[0]
        elif k >= len(ts) - 1: v = vs[-1]
        else:
            u = (t - ts[k]) / max(ts[k + 1] - ts[k], 1e-9)
            v = slerp(vs[k], vs[k + 1], u) if tg['path'] == 'rotation' else vs[k] + (vs[k + 1] - vs[k]) * u
        tr, q, s = local[tg['node']]
        local[tg['node']] = (v, q, s) if tg['path'] == 'translation' else ((tr, v, s) if tg['path'] == 'rotation' else (tr, q, v))
    world = {}
    def W(i):
        if i not in world:
            m = trs_mat(*local[i]); world[i] = (W(parent[i]) @ m) if i in parent else m
        return world[i]
    for i in range(len(nodes)): W(i)
    return world

skin = j['skins'][0]
joints = skin['joints']
ibm = acc(skin['inverseBindMatrices']).astype(float).reshape(-1, 4, 4).transpose(0, 2, 1)

GROUPS = ['hips', 'head', 'LArm', 'LFore', 'LHand', 'RArm', 'RFore', 'RHand', 'LUpLeg', 'LLeg', 'LFoot', 'RUpLeg', 'RLeg', 'RFoot']
def group_of(name):
    n = name.replace('mixamorig:', '')
    for side, o in (('Left', 0), ('Right', 3)):
        if n.startswith(side):
            r = n[len(side):]
            if r.startswith('UpLeg'): return 8 + 3 * (o // 3)
            if r.startswith('Leg'): return 9 + 3 * (o // 3)
            if r.startswith('Foot') or r.startswith('ToeBase'): return 10 + 3 * (o // 3)
            if r.startswith('ForeArm'): return 3 + o
            if r.startswith('Hand'): return 4 + o
            if r.startswith('Shoulder') or r.startswith('Arm'): return 2 + o
    if n.startswith('Neck') or n.startswith('Head'): return 1
    return 0
jgroup = [group_of(nodes[k]['name']) for k in joints]
# 마디마다 움직임을 따라갈 대표 뼈: 그 마디에서 가장 위쪽(몸 중심에 가까운) 뼈
rep = {}
for gi in range(len(GROUPS)):
    rep[gi] = [ji for ji, g in enumerate(jgroup) if g == gi][0]
def find(suffix): return [ji for ji in range(len(joints)) if nodes[joints[ji]]['name'].endswith(suffix)][0]
rep[1] = find(':Neck')                                      # 머리 마디는 목뼈를 따른다 (목 + 머리)
rep[2] = find(':LeftArm'); rep[5] = find(':RightArm')       # 위팔 마디는 어깨뼈가 아니라 위팔뼈를 따른다

clips = {a['name']: a for a in j['animations'] if a['name'] in ('Idle', 'Walk', 'Run')}
def clip_len(c): return max(acc(s['input'])[-1, 0] for s in c['samplers'])

# 바닥에 선 자세(Idle 0 초)의 키로 크기와 발 높이를 맞춘다. 앞(-Z)을 +Z 로 돌린다
w0 = clip_world(clips['Idle'], 0.0)
jm0 = np.array([w0[k] @ ibm[i] for i, k in enumerate(joints)])
def skin_pos(P, J, Wt, jm):
    p0 = np.hstack([P.astype(float), np.ones((len(P), 1))]); out = np.zeros((len(P), 3))
    for k in range(4): out += Wt[:, k:k + 1] * np.einsum('nij,nj->ni', jm[J[:, k]], p0)[:, :3]
    return out
ymin, ymax = 1e9, -1e9
prims = []
for ni, n in enumerate(nodes):
    if 'mesh' not in n or 'skin' not in n: continue
    pr = j['meshes'][n['mesh']]['primitives'][0]
    P = acc(pr['attributes']['POSITION']); N = acc(pr['attributes']['NORMAL']); UV = acc(pr['attributes']['TEXCOORD_0'])
    J = acc(pr['attributes']['JOINTS_0']).astype(int); Wt = acc(pr['attributes']['WEIGHTS_0']).astype(float); I = acc(pr['indices'])[:, 0].astype(int)
    o = skin_pos(P, J, Wt, jm0); ymin = min(ymin, o[:, 1].min()); ymax = max(ymax, o[:, 1].max())
    prims.append(dict(P=P.astype(float), N=N.astype(float), UV=UV.astype(float), J=J, W=Wt, I=I, mat=pr['material']))
s = 1.75 / (ymax - ymin)
Cf = np.eye(4); Cf[:3, :3] = np.diag([-1, 1, -1]) * s; Cf[:3, 3] = [0, -s * ymin, 0]   # 앞 뒤집기(Y 축 180 도) + 크기 + 발이 y=0
Cinv = np.linalg.inv(Cf)
print('height %.3f scale %.4f' % (ymax - ymin, s))

# 마디별 형상: 정점의 가장 큰 가중치 뼈가 속한 마디. 삼각형은 다수결
def part_geometry():
    parts = [[] for _ in GROUPS]
    for pi, pr in enumerate(prims):
        top = pr['J'][np.arange(len(pr['J'])), np.argmax(pr['W'], axis=1)]
        vg = np.array([jgroup[t] for t in top])
        if pi == 1: vg[:] = 1   # 바이저는 머리
        tri = pr['I'].reshape(-1, 3)
        for t in tri:
            g = np.bincount(vg[t], minlength=len(GROUPS)).argmax()
            parts[g].append((pi, t))
    return parts
parts = part_geometry()

def build_part(gi, transform=None):
    pos, nor, uv, idx, rng = [], [], [], [], []
    for pi in range(len(prims)):
        pr = prims[pi]; remap = {}; first = len(idx)
        for (pj, t) in parts[gi]:
            if pj != pi: continue
            for v in t:
                if v not in remap:
                    remap[v] = len(pos) - 0
                    p = Cf @ (R0[gi] @ np.append(pr['P'][v], 1.0)); pos.append(p[:3]); nr = Cf[:3, :3] @ R0[gi][:3, :3] @ pr['N'][v]; nor.append(nr / max(np.linalg.norm(nr), 1e-9)); uv.append(pr['UV'][v])
                idx.append(remap[v])
        rng.append((first, len(idx), pr['mat']))
    return np.array(pos), np.array(nor), np.array(uv), np.array(idx), rng

def pad4(b): return b + b'\0' * (-len(b) % 4)
def write_glb(path, geoms):   # geoms: [(pos, nor, uv, idx, rng)]
    img = j['images'][1]; ibv = j['bufferViews'][img['bufferView']]
    jpeg = bytes(bin_[ibv.get('byteOffset', 0): ibv.get('byteOffset', 0) + ibv['byteLength']])
    binb = bytearray(pad4(jpeg)); bvs = [{'buffer': 0, 'byteOffset': 0, 'byteLength': len(jpeg)}]; accs = []; prim_list = []
    def add(arr, ct, typ, target=None):
        nonlocal binb
        raw = pad4(arr.tobytes()); bvs.append({'buffer': 0, 'byteOffset': len(binb), 'byteLength': len(arr.tobytes()), **({'target': target} if target else {})}); binb += raw
        a = {'bufferView': len(bvs) - 1, 'componentType': ct, 'count': len(arr), 'type': typ}
        if typ == 'VEC3' and ct == 5126 and target == 34962 and arr.shape[1] == 3: a['min'] = arr.min(0).tolist(); a['max'] = arr.max(0).tolist()
        accs.append(a); return len(accs) - 1
    for (pos, nor, uv, idx, rng) in geoms:
        if len(idx) == 0: continue
        pa = add(pos.astype('<f4'), 5126, 'VEC3', 34962); na = add(nor.astype('<f4'), 5126, 'VEC3', 34962); ua = add(uv.astype('<f4'), 5126, 'VEC2', 34962)
        for (a0, a1, mat) in rng:
            if a1 == a0: continue
            ia = add(idx[a0:a1].astype('<u4'), 5125, 'SCALAR', 34963)
            prim_list.append({'attributes': {'POSITION': pa, 'NORMAL': na, 'TEXCOORD_0': ua}, 'indices': ia, 'material': mat, 'mode': 4})
    mats = []
    for m in j['materials']:
        mm = json.loads(json.dumps(m)); mm.pop('normalTexture', None); mm['pbrMetallicRoughness']['baseColorTexture'] = {'index': 0, 'texCoord': 0}; mats.append(mm)
    doc = {'asset': {'version': '2.0'}, 'scene': 0, 'scenes': [{'nodes': [0]}], 'nodes': [{'mesh': 0, 'name': os.path.basename(path)}],
           'meshes': [{'primitives': prim_list}], 'materials': mats, 'textures': [{'sampler': 0, 'source': 0}],
           'samplers': [j['samplers'][j['textures'][1]['sampler']]], 'images': [{'bufferView': 0, 'mimeType': 'image/jpeg'}],
           'bufferViews': bvs, 'accessors': accs, 'buffers': [{'byteLength': len(binb)}]}
    js = json.dumps(doc, separators=(',', ':')).encode(); js += b' ' * (-len(js) % 4)
    open(path, 'wb').write(b'glTF' + struct.pack('<II', 2, 12 + 8 + len(js) + 8 + len(binb)) + struct.pack('<I', len(js)) + b'JSON' + js + struct.pack('<I', len(binb)) + b'BIN\0' + bytes(binb))

R0 = {gi: jm0[rep[gi]] for gi in range(len(GROUPS))}   # 마디를 만든 기준 자세 = Idle 0 초 (T 자세가 아니라 서 있는 자세)
def rel_pose(world, gi):   # 마디의 지금 자세 = Cf * (W_j * IBM_j) * R0^-1 * Cf^-1
    ji = rep[gi]; m = Cf @ (world[joints[ji]] @ ibm[ji]) @ np.linalg.inv(R0[gi]) @ Cinv
    return m

if preview:
    cname, fr, outp = preview; c = clips[cname]; L = clip_len(c); t = (fr / 24.0) % L
    wf = clip_world(c, t); geoms = []
    for gi in range(len(GROUPS)):
        pos, nor, uv, idx, rng = build_part(gi); M = rel_pose(wf, gi)
        if len(pos): pos = (M @ np.hstack([pos, np.ones((len(pos), 1))]).T).T[:, :3]; nor = (M[:3, :3] @ nor.T).T
        geoms.append((pos, nor, uv, idx, rng))
    write_glb(outp, geoms); print('preview', outp); sys.exit(0)

os.makedirs(outdir, exist_ok=True)
for gi in range(len(GROUPS)):
    write_glb(os.path.join(outdir, 'p%d.glb' % gi), [build_part(gi)])
FPS = 24
lines = ['# human_anim.txt: tools/bake_human_parts.py 가 만든다. 마디 %d 개 (%s)' % (len(GROUPS), ' '.join(GROUPS)), 'parts %d' % len(GROUPS)]
for name in ('Idle', 'Walk', 'Run'):
    c = clips[name]; L = clip_len(c); nf = max(2, int(round(L * FPS)))
    lines.append('clip %s %d %.4f' % (name, nf, L))
    for f in range(nf):
        wf = clip_world(c, L * f / nf)   # 마지막 프레임은 처음으로 이어진다 (순환)
        row = []
        for gi in range(len(GROUPS)):
            M = rel_pose(wf, gi); q = mat_quat(M[:3, :3] / np.linalg.norm(M[:3, 0])); t = M[:3, 3]
            row += ['%.4f' % v for v in list(t) + list(q)]
        lines.append(' '.join(row))
open(os.path.join(outdir, 'human_anim.txt'), 'w').write('\n'.join(lines) + '\n')
print('wrote', outdir, 'parts', len(GROUPS), 'clips', {k: (int(round(clip_len(clips[k]) * FPS)), round(float(clip_len(clips[k])), 2)) for k in clips})
