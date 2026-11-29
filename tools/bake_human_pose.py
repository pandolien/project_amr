#!/usr/bin/env python3
"""human.glb (뼈대가 있는 군인) 의 Idle 첫 장면 자세를 정점에 구워 뼈대 없는 human_idle.glb 로 내보낸다.
데스크톱 엔진 뷰어는 뼈대 애니메이션을 못 그리므로, 웹과 같은 군인을 가만히 선 자세로 올리기 위한 도구다.
키 1.75 m 로 맞추고 앞을 +Z 로 돌린다 (엔진의 접속자 모델 규칙).  사용: python3 tools/bake_human_pose.py Data/Object/villagers/human.glb Data/Object/villagers/human_idle.glb"""
import json, struct, sys
import numpy as np

src, dst = sys.argv[1], sys.argv[2]
d = open(src, 'rb').read()
jl = struct.unpack('<I', d[12:16])[0]
j = json.loads(d[20:20 + jl])
bs = 20 + jl + 8
bin_ = bytearray(d[bs:])
CT = {5126: ('<f4', 4), 5125: ('<u4', 4), 5123: ('<u2', 2), 5121: ('<u1', 1)}
NC = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4, 'MAT4': 16}

def acc_view(i):
    a = j['accessors'][i]; bv = j['bufferViews'][a['bufferView']]
    dt, sz = CT[a['componentType']]; n = NC[a['type']]
    off = bv.get('byteOffset', 0) + a.get('byteOffset', 0); stride = bv.get('byteStride', 0) or n * sz
    arr = np.ndarray((a['count'], n), dtype=np.dtype(dt), buffer=bin_, offset=off, strides=(stride, sz))
    return arr

def trs(n):
    t = np.array(n.get('translation', [0, 0, 0]), float); q = np.array(n.get('rotation', [0, 0, 0, 1]), float); s = np.array(n.get('scale', [1, 1, 1]), float)
    return t, q, s

def mat(t, q, s):
    x, y, z, w = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    M = np.eye(4); M[:3, :3] = R * s; M[:3, 3] = t
    return M

nodes = j['nodes']
local = [trs(n) for n in nodes]
idle = [a for a in j['animations'] if a['name'] == 'Idle'][0]
for ch in idle['channels']:   # 첫 키 값
    tgt = ch['target']; smp = idle['samplers'][ch['sampler']]
    if tgt['path'] not in ('translation', 'rotation', 'scale'): continue
    v = acc_view(smp['output'])[0].astype(float)
    t, q, s = local[tgt['node']]
    local[tgt['node']] = (v, q, s) if tgt['path'] == 'translation' else ((t, v, s) if tgt['path'] == 'rotation' else (t, q, v))
parent = {}
for i, n in enumerate(nodes):
    for c in n.get('children', []): parent[c] = i
world = {}
def W(i):
    if i not in world:
        m = mat(*local[i]); world[i] = (W(parent[i]) @ m) if i in parent else m
    return world[i]

ymin, ymax = 1e9, -1e9
baked = []
for ni, n in enumerate(nodes):
    if 'mesh' not in n or 'skin' not in n: continue
    sk = j['skins'][n['skin']]
    ibm = acc_view(sk['inverseBindMatrices']).astype(float).reshape(-1, 4, 4).transpose(0, 2, 1)   # 열 우선 -> 행렬
    jm = np.array([W(jn) @ ibm[k] for k, jn in enumerate(sk['joints'])])
    pr = j['meshes'][n['mesh']]['primitives'][0]['attributes']
    P = acc_view(pr['POSITION']); N = acc_view(pr['NORMAL']); J = acc_view(pr['JOINTS_0']).astype(int); Wt = acc_view(pr['WEIGHTS_0']).astype(float)
    p0 = np.hstack([P.astype(float), np.ones((len(P), 1))])
    out = np.zeros((len(P), 3)); outn = np.zeros((len(P), 3))
    for k in range(4):
        m = jm[J[:, k]]
        out += Wt[:, k:k + 1] * np.einsum('nij,nj->ni', m, p0)[:, :3]
        outn += Wt[:, k:k + 1] * np.einsum('nij,nj->ni', m[:, :3, :3], N.astype(float))
    ymin = min(ymin, out[:, 1].min()); ymax = max(ymax, out[:, 1].max())
    baked.append((ni, pr, out, outn))
height = ymax - ymin
s = 1.75 / height
print('height %.3f -> scale %.4f' % (height, s))
for ni, pr, out, outn in baked:   # 메시 노드의 로컬 좌표로 되돌려 쓴다 (스킨이 없는 일반 메시로 취급되게)
    inv = np.linalg.inv(W(ni))
    loc = (inv @ np.hstack([out, np.ones((len(out), 1))]).T).T[:, :3]
    ln = (np.linalg.inv(W(ni)[:3, :3]).T @ outn.T).T
    ln /= np.maximum(np.linalg.norm(ln, axis=1, keepdims=True), 1e-9)
    acc_view(pr['POSITION'])[:] = loc.astype('<f4'); acc_view(pr['NORMAL'])[:] = ln.astype('<f4')
    a = j['accessors'][pr['POSITION']]; a['min'] = loc.min(0).tolist(); a['max'] = loc.max(0).tolist()
    pr.pop('JOINTS_0', None); pr.pop('WEIGHTS_0', None)
    nodes[ni].pop('skin', None)
j.pop('skins', None); j['animations'] = []
root = nodes[0]
qx = np.array([-0.7071067690849304, 0, 0, 0.7071067690849304])
qy = np.array([0, 1.0, 0, 0])   # Y 축 180 도: 앞(-Z) 을 +Z 로
def qmul(a, b):
    x1, y1, z1, w1 = a; x2, y2, z2, w2 = b
    return [w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2]
root['rotation'] = qmul(qy, qx)
root['scale'] = [0.01 * s] * 3
root['translation'] = [0.0, float(-s * ymin), 0.0]
js = json.dumps(j, separators=(',', ':')).encode()
js += b' ' * (-len(js) % 4)
bb = bytes(bin_) + b'\0' * (-len(bin_) % 4)
open(dst, 'wb').write(b'glTF' + struct.pack('<II', 2, 12 + 8 + len(js) + 8 + len(bb)) + struct.pack('<I', len(js)) + b'JSON' + js + struct.pack('<I', len(bb)) + b'BIN\0' + bb)
print('wrote', dst)
