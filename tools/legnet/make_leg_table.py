# game2 걷기·뛰기 동작 → 로봇 다리 12관절 정답 표
# 사용: python3 make_leg_table.py <base_anim.txt> <나갈 csv>
#   base_anim.txt = game2 브랜치의 Data/Object/game2/chars/base_parts/base_anim.txt (tools/make_game2_rigs.js 가 만든 파일)
# 로봇 좌표: x 앞, y 왼쪽, z 위. 다리 순서: 엉덩이 yaw(z) → roll(x) → pitch(y) → 무릎 pitch → 발목 pitch → roll
# 표의 부호: 엉덩이_앞뒤 + = 허벅지 앞으로, 무릎 + = 굽힘, 발목_앞뒤 + = 발끝 위로, 벌림(roll)·돌림(yaw) = 왼쪽 좌표계 그대로(왼·오른 부호 반대)
import sys, csv
import numpy as np

L1 = L2 = 0.42                      # 허벅지, 종아리 길이 (m)
SPEED = {'Walk': 1.4, 'Run': 5.0}   # make_game2_rigs.js 의 W.v, R.v
C = np.array([[0, 0, -1.0], [-1, 0, 0], [0, 1, 0]])   # GLB(오른쪽 x, 위 y, 뒤 z) → 로봇 좌표
NAMES = ['엉덩이_돌림', '엉덩이_벌림', '엉덩이_앞뒤', '무릎', '발목_앞뒤', '발목_좌우']

def Rx(a): c, s = np.cos(a), np.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def Ry(a): c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def Rz(a): c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
def quat(q):
    x, y, z, w = np.array(q) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def load(path):
    clips, cur, rest = {}, None, None
    for l in open(path, encoding='utf-8'):
        t = l.split()
        if not t or t[0] in '#': continue
        if t[0] == 'rest': rest = np.array(t[1:], float).reshape(-1, 7)
        elif t[0] == 'clip': cur = clips.setdefault(t[1], {'len': float(t[3]), 'n': int(t[2]), 'f': []})
        elif t[0] not in ('parts', 'parents'): cur['f'].append(np.array(t, float).reshape(-1, 7))
    return rest, clips

def world(rest, frame, k):          # 마디 k 의 로봇 좌표 (회전, 위치)
    R, r = quat(frame[k, 3:]), quat(rest[k, 3:])
    return C @ (R @ r) @ C.T, C @ (R @ rest[k, :3] + frame[k, :3])

def solve(Rp, hip, Rf, ank):        # 골반·발 자세 → 6관절 (라디안), 해석해
    v = Rf.T @ (hip - ank); d = np.linalg.norm(v)
    over = max(0.0, d - (L1 + L2)); d = min(d, L1 + L2)
    k = np.pi - np.arccos(np.clip((L1*L1 + L2*L2 - d*d) / (2*L1*L2), -1, 1))
    u = np.array([0, 0, L2]) + Ry(-k) @ np.array([0, 0, L1])      # 종아리 좌표에서 발목→엉덩이
    ar = np.arctan2(v[1], v[2]); z = np.hypot(v[1], v[2])
    ap = np.arctan2(u[0], u[2]) - np.arctan2(v[0], z)
    H = Rp.T @ Rf @ (Ry(k) @ Ry(ap) @ Rx(ar)).T                   # = Rz(yaw) Rx(roll) Ry(pitch)
    return np.array([np.arctan2(-H[0, 1], H[1, 1]), np.arcsin(np.clip(H[2, 1], -1, 1)), np.arctan2(-H[2, 0], H[2, 2]), k, ap, ar]), over

def fk(Rp, hip, q):                 # 6관절 → 무릎 위치, 발목 위치, 발 회전
    A = Rp @ Rz(q[0]) @ Rx(q[1]) @ Ry(q[2]); kn = hip + A @ [0, 0, -L1]
    B = A @ Ry(q[3]); return kn, kn + B @ [0, 0, -L2], B @ Ry(q[4]) @ Rx(q[5])

SIGN = np.array([1, 1, -1, 1, -1, 1])
LEGS = {'왼': (12, 13, 14, 18), '오른': (15, 16, 17, 19)}

def build(path):
    rest, clips = load(path); rows = []; err = []; sticks = {}
    for c, v in SPEED.items():
        n = clips[c]['n']; assert len(clips[c]['f']) == n
        for i, fr in enumerate(clips[c]['f']):
            Rp, pp = world(rest, fr, 0); row = [c, v, i / n, np.sin(2*np.pi*i/n), np.cos(2*np.pi*i/n)]; st = {}
            for s, (a, b, f, t) in LEGS.items():
                hip, knee, (Rf, ank) = world(rest, fr, a)[1], world(rest, fr, b)[1], world(rest, fr, f)
                q, over = solve(Rp, hip, Rf, ank); kn, an, R2 = fk(Rp, hip, q)
                ang = np.degrees(np.arccos(np.clip((np.trace(R2.T @ Rf) - 1) / 2, -1, 1)))
                err.append([np.linalg.norm(an - ank)*1000, ang, np.linalg.norm(kn - knee)*1000, over*1000])
                row += list(np.degrees(q) * SIGN); st[s] = [hip, kn, an, world(rest, fr, t)[1]]
            rows.append(row); sticks[c, i] = st
    return rows, np.array(err), sticks

HEAD = ['동작', '속도_mps', '박자', 'sin', 'cos'] + [f'{s}_{n}' for s in LEGS for n in NAMES]
if __name__ == '__main__':
    rows, err, _ = build(sys.argv[1])
    with open(sys.argv[2], 'w', newline='', encoding='utf-8-sig') as f:
        w = csv.writer(f); w.writerow(HEAD)
        for r in rows: w.writerow([r[0], r[1]] + [f'{x:.4f}' for x in r[2:5]] + [f'{x:.2f}' for x in r[5:]])
    print('행', len(rows), '최대 오차 [발목 mm, 발 각도 deg, 무릎 mm, 다리길이 초과 mm]', err.max(0).round(3))
