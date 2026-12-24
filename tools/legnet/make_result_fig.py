# 학습 결과 그림: python3 make_result_fig.py <표.csv> <시드1 폴더> <시드2 폴더> <시드3 폴더> <나갈 html> <글꼴 woff2>
#   시드1 폴더에는 pred_full.csv 와 pred_nophase.csv 가 있어야 한다
import sys, csv
import numpy as np
from make_leg_table import fk, SIGN
def pred(p):
    A = np.array([[float(x) for x in r] for r in list(csv.reader(open(p)))[1:]]); return {v: A[A[:, 0] == v][:, 1:] for v in np.unique(A[:, 0])}
tab = np.array([[float(x) for x in r[1:]] for r in list(csv.reader(open(sys.argv[1], encoding='utf-8-sig')))[1:]])
S = [pred(d + '/pred_full.csv') for d in sys.argv[2:5]]; NP = pred(sys.argv[2] + '/pred_nophase.csv')
C = ['#257de0', '#f47230', '#00b894']; INK, SUB, GRID = '#191919', '#666666', '#e1e0d9'; o = []
def T(x, y, s, sz=14, c=INK, a='start', w=400): o.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{sz}" fill="{c}" text-anchor="{a}" font-weight="{w}">{s}</text>')
def P(pts, c, w=2, d=''): o.append(f'<polyline points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in pts)}" fill="none" stroke="{c}" stroke-width="{w}" stroke-dasharray="{d}" stroke-linecap="round" stroke-linejoin="round"/>')
T(40, 44, '배운 속도는 잘 따라 그리고, 안 배운 3 m/s는 시작 가중치마다 다르게 짐작한다', 22, w=700)
def leg(kn_q, side):   # 골반을 세워 둔 채 옆에서 본 다리
    hip = np.array([0, .1 * side, .92]); q = np.radians(kn_q) * SIGN; kn, an, R = fk(np.eye(3), hip, q); return [hip, kn, an, an + R @ [.09, 0, -.08]]
for ci, (v, name) in enumerate([(1.4, '걷기 1.4 m/s (배움)'), (5.0, '뛰기 5.0 m/s (배움)'), (3.0, '3.0 m/s (안 배움)')]):
    X = 40 + ci * 410; x0, w, y0, h = X + 44, 320, 160, 230; fy = lambda a: y0 + h - (a + 30) / 150 * h
    T(X, 88, name, 17, w=700); T(X, 142, '왼무릎 각도 (+ 굽힘)', 14, w=600)
    for a in (-30, 0, 30, 60, 90, 120):
        o.append(f'<line x1="{x0}" y1="{fy(a):.1f}" x2="{x0+w}" y2="{fy(a):.1f}" stroke="{"#c3c2b7" if a == 0 else GRID}"/>'); T(x0 - 8, fy(a) + 4, f'{a}°', 12, SUB, 'end')
    for b in (0, .5, 1): T(x0 + b * w, y0 + h + 18, f'{b:g}', 12, SUB, 'middle')
    T(x0 + w / 2, y0 + h + 36, '박자', 12, SUB, 'middle')
    line = lambda M, c, wd=2, d='': P([(x0 + i / 100 * w, fy(M[i % 100, 4])) for i in range(101)], c, wd, d)
    if v != 3.0:
        line(NP[v], '#9c9c9c', 2, '6 5'); line(S[0][v], C[0])
        for r in tab[tab[:, 0] == v]: o.append(f'<circle cx="{x0+r[1]*w:.1f}" cy="{fy(r[4+3]):.1f}" r="4" fill="none" stroke="{INK}" stroke-width="1.5"/>')
        lx = X
        for t, c, d in (('정답', None, ''), ('신경망', C[0], ''), ('박자를 뺀 신경망', '#9c9c9c', '6 5')):
            if c: P([(lx, 112), (lx + 22, 112)], c, 3, d)
            else: o.append(f'<circle cx="{lx+11}" cy="112" r="4" fill="none" stroke="{INK}" stroke-width="1.5"/>')
            T(lx + 28, 117, t, 13); lx += 28 + 14 * len(t) + 14
    else:
        for i in range(3): line(S[i][v], C[i]); P([(X + i * 95, 112), (X + i * 95 + 22, 112)], C[i], 3); T(X + i * 95 + 28, 117, f'학습 {i+1}', 13)
    for row in range(3 if v == 3.0 else 1):                       # 다리 그림
        for j in range(4):
            cx, gy, s = X + 60 + j * 95, 600 + row * 150, 115; o.append(f'<line x1="{cx-42}" y1="{gy}" x2="{cx+42}" y2="{gy}" stroke="#c3c2b7"/>')
            r = S[row][v][j * 25]
            for q, sd, c in ((r[7:13], -1, '#b5b5b5'), (r[1:7], 1, C[row])):
                L = [(cx + p[0] * s, gy - p[2] * s) for p in leg(q, sd)]; P(L, c, 4)
            if row == 0: T(cx, 470, f'박자 {j*.25:g}', 13, SUB, 'middle')
T(40, 640, '다리 그림: 옆에서 본 모습, 오른쪽이 앞, 색 = 왼다리, 회색 = 오른다리. 골반은 세워 고정했다.', 13, SUB)
T(40, 662, '3 m/s의 세 줄은 시작 가중치만 바꿔 따로 학습한 신경망 세 개다.', 13, SUB)
open(sys.argv[5], 'w', encoding='utf-8').write(f'<meta charset="utf-8"><style>@font-face{{font-family:K;src:url("file://{sys.argv[6]}")}}body{{margin:0;background:#fff}}text{{font-family:K}}</style><svg width="1270" height="920" xmlns="http://www.w3.org/2000/svg">{"".join(o)}</svg>')
