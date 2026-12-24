# 정답 표 그림(HTML) 만들기: python3 make_leg_fig.py <base_anim.txt> <나갈 html> <글꼴 woff2>
import sys
import numpy as np
from make_leg_table import build
rows, _, sticks = build(sys.argv[1])
BL, OR, INK, SUB, GRID = '#257de0', '#f47230', '#191919', '#666666', '#e1e0d9'
o = []
def T(x, y, s, sz=14, c=INK, a='start', w=400): o.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{sz}" fill="{c}" text-anchor="{a}" font-weight="{w}">{s}</text>')
def P(pts, c, w=2): o.append(f'<polyline points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in pts)}" fill="none" stroke="{c}" stroke-width="{w}" stroke-linecap="round" stroke-linejoin="round"/>')
T(40, 44, '정답 데이터: 걷기 29장 + 뛰기 20장을 로봇 다리 각도로 바꾼 것', 22, w=700)
o.append(f'<line x1="40" y1="70" x2="64" y2="70" stroke="{BL}" stroke-width="4"/><line x1="130" y1="70" x2="154" y2="70" stroke="{OR}" stroke-width="4"/>')
T(72, 75, '왼다리', 14); T(162, 75, '오른다리', 14); T(250, 75, '박자 0 = 왼발이 땅에 닿는 순간. 다리 그림은 옆에서 본 모습이고 오른쪽이 앞', 14, SUB)
for ci, (c, name) in enumerate([('Walk', '걷기 1.4 m/s'), ('Run', '뛰기 5.0 m/s')]):
    X = 40 + ci * 620; R = [r for r in rows if r[0] == c]; n = len(R)
    T(X, 112, name, 17, w=700)
    for j in range(5):                                   # 옆에서 본 다리
        i = round(j * n / 5) % n; cx = X + 75 + j * 108; gy = 272; S = 130
        o.append(f'<line x1="{cx-50}" y1="{gy}" x2="{cx+50}" y2="{gy}" stroke="#c3c2b7"/>')
        for s, col in (('오른', OR), ('왼', BL)):
            q = [(cx + p[0] * S, gy - p[2] * S) for p in sticks[c, i][s]]; P(q, col, 4)
            for x, y in q[:3]: o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="4" fill="{col}" stroke="#ffffff" stroke-width="1.5"/>')
        T(cx, gy + 20, f'박자 {R[i][2]:.2f}', 13, SUB, 'middle')
    for k, (jn, idx, lo, hi) in enumerate([('엉덩이 앞뒤 (+ 앞으로)', 2, -30, 90), ('무릎 (+ 굽힘)', 3, -30, 90), ('발목 앞뒤 (+ 발끝 위로)', 4, -30, 90)]):
        y0 = 340 + k * 190; h = 130; x0 = X + 40; w = 510
        fy = lambda v: y0 + h - (v - lo) / (hi - lo) * h
        T(X, y0 - 12, jn, 15, w=600)
        for v in (-30, 0, 30, 60, 90):
            o.append(f'<line x1="{x0}" y1="{fy(v):.1f}" x2="{x0+w}" y2="{fy(v):.1f}" stroke="{"#c3c2b7" if v == 0 else GRID}"/>'); T(x0 - 8, fy(v) + 4, f'{v}°', 12, SUB, 'end')
        for b in (0, .25, .5, .75, 1): T(x0 + b * w, y0 + h + 18, f'{b:g}', 12, SUB, 'middle')
        for off, col in ((11, OR), (5, BL)):
            P([(x0 + (i / n) * w, fy(R[i % n][off + idx])) for i in range(n + 1)], col)
            for i in range(n): o.append(f'<circle cx="{x0+i/n*w:.1f}" cy="{fy(R[i][off+idx]):.1f}" r="2.6" fill="{col}"/>')
    T(X + 295, 900, '박자 (한 주기)', 13, SUB, 'middle')
open(sys.argv[2], 'w', encoding='utf-8').write(f'<meta charset="utf-8"><style>@font-face{{font-family:K;src:url("file://{sys.argv[3]}")}}body{{margin:0;background:#ffffff}}text{{font-family:K}}</style><svg width="1240" height="920" xmlns="http://www.w3.org/2000/svg">{"".join(o)}</svg>')
