import math, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Circle, Rectangle, Wedge, Polygon
fm.fontManager.addfont('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc')
plt.rcParams['font.family'] = 'WenQuanYi Zen Hei'
rng = np.random.default_rng(3)
S = 900; C = (450, 450)
fig, ax = plt.subplots(figsize=(11, 12.4), dpi=120)
ax.set_xlim(0, S); ax.set_ylim(0, S); ax.set_aspect('equal')

def pol(r, deg): a = math.radians(deg); return (C[0]+r*math.cos(a), C[1]+r*math.sin(a))

# 지형 높이: 바깥 낮고, 대각선 방향(강한 보스 산)이 높음
X, Y = np.meshgrid(np.linspace(0, S, 360), np.linspace(0, S, 360))
Z = 6*np.sin(X/41)*np.cos(Y/53)
for d in (45, 135, 225, 315):
    x, y = pol(230, d); Z += 55*np.exp(-((X-x)**2+(Y-y)**2)/(2*65**2))
for d in (0, 90, 180, 270):          # 능선: 바깥 링과 가운데 링 사이 일부를 막음
    for r in (300, 340):
        x, y = pol(r, d+22); Z += 30*np.exp(-((X-x)**2+(Y-y)**2)/(2*22**2))
        x, y = pol(r, d-22); Z += 30*np.exp(-((X-x)**2+(Y-y)**2)/(2*22**2))
ax.contourf(X, Y, Z, levels=[-20, 12, 24, 36, 48, 300], colors=['#e9f0d8', '#dde6c4', '#cfd8b0', '#bfc39a', '#a7a17f'])
ax.contour(X, Y, Z, levels=[24, 36, 48], colors='#8f8a6a', linewidths=.5, alpha=.6)

# 고리 표시
for r, lab in [(380, ''), (250, ''), (115, '')]:
    ax.add_patch(Circle(C, r, fill=False, ls=(0, (6, 5)), ec='#7d6608', lw=1, alpha=.55, zorder=3))
ax.text(450, 872, '바깥 고리: 잡파밍 지역 (안전, 상자 많음) · 가운데 고리: 보스·잡몹 지역 · 해자 안: 전장', ha='center', fontsize=10, color='#7d6608', weight='bold', zorder=9, bbox=dict(boxstyle='round,pad=.2', fc='white', ec='none', alpha=.85))

# 숲·마을 (바깥 고리)
def forest(cx, cy, r, n):
    for _ in range(n):
        a = rng.uniform(0, 2*math.pi); d = r*math.sqrt(rng.uniform())
        ax.add_patch(Circle((cx+d*math.cos(a), cy+d*math.sin(a)), rng.uniform(6, 11), color='#4f7f3a', alpha=.5, lw=0, zorder=3))
loot = [(0, '어촌'), (25, '풍차 언덕'), (65, '포도밭'), (90, '수도원'), (115, '폐허 농가'), (155, '사냥꾼 숲'),
        (180, '버려진 마을'), (205, '묘지'), (245, '목장'), (270, '시장 터'), (295, '벌목장'), (335, '약초 계곡')]
for d, name in loot:
    x, y = pol(345 + 25*((d//25) % 2), d)
    forest(*pol(395, d+12), 28, 14)
    ax.plot(x, y, 's', ms=11, color='#c49a6c', mec='k', mew=.6, zorder=7)
    ax.text(x, y-20, name, ha='center', fontsize=8, zorder=8, bbox=dict(boxstyle='round,pad=.12', fc='white', ec='none', alpha=.75))

# 가운데 고리: 대각선 = 강한 보스, 변 방향 = 쉬운 보스 + 잡몹
strong = {45: '용의 둥지', 135: '거인의 무덤', 225: '흑기사 요새', 315: '늑대왕 동굴'}
for d, n in strong.items():
    x, y = pol(225, d)
    ax.add_patch(Wedge(C, 280, d-17, d+17, width=110, color='#c0392b', alpha=.17, zorder=3))
    ax.plot(x, y, '*', ms=30, color='#7b241c', mec='k', zorder=7)
    ax.text(x, y-30, f'{n}\n(강한 보스)', ha='center', fontsize=9, weight='bold', color='#7b241c', zorder=8,
            bbox=dict(boxstyle='round,pad=.15', fc='white', ec='none', alpha=.8))
easy = {0: ('광산', '마녀의 늪'), 90: ('도적 야영지', '산적 두목'), 180: ('거미 굴', '거미 여왕'), 270: ('고블린 부락', '고블린 족장')}
for d, (area, boss) in easy.items():
    ax.add_patch(Wedge(C, 280, d-25, d+25, width=110, color='#d35400', alpha=.15, zorder=3))
    for k in (-14, 0, 14):
        ax.plot(*pol(250, d+k), 'o', ms=10, color='#a04000', mec='k', mew=.6, zorder=7)
    x, y = pol(195, d)
    ax.plot(x, y, '*', ms=19, color='#e67e22', mec='k', zorder=7)
    ax.text(x, y+16, f'{area}\n{boss}(쉬운 보스)', ha='center', fontsize=8, color='#a04000', zorder=8,
            bbox=dict(boxstyle='round,pad=.12', fc='white', ec='none', alpha=.8))

# 해자(강) + 다리 4개
th = np.linspace(0, 2*math.pi, 400)
rr = 128 + 6*np.sin(5*th)
ax.fill(np.r_[C[0]+(rr+9)*np.cos(th), C[0]+(rr-9)*np.cos(th[::-1])],
        np.r_[C[1]+(rr+9)*np.sin(th), C[1]+(rr-9)*np.sin(th[::-1])], color='#7fb3d5', zorder=4)
for d in (0, 90, 180, 270):
    x, y = pol(128, d)
    ax.add_patch(Rectangle((x-11, y-11), 22, 22, angle=0, color='#8b5a2b', zorder=6))
# 중앙 성터
ax.add_patch(Circle(C, 105, color='#b59ad1', alpha=.4, zorder=4))
for a in range(0, 360, 40):
    x, y = pol(70, a); ax.add_patch(Rectangle((x-8, y-4), 16, 8, angle=a, color='#6e5a7e', zorder=6))
ax.plot(*C, 'h', ms=26, color='#5b2c6f', mec='k', zorder=7)
ax.text(450, 400, '잿빛 성터\n목표 지점 = Day2 전장', ha='center', fontsize=11, weight='bold', color='#4a235a', zorder=8, bbox=dict(boxstyle='round,pad=.2', fc='white', ec='none', alpha=.7))

# 출발 지점 (네 모서리)
starts = [(55, 55), (845, 55), (845, 845), (55, 845)]
for i, (x, y) in enumerate(starts):
    ax.plot(x, y, '^', ms=20, color='k', zorder=8)
    ax.text(x, y + (22 if y < 450 else -34), f'출발 {"ABCD"[i]}', ha='center', fontsize=10, weight='bold', zorder=8)

# 출발 A 의 고를 수 있는 길 예시
def cr(pts, n=14):
    p = [pts[0]] + list(pts) + [pts[-1]]; out = []
    for i in range(1, len(p)-2):
        p0, p1, p2, p3 = map(np.array, (p[i-1], p[i], p[i+1], p[i+2]))
        for t in np.linspace(0, 1, n, endpoint=False):
            out.append(.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t*t+(-p0+3*p1-3*p2+p3)*t**3))
    out.append(np.array(p[-2])); return np.array(out)
def L(a): return float(np.sum(np.hypot(*np.diff(a, axis=0).T)))
ex = [
    ('예) 곧장: 강한 보스 돌파', '#c0392b', [(55, 55), (150, 150), pol(225, 225), pol(128, 180)]),
    ('예) 옆으로: 잡몹 + 쉬운 보스', '#d35400', [(55, 55), (200, 90), pol(250, 262), pol(195, 270), pol(128, 270)]),
    ('예) 크게 돌기: 잡파밍', '#2e8b57', [(55, 55), (90, 200), pol(355, 180), pol(370, 155), pol(345, 115), pol(250, 95), pol(195, 90), pol(128, 90)]),
]
for name, col, pts in ex:
    r = cr(pts); ax.plot(*r.T, color=col, lw=3, ls=(0, (2, 1.5)), zorder=6, label=f'{name} (약 {L(r):.0f} m)')

ax.plot([], [], 's', color='#c49a6c', mec='k', ms=10, label='파밍 장소 (바깥 고리)')
ax.plot([], [], '*', color='#7b241c', ms=14, label='강한 보스 (대각선 = 가장 빠른 길)')
ax.plot([], [], '*', color='#e67e22', ms=12, label='쉬운 보스 + 잡몹 (두 출발 지점 사이 = 이웃과 겹침)')
ax.plot([], [], 's', color='#8b5a2b', ms=10, label='해자 다리 4곳 (전장 입구)')
ax.set_xticks(range(0, 901, 100)); ax.set_yticks(range(0, 901, 100)); ax.grid(alpha=.12)
ax.set_xlabel('m'); ax.set_ylabel('m')
ax.legend(loc='upper center', bbox_to_anchor=(.5, -.05), ncol=2, fontsize=9, framealpha=.95)
ax.set_title('game2 맵 배치도 v3: 큰 맵, 가운데로 모이는 구조 (900 × 900 m)', fontsize=13)
plt.tight_layout(); plt.savefig('/home/user/mapwork/map_layout_v3.png')
for name, col, pts in ex: print(name, round(L(cr(pts))))
