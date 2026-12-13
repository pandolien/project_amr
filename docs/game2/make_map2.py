import math, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Polygon, Circle, Ellipse, Rectangle, FancyBboxPatch
fm.fontManager.addfont('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc')
plt.rcParams['font.family'] = 'WenQuanYi Zen Hei'
rng = np.random.default_rng(7)
W, H = 600, 700

def cr(pts, n=16):
    """Catmull-Rom smooth"""
    p = [pts[0]] + list(pts) + [pts[-1]]
    out = []
    for i in range(1, len(p) - 2):
        p0, p1, p2, p3 = map(np.array, (p[i-1], p[i], p[i+1], p[i+2]))
        for t in np.linspace(0, 1, n, endpoint=False):
            out.append(0.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t*t+(-p0+3*p1-3*p2+p3)*t**3))
    out.append(np.array(p[-2]))
    return np.array(out)
def L(a): return float(np.sum(np.hypot(*np.diff(a, axis=0).T)))

fig, ax = plt.subplots(figsize=(10, 11.6), dpi=120)
ax.set_xlim(0, W); ax.set_ylim(0, H); ax.set_aspect('equal')

# --- 높이 (언덕/산) ---
X, Y = np.meshgrid(np.linspace(0, W, 300), np.linspace(0, H, 350))
Z = np.zeros_like(X)
for cx, cy, h, s in [(200, 300, 60, 70), (230, 450, 55, 60), (400, 280, 65, 70), (380, 470, 50, 55),
                     (300, 215, 35, 40), (560, 620, 40, 60), (40, 620, 35, 50), (520, 120, 25, 50), (70, 90, 20, 45)]:
    Z += h * np.exp(-((X-cx)**2 + (Y-cy)**2) / (2*s*s))
Z += 4*np.sin(X/37)*np.cos(Y/29)
ax.contourf(X, Y, Z, levels=[-10, 12, 25, 38, 50, 200], colors=['#e9f0d8', '#dde6c4', '#cfd8b0', '#bfc39a', '#a7a17f'])
ax.contour(X, Y, Z, levels=[25, 38, 50], colors='#8f8a6a', linewidths=0.5, alpha=.6)

# --- 강 (서→동, 가운데쯤) ---
rx = np.linspace(-10, 610, 200)
ry = 375 + 22*np.sin(rx/55) + 10*np.sin(rx/23)
ax.fill_between(rx, ry-9, ry+9, color='#7fb3d5', zorder=2)
ax.text(18, 400, '은빛 강', color='#2e6f99', fontsize=9, zorder=6)
# 호수
ax.add_patch(Ellipse((515, 330), 70, 45, color='#7fb3d5', zorder=2))
ax.text(515, 326, '안개 호수', ha='center', fontsize=8, color='#1f4e6b', zorder=6)

# --- 숲 ---
def forest(cx, cy, r, n):
    for _ in range(n):
        a = rng.uniform(0, 2*math.pi); d = r*math.sqrt(rng.uniform())
        ax.add_patch(Circle((cx+d*math.cos(a), cy+d*math.sin(a)), rng.uniform(5, 9), color='#4f7f3a', alpha=.55, zorder=3, lw=0))
for f in [(95, 215, 55, 70), (60, 470, 45, 50), (150, 560, 35, 30), (480, 560, 40, 35), (560, 230, 30, 25), (250, 120, 30, 25)]:
    forest(*f)

# --- 길 ---
START = (300, 30); GOAL = (300, 625)
r1 = cr([START, (250, 55), (170, 90), (110, 150), (130, 205), (75, 260), (95, 330), (150, 372), (120, 420), (70, 480), (110, 540), (190, 585), (245, 615), GOAL])
r2 = cr([START, (305, 80), (285, 130), (300, 180), (310, 240), (300, 300), (297, 360), (305, 420), (300, 480), (295, 550), GOAL])
r3 = cr([START, (350, 55), (420, 80), (470, 135), (455, 195), (500, 255), (465, 300), (450, 372), (500, 420), (540, 475), (500, 530), (420, 590), (355, 615), GOAL])
routes = [('① 잡파밍 길', '#2e8b57', r1), ('② 강한 보스 길', '#c0392b', r2), ('③ 쉬운 보스 + 잡몹 길', '#d35400', r3)]
for name, c, r in routes:
    ax.plot(*r.T, color='#fdf6e3', lw=9, zorder=4, solid_capstyle='round')
    ax.plot(*r.T, color=c, lw=4.5, zorder=5, solid_capstyle='round', label=f'{name} (약 {L(r):.0f} m)')

# 곁가지 (막다른 파밍 공간, 샛길)
side = [
    ([(110, 150), (60, 130), (35, 155)], '#2e8b57'),     # 사냥꾼 오두막
    ([(75, 260), (30, 290)], '#2e8b57'),                  # 버려진 우물
    ([(70, 480), (35, 520), (40, 580)], '#2e8b57'),       # 묘지
    ([(300, 180), (345, 160), (365, 130)], '#c0392b'),    # 협곡 위 전망대
    ([(310, 240), (345, 250), (355, 300), (330, 345), (305, 420)], '#c0392b'),  # 보스 우회로
    ([(470, 135), (530, 110), (560, 85)], '#d35400'),     # 광산 입구
    ([(540, 475), (580, 470)], '#d35400'),                # 늪 오두막
]
for pts, c in side:
    s = cr(pts, 10); ax.plot(*s.T, color=c, lw=2, ls='--', zorder=5)

# 다리 (강을 건너는 곳 = 병목)
for (x, y) in [(147, 372), (298, 360), (452, 372)]:
    yy = 375 + 22*math.sin(x/55) + 10*math.sin(x/23)
    ax.add_patch(Rectangle((x-9, yy-12), 18, 24, color='#8b5a2b', zorder=6))
ax.plot([], [], 's', color='#8b5a2b', ms=9, label='다리 (병목)')

# --- 장소 (POI) ---
def poi(x, y, label, mk, col, ms=11, dx=8, dy=6, fs=8, ha='left'):
    ax.plot(x, y, mk, color=col, ms=ms, mec='k', mew=.6, zorder=7)
    ax.text(x+dx, y+dy, label, fontsize=fs, zorder=8, ha=ha,
            bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=.75))
# ① 잡파밍
poi(170, 92, '폐허 농가', 's', '#c49a6c')
poi(35, 155, '사냥꾼 오두막', 's', '#c49a6c', dx=-5, dy=10)
poi(130, 205, '약초 군락', 'P', '#58d68d')
poi(30, 290, '버려진 우물', 's', '#c49a6c', dx=-2, dy=10)
poi(95, 330, '풍차', 's', '#c49a6c', dx=8, dy=4)
poi(120, 420, '폐허 마을 (상자 多)', 's', '#f4d03f', ms=14, dx=10)
poi(40, 580, '오래된 묘지', 's', '#c49a6c', dx=-5, dy=10)
poi(190, 585, '양치기 언덕', 'P', '#58d68d', dx=-20, dy=10)
# ② 보스
poi(285, 130, '협곡 입구', '^', '#7f8c8d', dx=-75)
poi(365, 130, '전망대 (①③이 보임)', 'D', '#5dade2', dx=6)
ax.plot(300, 300, '*', color='#7b241c', ms=30, mec='k', zorder=7)
ax.text(255, 318, '용의 둥지\n(강한 보스)', fontsize=10, weight='bold', color='#7b241c', zorder=8, ha='right',
        bbox=dict(boxstyle='round,pad=0.2', fc='white', ec='none', alpha=.8))
poi(300, 480, '무너진 수도교', 's', '#c49a6c', dx=10)
# ③ 잡몹 + 쉬운 보스
poi(420, 80, '도적 야영지', 'o', '#a04000', dx=8, dy=-14)
poi(560, 85, '광산 입구 (동굴)', 'v', '#555555', dx=-60, dy=12)
poi(500, 255, '거미 굴', 'o', '#a04000', dx=8)
poi(450, 430, '나루터', 'o', '#a04000', dx=-55, dy=-8)
ax.plot(540, 475, '*', color='#e67e22', ms=20, mec='k', zorder=7)
ax.text(470, 500, '늪지 마녀\n(쉬운 보스)', fontsize=9, color='#a04000', zorder=8,
        bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=.8))
poi(580, 470, '늪 오두막', 's', '#c49a6c', dx=-30, dy=-20)

# 서로 보이는 곳 (견제 지점)
for a, b in [((365, 130), (455, 195)), ((230, 450), (120, 420)), ((380, 470), (500, 420))]:
    ax.plot(*zip(a, b), color='#5dade2', lw=1.3, ls=(0, (4, 3)), zorder=6)
poi(230, 450, '절벽 위 (내려다봄)', 'D', '#5dade2', dx=-40, dy=9, fs=7)
poi(380, 470, '절벽 위 (내려다봄)', 'D', '#5dade2', dx=-40, dy=-18, fs=7)
ax.plot([], [], color='#5dade2', ls='--', label='서로 보이는 곳 (멀리서 견제)')

# 목표 지점 / Day2 전장
ax.add_patch(Circle(GOAL, 70, color='#b59ad1', alpha=.35, zorder=3))
for a in range(0, 360, 45):
    x = GOAL[0]+48*math.cos(math.radians(a)); y = GOAL[1]+48*math.sin(math.radians(a))
    ax.add_patch(Rectangle((x-6, y-3), 12, 6, angle=a, color='#6e5a7e', zorder=6))
ax.plot(*GOAL, 'h', color='#5b2c6f', ms=20, mec='k', zorder=7)
ax.text(300, 688, '잿빛 성터 = 목표 지점 / Day2 전장 (지름 약 140 m, 무너진 성벽·탑)', ha='center', fontsize=10,
        weight='bold', color='#4a235a')
ax.plot(*START, '^', color='k', ms=17, zorder=7); ax.text(300, 6, '출발: 국경 초소', ha='center', fontsize=10, weight='bold')

# 범례용
ax.plot([], [], 's', color='#f4d03f', mec='k', ms=10, label='파밍 장소 (노랑 = 좋은 상자 몰림)')
ax.plot([], [], 'o', color='#a04000', mec='k', ms=10, label='잡몹 무리')
ax.plot([], [], color='#555', ls='--', label='곁가지·우회로 (막다른 파밍 공간)')
ax.add_patch(Circle((-100, -100), 5, color='#4f7f3a', alpha=.55, label='숲'))
ax.add_patch(Rectangle((-100, -100), 5, 5, color='#a7a17f', label='높은 곳 (진할수록 높음)'))

ax.set_xticks(range(0, 601, 100)); ax.set_yticks(range(0, 701, 100)); ax.grid(alpha=.15)
ax.set_xlabel('m'); ax.set_ylabel('m')
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.06), ncol=2, fontsize=9, framealpha=.95)
ax.set_title('game2 맵 배치도 초안 v2 (위에서 본 그림, 600 × 700 m)', fontsize=13)
plt.tight_layout(); plt.savefig('/home/user/mapwork/map_layout_v2.png')
for n, c, r in routes: print(n, round(L(r)))
