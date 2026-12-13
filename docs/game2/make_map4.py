import math, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Circle, Rectangle
from matplotlib.colors import ListedColormap
fm.fontManager.addfont('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc')
plt.rcParams['font.family'] = 'WenQuanYi Zen Hei'
rng = np.random.default_rng(11)
S = 900; C = (450, 450)
fig, ax = plt.subplots(figsize=(11.5, 13.6), dpi=120)
ax.set_xlim(0, S); ax.set_ylim(0, S); ax.set_aspect('equal')

# 9 구역: (열, 행) 행 0 = 아래
Z = {
 (0, 2): ('설원 마을', '파밍', '#f4f6f7', '발자국이 남음 → 쫓기 쉬움'),
 (1, 2): ('불의 화산', '강한 보스: 화염룡', '#e6b0aa', '3:00·5:00 용암 분출 (길 막힘)'),
 (2, 2): ('수도원 평원', '파밍', '#fcf3cf', '종탑: 올라가면 주변 위치 보임'),
 (0, 1): ('안개 늪', '쉬운 보스: 늪 마녀 + 잡몹', '#a9cce3', '이동 -20%, 안개로 시야 좁음'),
 (1, 1): ('잿빛 성터', '목표 지점 / Day2 전장', '#d7bde2', '해자 + 다리 4곳'),
 (2, 1): ('버려진 광산', '쉬운 보스: 고블린 족장 + 잡몹', '#d5d8dc', '갱도 = 숨은 지름길'),
 (0, 0): ('사냥꾼 숲', '파밍', '#a9dfbf', '숲 속에선 은신 유리'),
 (1, 0): ('모래 협곡', '강한 보스: 흑기사', '#f5cba7', '4:00 모래폭풍 (시야 차단)'),
 (2, 0): ('강변 어촌', '파밍', '#aed6f1', '나룻배로 빠른 이동'),
}
# 경계가 구불구불한 구역 지도: 좌표를 흔든 뒤 3x3 격자로 나눔
N = 450
X, Y = np.meshgrid(np.linspace(0, S, N), np.linspace(0, S, N))
Xw = X + 28*np.sin(Y/47) + 12*np.sin(Y/17)
Yw = Y + 28*np.cos(X/53) + 12*np.sin(X/19)
col = np.clip((Xw // 300).astype(int), 0, 2); row = np.clip((Yw // 300).astype(int), 0, 2)
idx = row*3 + col
cols = [Z[(i % 3, i // 3)][2] for i in range(9)]
ax.imshow(idx, origin='lower', extent=(0, S, 0, S), cmap=ListedColormap(cols), vmin=-.5, vmax=8.5, zorder=1, interpolation='nearest')
ax.contour(X, Y, idx, levels=np.arange(.5, 8.5, 1), colors='#6e6e6e', linewidths=1.3, linestyles='--', zorder=2)

def scatter(cx, cy, r, n, f):
    for _ in range(n):
        a = rng.uniform(0, 2*math.pi); d = r*math.sqrt(rng.uniform()); f(cx+d*math.cos(a), cy+d*math.sin(a))
# 구역별 장식
scatter(150, 130, 110, 60, lambda x, y: ax.add_patch(Circle((x, y), rng.uniform(6, 11), color='#2e7d32', alpha=.5, lw=0, zorder=3)))   # 숲
scatter(150, 760, 110, 40, lambda x, y: ax.plot(x, y, marker=(3, 0, 0), ms=rng.uniform(7, 12), color='#aab7b8', zorder=3))           # 설산
scatter(150, 450, 100, 22, lambda x, y: ax.add_patch(Circle((x, y), rng.uniform(8, 18), color='#5d8aa8', alpha=.45, lw=0, zorder=3)))  # 늪 웅덩이
for (x, y, r) in [(450, 770, 55), (420, 735, 30)]:
    ax.add_patch(Circle((x, y), r, color='#922b21', alpha=.35, zorder=3))
ax.add_patch(Circle((450, 770), 18, color='#e74c3c', alpha=.8, zorder=3))  # 분화구
for k in range(3):   # 용암 줄기
    t = np.linspace(0, 1, 30); ang = math.radians(200 + 60*k)
    ax.plot(450 + t*120*math.cos(ang) + 8*np.sin(t*9), 770 + t*120*math.sin(ang), color='#e67e22', lw=3, alpha=.7, zorder=3)
scatter(450, 140, 110, 30, lambda x, y: ax.add_patch(Rectangle((x, y), rng.uniform(10, 26), 4, angle=rng.uniform(-20, 20), color='#b9770e', alpha=.5, zorder=3)))  # 협곡 바위
# 강 (어촌 → 동쪽 가장자리)
rx = np.linspace(600, 900, 80); ry = 230 - 60*np.sin((rx-600)/95)
ax.fill_between(rx, ry-10, ry+10, color='#3498db', alpha=.8, zorder=3)
# 광산 갱도 (점선 지하길)
ax.plot([870, 810, 720, 650, 600], [330, 315, 340, 400, 450], color='#34495e', lw=2.5, ls=(0, (2, 2)), zorder=4)
ax.text(780, 345, '갱도 → 성터 동쪽', fontsize=8, color='#34495e', zorder=8)

# 중앙 성터 + 해자 + 다리
th = np.linspace(0, 2*math.pi, 300); rr = 118 + 5*np.sin(6*th)
ax.fill(np.r_[C[0]+(rr+9)*np.cos(th), C[0]+(rr-9)*np.cos(th[::-1])], np.r_[C[1]+(rr+9)*np.sin(th), C[1]+(rr-9)*np.sin(th[::-1])], color='#2e86c1', zorder=4)
for d in (0, 90, 180, 270):
    a = math.radians(d); ax.add_patch(Rectangle((C[0]+118*math.cos(a)-11, C[1]+118*math.sin(a)-11), 22, 22, color='#8b5a2b', zorder=5))
for a in range(0, 360, 40):
    ar = math.radians(a); ax.add_patch(Rectangle((C[0]+65*math.cos(ar)-8, C[1]+65*math.sin(ar)-4), 16, 8, angle=a, color='#6e5a7e', zorder=5))
ax.plot(*C, 'h', ms=26, color='#5b2c6f', mec='k', zorder=7)

# 구역 이름표
for (c, r), (name, role, color, gim) in Z.items():
    x, y = c*300+150, r*300+150
    if (c, r) == (1, 1): y = 450 - 40
    ec = {'파밍': '#2e8b57'}.get(role, '#7b241c' if '강한' in role else ('#d35400' if '쉬운' in role else '#5b2c6f'))
    ax.text(x, y + (0 if (c, r) == (1, 1) else 105), f'{name}\n{role}', ha='center', va='center', fontsize=11 if (c, r) != (1, 1) else 10,
            weight='bold', color=ec, zorder=9, bbox=dict(boxstyle='round,pad=.3', fc='white', ec=ec, lw=1.2, alpha=.9))
    if (c, r) != (1, 1):
        ax.text(x, y + 62, '◆ ' + gim, ha='center', fontsize=8.5, color='#333', zorder=9,
                bbox=dict(boxstyle='round,pad=.2', fc='#fffde7', ec='#999', lw=.6, alpha=.95))
# 보스 / 파밍 표시
for x, y in [(450, 700), (450, 200)]:
    ax.plot(x, y, '*', ms=30, color='#7b241c', mec='k', zorder=8)
for x, y in [(160, 470), (740, 430)]:
    ax.plot(x, y, '*', ms=20, color='#e67e22', mec='k', zorder=8)
for x, y in [(110, 380), (200, 520), (230, 420), (660, 360), (790, 500), (760, 380)]:
    ax.plot(x, y, 'o', ms=10, color='#a04000', mec='k', mew=.6, zorder=8)
loot = [(90, 200), (210, 90), (230, 230), (100, 690), (220, 800), (240, 680), (690, 700), (800, 800), (790, 680),
        (680, 110), (820, 140), (700, 250)]
for x, y in loot:
    ax.plot(x, y, 's', ms=10, color='#f4d03f', mec='k', mew=.6, zorder=8)
# 출발
for (x, y, n) in [(40, 40, 'A'), (860, 40, 'B'), (860, 860, 'C'), (40, 860, 'D')]:
    ax.plot(x, y, '^', ms=20, color='k', zorder=9)
    ax.text(x + (22 if x < 450 else -22), y, f'출발 {n}', ha='left' if x < 450 else 'right', va='center', fontsize=10, weight='bold', zorder=9)

ax.plot([], [], 's', color='#f4d03f', mec='k', ms=10, label='파밍 장소')
ax.plot([], [], '*', color='#7b241c', ms=15, label='강한 보스 (위·아래 가운데 구역)')
ax.plot([], [], '*', color='#e67e22', ms=12, label='쉬운 보스 (좌·우 가운데 구역)')
ax.plot([], [], 'o', color='#a04000', mec='k', ms=9, label='잡몹 무리')
ax.plot([], [], color='#6e6e6e', ls='--', label='구역 경계 (구불구불, 자유롭게 넘나듦)')
ax.plot([], [], 's', color='#8b5a2b', ms=10, label='해자 다리 4곳 (전장 입구)')
ax.set_xticks(range(0, 901, 100)); ax.set_yticks(range(0, 901, 100)); ax.grid(alpha=.1)
ax.set_xlabel('m'); ax.set_ylabel('m')
ax.legend(loc='upper center', bbox_to_anchor=(.5, -.045), ncol=2, fontsize=9.5, framealpha=.95)
ax.set_title('game2 맵 배치도 v4: 9구역 테마 (900 × 900 m, 구역 하나 약 300 m)', fontsize=13)
plt.tight_layout(); plt.savefig('/home/user/mapwork/map_layout_v4.png')
