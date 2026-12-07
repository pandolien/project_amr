# 4WS 기구학 공부자료 그림 생성 (python3 make_figs.py <출력 폴더>)
import math, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle, Polygon, FancyArrowPatch

for f in font_manager.findSystemFonts():
    if "wqy-zenhei" in f:
        font_manager.fontManager.addfont(f)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=f).get_name()
plt.rcParams["axes.unicode_minus"] = False

OUT = sys.argv[1] if len(sys.argv) > 1 else "."
M = [("fl", .27, .17), ("fr", .27, -.17), ("rl", -.27, .17), ("rr", -.27, -.17)]
R = 0.1   # 바퀴 반지름
W = 0.06  # 바퀴 폭


def module_cmd(vx, vy, w, x, y):
    a, b = vx - w * y, vy + w * x
    return math.atan2(b, a), math.hypot(a, b), a, b


def draw_robot(ax, vx, vy, w, title, icr=True):
    ax.add_patch(Rectangle((-0.4, -0.3), 0.8, 0.6, fc="#eceef2", ec="#888", lw=1.2, zorder=1))
    ax.add_patch(Polygon([[0.4, 0.06], [0.46, 0], [0.4, -0.06]], fc="#f5c518", ec="none", zorder=2))
    ax.text(0.0, -0.36, "+X (앞)", ha="center", fontsize=8, color="#555")
    for n, x, y in M:
        d, v, a, b = module_cmd(vx, vy, w, x, y)
        c, s = math.cos(d), math.sin(d)
        pts = [(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in [(-R, -W / 2), (R, -W / 2), (R, W / 2), (-R, W / 2)]]
        ax.add_patch(Polygon(pts, fc="#222", ec="none", zorder=3))
        ax.plot(x, y, "o", ms=3, color="#f5c518", zorder=4)
        k = 0.45
        ax.add_patch(FancyArrowPatch((x, y), (x + a * k, y + b * k), arrowstyle="-|>", mutation_scale=10, color="#d6452c", lw=1.6, zorder=5))
        ax.text(x + (0.06 if x > 0 else -0.06), y + (0.08 if y > 0 else -0.1), f"{n}\nδ={math.degrees(d):.1f}°\nv={v:.2f}",
                fontsize=7, ha="left" if x > 0 else "right", color="#333", zorder=6)
        if icr and abs(w) > 1e-9:
            ix, iy = -vy / w, vx / w
            ax.plot([x, ix], [y, iy], ls=":", color="#3a6fd8", lw=0.9, zorder=2)
    if icr and abs(w) > 1e-9:
        ix, iy = -vy / w, vx / w
        ax.plot(ix, iy, "x", color="#3a6fd8", ms=9, mew=2, zorder=6)
        ax.text(ix + 0.04, iy, "ICR", color="#3a6fd8", fontsize=9, va="center")
    ax.set_title(title, fontsize=10)
    ax.set_aspect("equal")
    ax.grid(alpha=0.25)


fig, axs = plt.subplots(1, 3, figsize=(13, 5.2))
draw_robot(axs[0], 0.5, 0, 0.5, "(a) 전진 + 회전: vx=0.5, vy=0, ω=0.5")
axs[0].set_xlim(-0.7, 0.8); axs[0].set_ylim(-0.6, 1.15)
draw_robot(axs[1], 0.3, 0.3, 0, "(b) 평행 이동(크랩): vx=0.3, vy=0.3, ω=0", icr=False)
axs[1].set_xlim(-0.7, 0.8); axs[1].set_ylim(-0.6, 0.75)
draw_robot(axs[2], 0, 0, 1.0, "(c) 제자리 회전: vx=0, vy=0, ω=1.0")
axs[2].set_xlim(-0.7, 0.8); axs[2].set_ylim(-0.6, 0.75)
for ax in axs:
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
fig.suptitle("그림 1. 로봇 속도 명령 → 바퀴마다 조향각 δ 와 바퀴 선속도 v (빨간 화살표 = 바퀴 중심의 속도)", fontsize=11)
fig.tight_layout()
fig.savefig(f"{OUT}/fig1_modes.png", dpi=130)

# 그림 2: 최적화 (90도 넘는 회전 대신 반대 방향으로)
fig, ax = plt.subplots(figsize=(5.5, 5))
th = [i * math.pi / 90 for i in range(181)]
ax.plot([math.cos(t) for t in th], [math.sin(t) for t in th], color="#bbb")
cur, tgt = math.radians(-100), math.radians(122.2)
alt = tgt - math.pi
for ang, col, lab, ha in [(cur, "#555", "현재 조향각 -100°", "right"), (tgt, "#d6452c", "목표 122.2° (v = +0.32)\n→ 137.8° 돌아야 함", "center"), (alt, "#2a9d55", "대안 -57.8° (v = -0.32)\n→ 42.2° 만 돌면 됨", "left")]:
    ax.add_patch(FancyArrowPatch((0, 0), (math.cos(ang), math.sin(ang)), arrowstyle="-|>", mutation_scale=14, color=col, lw=2))
    ax.text(1.12 * math.cos(ang), 1.12 * math.sin(ang), lab, fontsize=8, color=col, ha=ha, va="center")
ax.set_xlim(-1.6, 1.6); ax.set_ylim(-1.5, 1.5); ax.set_aspect("equal"); ax.axis("off")
ax.set_title("그림 2. 조향 최적화: 같은 바퀴 속도 벡터를 만드는 두 가지 조향각", fontsize=10)
fig.tight_layout()
fig.savefig(f"{OUT}/fig2_optimize.png", dpi=130)
