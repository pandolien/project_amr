import math, os, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
for f in fm.findSystemFonts():
    if "wqy-zenhei" in f.lower(): fm.fontManager.addfont(f)
plt.rcParams.update({"font.family":"WenQuanYi Zen Hei","axes.unicode_minus":False,
  "axes.spines.top":False,"axes.spines.right":False,"axes.edgecolor":"#999999",
  "axes.labelcolor":"#191919","xtick.color":"#666666","ytick.color":"#666666",
  "axes.grid":True,"grid.color":"#e6e6e6","grid.linewidth":0.8,"font.size":11,
  "lines.linewidth":2,"figure.dpi":100})
C=["#257de0","#f47230","#00b894","#f2a600","#ee7fac","#008a17","#6a4ce2","#ec4647"]
INK="#191919"; INK2="#666666"
OUT=sys.argv[1]; os.makedirs(OUT,exist_ok=True)
G=-9.8

def step(st,dt,e,rs=0.4,gz=G):
    h0,v0=st["h"],st["v"]
    if dt>0.1: dt=0.1
    if h0<0: st["v"]=0; return False,None
    if h0==0 and v0<=0: st["v"]=0; return False,None
    h=h0+v0*dt+0.5*gz*dt*dt; v=v0+gz*dt
    if h>0: st["h"],st["v"]=h,v; return True,None
    st["h"]=0.0
    if -v<rs: st["v"]=0; return False,-v
    st["v"]=-v*e
    if st["v"]<rs*0.5: st["v"]=0; return False,-v
    return True,-v

def run(dt,e,T,h=1.0):
    st={"h":h,"v":0.0}; ts=[0.0]; hs=[h]; hits=[]; t=0.0
    while t<T-1e-12:
        moving,hit=step(st,dt,e); t+=dt
        ts.append(t); hs.append(st["h"])
        if hit is not None: hits.append((t,hit))
        if not moving and hit is not None and st["v"]==0: pass
    return ts,hs,hits

def save(fig,name):
    fig.savefig(os.path.join(OUT,name),dpi=150,bbox_inches="tight",facecolor="white"); plt.close(fig)

# ---- Fig 1: 세 가지 적분 방법 비교 (dt=0.1) ----
dt=0.1; N=4
tt=[i/200 for i in range(0,int(0.45*200)+1)]
fig,ax=plt.subplots(figsize=(7.5,4.2))
ax.plot(tt,[1-4.9*t*t for t in tt],color=INK2,lw=2,label="정확한 값 (1 - 4.9t²)")
def integ(kind):
    h,v=1.0,0.0; T=[0];H=[1.0]
    for i in range(N):
        if kind=="code": h,v=h+v*dt+0.5*G*dt*dt, v+G*dt
        elif kind=="euler": h,v=h+v*dt, v+G*dt
        else: v=v+G*dt; h=h+v*dt
        T.append((i+1)*dt);H.append(h)
    return T,H
for k,lab,c,m in [("euler","속도로 먼저 이동 (오차 +)",C[1],"s"),("semi","속도를 먼저 바꾸고 이동 (오차 -)",C[0],"^"),("code","이 코드의 식 (FallBody::Step)",C[2],"o")]:
    T,H=integ(k)
    ax.plot(T,H,color=c,marker=m,ms=8,lw=1.5,ls="--" if k!="code" else "-",label=lab,markeredgecolor="white",markeredgewidth=1.5,zorder=3 if k=="code" else 2)
ax.annotate("0.2초: 0.902 m\n(0.098 m 높음)",xy=(0.2,0.902),xytext=(0.24,1.0),color=INK,fontsize=10,arrowprops=dict(arrowstyle="-",color=INK2))
ax.annotate("0.2초: 0.706 m\n(0.098 m 낮음)",xy=(0.2,0.706),xytext=(0.05,0.55),color=INK,fontsize=10,arrowprops=dict(arrowstyle="-",color=INK2))
ax.set_xlabel("시간 t (초)"); ax.set_ylabel("높이 (m)"); ax.set_ylim(0,1.08); ax.set_xlim(0,0.45)
ax.set_title("dt = 0.1초로 한 걸음씩 계산했을 때: 이 코드의 식만 곡선 위에 있다",fontsize=12,color=INK,loc="left")
ax.legend(frameon=False,fontsize=10,loc="lower left")
save(fig,"p1_methods.png")

# ---- Fig 2: 바닥에 닿는 순간 (dt=0.1) ----
tc=math.sqrt(2/9.8)
fig,ax=plt.subplots(figsize=(7.5,4.2))
tt=[0.3+i/1000 for i in range(0,int(0.22*1000))]
ax.plot(tt,[1-4.9*t*t for t in tt],color=INK2,lw=2,label="실제 움직임 (바닥이 없다면)")
ax.axhline(0,color=INK,lw=1.2)
ax.axhspan(-0.4,0,color="#f2f2f2",zorder=0)
pts=[(0.3,1-4.9*0.09),(0.4,1-4.9*0.16)]
h5=pts[1][1]+(-9.8*0.4)*0.1+0.5*G*0.01
ax.plot([p[0] for p in pts],[p[1] for p in pts],"o",color=C[0],ms=9,markeredgecolor="white",markeredgewidth=1.5,label="스텝 끝에서 계산한 높이 (dt = 0.1초)",zorder=4)
ax.plot([0.5],[h5],"o",color=C[0],ms=9,mfc="white",markeredgewidth=2,zorder=4)
ax.plot([0.5],[0],"o",color=C[7],ms=9,markeredgecolor="white",markeredgewidth=1.5,zorder=5,label="코드가 '닿았다'고 처리한 점 (높이 0으로 맞춤)")
ax.annotate("",xy=(0.5,0),xytext=(0.5,h5),arrowprops=dict(arrowstyle="->",color=C[7],lw=1.5))
ax.plot([tc],[0],"D",color=C[2],ms=8,markeredgecolor="white",zorder=5,label=f"실제로 닿는 순간 ({tc:.3f}초, 4.43 m/s)")
ax.annotate("",xy=(0.5,-0.36),xytext=(tc,-0.36),arrowprops=dict(arrowstyle="<->",color=INK,lw=1.2))
ax.text(tc-0.006,-0.36,f"{0.5-tc:.3f}초 늦게 처리,\n속도도 4.9 m/s로 계산",ha="right",va="center",fontsize=10,color=INK)
ax.text(0.502,h5,f"  계산 높이 {h5:.2f} m\n  (바닥 아래)",fontsize=10,color=INK,va="center")
ax.set_xlim(0.28,0.6); ax.set_ylim(-0.4,0.65)
ax.set_xlabel("시간 t (초)"); ax.set_ylabel("높이 (m)")
ax.set_title("공중 계산은 정확하지만, 바닥은 스텝 끝에서만 확인한다",fontsize=12,color=INK,loc="left")
ax.legend(frameon=False,fontsize=9.5,loc="upper right")
save(fig,"p1_contact.png")

# ---- Fig 3: dt별 튕김 (e=0.3) ----
fig,ax=plt.subplots(figsize=(7.5,4.2))
for dtv,c,lab,mk in [(0.001,INK2,"dt = 0.001초 (거의 정확)",None),(0.01,C[0],"dt = 0.01초",None),(0.1,C[1],"dt = 0.1초","o")]:
    ts,hs,hits=run(dtv,0.3,1.0)
    ax.plot(ts,hs,color=c,lw=2 if dtv!=0.1 else 1.5,marker=mk,ms=5,label=lab,zorder=3 if dtv==0.1 else 2)
    for t,_ in hits: ax.plot([t],[0],"|",color=c,ms=14,mew=2)
ax.set_xlim(0,1.0); ax.set_ylim(-0.03,1.05)
ax.set_xlabel("시간 t (초)"); ax.set_ylabel("높이 (m)")
ax.set_title("1 m 낙하, 반발 계수 0.3: dt가 클수록 닿는 시각(세로 눈금)이 뒤로 밀린다",fontsize=12,color=INK,loc="left")
ax.legend(frameon=False,fontsize=10)
save(fig,"p1_dt_bounce.png")

# ---- Fig 4: 반발 계수별 튕김 (small multiples) ----
fig,axs=plt.subplots(2,2,figsize=(8,5.2),sharex=True,sharey=True)
for ax,(e,c) in zip(axs.flat,[(0,C[0]),(0.3,C[1]),(0.6,C[2]),(1.0,C[6])]):
    ts,hs,hits=run(0.001,e,2.5)
    ax.plot(ts,hs,color=c,lw=2)
    if e>0: ax.axhline(e*e,color=INK2,lw=1,ls="--"); ax.text(2.48,e*e+0.03,f"e² × 1 m = {e*e:.2f} m",ha="right",fontsize=9.5,color=INK)
    stop=f"{hits[-1][0]:.2f}초에 멈춤" if e<1 else "멈추지 않음"
    ax.set_title(f"e = {e}   ·   {'닿은 횟수 '+str(len(hits)) if e<1 else '계속 튕김'}   ·   {stop}",fontsize=10.5,color=INK,loc="left")
    ax.set_ylim(-0.03,1.1); ax.set_xlim(0,2.5)
for ax in axs[1]: ax.set_xlabel("시간 t (초)")
for ax in axs[:,0]: ax.set_ylabel("높이 (m)")
fig.suptitle("1 m에서 떨어뜨린 공 (dt = 0.001초): 첫 되튐 높이는 e²배",fontsize=12.5,color=INK,x=0.02,ha="left")
fig.tight_layout()
save(fig,"p2_bounce_e.png")

# ---- Fig 5: 닿는 속도와 정지 판정 ----
fig,(a1,a2)=plt.subplots(1,2,figsize=(9,4),gridspec_kw={"width_ratios":[1.3,1]})
for e,c,mk in [(0.3,C[1],"o"),(0.6,C[2],"s")]:
    _,_,hits=run(0.001,e,3)
    xs=list(range(1,len(hits)+1)); ys=[h[1] for h in hits]
    a1.plot(xs,ys,color=c,marker=mk,ms=8,markeredgecolor="white",markeredgewidth=1.5,label=f"e = {e}")
    a1.text(xs[-1]+0.15,ys[-1],f"{ys[-1]:.2f}",fontsize=9.5,color=INK,va="center")
a1.axhline(0.4,color=C[7],lw=1.2,ls="--"); a1.text(1.05,0.08,"restSpeed 0.4 m/s: 이보다 느리게 닿으면 멈춤",ha="left",va="bottom",fontsize=9.5,color=INK)
a1.set_xlabel("몇 번째로 닿았나"); a1.set_ylabel("닿는 속도 (m/s)"); a1.set_xticks(range(1,7)); a1.set_ylim(0,4.8)
a1.set_title("닿을 때마다 e배로 줄다가 멈춤 기준에서 끝난다",fontsize=11,color=INK,loc="left")
a1.legend(frameon=False,fontsize=10)
_,_,hits=run(0.001,1.0,10)
xs=list(range(1,len(hits)+1)); ys=[h[1] for h in hits]
a2.plot(xs,ys,color=C[6],marker="o",ms=7,markeredgecolor="white",markeredgewidth=1.5,label="e = 1.0 계산값")
a2.axhline(math.sqrt(2*9.8),color=INK2,lw=1.2,ls="--"); a2.text(len(xs),math.sqrt(19.6)-0.004,"정확한 값 4.427 m/s",ha="right",va="top",fontsize=9.5,color=INK)
a2.set_xlabel("몇 번째로 닿았나"); a2.set_ylabel("닿는 속도 (m/s)"); a2.set_ylim(4.40,4.55)
a2.set_title("e = 1: 오차로 조금씩 빨라진다",fontsize=11,color=INK,loc="left")
fig.tight_layout()
save(fig,"p2_contact_speed.png")
print("ok", [ (round(t,3),round(v,3)) for t,v in run(0.1,0.3,1.0)[2]], [round(v,3) for _,v in hits])
