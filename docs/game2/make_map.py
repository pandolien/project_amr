import math, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
fm.fontManager.addfont('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc')
plt.rcParams['font.family']='WenQuanYi Zen Hei'
W,H=600,700
START=(300,40); GOAL=(300,620)
routes={
 '① 잡파밍 길 (숲·폐허 마을)':('#2e8b57',[START,(220,80),(120,140),(80,240),(110,330),(60,420),(100,500),(180,560),(250,600),GOAL]),
 '② 강한 보스 길 (협곡)':('#c0392b',[START,(300,150),(300,300),(300,330),(300,480),GOAL]),
 '③ 쉬운 보스 + 잡몹 길 (광산·늪)':('#d68910',[START,(380,80),(470,160),(520,260),(480,360),(530,450),(470,540),(370,600),GOAL]),
}
def L(p): return sum(math.dist(p[i],p[i+1]) for i in range(len(p)-1))
fig,ax=plt.subplots(figsize=(8,10.3),dpi=110)
ax.set_xlim(0,W);ax.set_ylim(0,H);ax.set_aspect('equal')
ax.add_patch(plt.Rectangle((0,0),W,H,color='#eef3e2'))
# terrain blocks between routes
ax.add_patch(plt.Polygon([(160,170),(260,190),(255,470),(170,470),(150,330)],color='#9aa58a',alpha=.6))
ax.add_patch(plt.Polygon([(340,190),(450,200),(450,450),(345,470),(350,330)],color='#9aa58a',alpha=.6))
ax.text(210,400,'산\n(넘을 수 없음)',ha='center',fontsize=9,color='#444')
ax.text(400,400,'산\n(넘을 수 없음)',ha='center',fontsize=9,color='#444')
# arena
ax.add_patch(plt.Circle(GOAL,75,color='#b59ad1',alpha=.45))
ax.text(300,680,'목표 지점 = Day2 전장 (지름 약 150 m, 성터)',ha='center',fontsize=10,weight='bold',color='#5b2c6f')
for name,(c,p) in routes.items():
    xs,ys=zip(*p); ax.plot(xs,ys,color=c,lw=5,solid_capstyle='round',label=f'{name}  약 {L(p):.0f} m')
# ② bypass
byp=[(300,260),(330,280),(335,330),(330,520-130),(300,430)]
ax.plot(*zip(*[(300,250),(325,265),(332,330),(325,400),(300,415)]),color='#c0392b',lw=2,ls='--')
ax.text(338,330,'우회로\n(+약 60 s)',fontsize=8,color='#c0392b')
# markers
for x,y in [(110,150),(80,230),(100,300),(70,380),(75,450),(120,520),(200,570)]:
    ax.plot(x,y,'s',color='#8b5a2b',ms=8)
ax.plot([],[],'s',color='#8b5a2b',ms=8,label='상자·채집 (많음)')
ax.plot(300,320,'*',color='#7b241c',ms=26); ax.text(255,345,'강한 보스',fontsize=10,weight='bold',color='#7b241c')
for x,y in [(470,165),(520,265),(485,360)]:
    ax.plot(x,y,'o',color='#a04000',ms=11)
ax.plot([],[],'o',color='#a04000',ms=11,label='잡몹 무리')
ax.plot(530,450,'*',color='#e67e22',ms=18); ax.text(540,425,'쉬운 보스',fontsize=9,color='#a04000')
ax.plot(*START,'^',color='k',ms=16); ax.text(300,12,'출발 지점 (공용)',ha='center',fontsize=10,weight='bold')
ax.plot(*GOAL,'h',color='#5b2c6f',ms=18)
# P5 optional crossings
for a,b in [((110,330),(170,330)),((480,360),(430,360))]:
    ax.plot(*zip(a,b),color='#555',lw=1.5,ls=':')
ax.text(112,340,'P5 교차(보류)',fontsize=7,color='#555'); ax.text(415,370,'P5 교차 (보류)',fontsize=7,color='#555')
ax.text(560,600,'④ 길\n(P4 미정)',fontsize=8,color='#777',ha='center')
ax.plot([520,560,560],[90,300,560],color='#999',lw=2,ls=(0,(1,3)))
ax.set_xticks(range(0,601,100));ax.set_yticks(range(0,701,100))
ax.set_xlabel('m');ax.set_ylabel('m');ax.grid(alpha=.25)
ax.legend(loc='upper center',fontsize=9,framealpha=.95,bbox_to_anchor=(0.5,-0.07),ncol=2)
ax.set_title('game2 맵 배치도 초안 (위에서 본 그림, 600 × 700 m)',fontsize=12)
plt.tight_layout(); plt.savefig('/home/user/mapwork/map_layout.png')
for n,(c,p) in routes.items(): print(n,round(L(p)), 's@5m/s', round(L(p)/5))
