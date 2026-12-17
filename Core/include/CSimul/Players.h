// 접속자(웹으로 들어온 사람)의 캐릭터: 이동, 장애물/접속자 충돌, 땅 높이, 엔진 연결.
// (Qt 와 Python 에 의존하지 않는다)
//
//   PlayerWorld  접속자들의 위치만 계산한다 (엔진 없음). 입력(앞뒤/좌우/달리기/바라보는 방향)대로 걷고,
//                나무·집 같은 원 장애물, 다른 접속자, 물가(땅이 낮은 곳)에 막힌다. 땅 높이는 ground.txt 표(이중선형).
//   Players      PlayerWorld 를 엔진에 붙이는 Listener. 접속하면 Spawner 가 장면에 주민 모델을 올리고(AddModel),
//                매 틱마다 접속자 위치를 엔진의 오브젝트 자세로 쓴다(SetPose). 그래서 데스크톱 3D 화면에도 같이 보인다.
//                NPC(순찰하는 주민)는 SetNpcNames 로 알려 주면 상태 JSON 에 같이 실리고, 접속자가 그들에게도 막힌다.
//
//   좌표는 엔진 좌표(x, y, 높이 z; Z-up, m). 몸의 방향 yaw 에서 앞쪽은 (sin yaw, -cos yaw), 오른쪽은 (-cos yaw, -sin yaw).
#ifndef CORE_CSIMUL_PLAYERS_H
#define CORE_CSIMUL_PLAYERS_H

#include "CBase/Array.h"
#include "CBase/String.h"
#include "CSimul/AStar.h"
#include "CSimul/Chat.h"
#include "CSimul/Engine.h"
#include "CSimul/Particles.h"

namespace simul {
namespace sim {

struct Player {
    int id;
    String name;            // 화면에 보일 이름
    String model;           // 장면의 모델 이름 (Players 가 채운다)
    double x, y, z, yaw;    // 위치(발)와 몸 방향
    int fwd, side, run;     // 입력: 앞뒤 -1..1, 좌우 -1..1, 달리기 0/1
    double inYaw;           // 입력으로 받은 바라보는 방향
    String say;             // 말풍선에 보일 글 (비었거나 sayLeft 가 0 이하면 없음)
    double sayLeft;         // 말풍선이 앞으로 보일 시간 (s)
    int sayId;              // 말할 때마다 하나씩 늘어난다 (받는 쪽이 새 말인지 알아보게)
    double hp;              // 체력 0..kMaxHp. 0 이 되면 시작 위치에서 가득 채워 다시 나타난다
    double sinceHit;        // 마지막으로 맞은 뒤 지난 시간 (s). 체력은 저절로 차지 않는다 (치료 상자로만 회복)
    bool lastMelee;         // 마지막 공격이 총을 든 채 친 평타였는가 (화면 동작 구분용)
    double cd[5];           // 무기마다 따로 센 다음 공격까지 남은 시간 (s). 번호는 weapon 과 같다 (검 0 .. 테이저 4)
    int weapon;             // 0 검, 1 창, 2 도끼
    String armModel, weaponModel;   // 데스크톱 화면에 올린 팔/무기 모델 이름 (Players 가 채운다)
    int weaponShown;                // weaponModel 이 어느 무기인지 (-1 이면 없음)
    double swing;                   // 휘두르는 동작이 앞으로 남은 시간 (s). 0 이면 가만히
    double jumpH, jumpV;    // 점프: 땅에서 떠 있는 높이(m)와 위로 향하는 속도(m/s). 땅에 있으면 둘 다 0
    bool dead;              // 쓰러져 있다 (kRespawnTime 뒤에 무작위 자리에서 체력을 채워 다시 나타난다)
    double respawnLeft;     // 다시 나타나기까지 남은 시간 (s)
    bool hasRanged;         // 적을 쓰러뜨려 유탄 발사기(4 번)와 테이저건(5 번)을 얻었다
    int grenades;           // 남은 유탄 수. 적을 쓰러뜨리면 kGrenades 발이 채워지고, 다 쏘면 유탄 발사기는 사라진다
    double stun;            // 기절해 있는 시간 (s): 움직이거나 공격할 수 없다
    bool smoke;             // 연막 안에 서 있다 (화면이 흐려진다)
    double tx, ty;          // 마지막으로 쏜 총알이 닿은 자리 (화면이 총알 자국을 그린다)
    Array<String> partModels;   // 마디 인형: 화면에 올린 몸 마디 모델들 (첫째가 몸통 = model)
    double animT;               // 걷기/달리기 동작의 재생 시각 (s)
    double lastX, lastY;        // 지난 틱의 위치 (속도로 동작을 고른다)
    int atkId;              // 휘두를 때마다 하나씩 늘어난다 (받는 쪽이 새 공격인지 알아보게)
    // game2 (PvP 파밍 게임): 직업과 동작. 마을에서는 cls = -1 이고 아래는 쓰지 않는다
    int cls;                // 직업: -1 없음(마을), 0 암살자, 1 창병, 2 궁수
    int act;                // 지금 하는 동작 (PlayerWorld::kAct...): 0 없음
    int actId;              // 동작을 시작할 때마다 하나씩 늘어난다 (받는 쪽이 새 동작인지 알아보게)
    int combo;              // 평타 몇 번째 (암살자 1타/2타를 번갈아)
    double actT, actLen;    // 동작이 시작된 뒤 지난 시간, 동작 길이 (s)
    double actDx, actDy;    // 동작으로 미끄러져 가는 방향 (단위 벡터)과
    double actDist;         // 그 거리 (m)
    double actYaw;          // 구르기처럼 몸을 가는 방향으로 돌리는 동작의 몸 방향
    bool actHit;            // 이번 동작의 판정을 이미 했는가
    double actCd;           // 다음 회피/구르기까지 남은 시간 (s)
    double mvx, mvy;        // game2: 지금 움직이는 속도 (m/s). 입력 속도로 서서히 다가간다 (출발·멈춤이 부드럽게)
    Array<double> poseOut;  // game2 화면: 지난 틱에 마디마다 놓은 자세 (마디 x 7). 동작이 바뀌면 여기서 새 동작으로 부드럽게 넘어간다
    String poseKey;         // game2 화면: 지난 틱의 동작 이름 (Idle / Walk / Run / 공격 이름)
    double poseBlend;       // game2 화면: 동작이 바뀐 뒤 섞어 넘어가는 시간이 얼마나 남았나 (s)
    String hold;            // game2 화면: 들고 있는 것의 팔 자세 동작 이름 (빈 문자열 = 빈손). Hold2_ 두 팔, HoldR_ 오른팔, HoldL_ 왼팔만 덮어쓴다
    bool twoHand;           // game2: 양손잡기 (창병은 창을 두 손으로 쥔다)
    double skillCd[3];      // game2 기술 칸 (0 기술1 E, 1 기술2 C, 2 견제 V) 다시 쓰기까지 남은 시간 (s)
    double slowT, slowK;    // game2: 느려짐 남은 시간과 비율 (0.3 = 30% 느려짐)
    double stealth;         // game2: 은신 남은 시간 (암살자)
    double blockT;          // game2: 방패 막기 남은 시간 (창병)
    double markT;           // game2: 표식 화살에 맞아 위치가 드러난 남은 시간
    double holdW;           // game2 화면: 팔 층이 얼마나 덮었나 (0 빈손 ~ 1 드는 자세). 들고 내릴 때 0.2 초쯤 섞어 넘어간다
    double airT, landT;     // game2 점프: 뛰어오른 뒤 지난 시간(공중일 때), 내려앉은 뒤 남은 착지 자세 시간
    bool wasActing;         // game2 화면: 지난 그림에서 동작(공격·대시 ...) 중이었나 (끝나면 걸음 위상을 발 자리에 맞춘다)
    double ikL, ikR, ikHip; // game2 발 IK: 왼·오른발 밑 땅이 몸 기준보다 높은 만큼(m, 부드럽게 따라감), 골반을 내린 만큼
    double leanAng, lastVf; // game2 화면: 출발·멈춤으로 몸이 앞뒤로 쏠린 각도(라디안, + 앞)와 지난 틱의 앞쪽 속도
    Player() : id(0), x(0), y(0), z(0), yaw(0), fwd(0), side(0), run(0), inYaw(0), sayLeft(0), sayId(0), hp(100), sinceHit(99), lastMelee(false), weapon(0), weaponShown(-1), swing(0), jumpH(0), jumpV(0), dead(false), respawnLeft(0), hasRanged(false), grenades(0), stun(0), smoke(false), tx(0), ty(0), animT(0), lastX(0), lastY(0), atkId(0), cls(-1), act(0), actId(0), combo(0), actT(0), actLen(0), actDx(0), actDy(0), actDist(0), actYaw(0), actHit(true), actCd(0), mvx(0), mvy(0), poseBlend(0), holdW(0), twoHand(false), slowT(0), slowK(0), stealth(0), blockT(0), markT(0), airT(0), landT(0), wasActing(false), ikL(0), ikR(0), ikHip(0), leanAng(0), lastVf(0) { for (int i = 0; i < 5; i++) cd[i] = 0; for (int i = 0; i < 3; i++) skillCd[i] = 0; }
};

// 건물 내부: 문 앞(밖)에서 B 를 누르면 지도 밖에 따로 놓인 방으로 옮겨지고, 방 안 문 앞에서 B 를 누르면 도로 나온다.
// 방 안의 문은 남쪽 벽(y = cy - hd)에 있다. portals.txt (생성기가 지도와 함께 내보낸다) 의 room / furn 줄로 정한다.
struct Room {
    String name, kind;           // kind: house, castle
    double outX, outY, outYaw;   // 문 앞(밖) 위치와, 나올 때 바라볼 방향
    double cx, cy, hw, hd;       // 방 중심과 반 크기 (x 반폭, y 반깊이)
    double ceil, floorZ;         // 천장 높이(바닥에서), 바닥 높이
    Room() : outX(0), outY(0), outYaw(0), cx(0), cy(0), hw(0), hd(0), ceil(0), floorZ(1) {}
};

// 여러 층 건물: 땅 위에 겹쳐 있는 걸을 수 있는 면(바닥판, 경사/계단)과 층마다 다른 벽. layout.txt (map 생성기가 내보낸다)
//   slab x0 y0 x1 y1 z               바닥판: 이 직사각형 안에서 높이 z 로 걸을 수 있다
//   ramp x0 y0 x1 y1 z0 z1 x|y       경사/계단: 직사각형 안에서 x(또는 y) 가 커질수록 높이가 z0 에서 z1 으로 바뀐다
//   spawn x y                        처음 서는 자리
//   wall x0 y0 x1 y1 두께 zmin zmax  벽: 선분. 발 높이가 [zmin-0.35, zmax-0.35) 일 때만 막는다 (층마다 다른 벽이 막도록)
// 바닥판·경사: 축에 나란한 사각형. rot 이면 (cx, cy) 에서 ang 만큼 돌린 지역 좌표 (s, t) 의 사각형 [x0,x1]x[y0,y1] (game2 집: oslab/oramp 줄)
struct Slab { double x0, y0, x1, y1, z; bool rot; double cx, cy, ca, sa; };
struct Ramp { double x0, y0, x1, y1, z0, z1; bool alongX; bool rot; double cx, cy, ca, sa; };
struct HouseBox { double cx, cy, ca, sa, hl, hw, z0, z1; };   // 집 안 (카메라를 당기는 곳): 돌린 사각형과 높이
struct Wall { double x0, y0, x1, y1, half, zmin, zmax; };
// 치료 상자 (오버워치처럼 바닥에 놓여 있다): 다친 사람이 다가가면 체력을 채우고, 한동안 사라졌다가 다시 나타난다. 저절로 회복되지는 않는다.
//   pack x y z kind     kind 0 작은 상자(+30, 10 초 뒤 다시), 1 큰 상자(+100, 25 초 뒤 다시)
struct Pack { double x, y, z; int kind; double cd; };
// 적 NPC: layout.txt 의 `enemy x y z` 자리에서 서성이다가, 가까이 온 사람을 쫓아와 때린다. 쓰러뜨리면 그 사람이 원거리 무기(소총)를 얻고, 한참 뒤 제자리에서 다시 나타난다.
// 유탄: 쏘면 곡선을 그리며 날아가 떨어진 자리에서 터진다. 피해는 없고, 연막이 퍼져 범위 안은 시야가 흐려진다.
struct Shot { double x0, y0, x1, y1, z, t, T; int kind; int owner; };
struct Zone { double x, y, z, r; int kind; double left; };
struct Missile { double x, y, z, vx, vy, left; int owner, kind, damage; };   // game2 날아가는 것: kind 0 투척 단검, 1 투창, 2 표식 화살, 3 석궁 화살
struct FxEvent { int kind, who; double x, y, z, dx, dy, dz; };              // game2 화면 효과를 낼 일 (kind = Particles::Kind, who = 일으킨 사람)
struct Trap { double x, y, z, arm; int owner; };                                // game2 궁수 덫 (arm: 깔린 뒤 작동까지 남은 시간)   // kind 0 기절(터지는 순간만 보임), 1 연막
struct Enemy {
    int id;                  // 화면/통신용 번호 (1000 + 순서)
    double x, y, z, yaw;     // 위치(발)와 몸 방향
    double hx, hy;           // 서성이는 중심 (처음 선 자리)
    double hp;
    bool dead;
    double respawnLeft;      // 다시 나타나기까지 (s)
    double atkCd;            // 다음 공격까지 (s)
    double stun;             // 기절해 있는 시간 (s)
    int atkId;               // 때릴 때마다 하나씩 늘어난다
    double wx, wy, wanderLeft;   // 서성이는 목표와 그 시간
};

class PlayerWorld;

// 무기 한 종류 = 클래스 하나. 무기마다 닿는 거리, 피해, 쿨다운(그리고 쿨다운 시계는 플레이어가 무기마다 따로 갖는다)과 쓰는 방식이 다르다.
// 무기 객체는 상태가 없다 (남은 쿨다운, 유탄 수 같은 것은 Player 에 있다).
class Weapon {
public:
    virtual ~Weapon() {}
    virtual int Id() const = 0;                       // 0 검, 1 창, 2 도끼, 3 유탄 발사기, 4 테이저건
    virtual double Reach() const = 0;                 // 닿는 거리 (m)
    virtual double CosCone() const { return 0.0; }    // 앞쪽 각도의 cos (작을수록 넓게 휘두른다)
    virtual int Damage() const = 0;
    virtual double Cooldown() const = 0;              // 다시 쓰기까지 (s)
    virtual bool IsRanged() const { return false; }   // 총: 적을 쓰러뜨려야 얻는다. 쓰는 사람의 평타와는 별개
    virtual bool CanEquip(const Player& p) const { (void)p; return true; }
    virtual bool Use(PlayerWorld& w, Player* a) const = 0;   // 한 번 쓴다. 맞혔으면 true
};

class MeleeWeapon : public Weapon {   // 검, 창, 도끼: 앞쪽 부채꼴 안의 가장 가까운 한 명을 벤다
public:
    bool Use(PlayerWorld& w, Player* a) const;
};
class Sword : public MeleeWeapon {
public:
    int Id() const { return 0; }
    double Reach() const { return 1.8; }
    double CosCone() const { return 0.5; }
    int Damage() const { return 10; }
    double Cooldown() const { return 0.6; }
};
class Spear : public MeleeWeapon {    // 멀리, 좁게
public:
    int Id() const { return 1; }
    double Reach() const { return 2.8; }
    double CosCone() const { return 0.85; }
    int Damage() const { return 8; }
    double Cooldown() const { return 0.8; }
};
class Axe : public MeleeWeapon {      // 가깝고 넓게, 아프지만 느리다
public:
    int Id() const { return 2; }
    double Reach() const { return 1.5; }
    double CosCone() const { return 0.3; }
    int Damage() const { return 16; }
    double Cooldown() const { return 1.1; }
};
class GrenadeLauncher : public Weapon {   // 연막탄 (피해 없음). 다 쏘면 사라진다
public:
    int Id() const { return 3; }
    double Reach() const { return 14.0; }
    int Damage() const { return 0; }
    double Cooldown() const { return 2.0; }
    bool IsRanged() const { return true; }
    bool CanEquip(const Player& p) const;
    bool Use(PlayerWorld& w, Player* a) const;
};
class Taser : public Weapon {             // 피해 없이 기절, 한 발 쏘면 8 초 뒤에야 다시 쏜다
public:
    int Id() const { return 4; }
    double Reach() const { return 12.0; }
    int Damage() const { return 0; }
    double Cooldown() const { return 8.0; }
    bool IsRanged() const { return true; }
    bool CanEquip(const Player& p) const;
    bool Use(PlayerWorld& w, Player* a) const;
};

class PlayerWorld {
public:
    static const int kMaxHp = 100;        // 체력
    static const double kRespawnTime() { return 3.0; }   // 쓰러진 뒤 다시 나타나기까지 (s)
    static const double kJumpSpeed() { return 5.0; }
    static const double kLandTime() { return 0.3; }    // game2 착지 자세 (JumpLand) 길이 (s)   // 뛰어오르는 속도 (m/s) -> 높이 0.9 m
    static const double kGravity() { return 14.0; }    // 중력 가속도 (m/s^2)
    static const int kWeapons = 5;        // 검, 창, 도끼, 유탄 발사기, 테이저건 (뒤의 둘은 적을 쓰러뜨려야 쓸 수 있다)
    static const int kGrenades = 2;       // 적을 쓰러뜨릴 때마다 받는 유탄 수
    static double kGrenadeRange() { return 14.0; }
    static double kSmokeRadius() { return 4.5; }
    static double kStunRadius() { return 3.5; }
    static const int kEnemyHp = 60;
    static const double kEnemyRespawn() { return 20.0; }
    static const Weapon& WeaponOf(int w);   // 무기 번호 -> 무기 객체 (범위 밖이면 검)
    bool Strike(Player* a, double reach, double cosCone, int damage);   // 앞쪽 부채꼴의 가장 가까운 사람/적 한 명을 친다 (근접 무기가 부른다)
    bool Taser(Player* a) { return taser(a); }
    void Launch(Player* a) { launch(a); }
    // 휘두르는 동안 팔과 무기의 자세 (웹 화면 client.js 와 같은 식). phi: 팔이 아래(0)에서 앞(1.57)·위(3.14)로 든 각도, rx: 무기가 앞으로 기운 각도, slide: 창이 앞으로 미끄러진 거리
    struct FighterPose { double phi, rx, slide; };
    static FighterPose PoseOf(int weapon, double swingLeft);
    static const double kSwingTime() { return 0.32; }
    static const double kArm() { return 0.36; }          // 어깨에서 손까지
    static const double kShoulderUp() { return 0.57; }   // 어깨 높이
    static const double kShoulderSide() { return 0.17; } // 몸 오른쪽으로 어깨까지
    bool SetWeapon(int id, int w);                                 // 1/2/3 키
    PlayerWorld();

    bool LoadGround(const String& text, String* error);            // tools/make_ground.js 가 만든 ground.txt
    bool ParseObstacles(const String& text, String* error);        // obstacles.txt: "x y 반지름" 줄들
    bool ParseLayout(const String& text, String* error, bool append = false);   // append: 지금 것을 지우지 않고 더한다
    // (x, y, z) 가 집 안인가 (layout 의 house 줄). 카메라를 사람 가까이 당기는 데 쓴다
    bool Indoors(double x, double y, double z) const;           // layout.txt: 바닥판/경사/벽 (여러 층 건물)
    double SurfaceAt(double x, double y, double zBase) const;      // 발 높이 zBase 에서 걸어갈 수 있는 면의 높이 (없으면 -99). layout 이 없으면 GroundAt 과 같다
    bool CanStand(double x, double y, double zBase) const { return isFree(x, y, -1, 0.0, zBase); }   // 그 높이에서 그 자리에 설 수 있나 (지도 검사용)
    int EnemyCount() const { return static_cast<int>(enemies_.size()); }
    const Enemy& EnemyAt(int i) const { return enemies_[static_cast<size_t>(i)]; }
    String StateItems() const;     // 접속자와 적의 JSON 항목들 ("{...},{...}")
    String EffectJson() const;     // "g":[날아가는 유탄],"z":[터진 자리]
    String PackBits() const;       // 치료 상자: 순서대로 1(놓여 있음) / 0(쓰여서 사라짐)
    int PackCount() const { return static_cast<int>(packs_.size()); }
    const Pack& PackAt(int i) const { return packs_[static_cast<size_t>(i)]; }
    static int PackHeal(int kind) { return kind == 1 ? 100 : 30; }          // 채워 주는 체력
    static double PackRespawn(int kind) { return kind == 1 ? 25.0 : 10.0; } // 다시 나타나기까지 (s)
    int WallCount() const { return static_cast<int>(walls_.size()); }
    bool ParsePortals(const String& text, String* error);          // portals.txt: 방과 가구(막히는 가구는 장애물 원이 된다)
    bool Jump(int id);                                             // 스페이스: 땅에 있을 때만 뛰어오른다
    bool Attack(int id, bool melee = false);                                           // F 키: 앞쪽 가까운 접속자 한 명을 때린다 (같은 방/마을 안에서만). 맞혔으면 true
    // ---- game2 ----
    enum { kActNone = 0, kActAttack = 1, kActHeavy = 2, kActDodge = 3, kActRoll = 4, kActDash = 5, kActRollAttack = 6, kActSkill1 = 7, kActSkill2 = 8, kActSkill3 = 9, kActKinds = 10 };
    static double SkillCooldown(int cls, int slot);                // 기술 다시 쓰기 시간 (s)
    static const char* SkillName(int cls, int slot);               // 기술 이름 (화면 표시)
    int MissileCount() const { return static_cast<int>(missiles_.size()); }
    const Missile& MissileAt(int i) const { return missiles_[static_cast<size_t>(i)]; }
    int TrapCount() const { return static_cast<int>(traps_.size()); }
    const Trap& TrapAt(int i) const { return traps_[static_cast<size_t>(i)]; }
    // 화면 효과를 낼 일 (맞음, 막음, 대시·착지 먼지, 연기 ...). 화면 쪽이 읽고 ClearFx 로 비운다 (안 비우면 512 개에서 멈춘다)
    int FxCount() const { return static_cast<int>(fx_.size()); }
    const FxEvent& FxAt(int i) const { return fx_[static_cast<size_t>(i)]; }
    void ClearFx() { fx_.clear(); }
    static const int kClasses = 3;                                 // 0 암살자, 1 창병, 2 궁수
    struct ActSpec { double len, hitAt, dist, reach, cosCone; int damage; double invFrom, invTo, moveFrom, moveTo; };   // 길이, 판정 시각, 가는 거리, 닿는 거리, 앞쪽 각도 cos, 피해, 무적 구간, 미끄러지는 구간(초, 없으면 처음부터 끝까지 u(2-u))
    static const ActSpec& SpecOf(int cls, int act);
    static const char* ActClip(int cls, int act, int combo, bool twoHand = false);   // 동작 이름 (양손잡기면 _2H) (마디 인형 동작 표의 clip 이름): Attack1, HeavyAttack, ...
    bool SetClass(int id, int cls);                                // 직업을 고른다 (0..2)
    void SetDefaultClass(int cls) { defaultClass_ = cls; }         // 접속하면 이 직업으로 시작 (-1: 마을)
    bool Act(int id, int act);                                     // 동작: 평타(달리면서면 대시 공격, 구르는 중이면 구르기 공격), 강공격, 회피, 구르기
    bool ParseStarts(const String& text, String* error);           // zones.txt 의 "start 이름 x y" 줄: 접속 순서대로 돌아가며 그 자리에서 시작한다
    int StartCount() const { return static_cast<int>(starts_.size() / 2); }
    bool Enter(int id);                                            // B 키: 문 앞이면 들어가거나 나온다. 옮겼으면 true
    int RoomAt(double x, double y) const;                          // 이 자리가 들어 있는 방 번호 (밖이면 -1)
    int RoomCount() const { return static_cast<int>(rooms_.size()); }
    const Room& RoomInfo(int i) const { return rooms_[static_cast<size_t>(i)]; }
    void SetSpawn(double x, double y) { spawnX_ = x; spawnY_ = y; }
    void SetMaxPlayers(int n) { max_ = n < 1 ? 1 : n; }
    void SetExternals(const Array<Circle2>& c) { external_ = c; }  // 움직이는 다른 몸(NPC): 지금 위치의 원
    void SetSpeeds(double walk, double run) { walk_ = walk; run_ = run; }

    bool Join(int id, const String& name);                         // 시작 위치 근처의 빈 곳에 세운다. 가득 찼거나 같은 id 면 false
    bool Leave(int id);
    bool SetInput(int id, int fwd, int side, int run, double yaw);
    bool Say(int id, const String& text);                          // 말풍선: 글자 수 60 까지, 길이에 따라 3~9 초
    void Step(double dt);

    int Count() const { return static_cast<int>(players_.size()); }
    const Player& At(int i) const { return players_[static_cast<size_t>(i)]; }
    Player* Find(int id);
    double GroundAt(double x, double y) const;                     // 표 밖은 아주 낮은 값(바다). 표를 안 읽었으면 어디나 평평한 땅(1 m)
    int ObstacleCount() const { return static_cast<int>(obs_.size()); }
    bool HasGround() const { return gw_ > 0; }
    double GroundMinX() const { return ox_; }                       // 땅 높이 표의 범위 (game2: 맵 왼쪽 아래 모서리와 한 변 길이)
    double GroundMinY() const { return oy_; }
    double GroundSpan() const { return gw_ > 1 ? (gw_ - 1) * cell_ : 0; }

    static String CleanName(const String& in);                     // JSON 을 깨뜨릴 글자를 바꾼다 (한글 등 UTF-8 은 그대로)
    static String CleanText(const String& in, int maxChars);      // 채팅 글: 조절 문자 제거, 따옴표/역슬래시 치환, 글자 수 제한 (UTF-8 글자 단위)

private:
    bool isFree(double x, double y, int self, double margin, double zb = -1e9) const;
    bool rayFree(double x, double y, double zb) const;                 // 총알이 지나갈 수 있는 점인가 (벽, 나무, 가로등에 안 막히나)
    bool taser(Player* a);                                             // 테이저건: 앞으로 곧게 날아가 처음 닿는 사람/적을 기절시킨다 (피해 없음)
    void launch(Player* a);                                            // 유탄 발사기
    void aimPoint(const Player& a, double* x, double* y) const;        // 유탄이 떨어질 자리
    void stepEffects(double dt);
    void damagePlayer(Player* t, int damage);
    void damageEnemy(Enemy* e, int damage, Player* killer);
    void moveEnemy(Enemy* e, double dx, double dy) const;
    void stepEnemies(double dt);
    bool findSpawn(double* x, double* y) const;
    bool randomSpawn(int self, double* x, double* y) const;   // 지도 안의 무작위 빈 자리 (다른 사람에게서 멀리)
    bool teleport(Player* p, double x, double y) const;           // 그 자리 근처 빈 곳으로 옮긴다
    void moveBy(size_t i, double vx, double vy);                  // 접속자 i 를 (vx, vy) 만큼 옮긴다 (장애물/사람에 밀리고 물가에서 멈춘다)
    void stepAct(Player& p, size_t i, double dt);                  // game2 동작 진행 (미끄러짐, 판정)
    bool invulnerable(const Player& p) const;                      // 회피/구르기 중 무적 구간
    bool recoverable(const Player& p) const;
    void emitFx(int kind, int who, double x, double y, double z, double dx, double dy, double dz);
    Array<FxEvent> fx_;
    void doSkill(Player& p, size_t i, int slot);                   // game2 기술이 나가는 순간 (판정 시각)
    void stepSkills(double dt);                                    // game2 날아가는 것, 덫, 상태 시간
    bool hitPlayer(Player* a, Player* t, int damage);              // 사람이 사람을 맞힌다: 뒤치기(암살자 2배), 방패 막기(앞쪽 -70%), 은신 풀림
    void nextStart();                                              // 다음 시작 자리를 spawnX_/spawnY_ 로

    Array<Player> players_;
    Array<Circle2> obs_;
    Array<Circle2> external_;
    Array<Slab> slabs_;
    Array<Ramp> ramps_;
    Array<HouseBox> houses_;
    Array<Wall> walls_;
    Array<Pack> packs_;
    Array<Enemy> enemies_;
    Array<Shot> shots_;
    Array<Zone> zones_;
    Array<Missile> missiles_;
    Array<Trap> traps_;
    Array<Room> rooms_;
    int gw_, gh_;
    double ox_, oy_, cell_;
    Array<double> height_;
    double spawnX_, spawnY_;
    int max_;
    double walk_, run_;
    int defaultClass_;
    Array<double> starts_;   // 시작 자리 x, y 쌍
    int nextStart_;
};

// 장면에 모델을 올리고 내리는 쪽(데스크톱 앱)이 구현한다
class PlayerSpawner {
public:
    virtual ~PlayerSpawner() {}
    virtual bool AddModel(int id, String* modelName) = 0;          // id 에 맞는 주민 모델을 올리고 장면 이름을 돌려준다
    virtual void RemoveModel(const String& modelName) = 0;
    virtual bool UsesPuppet() const { return false; }   // 몸을 마디 모델로 나눠 올릴 수 있으면 true (human_parts/p0.glb ...)
    virtual bool UsesOwnArm() const { return false; }   // 모델이 팔을 몸에 달고 있으면 true: 따로 오른팔 부품을 올리지 않는다
    virtual bool AddPart(const String& file, String* modelName) { (void)file; (void)modelName; return false; }   // 팔/무기 같은 부품 모델 (arm.glb, sword.glb, ...) 을 올린다
    // 모델을 여러 개 올리고 내릴 때 감싼다: 안쪽에서는 이름만 정하고, 월드 합치기/화면 갱신은 EndBatch 에서 한 번만 한다 (모델 하나마다 전체를 다시 만들면 접속자가 늘수록 몇 초씩 멈춘다)
    virtual void BeginBatch() {}
    virtual void EndBatch() {}
};

// 군인을 마디(몸통, 머리, 팔, 다리 …)로 나눈 인형. 마디마다 모델 하나, 동작(Idle/Walk/Run)은 프레임별 자세 표(human_anim.txt)로 재생한다.
// 웹 화면과 같은 걷기/달리기 동작을 엔진 뷰어에서도 보이게 한다. tools/bake_human_parts.py 가 만든다.
struct PuppetClip {
    String name;
    int frames;
    double length;
    Array<double> data;   // 프레임마다 마디당 7 개: 이동(x y z) + 회전(x y z w), GLB 좌표
};
struct Puppet {
    int parts;
    Array<PuppetClip> clips;
    Array<int> parent;      // 마디마다 부모 마디 번호 (-1 = 뿌리). 비었으면 뼈대 정보 없음 (마디마다 따로 섞는다)
    Array<double> rest;     // 마디마다 서 있는 자세의 월드 이동 3 + 회전 4 (GLB 좌표)
    Puppet() : parts(0) {}
};

class Players : public Listener {
public:
    Players();
    bool LoadPuppet(const String& text);   // human_anim.txt 를 읽는다. 성공하면 접속자를 마디 인형으로 올린다
    // game2: 직업(0 암살자, 1 창병, 2 궁수)의 마디 인형 (<이름>_parts/<이름>_anim.txt). partDir 은 spawner->AddPart 에 넘길 마디 모델 앞부분 (예: "assassin_parts/")
    // 앞쪽이 GLB -Z 로 만들어져 있어 몸을 반 바퀴 돌려 올린다
    bool LoadClassPuppet(int cls, const String& text, const String& partDir);
    // game2: 팔 층. 걷기·뛰기(하체 층)와 따로, 팔 마디(빗장뼈~손)를 드는 자세 동작으로 덮어쓴다. clip 은 "Hold2_Box" 같은 동작 이름, 빈 문자열이면 빈손(팔을 흔든다)
    bool SetHold(int id, const String& clip);
    bool SetTwoHand(int id, bool on);
    void SetViewerId(int id) { viewerId_ = id; }   // 이 화면의 주인 (은신한 다른 사람은 3 m 밖이면 안 보인다)   // game2: 양손잡기 (창병: 창을 두 손으로, 공격은 _2H 동작)
    PlayerWorld& World() { return world_; }
    // game2 발 IK: 발마다 그 자리 땅 높이에 발바닥을 맞추고(경사·계단), 낮은 쪽 발이 닿게 골반을 내린다.
    //   footLift: 걸음에서 발을 드는 높이 배수 (1 = 동작 그대로, 0.5 = 절반, 1.5 = 더 높이). 0~2.5
    void SetFootIK(bool on) { footIK_ = on; }
    bool FootIK() const { return footIK_; }
    void SetFootLift(double k) { footLift_ = k < 0 ? 0 : (k > 2.5 ? 2.5 : k); }
    double FootLift() const { return footLift_; }
    void SetSpawner(PlayerSpawner* s) { spawner_ = s; }
    void SetNext(Listener* l) { next_ = l; }                       // 순찰 등 다른 Listener 도 같이 부른다
    void SetNpcNames(const Array<String>& names) { npcs_ = names; }

    bool Join(int id, const String& name);
    void Leave(int id);
    // 한 줄 명령: "join <id> <이름>", "leave <id>", "input <id> <앞뒤> <좌우> <달리기> <방향>", "chat <id> <글>", "enter <id>" (문 앞에서 B), "attack <id>" (F), "jump <id>" (스페이스), "weapon <id> <0|1|2>" (검/창/도끼),
    // game2: "class <id> <0|1|2>" (암살자/창병/궁수), "act <id> <1..4>" (평타/강공격/회피/구르기). 처리했으면 true
    bool Command(const String& line);
    // 지금 모두의 상태: {"t":..,"p":[{"id":..,"n":"..","x":..,"y":..,"z":..,"yaw":..},...]} (NPC 의 id 는 -1, -2, ...)
    String StateJson(Engine& e, double time);
    // 지금 보이는 말풍선 (모델 이름 + 글 + 사라질 시뮬레이션 시각). 데스크톱의 SpeechBubbles 에 그대로 넘긴다
    Array<Bubble> Bubbles() const;

    void OnStart(Engine& e) override;
    void OnTick(Engine& e, double time, double dt) override;
    void OnEvent(Engine& e, const Event& ev) override;
    void OnStop(Engine& e) override;

private:
    void attachFighter(Player* p);
    void poseFighter(Engine& e, Player* p);
    void posePuppet(Engine& e, Player* p, double dt);
    void footIK(const Puppet& pu, Player* p, double* pose, const dhQuat& base, double dt);
    void blendPose(const Puppet& pu, double* a, const double* b, double mix, const bool* mask = NULL) const;   // mask 가 있으면 mask[k] 인 마디만 섞는다 (나머지는 a 그대로, 자식은 따라온다)   // 자세 a 를 b 쪽으로 mix 만큼 (관절 기준으로) 섞는다
    bool puppetPose(const Puppet& pu, const PuppetClip& c, double t, bool loop, int part, double* o) const;   // 시각 t 의 마디 자세 (프레임 사이는 이어 붙인다)
    bool addBody(Player* p);                                       // 마디 인형(직업이 있으면 그 직업의 인형)이나 주민 모델을 올린다
    void removeBody(Player* p);
    static bool parsePuppet(const String& text, Puppet* out);
    PlayerWorld world_;
    PlayerSpawner* spawner_;
    Puppet puppet_;
    Puppet classPuppet_[PlayerWorld::kClasses];
    String classDir_[PlayerWorld::kClasses];
    double hand_[3];      // 이번 틱 오른손 자리 (마디 인형일 때 무기를 쥘 곳)
    bool haveHand_;
    int viewerId_ = -1;
    double footLift_ = 1.0;   // game2 걸음 발 들림 배수 (동작 표의 발 높이에 곱한다)
    bool footIK_ = true;      // game2 발 IK 켜기
    Listener* next_;
    Array<String> npcs_;
    double time_;
};

}  // namespace sim
}  // namespace simul

#endif  // CORE_CSIMUL_PLAYERS_H
