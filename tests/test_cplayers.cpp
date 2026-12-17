// CSimul 접속자 테스트: 걷기, 장애물/접속자/물가에 막힘, 입장과 퇴장, 채팅 글 걸러내기, 한 줄 명령
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "CSimul/Players.h"
#include "TestUtil.h"

using namespace simul;
using namespace simul::sim;

namespace {

int g_fail = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        printf("FAIL: %s\n", what);
        ++g_fail;
    }
}
bool near(double a, double b, double tol = 1e-3) { return fabs(a - b) <= tol; }

// 4x4 땅: 대부분 높고(2 m), 오른쪽 한 줄(x = 1 m)은 물가(0 m). 칸 1 m, 원점 (-2, -2)
const char* kGround =
    "size 4 4\n"
    "origin -2 -2\n"
    "cell 1\n"
    "2 2 2 0\n"
    "2 2 2 0\n"
    "2 2 2 0\n"
    "2 2 2 0\n";

void walk(PlayerWorld& w, double seconds) {
    for (double t = 0; t < seconds; t += 0.05) w.Step(0.05);
}

void testWalk() {
    PlayerWorld w;
    check(w.Join(1, "한솔"), "join");
    check(!w.Join(1, "again"), "같은 id 는 두 번 못 들어온다");
    check(w.Count() == 1, "한 명");
    check(near(w.At(0).x, 0) && near(w.At(0).y, 0), "시작 위치");
    w.SetInput(1, 1, 0, 0, 0.0);   // yaw 0: 앞쪽은 -y
    walk(w, 2.0);
    check(near(w.At(0).y, -5.0, 0.05), "2초에 5 m (2.5 m/s) 앞(-y)으로");
    check(near(w.At(0).x, 0, 1e-6), "옆으로는 안 간다");
    w.SetInput(1, 0, 1, 1, 0.0);   // 오른쪽(-x), 달리기
    walk(w, 1.0);
    check(near(w.At(0).x, -5.0, 0.05), "오른쪽은 -x 이고 달리면 5 m/s");
    check(w.Leave(1) && w.Count() == 0, "퇴장");
    check(!w.Leave(1), "없는 id 퇴장은 false");
    check(!w.SetInput(7, 1, 0, 0, 0), "없는 id 입력은 false");
}

void testBlocked() {
    PlayerWorld w;
    String err;
    w.ParseObstacles("# 나무\n0 -3 1\n", &err);
    w.Join(1, "a");
    w.SetInput(1, 1, 0, 0, 0.0);
    walk(w, 4.0);
    check(w.At(0).y > -3 + 1 + 0.4 - 0.05, "장애물(나무)을 뚫지 못한다");
    check(w.At(0).y < -3 + 1 + 0.4 + 1.0, "그래도 닿을 때까지는 간다");
    // 두 사람이 겹치지 않는다
    PlayerWorld v;
    v.Join(1, "a");
    v.Join(2, "b");
    double dx = v.At(0).x - v.At(1).x, dy = v.At(0).y - v.At(1).y;
    check(sqrt(dx * dx + dy * dy) >= 0.8, "시작할 때 겹치지 않는다");
    v.SetInput(1, 1, 0, 0, 0.0);
    v.SetInput(2, 1, 0, 0, 0.0);
    walk(v, 3.0);
    dx = v.At(0).x - v.At(1).x; dy = v.At(0).y - v.At(1).y;
    check(sqrt(dx * dx + dy * dy) >= 0.8 - 1e-6, "같이 걸어도 겹치지 않는다");
    // 외부 몸(NPC)
    PlayerWorld u;
    u.Join(1, "a");
    Array<Circle2> ext;
    ext.push_back(Circle2(0, -2, 0.8));
    u.SetExternals(ext);
    u.SetInput(1, 1, 0, 0, 0.0);
    walk(u, 3.0);
    check(u.At(0).y > -2 + 0.8 - 0.05, "NPC 에도 막힌다");
}

void testGround() {
    PlayerWorld w;
    String err;
    check(w.LoadGround(kGround, &err), "땅 높이 읽기");
    check(near(w.GroundAt(-1, -1), 2.0), "높이 2");
    check(near(w.GroundAt(1, 0), 0.0), "물가 0");
    check(w.GroundAt(-5, 0) < -50, "표 밖은 바다");
    w.SetSpawn(-1, -1);
    w.Join(1, "a");
    check(near(w.At(0).z, 2.0), "발 높이가 땅을 따른다");
        w.SetInput(1, 0, 1, 0, 3.14159265358979);   // yaw=pi 면 오른쪽이 +x (물가 쪽)
    walk(w, 5.0);
    check(w.GroundAt(w.At(0).x, w.At(0).y) >= 0.65, "물가(낮은 땅)로는 들어가지 않는다");
    check(w.At(0).x < 1.6, "물가 앞에서 멈춘다");
    PlayerWorld bad;
    check(!bad.LoadGround("size 2 2\norigin 0 0\ncell 1\n1 1\n", &err), "줄이 모자라면 실패");
}

void testChat() {
    check(PlayerWorld::CleanText("  안녕 \"하세요\" \\ 끝  ", 60) == "안녕 '하세요' / 끝", "따옴표/역슬래시 치환, 앞뒤 공백 제거");
    check(PlayerWorld::CleanText("a\nb\tc", 60) == "a b c", "조절 문자는 공백으로");
    const String cut = PlayerWorld::CleanText("가나다라마바사", 3);
    check(cut == "가나다", "글자 수(한글 3자)로 자른다");
    check(PlayerWorld::CleanName("a\"b") == "a_b", "이름의 따옴표");
    check(PlayerWorld::CleanName("") == "guest", "빈 이름");
    PlayerWorld w;
    w.Join(1, "a");
    check(!w.Say(1, "   "), "빈 말은 안 한다");
    check(!w.Say(9, "hi"), "없는 id");
    check(w.Say(1, "안녕"), "말하기");
    check(w.At(0).say == "안녕" && w.At(0).sayLeft > 3.0 && w.At(0).sayId == 1, "말풍선 시간과 번호");
    walk(w, 2.0);
    check(w.At(0).say == "안녕", "아직 보인다");
    walk(w, 2.0);
    check(w.At(0).say.empty(), "시간이 지나면 사라진다");
    w.Say(1, "또");
    check(w.At(0).sayId == 2, "말할 때마다 번호가 늘어난다");
}

void testCommands() {
    Players g;
    check(g.Command("join 5 마리"), "join 명령");
    check(g.World().Count() == 1 && g.World().At(0).name == "마리", "이름");
    check(g.Command("input 5 1 0 0 0.0"), "input 명령");
    check(g.Command("chat 5 안녕 하세요"), "chat 명령");
    check(g.World().At(0).say == "안녕 하세요", "chat 은 id 뒤의 나머지 전체");
    g.World().Step(0.05);
    check(g.World().At(0).fwd == 1, "입력이 들어갔다");
    check(!g.Command("input 5 1 0"), "모자란 인자는 거절");
    check(!g.Command("nonsense"), "모르는 명령");
    check(!g.Command("enter 5"), "문 앞이 아니면 enter 는 false");
    check(g.Command("leave 5") && g.World().Count() == 0, "leave 명령");
    g.World().SetMaxPlayers(2);
    g.Command("join 1 a"); g.Command("join 2 b");
    check(!g.Command("join 3 c"), "가득 차면 못 들어온다");
}


// 건물 내부: 문 앞에서 B 로 방에 들어가고 나온다. 방 안은 벽과 가구에 막힌다.
const char* kPortals =
    "room h1 house 0 -1 0 100 0 3 3 2.7 1 fff0d6 c9a37a\n"
    "furn h1 100 1.5 1 1 0.75 8a5a3c 1 0\n"
    "furn h1 100 0 2 2 0.03 e86a5f 0 0\n";

void testRooms() {
    PlayerWorld w;
    String err;
    check(w.LoadGround(kGround, &err), "ground");
    check(w.ParsePortals(kPortals, &err), "portals 읽기");
    check(w.RoomCount() == 1 && w.RoomInfo(0).name == "h1", "방 하나");
    check(w.ObstacleCount() == 1, "막히는 가구만 장애물이 된다 (깔개는 아님)");
    w.SetSpawn(0, 0);
    w.Join(1, "a");
    w.Find(1)->x = -1.5; w.Find(1)->y = 1.0;   // 문 앞(0, -1) 에서 2.5 m
    check(!w.Enter(1), "문에서 멀면 아무 일도 없다");
    w.Find(1)->x = 0.5; w.Find(1)->y = -1;
    check(w.Enter(1), "문 앞에서 B");
    const Player& p = *w.Find(1);
    check(w.RoomAt(p.x, p.y) == 0, "방 안에 들어왔다");
    check(near(p.x, 100, 0.6) && near(p.y, -1.5, 0.6), "방 남쪽 문 안쪽");
    check(near(p.z, 1.0), "바닥 높이");
    check(!w.Enter(2), "없는 접속자");
    // 방 안: 문에서 멀어지면 B 가 안 먹고, 벽 너머로는 못 간다
    w.Find(1)->x = 100; w.Find(1)->y = 0;
    check(!w.Enter(1), "방 한가운데서는 나갈 수 없다");
    w.SetInput(1, 1, 0, 1, 3.14159265);   // 방 안쪽(+y) 으로 달린다
    walk(w, 6);
    check(w.Find(1)->y < 3.0 - 0.4, "북쪽 벽에 막힌다");
    check(fabs(w.Find(1)->x - 100) < 3.0, "방 밖으로 못 나간다");
    w.Find(1)->x = 100; w.Find(1)->y = -2.4; w.SetInput(1, 0, 0, 0, 0);
    check(w.Enter(1), "문 앞에서 B 로 나온다");
    check(w.RoomAt(w.Find(1)->x, w.Find(1)->y) < 0 && near(w.Find(1)->x, 0, 0.6) && near(w.Find(1)->y, -1, 0.6), "문 앞(밖)에 나온다");
    // 문 앞이 이미 차 있으면 가까운 빈 곳에
    w.Join(2, "b");
    w.Find(2)->x = 0.5; w.Find(2)->y = -1;
    check(w.Enter(2), "두 번째도 들어간다");
    check(w.RoomAt(w.Find(2)->x, w.Find(2)->y) == 0, "두 번째도 방 안");
    w.Find(1)->x = 0.5; w.Find(1)->y = -1;   // 1 번이 문 앞에 선 채 2 번이 나오면
    w.Find(2)->x = 100; w.Find(2)->y = -2.4;
    check(w.Enter(2), "나온다");
    check(hypot(w.Find(2)->x - w.Find(1)->x, w.Find(2)->y - w.Find(1)->y) >= 0.8, "문 앞이 차 있으면 가까운 빈 곳에 나온다 (겹치지 않는다)");
}

void testJump() {
    PlayerWorld w;
    w.SetSpawn(0, 0);
    w.Join(1, "a");
    const double g0 = w.Find(1)->z;
    check(w.Jump(1), "땅에서 뛴다");
    check(!w.Jump(1), "공중에서는 다시 못 뛴다");
    double top = 0;
    for (int i = 0; i < 10; i++) { w.Step(0.05); if (w.Find(1)->z - g0 > top) top = w.Find(1)->z - g0; }
    check(top > 0.5 && top < 1.1, "0.9 m 안팎까지 올라간다");
    for (int i = 0; i < 20; i++) w.Step(0.05);
    check(near(w.Find(1)->z, g0, 1e-6) && w.Jump(1), "1 초 안에 내려와 다시 뛸 수 있다");
}

void testHp() {
    PlayerWorld w;
    w.SetSpawn(0, 0);
    w.Join(1, "a"); w.Join(2, "b");
    w.Find(1)->x = 0; w.Find(1)->y = 0; w.Find(2)->x = 0; w.Find(2)->y = 1.0;   // 2 번은 1 번의 앞(+y)
    w.SetInput(1, 0, 0, 0, 3.14159265);   // 1 번이 +y 를 본다
    check(near(w.Find(2)->hp, 100), "처음엔 가득");
    check(w.Attack(1), "앞의 사람을 때린다");
    check(near(w.Find(2)->hp, 90), "10 줄었다");
    check(!w.Attack(1), "연타는 안 된다 (쿨다운)");
    w.Step(0.7);
    w.SetInput(1, 0, 0, 0, 0);   // 뒤를 보면 못 맞힌다
    check(!w.Attack(1), "등 뒤는 못 때린다");
    w.Step(0.7);
    w.SetInput(1, 0, 0, 0, 3.14159265);
    w.Find(2)->x = 0; w.Find(2)->y = 3.0;
    check(!w.Attack(1), "멀면 못 때린다");
    w.Find(2)->y = 1.0;
    w.Find(2)->hp = 10;
    w.Step(0.7);
    check(w.Attack(1), "마지막 한 대");
    check(w.Find(2)->dead && near(w.Find(2)->hp, 0), "쓰러진다");
    for (int k = 0; k < PlayerWorld::kWeapons; k++) w.Find(1)->cd[k] = 0;
    check(!w.Attack(1), "쓰러진 사람은 때릴 수 없다");
    w.SetInput(2, 1, 0, 0, 0);
    w.Step(1.0);
    check(w.Find(2)->dead && near(w.Find(2)->y, 1.0), "쓰러져 있는 동안은 움직이지 않는다");
    w.Step(2.2);
    check(!w.Find(2)->dead && near(w.Find(2)->hp, 100), "3 초 뒤 체력을 채워 다시 나타난다");
    // 무기: 창은 멀리(좁게), 도끼는 가깝게(세게)
    w.Find(2)->x = 0; w.Find(2)->y = 2.4; w.Find(2)->hp = 100;
    w.Step(2.0);
    check(!w.Attack(1), "검은 2.4 m 에 안 닿는다");
    w.Step(2.0);
    check(w.SetWeapon(1, 1) && !w.SetWeapon(1, 5) && !w.SetWeapon(9, 1), "창으로 바꾼다 (없는 무기/사람은 안 된다)");
    check(w.Attack(1) && near(w.Find(2)->hp, 92), "창은 2.4 m 에서 8");
    w.Step(2.0);
    w.SetWeapon(1, 2);
    w.Find(2)->y = 1.2; w.Find(2)->hp = 100;
    check(w.Attack(1) && near(w.Find(2)->hp, 84), "도끼는 16");
    const int ak = w.Find(1)->atkId;
    w.Step(2.0);
    w.Find(2)->y = 9;
    check(!w.Attack(1) && w.Find(1)->atkId == ak + 1, "헛스윙도 휘두른 것으로 센다");
    w.SetWeapon(1, 0);
    w.Find(2)->hp = 100; w.Find(2)->y = 1.0;
    w.Find(2)->hp = 50; w.Find(2)->sinceHit = 0;
    for (int i = 0; i < 100; i++) w.Step(0.1);   // 10 초
    check(near(w.Find(2)->hp, 50), "체력은 저절로 차지 않는다");
}

void testEnemies() {
    PlayerWorld w;
    String err;
    check(w.ParseLayout("enemy 6 0 1\n", &err) && w.EnemyCount() == 1, "enemy 줄을 읽는다");
    w.SetMaxPlayers(4);
    w.Join(1, "a");
    Player* a = w.Find(1);
    a->x = 0; a->y = 0;
    check(!w.SetWeapon(1, 3), "적을 잡기 전에는 유탄 발사기를 쓸 수 없다");
    for (int i = 0; i < 40; i++) w.Step(0.1);   // 4 초: 6 m 앞의 적이 쫓아와 때린다
    check(a->hp < 100, "적이 쫓아와 때린다");
    check(w.EnemyAt(0).x < 3.0, "적이 가까이 왔다");
    // 적을 향해 검을 휘둘러 쓰러뜨린다 (피해 10, 체력 60)
    a->hp = 100;
    for (int i = 0; i < 12 && !w.EnemyAt(0).dead; i++) {
        const Enemy& e = w.EnemyAt(0);
        w.SetInput(1, 0, 0, 0, atan2(e.x - a->x, -(e.y - a->y)));
        a->hp = 100;
        w.Step(0.05);
        w.Attack(1);
        w.Step(0.7);
    }
    check(w.EnemyAt(0).dead, "적을 쓰러뜨린다");
    check(a->hasRanged && a->grenades == 2 && w.SetWeapon(1, 3), "쓰러뜨리면 유탄 발사기(2발)를 얻는다");
    a->hp = 100;
    for (int i = 0; i < 260; i++) w.Step(0.1);   // 26 초
    check(!w.EnemyAt(0).dead && near(w.EnemyAt(0).hp, 60), "한참 뒤 적이 다시 나타난다");
    // 테이저건: 피해 없이 기절시킨다 (벽에 막히면 못 맞힌다)
    PlayerWorld w2;
    w2.ParseLayout("wall 5 -3 5 3 0.2 0 3\n", &err);
    w2.SetMaxPlayers(4);
    w2.Join(1, "a"); w2.Join(2, "b");
    w2.Find(1)->x = 0; w2.Find(1)->y = 0; w2.Find(2)->x = 0; w2.Find(2)->y = 8;
    w2.Find(1)->hasRanged = true;
    w2.SetWeapon(1, 4);
    w2.SetInput(1, 0, 0, 0, 3.14159265);   // +y 쪽
    check(w2.Attack(1) && w2.Find(2)->stun > 2 && near(w2.Find(2)->hp, 100), "테이저건은 8 m 앞의 사람을 피해 없이 기절시킨다");
    check(!w2.Attack(1), "테이저건은 한 발 쏘면 바로 다시 쏠 수 없다");
    w2.SetInput(2, 1, 0, 0, 0);
    w2.Step(0.5);
    check(near(w2.Find(2)->y, 8), "기절하면 움직일 수 없다");
    w2.Step(3.0);
    check(w2.Find(2)->stun <= 0, "기절은 풀린다");
    w2.Step(8.0);   // 다시 쏠 수 있을 때까지
    w2.Find(2)->x = 10; w2.Find(2)->y = 0;
    w2.SetInput(1, 0, 0, 0, 1.5707963);   // +x 쪽: 5 m 앞에 벽
    check(!w2.Attack(1) && w2.Find(2)->stun <= 0, "벽 뒤의 사람은 못 맞힌다");
    // 총을 들고 있어도 평타(근접)는 칠 수 있다: 총 쿨다운과 근접 쿨다운은 따로다
    PlayerWorld w3;
    w3.SetMaxPlayers(4);
    w3.Join(1, "a"); w3.Join(2, "b");
    w3.Find(1)->x = 0; w3.Find(1)->y = 0; w3.Find(2)->x = 0; w3.Find(2)->y = 1.2;   // 1.2 m 앞
    w3.Find(1)->hasRanged = true;
    w3.SetWeapon(1, 4);
    w3.SetInput(1, 0, 0, 0, 3.14159265);   // +y 쪽
    w3.Attack(1);   // 테이저를 쏜다 (다음 발까지 8 초)
    w3.Find(2)->stun = 0; w3.Find(2)->hp = 100;
    check(w3.Attack(1, true) && near(w3.Find(2)->hp, 90), "테이저건을 들고 있어도 평타(근접)는 검 피해로 바로 칠 수 있다");
    w3.Step(0.7); w3.Find(2)->hp = 100;
    w3.SetWeapon(1, 0);
    check(w3.Attack(1) && near(w3.Find(2)->hp, 90), "테이저를 쏜 직후 검으로 바꿔도 바로 벤다 (쿨다운이 따로)");
    // 무기마다 쿨다운이 따로다: 검을 휘두른 직후 도끼로 바꿔도 바로 치고, 검은 아직 쿨다운 중이다
    w3.Step(1.0);
    w3.Find(2)->hp = 100;
    w3.SetWeapon(1, 0);
    check(w3.Attack(1) && near(w3.Find(2)->hp, 90), "검으로 친다");
    w3.SetWeapon(1, 2);
    check(w3.Attack(1) && near(w3.Find(2)->hp, 74), "곧바로 도끼로 바꿔도 바로 친다 (도끼 피해 16)");
    w3.SetWeapon(1, 0);
    check(!w3.Attack(1), "검은 자기 쿨다운이 남아 있다");
    // 유탄: 떨어진 자리에서 연막이 퍼진다 (범위 안 사람의 smoke, 기절은 없다)
    {
        PlayerWorld w3;
        w3.SetMaxPlayers(4);
        w3.Join(1, "a"); w3.Join(2, "b");
        w3.Find(1)->x = 0; w3.Find(1)->y = 0; w3.Find(2)->x = 0; w3.Find(2)->y = 13;
        w3.Find(1)->hasRanged = true; w3.Find(1)->grenades = 2;
        w3.SetWeapon(1, 3);
        w3.SetInput(1, 0, 0, 0, 3.14159265);
        w3.Attack(1);
        w3.Step(0.2);
        check(w3.EffectJson().find("\"g\":[[") != String::npos, "날아가는 유탄이 상태에 실린다");
        w3.Step(1.0);
        check(near(w3.Find(2)->hp, 100) && w3.Find(2)->stun <= 0, "유탄은 피해도 기절도 없다");
        check(w3.Find(2)->smoke, "터진 자리 가까이 있으면 연막 속에 든다");
        w3.Step(10.0);
        check(!w3.Find(2)->smoke, "연막은 한참 뒤 걷힌다");
    }
    PlayerWorld w4;   // 유탄은 두 발뿐: 다 쏘면 발사기는 사라진다
    w4.SetMaxPlayers(2);
    w4.Join(1, "a");
    w4.Find(1)->hasRanged = true; w4.Find(1)->grenades = 2;
    w4.SetWeapon(1, 3);
    w4.Attack(1);
    check(w4.Find(1)->grenades == 1 && w4.Find(1)->weapon == 3, "유탄을 한 발 쓰면 한 발 남는다");
    w4.Step(2.1);
    w4.Attack(1);
    check(w4.Find(1)->grenades == 0 && w4.Find(1)->weapon == 0 && !w4.SetWeapon(1, 3), "다 쏘면 유탄 발사기는 사라진다");
}

void testPacks() {
    PlayerWorld w;
    String err;
    check(w.ParseLayout("pack 5 0 1 0\npack 9 0 1 1\n", &err), "pack 줄을 읽는다");
    check(w.PackCount() == 2, "상자 둘");
    w.SetMaxPlayers(4);
    w.Join(1, "a");
    Player* a = w.Find(1);
    a->x = 5; a->y = 0; a->hp = 100;
    w.Step(0.1);
    check(w.PackAt(0).cd == 0, "체력이 가득이면 상자를 쓰지 않는다");
    a->hp = 40;
    w.Step(0.1);
    check(near(a->hp, 70) && w.PackAt(0).cd > 9, "작은 상자는 30 을 채우고 사라진다");
    a->hp = 40;
    w.Step(0.1);
    check(near(a->hp, 40), "사라진 상자는 쓸 수 없다");
    a->hp = 100;
    for (int i = 0; i < 110; i++) w.Step(0.1);   // 11 초
    check(w.PackAt(0).cd == 0, "10 초 뒤 다시 나타난다");
    a->hp = 40; a->x = 9; a->y = 0;
    w.Step(0.1);
    check(near(a->hp, 100) && w.PackAt(1).cd > 24, "큰 상자는 가득 채운다");
    a->hp = 10; a->x = 9; a->y = 0; a->z = 4.2;
    w.Step(0.1);
    check(near(a->hp, 10), "다른 층의 상자는 쓸 수 없다");
}

void testLayout() {
    // 1층 바닥(땅 1 m), 2층 바닥판(4.2 m, x 0..10), 계단(x -6..0 에서 1 -> 4.2), 층별 벽
    PlayerWorld w;
    String err;
    check(w.ParseLayout("slab 0 -4 10 4 4.2\n"
                        "ramp -6 -1 0 1 1.0 4.2 x\n"
                        "wall -6 -1 0 -1 0.2 1.0 4.2\n"
                        "wall 5 -4 5 -1 0.2 4.2 7.4\n", &err), "layout 읽기");
    check(w.WallCount() == 2, "벽 두 개");
    check(fabs(w.SurfaceAt(5, 0, 1.0) - 1.0) < 1e-9, "1층 사람은 2층 바닥판 아래(1층 바닥)를 걷는다");
    check(w.SurfaceAt(5, 0, 4.2) > 4.0 && w.SurfaceAt(5, 0, 4.2) < 4.4, "2층 바닥 위");
    check(w.SurfaceAt(-3, 0, 2.6) > 2.5 && w.SurfaceAt(-3, 0, 2.6) < 2.7, "계단 중간 높이");
    check(fabs(w.SurfaceAt(-3, 0, 1.0) - 1.0) < 1e-9, "계단 중간으로 옆에서 뛰어오를 수는 없다");
    check(w.SurfaceAt(20, 20, 4.2) < 0, "2층 가장자리 밖으로는 떨어지는 높이라 막는다");
    check(w.Join(1, "a"), "join");
    Player* p = w.Find(1);
    p->x = -7.5; p->y = 0; p->z = 1.0;
    w.Step(0.01);
    w.SetInput(1, 1, 0, 0, 3.14159265358979 / 2);   // yaw +90 도: 앞이 +x
    for (int i = 0; i < 400 && p->x < 5; i++) w.Step(0.05);
    check(p->x > 4.5, "계단을 걸어 2층에 닿는다");
    check(fabs(p->z - 4.2) < 0.05, "발 높이가 2층 바닥");
    // 1층 벽은 2층 높이에서는 막지 않고, 층 벽은 그 층에서만 막는다
    p->x = 3; p->y = -3.5; p->z = 4.2;
    w.SetInput(1, 1, 0, 0, 0);   // yaw 0: 앞이 -y
    for (int i = 0; i < 4; i++) w.Step(0.05);
    check(p->y < -3.5, "2층 바닥판 위에서 아래(-y)로 걷는다");
}

// game2 집: 돌린 바닥판(oslab)·돌린 경사(oramp)·집 안(house), append 로 더하기
void testRotatedLayout() {
    PlayerWorld w;
    String err;
    check(w.ParseLayout("slab 100 100 101 101 1.5\n", &err), "먼저 있는 layout");
    // 집 중심 (10, 20), 90 도 돌림: 지역 s 축 = 세계 +y, t 축 = 세계 -x
    check(w.ParseLayout("oslab 10 20 1.5707963 -4 -3 4 3 4.0\n"
                        "oramp 10 20 1.5707963 0 -1 3 1 1.0 4.0 s\n"
                        "house 10 20 1.5707963 4 3 0.5 9\n", &err, true), "oslab/oramp/house 읽기 (append)");
    check(fabs(w.SurfaceAt(100.5, 100.5, 1.5) - 1.5) < 1e-9, "append 는 앞의 것을 지우지 않는다");
    check(fabs(w.SurfaceAt(10 + 2.5, 20 + 3.5, 4.0) - 4.0) < 1e-6, "돌린 바닥판 위 (세계 x 는 지역 -t, y 는 s)");
    check(fabs(w.SurfaceAt(10 + 3.5, 20, 1.0) - 1.0) < 1e-9 && w.SurfaceAt(10 + 3.5, 20, 4.0) < 0, "돌린 바닥판 밖 (지역 t=-3.5): 땅이 너무 낮아 떨어짐");
    check(fabs(w.SurfaceAt(10, 20 + 1.5, 2.5) - 2.5) < 0.05, "돌린 경사 가운데 높이 2.5 (s=1.5)");
    check(w.Indoors(10 + 1, 20 + 2, 2.0) && !w.Indoors(10 + 3.5, 20, 2.0) && !w.Indoors(10, 20, 10.0), "집 안 판정 (돌린 상자)");
}

// game2: 직업과 동작 (평타, 대시 공격, 구르기 무적, 궁수 원거리, 시작 자리)
void testGame2() {
    PlayerWorld w;
    String err;
    check(w.ParseStarts("# 시작\nzone 0 a 0 0 0 0\nstart A -10 0\nstart B 10 0\n", &err), "start 줄을 읽는다");
    check(w.StartCount() == 2, "시작 자리 2 곳");
    w.SetDefaultClass(0);
    check(w.Join(1, "a") && w.Join(2, "b"), "두 명 접속");
    Player* a = w.Find(1);
    Player* b = w.Find(2);
    check(a->cls == 0 && fabs(a->x + 10) < 0.01 && fabs(b->x - 10) < 0.01, "암살자로 시작하고 시작 자리를 돌아가며 쓴다");
    // b 를 a 바로 앞(-y 쪽 1.5 m)에 세운다
    b->x = a->x; b->y = a->y - 1.5;
    b->yaw = 3.14159265358979;   // b 는 a 를 마주 본다 (등 뒤면 암살자 2 배)
    w.SetInput(2, 0, 0, 0, 3.14159265358979);
    check(w.Act(1, PlayerWorld::kActAttack), "평타");
    check(!w.Act(1, PlayerWorld::kActHeavy), "동작 중에는 다른 동작을 못 한다");
    for (int i = 0; i < 6; i++) w.Step(0.05);
    check(b->hp == 100 - PlayerWorld::SpecOf(0, PlayerWorld::kActAttack).damage, "판정 시각에 앞사람이 맞는다");
    check(w.Act(1, PlayerWorld::kActAttack) && a->combo == 1, "평타를 이어 치면 2타");
    for (int i = 0; i < 12; i++) w.Step(0.05);
    check(a->act == PlayerWorld::kActNone, "동작이 끝난다");
    // 구르기 중에는 맞지 않는다
    const double hp = b->hp;
    check(w.SetClass(2, 1) && b->cls == 1, "창병으로 바꾼다");
    w.SetInput(2, 0, 0, 0, 3.14159265358979);   // b 는 a 를 보지 않는다
    check(w.Act(2, PlayerWorld::kActDodge), "회피");
    w.Step(0.05);
    w.Act(1, PlayerWorld::kActHeavy);   // 암살자 뛰어들며 찌르기
    for (int i = 0; i < 12; i++) w.Step(0.05);
    check(b->hp == hp, "회피 무적 중에는 강공격을 맞지 않는다 (판정 0.5 초는 회피 무적 0.4 초 뒤라 b 는 이미 3 m 물러났다)");
    // 달리면서 평타 = 대시 공격 (앞으로 간다)
    for (int i = 0; i < 20; i++) w.Step(0.05);
    w.SetInput(1, 1, 0, 1, 0);
    const double y0 = a->y;
    check(w.Act(1, PlayerWorld::kActAttack) && a->act == PlayerWorld::kActDash, "달리며 평타는 대시 공격");
    for (int i = 0; i < 16; i++) w.Step(0.05);   // 대시 공격 0.8 초
    w.SetInput(1, 0, 0, 0, 0);
    w.Step(0.05);
    check(y0 - a->y > 1.7 && y0 - a->y < 2.0, "대시 공격으로 약 1.8 m 나아간다");
    // 대시: 방향 입력이 없으면 뒤로 (거리 0.7 배), 몸 방향은 그대로
    for (int i = 0; i < 10; i++) w.Step(0.05);
    w.SetInput(1, 0, 0, 0, 0);
    const double dy0 = a->y, yaw0 = a->yaw;
    check(w.Act(1, PlayerWorld::kActRoll) && a->combo == 1 && strcmp(PlayerWorld::ActClip(0, PlayerWorld::kActRoll, a->combo), "DashB") == 0, "입력 없이 대시 = 뒤로 (DashB)");
    for (int i = 0; i < 10; i++) w.Step(0.05);
    check(fabs((a->y - dy0) - 3.2 * 0.7) < 0.1 && fabs(a->yaw - yaw0) < 1e-6, "뒤 대시는 약 2.2 m 물러나고 몸은 돌지 않는다");
    check(strcmp(PlayerWorld::ActClip(1, PlayerWorld::kActAttack, 0, true), "Attack_2H") == 0 && strcmp(PlayerWorld::ActClip(1, PlayerWorld::kActHeavy, 0, false), "HeavyAttack") == 0 &&
          strcmp(PlayerWorld::ActClip(0, PlayerWorld::kActAttack, 1, true), "Attack2") == 0, "양손잡기는 창병만 _2H 동작");
    // 궁수는 멀리 맞힌다
    w.SetClass(1, 2);
    b->x = a->x; b->y = a->y - 12; b->act = PlayerWorld::kActNone;
    const double hb = b->hp;
    check(w.Act(1, PlayerWorld::kActAttack), "궁수 평타 (석궁)");
    for (int i = 0; i < 20; i++) w.Step(0.05);
    check(b->hp < hb, "12 m 앞의 사람을 맞힌다");
}

// 파티클: 뿌리면 개수만큼 생기고, 수명이 지나면 사라지고, 바닥 아래로 안 내려간다
void testParticles() {
    Particles ps;
    ParticleDesc d = Particles::Preset(Particles::kHitSpark, 0);
    ps.Burst(d, 0, 0, 1, 1, 0, 0, 0);
    check(ps.Count() == d.count, "뿌린 만큼 생긴다");
    for (int i = 0; i < 10; i++) ps.Step(0.02f);
    bool above = true;
    for (int i = 0; i < ps.Count(); i++) above = above && ps.At(i).z >= 0.0f;
    check(above, "바닥(0) 아래로 내려가지 않는다");
    for (int i = 0; i < 100; i++) ps.Step(0.02f);
    check(ps.Count() == 0, "수명이 지나면 사라진다");
    ps.Emit(Particles::kSmoke, 0, 0, 1, 0, 0, 1, 0);
    check(ps.Count() == Particles::Preset(Particles::kSmoke, 0).count + Particles::Preset(Particles::kSmoke, 1).count, "이름 붙은 효과는 두 겹");
    float c[4];
    Particles::ColorOf(ps.At(0), c);
    check(c[3] >= 0.0f && c[3] <= 1.0f && Particles::SizeOf(ps.At(0)) > 0, "색·크기");
    ps.SetMax(5); ps.Clear(); ps.Emit(Particles::kSmoke, 0, 0, 1, 0, 0, 1, 0);
    check(ps.Count() == 5, "최대 개수에서 멈춘다");
}

// game2 기술: 재사용 대기, 투척 단검 느려짐, 덫 묶임, 방패 막기, 은신
void testGame2Skills() {
    PlayerWorld w;
    String err;
    check(w.ParseStarts("zone 0 a 0 0 0 0\nstart A -10 0\nstart B 10 0\n", &err), "start");
    w.SetDefaultClass(0);
    check(w.Join(1, "a") && w.Join(2, "b"), "두 명");
    Player* a = w.Find(1);
    Player* b = w.Find(2);
    a->x = 0; a->y = 0; a->yaw = 0;                  // a 앞 = -y
    b->x = 0; b->y = -8; b->yaw = 3.14159265358979; // b 는 a 를 본다
    w.SetInput(2, 0, 0, 0, 3.14159265358979);
    // 투척 단검 (암살자 V)
    check(w.Act(1, PlayerWorld::kActSkill3), "투척 단검");
    check(!w.Act(1, PlayerWorld::kActSkill3), "동작 중엔 다시 못 씀");
    for (int i = 0; i < 20; i++) w.Step(0.05);
    check(b->hp < 100 && b->slowT > 0, "8 m 앞 사람이 맞고 느려진다");
    {
        bool spark = false;
        for (int i = 0; i < w.FxCount(); i++) spark = spark || w.FxAt(i).kind == Particles::kHitSpark;
        check(spark, "맞으면 불꽃 효과를 낼 일이 쌓인다");
        w.ClearFx();
    }
    check(a->skillCd[2] > 0 && !w.Act(1, PlayerWorld::kActSkill3), "재사용 대기 중에는 못 쓴다");
    // 은신 (암살자 E): 평타하면 풀린다
    check(w.Act(1, PlayerWorld::kActSkill1), "은신");
    for (int i = 0; i < 12; i++) w.Step(0.05);
    check(a->stealth > 0, "은신 상태");
    check(w.Act(1, PlayerWorld::kActAttack) && a->stealth <= 0, "공격하면 은신이 풀린다");
    for (int i = 0; i < 20; i++) w.Step(0.05);
    // 창병 막기 (C): 앞에서 오는 공격은 0.3 배
    check(w.SetClass(2, 1), "b 창병");
    b->x = 0; b->y = -1.5; b->yaw = 3.14159265358979; b->hp = 100;
    w.SetInput(2, 0, 0, 0, 3.14159265358979);
    check(w.Act(2, PlayerWorld::kActSkill2) && b->blockT > 0, "방패 막기");
    check(w.Act(1, PlayerWorld::kActAttack), "a 평타");
    for (int i = 0; i < 6; i++) w.Step(0.05);
    const int dmg = PlayerWorld::SpecOf(0, PlayerWorld::kActAttack).damage;
    check(b->hp > 100 - dmg && b->hp < 100, "막으면 피해가 줄어든다");
    for (int i = 0; i < 60; i++) w.Step(0.05);
    // 궁수 덫 (C): 밟으면 묶인다
    check(w.SetClass(1, 2), "a 궁수");
    a->x = 0; a->y = 0; a->act = PlayerWorld::kActNone;
    b->x = 5; b->y = 5;   // 덫에서 멀리
    check(w.Act(1, PlayerWorld::kActSkill2), "덫");
    for (int i = 0; i < 30; i++) w.Step(0.05);
    check(w.TrapCount() == 1, "덫 하나가 놓였다");
    const double hp = b->hp;
    b->x = w.TrapAt(0).x; b->y = w.TrapAt(0).y; b->act = PlayerWorld::kActNone;
    w.Step(0.05);
    check(b->hp < hp && w.TrapCount() == 0, "밟으면 피해를 입고 덫이 사라진다");
    check(PlayerWorld::SkillCooldown(2, 0) > 0 && PlayerWorld::SkillName(1, 1) != 0, "기술 표");
    // 점프: 동작 중에는 못 뛰고, 공중에서는 공격 못 하고, 내려앉으면 착지 자세 시간
    for (int i = 0; i < 40; i++) w.Step(0.05);
    a->act = PlayerWorld::kActNone;
    check(w.Act(1, PlayerWorld::kActAttack) && !w.Jump(1), "공격 중에는 못 뛴다");
    for (int i = 0; i < 30; i++) w.Step(0.05);
    check(w.Jump(1) && !w.Jump(1), "점프 (공중에서 다시 못 뜀)");
    w.Step(0.05);
    check(a->jumpH > 0 && a->airT > 0 && !w.Act(1, PlayerWorld::kActRoll) && !w.Act(1, PlayerWorld::kActSkill1), "공중에서는 대시·기술 못 한다");
    check(w.Act(1, PlayerWorld::kActAttack) && a->act == PlayerWorld::kActAttack, "공중 평타 (궁수 점프하며 쏘기)");
    for (int i = 0; i < 40 && (a->jumpH > 0 || a->act != PlayerWorld::kActNone); i++) w.Step(0.05);
    // 공격이 끝나 가면 대시로 끊는다
    for (int i = 0; i < 10; i++) w.Step(0.05);
    check(w.Act(1, PlayerWorld::kActAttack), "평타");
    check(!w.Act(1, PlayerWorld::kActRoll), "공격 시작 직후에는 대시로 못 끊는다");
    for (int i = 0; i < 200 && !(a->actT >= a->actLen * 0.75); i++) w.Step(0.01);
    check(w.Act(1, PlayerWorld::kActRoll) && a->act == PlayerWorld::kActRoll, "공격 끝무렵에는 대시로 끊는다");
    for (int i = 0; i < 40; i++) w.Step(0.05);
    w.Act(1, PlayerWorld::kActAttack);
    for (int i = 0; i < 200 && !(a->actT >= a->actLen * 0.75); i++) w.Step(0.01);
    check(w.Jump(1) && a->act == PlayerWorld::kActNone, "공격 끝무렵에는 점프로 끊는다");
    w.Step(0.05);
    for (int i = 0; i < 40 && a->jumpH > 0; i++) w.Step(0.05);
    check(a->jumpH == 0 && a->landT > 0, "내려앉으면 착지 자세");
}

}  // namespace

int main() {
    testWalk();
    testParticles();
    testGame2Skills();
    testBlocked();
    testGround();
    testChat();
    testCommands();
    testRooms();
    testHp();
    testJump();
    testLayout();
    testRotatedLayout();
    testPacks();
    testEnemies();
    testGame2();
    if (g_fail == 0) printf("OK: test_cplayers\n");
    return g_fail == 0 ? 0 : 1;
}
