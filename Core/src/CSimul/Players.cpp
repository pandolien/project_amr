#include "CSimul/Players.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "3d/dhPose.h"
#include "3d/dhQuat.h"
#include "3d/dhVector.h"

namespace simul {
namespace sim {

namespace {

const double kBody = 0.4;          // 접속자 몸 반지름 (장애물에 더한다)
const double kPlayerGap = 0.8;     // 접속자끼리, 접속자와 NPC 의 중심 거리 최소값
const double kMinGround = 0.65;    // 이보다 낮은 땅(물가, 바다)에는 올라서지 못한다
const double kPi = 3.14159265358979323846;
const double kWallGap = 0.45;      // 방 안에서 벽에서 떨어져 서는 거리
const double kDoorReach = 2.4;     // 문 앞에서 이 거리 안이면 B 가 먹는다

void PushOut(double* x, double* y, double cx, double cy, double r) {
    const double dx = *x - cx, dy = *y - cy, d2 = dx * dx + dy * dy;
    if (d2 >= r * r) return;
    const double d = sqrt(d2);
    if (d < 1e-9) { *x = cx + r; return; }
    *x = cx + dx / d * r;
    *y = cy + dy / d * r;
}

// 선분(두께 half*2)에 반지름 r 짜리 몸이 닿으면 밀어낸다
void PushOutSeg(double* x, double* y, const Wall& w, double r) {
    const double ex = w.x1 - w.x0, ey = w.y1 - w.y0, l2 = ex * ex + ey * ey;
    double t = l2 < 1e-12 ? 0.0 : ((*x - w.x0) * ex + (*y - w.y0) * ey) / l2;
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    PushOut(x, y, w.x0 + ex * t, w.y0 + ey * t, r + w.half);
}
bool WallActive(const Wall& w, double zb) { return zb >= w.zmin - 0.35 && zb < w.zmax - 0.35; }

// 텍스트를 줄 단위로 읽는다 (\n, \r\n)
bool NextLine(const String& s, size_t* pos, String* line) {
    if (*pos >= s.size()) return false;
    size_t e = *pos;
    while (e < s.size() && s[e] != '\n') e++;
    size_t end = e;
    if (end > *pos && s[end - 1] == '\r') end--;
    *line = s.substr(*pos, end - *pos);
    *pos = e < s.size() ? e + 1 : e;
    return true;
}

}  // namespace

PlayerWorld::PlayerWorld() : gw_(0), gh_(0), ox_(0), oy_(0), cell_(1), spawnX_(0), spawnY_(0), max_(64), walk_(2.5), run_(5.0), defaultClass_(-1), nextStart_(0) {}

bool PlayerWorld::LoadGround(const String& text, String* error) {
    gw_ = gh_ = 0;
    height_.clear();
    size_t pos = 0;
    String line;
    int w = 0, h = 0, row = 0;
    bool haveSize = false;
    while (NextLine(text, &pos, &line)) {
        if (line.empty() || line[0] == '#') continue;
        if (strncmp(line.c_str(), "size", 4) == 0 && line.size() > 4 && (line[4] == ' ' || line[4] == '\t')) {
            if (sscanf(line.c_str() + 4, "%d %d", &w, &h) != 2 || w < 2 || h < 2 || w > 4096 || h > 4096) {
                if (error) *error = "ground: size 줄이 이상합니다";
                return false;
            }
            height_.resize(static_cast<size_t>(w) * static_cast<size_t>(h), 0.0);
            haveSize = true;
        } else if (strncmp(line.c_str(), "origin", 6) == 0) {
            if (sscanf(line.c_str() + 6, "%lf %lf", &ox_, &oy_) != 2) { if (error) *error = "ground: origin 줄이 이상합니다"; return false; }
        } else if (strncmp(line.c_str(), "cell", 4) == 0) {
            if (sscanf(line.c_str() + 4, "%lf", &cell_) != 1 || cell_ <= 0) { if (error) *error = "ground: cell 줄이 이상합니다"; return false; }
        } else if (haveSize && row < h) {
            const char* p = line.c_str();
            for (int c = 0; c < w; c++) {
                char* end = NULL;
                const double v = strtod(p, &end);
                if (end == p) { if (error) *error = "ground: 높이 값이 모자랍니다"; return false; }
                height_[static_cast<size_t>(row) * static_cast<size_t>(w) + static_cast<size_t>(c)] = v;
                p = end;
            }
            row++;
        }
    }
    if (!haveSize || row != h) {
        if (error) *error = "ground: 높이 표의 줄 수가 맞지 않습니다";
        return false;
    }
    gw_ = w;
    gh_ = h;
    return true;
}

bool PlayerWorld::ParseLayout(const String& text, String* error, bool append) {
    if (!append) {
        slabs_.clear();
        ramps_.clear();
        walls_.clear();
        packs_.clear();
        enemies_.clear();
        houses_.clear();
    }
    size_t pos = 0;
    String line;
    while (NextLine(text, &pos, &line)) {
        if (line.empty() || line[0] == '#') continue;
        if (strncmp(line.c_str(), "slab ", 5) == 0) {
            Slab s;
            s.rot = false; s.cx = s.cy = 0; s.ca = 1; s.sa = 0;
            if (sscanf(line.c_str() + 5, "%lf %lf %lf %lf %lf", &s.x0, &s.y0, &s.x1, &s.y1, &s.z) != 5) { if (error) *error = "layout: slab 줄이 이상합니다: " + line; return false; }
            slabs_.push_back(s);
        } else if (strncmp(line.c_str(), "ramp ", 5) == 0) {
            Ramp r;
            r.rot = false; r.cx = r.cy = 0; r.ca = 1; r.sa = 0;
            char axis = 'x';
            if (sscanf(line.c_str() + 5, "%lf %lf %lf %lf %lf %lf %c", &r.x0, &r.y0, &r.x1, &r.y1, &r.z0, &r.z1, &axis) != 7) { if (error) *error = "layout: ramp 줄이 이상합니다: " + line; return false; }
            r.alongX = axis != 'y';
            ramps_.push_back(r);
        } else if (strncmp(line.c_str(), "oslab ", 6) == 0) {   // oslab cx cy ang s0 t0 s1 t1 z : 돌린 바닥판 (지역 좌표 s 는 ang 방향, t 는 그 왼쪽)
            Slab s;
            double a;
            if (sscanf(line.c_str() + 6, "%lf %lf %lf %lf %lf %lf %lf %lf", &s.cx, &s.cy, &a, &s.x0, &s.y0, &s.x1, &s.y1, &s.z) != 8) { if (error) *error = "layout: oslab 줄이 이상합니다: " + line; return false; }
            s.rot = true; s.ca = cos(a); s.sa = sin(a);
            slabs_.push_back(s);
        } else if (strncmp(line.c_str(), "oramp ", 6) == 0) {   // oramp cx cy ang s0 t0 s1 t1 z0 z1 s|t : 돌린 경사 (s 축이면 s0 에서 z0, s1 에서 z1)
            Ramp r;
            double a;
            char axis = 's';
            if (sscanf(line.c_str() + 6, "%lf %lf %lf %lf %lf %lf %lf %lf %lf %c", &r.cx, &r.cy, &a, &r.x0, &r.y0, &r.x1, &r.y1, &r.z0, &r.z1, &axis) != 10) { if (error) *error = "layout: oramp 줄이 이상합니다: " + line; return false; }
            r.rot = true; r.ca = cos(a); r.sa = sin(a); r.alongX = axis != 't';
            ramps_.push_back(r);
        } else if (strncmp(line.c_str(), "house ", 6) == 0) {   // house cx cy ang 반길이 반폭 z0 z1 : 집 안 (카메라)
            HouseBox h;
            double a;
            if (sscanf(line.c_str() + 6, "%lf %lf %lf %lf %lf %lf %lf", &h.cx, &h.cy, &a, &h.hl, &h.hw, &h.z0, &h.z1) != 7) { if (error) *error = "layout: house 줄이 이상합니다: " + line; return false; }
            h.ca = cos(a); h.sa = sin(a);
            houses_.push_back(h);
        } else if (strncmp(line.c_str(), "spawn ", 6) == 0) {
            double x, y;
            if (sscanf(line.c_str() + 6, "%lf %lf", &x, &y) == 2) SetSpawn(x, y);
        } else if (strncmp(line.c_str(), "pack ", 5) == 0) {
            Pack k;
            k.cd = 0;
            if (sscanf(line.c_str() + 5, "%lf %lf %lf %d", &k.x, &k.y, &k.z, &k.kind) != 4) { if (error) *error = "layout: pack 줄이 이상합니다: " + line; return false; }
            packs_.push_back(k);
        } else if (strncmp(line.c_str(), "enemy ", 6) == 0) {
            Enemy e;
            memset(&e, 0, sizeof(e));
            if (sscanf(line.c_str() + 6, "%lf %lf %lf", &e.x, &e.y, &e.z) != 3) { if (error) *error = "layout: enemy 줄이 이상합니다: " + line; return false; }
            e.id = 1000 + static_cast<int>(enemies_.size());
            e.hx = e.x; e.hy = e.y; e.hp = kEnemyHp;
            e.wx = e.x; e.wy = e.y;
            enemies_.push_back(e);
        } else if (strncmp(line.c_str(), "wall ", 5) == 0) {
            Wall w;
            double thick;
            if (sscanf(line.c_str() + 5, "%lf %lf %lf %lf %lf %lf %lf", &w.x0, &w.y0, &w.x1, &w.y1, &thick, &w.zmin, &w.zmax) != 7) { if (error) *error = "layout: wall 줄이 이상합니다: " + line; return false; }
            w.half = thick / 2;
            walls_.push_back(w);
        }
    }
    return true;
}

// 걸을 수 있는 면 중에서, 발 높이 zBase 에서 올라설 수 있는(0.6 m 까지 올라가는) 가장 높은 면. 0.8 m 넘게 내려가는 곳은 막는다 (난간처럼).
double PlayerWorld::SurfaceAt(double x, double y, double zBase) const {
    const double terrain = GroundAt(x, y);
    if (slabs_.empty() && ramps_.empty()) return terrain;
    if (zBase < -1e8) return terrain;   // 높이를 모르면 땅
    const double kUp = 0.6, kDown = 0.8;
    double best = -99.0;
    if (terrain >= kMinGround && terrain <= zBase + kUp) best = terrain;
    for (size_t i = 0; i < slabs_.size(); i++) {
        const Slab& s = slabs_[i];
        double u = x, v = y;
        if (s.rot) {   // 지역 좌표로
            const double dx = x - s.cx, dy = y - s.cy;
            if (fabs(dx) > 40 || fabs(dy) > 40) continue;
            u = dx * s.ca + dy * s.sa; v = -dx * s.sa + dy * s.ca;
        }
        if (u >= s.x0 && u <= s.x1 && v >= s.y0 && v <= s.y1 && s.z <= zBase + kUp && s.z > best) best = s.z;
    }
    for (size_t i = 0; i < ramps_.size(); i++) {
        const Ramp& r = ramps_[i];
        double u = x, v = y;
        if (r.rot) {
            const double dx = x - r.cx, dy = y - r.cy;
            if (fabs(dx) > 40 || fabs(dy) > 40) continue;
            u = dx * r.ca + dy * r.sa; v = -dx * r.sa + dy * r.ca;
        }
        if (u < r.x0 || u > r.x1 || v < r.y0 || v > r.y1) continue;
        const double t = r.alongX ? (u - r.x0) / (r.x1 - r.x0) : (v - r.y0) / (r.y1 - r.y0);
        const double z = r.z0 + (r.z1 - r.z0) * t;
        if (z <= zBase + kUp && z > best) best = z;
    }
    if (best < -50 || best < zBase - kDown) return -99.0;
    return best;
}

bool PlayerWorld::Indoors(double x, double y, double z) const {
    for (size_t i = 0; i < houses_.size(); i++) {
        const HouseBox& h = houses_[i];
        const double dx = x - h.cx, dy = y - h.cy;
        if (fabs(dx) > 40 || fabs(dy) > 40 || z < h.z0 || z > h.z1) continue;
        const double u = dx * h.ca + dy * h.sa, v = -dx * h.sa + dy * h.ca;
        if (fabs(u) <= h.hl && fabs(v) <= h.hw) return true;
    }
    return false;
}

bool PlayerWorld::ParseObstacles(const String& text, String* error) {
    (void)error;
    obs_.clear();
    size_t pos = 0;
    String line;
    while (NextLine(text, &pos, &line)) {
        if (line.empty() || line[0] == '#') continue;
        double x, y, r;
        if (sscanf(line.c_str(), "%lf %lf %lf", &x, &y, &r) == 3) obs_.push_back(Circle2(x, y, r));
    }
    return true;
}

int PlayerWorld::RoomAt(double x, double y) const {
    for (size_t i = 0; i < rooms_.size(); i++) {
        const Room& r = rooms_[i];
        if (fabs(x - r.cx) <= r.hw && fabs(y - r.cy) <= r.hd) return static_cast<int>(i);
    }
    return -1;
}

bool PlayerWorld::ParsePortals(const String& text, String* error) {
    rooms_.clear();
    size_t pos = 0;
    String line;
    Array<Circle2> blocks;
    while (NextLine(text, &pos, &line)) {
        if (line.empty() || line[0] == '#') continue;
        char kind[8] = "", name[40] = "", type[24] = "";
        if (strncmp(line.c_str(), "room ", 5) == 0) {
            Room r;
            double wall = 0;
            char w[16] = "", f[16] = "";
            if (sscanf(line.c_str(), "%7s %39s %23s %lf %lf %lf %lf %lf %lf %lf %lf %lf %15s %15s", kind, name, type, &r.outX, &r.outY, &r.outYaw,
                       &r.cx, &r.cy, &r.hw, &r.hd, &r.ceil, &r.floorZ, w, f) < 12) {
                if (error) *error = "portals: room 줄이 이상합니다: " + line;
                return false;
            }
            (void)wall;
            r.name = name;
            r.kind = type;
            rooms_.push_back(r);
        } else if (strncmp(line.c_str(), "furn ", 5) == 0) {
            double x, y, w, d, h;
            char col[16] = "";
            int solid = 0, glow = 0;
            if (sscanf(line.c_str(), "%7s %39s %lf %lf %lf %lf %lf %15s %d %d", kind, name, &x, &y, &w, &d, &h, col, &solid, &glow) < 9) {
                if (error) *error = "portals: furn 줄이 이상합니다: " + line;
                return false;
            }
            if (!solid) continue;
            // 긴 가구는 짧은 변을 지름으로 하는 원 여러 개로 막는다
            const bool alongX = w >= d;
            const double shortS = alongX ? d : w, longS = alongX ? w : d, r = shortS / 2;
            const int n = longS - shortS < 1e-6 ? 1 : static_cast<int>(ceil((longS - shortS) / (shortS * 0.8))) + 1;
            for (int k = 0; k < n; k++) {
                const double t = n == 1 ? 0.0 : -(longS - shortS) / 2 + (longS - shortS) * k / (n - 1);
                blocks.push_back(alongX ? Circle2(x + t, y, r) : Circle2(x, y + t, r));
            }
        }
    }
    for (size_t i = 0; i < blocks.size(); i++) obs_.push_back(blocks[i]);
    return true;
}

bool PlayerWorld::teleport(Player* p, double x, double y) const {
    for (int ring = 0; ring < 8; ring++) {
        const double r = ring * 0.5;
        const int n = ring == 0 ? 1 : 6 + ring * 3;
        for (int k = 0; k < n; k++) {
            const double a = 2.0 * kPi * k / n;
            const double tx = x + r * cos(a), ty = y + r * sin(a);
            if (GroundAt(tx, ty) >= kMinGround && isFree(tx, ty, p->id, 0.2)) {
                p->x = tx;
                p->y = ty;
                p->z = GroundAt(tx, ty);
                p->jumpH = p->jumpV = 0;
                return true;
            }
        }
    }
    return false;
}

const Weapon& PlayerWorld::WeaponOf(int w) {
    static const Sword sword;
    static const Spear spear;
    static const Axe axe;
    static const GrenadeLauncher launcher;
    static const class Taser taser;
    switch (w) {
        case 1: return spear;
        case 2: return axe;
        case 3: return launcher;
        case 4: return taser;
        default: return sword;
    }
}

bool MeleeWeapon::Use(PlayerWorld& w, Player* a) const { return w.Strike(a, Reach(), CosCone(), Damage()); }
bool GrenadeLauncher::CanEquip(const Player& p) const { return p.grenades > 0; }
bool Taser::CanEquip(const Player& p) const { return p.hasRanged; }
bool GrenadeLauncher::Use(PlayerWorld& w, Player* a) const {
    if (a->grenades <= 0) return false;
    w.Launch(a);
    if (--a->grenades <= 0) a->weapon = 0;   // 다 쏘면 유탄 발사기는 사라지고 검으로 돌아간다
    return false;
}
bool Taser::Use(PlayerWorld& w, Player* a) const { return w.Taser(a); }

PlayerWorld::FighterPose PlayerWorld::PoseOf(int weapon, double swingLeft) {
    FighterPose f;
    f.phi = 1.0; f.rx = 0; f.slide = 0;
    const double tt = swingLeft > 0 ? 1 - swingLeft / kSwingTime() : 0;
    if (weapon == 1) {   // 창: 팔을 앞으로 뻗으며 찌른다
        const double s = sin(kPi * tt);
        f.phi = 1.0 + 0.5 * s;
        f.slide = 0.55 * s;
    } else if (tt > 0) {   // 검/도끼: 머리 위로 들었다가 앞으로 내려친다
        if (tt < 0.4) { f.phi = 1.0 + 1.3 * (tt / 0.4); f.rx = -(f.phi - 1.0); }
        else {
            const double u = (tt - 0.4) / 0.6;
            f.phi = 2.3 - 1.3 * u - 0.9 * sin(kPi * u);
            f.rx = -(f.phi - 1.0) + (weapon == 2 ? 1.9 : 1.6) * sin(kPi * u);
        }
    }
    return f;
}

// 공격(평타·강공격·대시 공격)의 판정이 지나고 끝 30% 에 들어섰나: 이때는 대시·점프로 끊을 수 있다
bool PlayerWorld::recoverable(const Player& p) const {
    if (p.act != kActAttack && p.act != kActHeavy && p.act != kActDash) return false;
    const ActSpec& s = SpecOf(p.cls, p.act);
    return p.actHit && p.actT >= p.actLen * 0.7 && p.actT >= s.hitAt + 0.05;
}

bool PlayerWorld::Jump(int id) {
    Player* p = Find(id);
    if (!p || p->dead || p->stun > 0 || p->jumpH > 0 || p->jumpV > 0) return false;   // 공중에서는 다시 못 뛴다
    if (p->cls >= 0 && p->act != kActNone) {   // game2: 대시 끝무렵이나 공격이 끝나 가면 점프로 끊는다. 그 밖의 동작 중에는 못 뛴다
        if (!(p->act == kActRoll && p->actT >= p->actLen * 0.6) && !recoverable(*p)) return false;
        p->act = kActNone;
    }
    p->jumpV = kJumpSpeed();
    p->airT = 0; p->landT = 0;
    if (p->cls >= 0) emitFx(Particles::kLandDust, p->id, p->x, p->y, p->z + 0.05, 0, 0, 0);
    return true;
}

bool PlayerWorld::SetWeapon(int id, int w) {
    Player* p = Find(id);
    if (!p || w < 0 || w >= kWeapons || !WeaponOf(w).CanEquip(*p)) return false;
    p->weapon = w;
    return true;
}

void PlayerWorld::damagePlayer(Player* t, int damage) {
    t->hp -= damage;
    t->sinceHit = 0;
    if (t->hp <= 0) {   // 쓰러진다: 그 자리에 누워 있다가 3 초 뒤 무작위 자리에서 체력을 채워 다시 나타난다
        t->hp = 0;
        t->dead = true;
        t->respawnLeft = kRespawnTime();
        t->fwd = t->side = t->run = 0;
        t->swing = 0;
        t->act = kActNone;
    }
}

void PlayerWorld::damageEnemy(Enemy* e, int damage, Player* killer) {
    e->hp -= damage;
    if (e->hp <= 0 && !e->dead) {
        e->hp = 0;
        e->dead = true;
        e->respawnLeft = kEnemyRespawn();
        if (killer) { killer->hasRanged = true; killer->grenades = kGrenades; }   // 적을 쓰러뜨린 사람에게 원거리 무기를 준다
    }
}

bool PlayerWorld::rayFree(double x, double y, double zb) const {
    for (size_t i = 0; i < obs_.size(); i++) {
        const double dx = x - obs_[i].x, dy = y - obs_[i].y;
        if (dx * dx + dy * dy < obs_[i].r * obs_[i].r) return false;
    }
    for (size_t i = 0; i < walls_.size(); i++) {
        if (!WallActive(walls_[i], zb)) continue;
        double px = x, py = y;
        PushOutSeg(&px, &py, walls_[i], 0.02);
        if (px != x || py != y) return false;
    }
    return true;
}

void PlayerWorld::aimPoint(const Player& a, double* x, double* y) const {
    const double fx = sin(a.inYaw), fy = -cos(a.inYaw), zb = a.z - a.jumpH;
    double s = kGrenadeRange();
    for (double t = 0.4; t <= kGrenadeRange(); t += 0.3)
        if (!rayFree(a.x + fx * t, a.y + fy * t, zb)) { s = t - 0.3; break; }   // 벽/나무에 막히면 그 앞에 떨어진다
    if (s < 0.5) s = 0.5;
    *x = a.x + fx * s;
    *y = a.y + fy * s;
}

void PlayerWorld::launch(Player* a) {
    Shot sh;
    sh.x0 = a->x; sh.y0 = a->y; sh.z = a->z - a->jumpH; sh.t = 0; sh.T = 0.8; sh.owner = a->id;
    aimPoint(*a, &sh.x1, &sh.y1);
    sh.kind = 1;   // 연막탄 (기절탄은 없앴다)
    shots_.push_back(sh);
}

void PlayerWorld::stepEffects(double dt) {
    for (size_t i = 0; i < shots_.size();) {
        shots_[i].t += dt;
        if (shots_[i].t < shots_[i].T) { i++; continue; }
        const Shot sh = shots_[i];
        shots_.erase(shots_.begin() + static_cast<ptrdiff_t>(i));
        Zone z;
        z.x = sh.x1; z.y = sh.y1; z.z = sh.z; z.kind = sh.kind;
        z.r = sh.kind == 0 ? kStunRadius() : kSmokeRadius();
        z.left = sh.kind == 0 ? 0.7 : 9.0;
        zones_.push_back(z);
    }
    for (size_t i = 0; i < zones_.size();) {
        zones_[i].left -= dt;
        if (zones_[i].left <= 0) zones_.erase(zones_.begin() + static_cast<ptrdiff_t>(i)); else i++;
    }
    for (size_t k = 0; k < players_.size(); k++) {   // 연막 안에 있으면 시야가 흐려진다
        Player& p = players_[k];
        p.smoke = false;
        for (size_t i = 0; i < zones_.size() && !p.smoke; i++) {
            if (zones_[i].kind != 1) continue;
            const double dx = p.x - zones_[i].x, dy = p.y - zones_[i].y;
            if (dx * dx + dy * dy <= zones_[i].r * zones_[i].r && fabs((p.z - p.jumpH) - zones_[i].z) <= 1.5) p.smoke = true;
        }
    }
}

bool PlayerWorld::taser(Player* a) {
    const double reach = WeaponOf(4).Reach();
    const double fx = sin(a->inYaw), fy = -cos(a->inYaw), zb = a->z - a->jumpH;
    double blockT = reach;
    for (double s = 0.3; s <= reach; s += 0.3)
        if (!rayFree(a->x + fx * s, a->y + fy * s, zb)) { blockT = s; break; }
    double bestT = blockT + 1;
    Player* hitP = NULL;
    Enemy* hitE = NULL;
    const int zone = RoomAt(a->x, a->y);
    for (size_t i = 0; i < players_.size(); i++) {
        Player& t = players_[i];
        if (t.id == a->id || t.dead || RoomAt(t.x, t.y) != zone || fabs((t.z - t.jumpH) - zb) > 1.5) continue;
        const double rx = t.x - a->x, ry = t.y - a->y, along = rx * fx + ry * fy, perp = fabs(rx * fy - ry * fx);
        if (along < 0.3 || along > blockT || perp > 0.5) continue;
        if (along < bestT) { bestT = along; hitP = &t; hitE = NULL; }
    }
    for (size_t i = 0; i < enemies_.size(); i++) {
        Enemy& t = enemies_[i];
        if (t.dead || fabs(t.z - zb) > 1.5) continue;
        const double rx = t.x - a->x, ry = t.y - a->y, along = rx * fx + ry * fy, perp = fabs(rx * fy - ry * fx);
        if (along < 0.3 || along > blockT || perp > 0.5) continue;
        if (along < bestT) { bestT = along; hitE = &t; hitP = NULL; }
    }
    const double endT = (hitP || hitE) ? bestT : blockT;
    a->tx = a->x + fx * endT;
    a->ty = a->y + fy * endT;
    if (hitP) { hitP->stun = 2.5; hitP->fwd = hitP->side = hitP->run = 0; }
    else if (hitE) hitE->stun = 2.5;
    return hitP != NULL || hitE != NULL;
}

bool PlayerWorld::Attack(int id, bool melee) {
    Player* a = Find(id);
    if (!a || a->dead || a->stun > 0) return false;
    // 평타(melee): 총을 들고 있으면 검으로 친다. 아니면 든 무기가 그대로 나간다
    const int w = (melee && WeaponOf(a->weapon).IsRanged()) ? 0 : a->weapon;
    const Weapon& wp = WeaponOf(w);
    if (a->cd[w] > 0) return false;   // 쿨다운은 무기마다 따로: 테이저를 쏜 직후에도 검은 바로 쓴다
    a->cd[w] = wp.Cooldown();
    a->lastMelee = w != a->weapon;
    a->atkId++;   // 헛스윙도 휘두른 것
    a->swing = kSwingTime();
    return wp.Use(*this, a);
}

bool PlayerWorld::Strike(Player* a, double reach, double cosCone, int damage) {
    const int id = a->id;
    const double fx = sin(a->inYaw), fy = -cos(a->inYaw);
    const int zone = RoomAt(a->x, a->y);
    Player* best = NULL;
    Enemy* bestE = NULL;
    double bestD = reach + 1;
    for (size_t i = 0; i < players_.size(); i++) {
        Player& t = players_[i];
        if (t.id == id || t.dead || RoomAt(t.x, t.y) != zone || fabs(t.z - a->z) > 1.5) continue;   // 같은 방/바깥, 같은 층만
        if (invulnerable(t)) continue;   // game2: 회피/구르기 중에는 맞지 않는다
        const double dx = t.x - a->x, dy = t.y - a->y, d = sqrt(dx * dx + dy * dy);
        if (d > reach || d < 1e-6) continue;
        if ((dx * fx + dy * fy) / d < cosCone) continue;
        if (d > 4.0) {   // 멀리 쏘는 공격(궁수): 나무·집·벽에 막히면 못 맞힌다
            bool blocked = false;
            const int n = static_cast<int>(d / 0.5);
            for (int k = 1; k < n && !blocked; k++) blocked = !rayFree(a->x + dx * k / n, a->y + dy * k / n, a->z - a->jumpH);
            if (blocked) continue;
        }
        if (d < bestD) { bestD = d; best = &t; }
    }
    for (size_t i = 0; i < enemies_.size(); i++) {
        Enemy& t = enemies_[i];
        if (t.dead || fabs(t.z - a->z) > 1.5) continue;
        const double dx = t.x - a->x, dy = t.y - a->y, d = sqrt(dx * dx + dy * dy);
        if (d > reach || d < 1e-6) continue;
        if ((dx * fx + dy * fy) / d < cosCone) continue;
        if (d < bestD) { bestD = d; bestE = &t; best = NULL; }
    }
    if (bestE) { damageEnemy(bestE, damage, a); return true; }
    if (!best) return false;
    return hitPlayer(a, best, damage);
}

void PlayerWorld::emitFx(int kind, int who, double x, double y, double z, double dx, double dy, double dz) {
    if (fx_.size() >= 512) return;   // 화면 쪽이 안 읽으면 더 쌓지 않는다
    FxEvent e;
    e.kind = kind; e.who = who; e.x = x; e.y = y; e.z = z; e.dx = dx; e.dy = dy; e.dz = dz;
    fx_.push_back(e);
}

bool PlayerWorld::hitPlayer(Player* a, Player* t, int damage) {
    if (!t || t->dead || invulnerable(*t)) return false;
    double d = damage;
    const double tfx = sin(t->yaw), tfy = -cos(t->yaw);
    double hx = -tfx, hy = -tfy;   // 맞은 쪽으로 튀는 방향 (때린 사람 -> 맞은 사람)
    bool blocked = false;
    if (a) {
        const double vx = t->x - a->x, vy = t->y - a->y, n = sqrt(vx * vx + vy * vy);
        if (n > 1e-6) {
            hx = vx / n; hy = vy / n;
            if (a->cls == 0 && (tfx * vx + tfy * vy) / n > 0.5) d *= 2.0;        // 뒤치기: 상대 등 뒤에서 때리면 2 배 (암살자)
            if (t->blockT > 0 && (tfx * -vx + tfy * -vy) / n > 0.3) { d *= 0.3; blocked = true; }   // 방패 막기: 앞쪽에서 온 피해 -70%
        }
    }
    if (blocked) emitFx(Particles::kBlockSpark, t->id, t->x - hx * 0.45, t->y - hy * 0.45, t->z + 1.25, -hx, -hy, 0.3);   // 방패 앞에서 불꽃이 되튄다
    else emitFx(Particles::kHitSpark, t->id, t->x - hx * 0.15, t->y - hy * 0.15, t->z + 1.15, hx, hy, 0.2);
    t->stealth = 0;   // 맞으면 은신이 풀린다
    damagePlayer(t, static_cast<int>(d + 0.5));
    return true;
}

void PlayerWorld::moveEnemy(Enemy* e, double dx, double dy) const {
    double x = e->x + dx, y = e->y + dy;
    for (int it = 0; it < 2; it++) {
        for (size_t k = 0; k < obs_.size(); k++) PushOut(&x, &y, obs_[k].x, obs_[k].y, obs_[k].r + kBody);
        for (size_t k = 0; k < walls_.size(); k++)
            if (WallActive(walls_[k], e->z)) PushOutSeg(&x, &y, walls_[k], kBody);
    }
    const double s = SurfaceAt(x, y, e->z);
    if (s >= kMinGround) { e->x = x; e->y = y; e->z = s; }
}

void PlayerWorld::stepEnemies(double dt) {
    for (size_t i = 0; i < enemies_.size(); i++) {
        Enemy& e = enemies_[i];
        if (e.dead) {   // 한참 뒤 제자리에서 다시 나타난다
            e.respawnLeft -= dt;
            if (e.respawnLeft <= 0) { e.dead = false; e.hp = kEnemyHp; e.x = e.hx; e.y = e.hy; e.atkCd = 1.0; }
            continue;
        }
        if (e.atkCd > 0) e.atkCd -= dt;
        if (e.stun > 0) { e.stun -= dt; continue; }   // 기절: 서 있기만 한다
        Player* target = NULL;
        double td = 14.0;   // 이 안의 가장 가까운 사람을 쫓는다 (같은 층만)
        for (size_t k = 0; k < players_.size(); k++) {
            Player& p = players_[k];
            if (p.dead || fabs((p.z - p.jumpH) - e.z) > 1.5) continue;
            const double dx = p.x - e.x, dy = p.y - e.y, d = sqrt(dx * dx + dy * dy);
            if (d < td) { td = d; target = &p; }
        }
        if (target) {
            const double dx = target->x - e.x, dy = target->y - e.y;
            e.yaw = atan2(dx, -dy);
            if (td > 1.2) moveEnemy(&e, dx / td * 3.0 * dt, dy / td * 3.0 * dt);   // 달리는 사람(5 m/s)보다 느리다
            if (td <= 1.9 && e.atkCd <= 0) {
                e.atkCd = 1.4;
                e.atkId++;
                damagePlayer(target, 10);
            }
        } else {   // 제자리 근처를 서성인다
            e.wanderLeft -= dt;
            if (e.wanderLeft <= 0) {
                const double a = 2.0 * kPi * (rand() / (RAND_MAX + 1.0)), r = 4.0 * (rand() / (RAND_MAX + 1.0));
                e.wx = e.hx + cos(a) * r; e.wy = e.hy + sin(a) * r;
                e.wanderLeft = 2.0 + 3.0 * (rand() / (RAND_MAX + 1.0));
            }
            const double dx = e.wx - e.x, dy = e.wy - e.y, d = sqrt(dx * dx + dy * dy);
            if (d > 0.3) { e.yaw = atan2(dx, -dy); moveEnemy(&e, dx / d * 1.2 * dt, dy / d * 1.2 * dt); }
        }
    }
}

String PlayerWorld::StateItems() const {
    String out;
    char buf[400];
    for (size_t i = 0; i < players_.size(); i++) {
        const Player& p = players_[i];
        snprintf(buf, sizeof(buf), "%s{\"id\":%d,\"n\":\"%s\",\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,\"yaw\":%.4f,\"sid\":%d,\"hp\":%d,\"w\":%d,\"ak\":%d,\"jh\":%.2f,\"rg\":%d,\"gr\":%d", i ? "," : "", p.id, p.name.c_str(), p.x, p.y, p.z, p.yaw, p.sayId, static_cast<int>(p.hp + 0.5), p.weapon, p.atkId, p.jumpH, p.hasRanged ? 1 : 0, p.grenades);
        out += buf;
        if (p.weapon >= 3) {   // 3: 유탄이 떨어질 자리(겨눈 자리), 4: 마지막 전기침이 닿은 자리
            double ax = p.tx, ay = p.ty;
            if (p.weapon == 3) aimPoint(p, &ax, &ay);
            snprintf(buf, sizeof(buf), ",\"tx\":%.2f,\"ty\":%.2f", ax, ay); out += buf;
        }
        if (p.lastMelee && p.weapon >= 3) out += ",\"mk\":1";   // 총을 든 채 친 평타: 화면은 칼 휘두르는 동작, 전기침 선은 그리지 않는다
        if (p.cls >= 0) {   // game2: 직업, 지금 동작과 그 번호, 평타 몇 번째, 동작 시작 뒤 지난 시간
            snprintf(buf, sizeof(buf), ",\"c\":%d,\"ac\":%d,\"ai\":%d,\"cb\":%d,\"at\":%.2f", p.cls, p.act, p.actId, p.combo, p.actT);
            out += buf;
        }
        if (p.smoke) out += ",\"sm\":1";
        if (p.stun > 0) out += ",\"st\":1";
        if (p.dead) { snprintf(buf, sizeof(buf), ",\"d\":%d", static_cast<int>(p.respawnLeft * 10 + 0.5)); out += buf; }   // 쓰러져 있으면 다시 나타나기까지 남은 시간(0.1 초 단위)
        if (p.sayLeft > 0 && !p.say.empty()) { out += ",\"s\":\""; out += p.say; out += "\""; }
        out += "}";
    }
    for (size_t i = 0; i < enemies_.size(); i++) {   // 적: 접속자처럼 보내고 "E":1 로 구분한다. 쓰러진 뒤 4 초가 지나면 목록에서 뺀다
        const Enemy& e = enemies_[i];
        if (e.dead && e.respawnLeft < kEnemyRespawn() - 4.0) continue;
        snprintf(buf, sizeof(buf), "%s{\"id\":%d,\"n\":\"적\",\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,\"yaw\":%.4f,\"sid\":0,\"hp\":%d,\"w\":0,\"ak\":%d,\"jh\":0.00,\"E\":1", (out.empty() ? "" : ","), e.id, e.x, e.y, e.z, e.yaw, static_cast<int>(e.hp * 100.0 / kEnemyHp + 0.5), e.atkId);
        out += buf;
        if (e.dead) out += ",\"d\":10";
        if (e.stun > 0) out += ",\"st\":1";
        out += "}";
    }
    return out;
}

String PlayerWorld::EffectJson() const {
    String out = "\"g\":[";
    char buf[200];
    for (size_t i = 0; i < shots_.size(); i++) {
        const Shot& h = shots_[i];
        snprintf(buf, sizeof(buf), "%s[%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d]", i ? "," : "", h.x0, h.y0, h.x1, h.y1, h.z, h.t, h.T, h.kind);
        out += buf;
    }
    out += "],\"z\":[";
    for (size_t i = 0; i < zones_.size(); i++) {
        const Zone& z = zones_[i];
        snprintf(buf, sizeof(buf), "%s[%.2f,%.2f,%.2f,%.2f,%d,%.2f]", i ? "," : "", z.x, z.y, z.z, z.r, z.kind, z.left);
        out += buf;
    }
    out += "]";
    return out;
}

String PlayerWorld::PackBits() const {
    String out;
    for (size_t i = 0; i < packs_.size(); i++) out += packs_[i].cd > 0 ? "0" : "1";
    return out;
}

bool PlayerWorld::Enter(int id) {
    Player* p = Find(id);
    if (!p) return false;
    const int in = RoomAt(p->x, p->y);
    if (in >= 0) {   // 방 안: 남쪽 벽의 문 앞이면 나간다
        const Room& r = rooms_[static_cast<size_t>(in)];
        const double dx = p->x - r.cx, dy = p->y - (r.cy - r.hd);
        if (dx * dx + dy * dy > kDoorReach * kDoorReach) return false;
        return teleport(p, r.outX, r.outY);
    }
    for (size_t i = 0; i < rooms_.size(); i++) {   // 밖: 어느 건물 문 앞이면 들어간다
        const Room& r = rooms_[i];
        const double dx = p->x - r.outX, dy = p->y - r.outY;
        if (dx * dx + dy * dy <= kDoorReach * kDoorReach) return teleport(p, r.cx, r.cy - r.hd + 1.5);
    }
    return false;
}

double PlayerWorld::GroundAt(double x, double y) const {
    for (size_t i = 0; i < rooms_.size(); i++) {   // 방 바닥 (벽에서 조금 떨어진 안쪽만 걸을 수 있다)
        const Room& r = rooms_[i];
        if (fabs(x - r.cx) <= r.hw - kWallGap && fabs(y - r.cy) <= r.hd - kWallGap) return r.floorZ;
    }
    if (gw_ <= 0) return 1.0;   // 표가 없으면 어디나 걸을 수 있는 평평한 땅(높이 1 m)
    const double gx = (x - ox_) / cell_, gy = (y - oy_) / cell_;
    if (gx < 0 || gy < 0 || gx > gw_ - 1 || gy > gh_ - 1) return -99.0;
    int ix = static_cast<int>(gx), iy = static_cast<int>(gy);
    if (ix > gw_ - 2) ix = gw_ - 2;
    if (iy > gh_ - 2) iy = gh_ - 2;
    const double fx = gx - ix, fy = gy - iy;
    const size_t w = static_cast<size_t>(gw_);
    const size_t i0 = static_cast<size_t>(iy) * w + static_cast<size_t>(ix);
    const double a = height_[i0], b = height_[i0 + 1], c = height_[i0 + w], d = height_[i0 + w + 1];
    return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy;
}

bool PlayerWorld::isFree(double x, double y, int self, double margin, double zb) const {
    if (SurfaceAt(x, y, zb) < kMinGround) return false;
    for (size_t i = 0; i < walls_.size(); i++) {
        if (!WallActive(walls_[i], zb)) continue;
        double px = x, py = y;
        PushOutSeg(&px, &py, walls_[i], kBody + margin);
        if (px != x || py != y) return false;
    }
    for (size_t i = 0; i < obs_.size(); i++) {
        const double dx = x - obs_[i].x, dy = y - obs_[i].y, r = obs_[i].r + kBody + margin;
        if (dx * dx + dy * dy < r * r) return false;
    }
    for (size_t i = 0; i < players_.size(); i++) {
        if (players_[i].id == self || players_[i].dead) continue;
        if (zb > -1e8 && fabs(players_[i].z - players_[i].jumpH - zb) > 1.5) continue;   // 다른 층 사람과는 겹쳐도 된다
        const double dx = x - players_[i].x, dy = y - players_[i].y, r = kPlayerGap + margin;
        if (dx * dx + dy * dy < r * r) return false;
    }
    for (size_t i = 0; i < external_.size(); i++) {
        const double dx = x - external_[i].x, dy = y - external_[i].y, r = external_[i].r + margin;
        if (dx * dx + dy * dy < r * r) return false;
    }
    return true;
}

bool PlayerWorld::findSpawn(double* ox, double* oy) const {
    for (int ring = 0; ring < 60; ring++) {
        const double r = ring * 1.2;
        const int n = ring == 0 ? 1 : 6 + ring * 4;
        for (int k = 0; k < n; k++) {
            const double a = 2.0 * kPi * k / n;
            const double x = spawnX_ + r * cos(a), y = spawnY_ + r * sin(a);
            if (GroundAt(x, y) >= 0.9 && isFree(x, y, -1, 0.3)) { *ox = x; *oy = y; return true; }
        }
    }
    return false;
}

bool PlayerWorld::randomSpawn(int self, double* ox, double* oy) const {
    if (gw_ <= 0) return false;
    const double x0 = ox_, y0 = oy_, w = gw_ * cell_, h = gh_ * cell_;
    double bestX = 0, bestY = 0, bestD = -1;
    for (int k = 0; k < 400; k++) {
        const double x = x0 + (rand() / (RAND_MAX + 1.0)) * w, y = y0 + (rand() / (RAND_MAX + 1.0)) * h;
        const double g = GroundAt(x, y);
        if (g < 0.9 || !isFree(x, y, self, 0.6, g)) continue;
        double dmin = 1e9;   // 살아 있는 다른 사람들에게서 가장 가까운 거리
        for (size_t i = 0; i < players_.size(); i++) {
            if (players_[i].id == self || players_[i].dead) continue;
            const double dx = x - players_[i].x, dy = y - players_[i].y, d = sqrt(dx * dx + dy * dy);
            if (d < dmin) dmin = d;
        }
        if (dmin >= 8.0) { *ox = x; *oy = y; return true; }   // 8 m 이상 떨어진 자리면 바로 쓴다
        if (dmin > bestD) { bestD = dmin; bestX = x; bestY = y; }   // 아니면 가장 먼 자리
    }
    if (bestD < 0) return false;
    *ox = bestX; *oy = bestY;
    return true;
}

Player* PlayerWorld::Find(int id) {
    for (size_t i = 0; i < players_.size(); i++)
        if (players_[i].id == id) return &players_[i];
    return NULL;
}

String PlayerWorld::CleanName(const String& in) {
    String out;
    for (size_t i = 0; i < in.size() && out.size() < 39; i++) {
        const unsigned char c = static_cast<unsigned char>(in[i]);
        out += (c < 0x20 || c == '"' || c == '\\' || c == 0x7f) ? '_' : static_cast<char>(c);
    }
    if (out.empty()) out = "guest";
    return out;
}

String PlayerWorld::CleanText(const String& in, int maxChars) {
    String out;
    int chars = 0;
    for (size_t i = 0; i < in.size(); i++) {
        const unsigned char c = static_cast<unsigned char>(in[i]);
        const bool cont = (c & 0xC0) == 0x80;   // UTF-8 이어지는 바이트
        if (!cont && ++chars > maxChars) break;
        if (c == '"') out += '\'';
        else if (c == '\\') out += '/';
        else if (c < 0x20 || c == 0x7f) { if (!cont) out += ' '; }
        else out += static_cast<char>(c);
    }
    size_t a = 0, b = out.size();
    while (a < b && out[a] == ' ') a++;
    while (b > a && out[b - 1] == ' ') b--;
    return out.substr(a, b - a);
}

bool PlayerWorld::Say(int id, const String& text) {
    Player* p = Find(id);
    if (!p) return false;
    const String t = CleanText(text, 60);
    if (t.empty()) return false;
    p->say = t;
    int chars = 0;
    for (size_t i = 0; i < t.size(); i++) if ((static_cast<unsigned char>(t[i]) & 0xC0) != 0x80) chars++;
    p->sayLeft = 3.0 + 0.12 * chars;
    if (p->sayLeft > 9.0) p->sayLeft = 9.0;
    p->sayId++;
    return true;
}

bool PlayerWorld::Join(int id, const String& name) {
    if (Find(id) || static_cast<int>(players_.size()) >= max_) return false;
    if (!starts_.empty()) nextStart();   // game2: 네 모서리 시작 자리를 접속 순서대로 돌아가며
    double x = spawnX_, y = spawnY_;
    if (!findSpawn(&x, &y)) return false;
    Player p;
    p.id = id;
    p.name = CleanName(name);
    p.x = x;
    p.y = y;
    p.z = GroundAt(x, y);
    p.cls = defaultClass_;
    players_.push_back(p);
    return true;
}

bool PlayerWorld::Leave(int id) {
    for (size_t i = 0; i < players_.size(); i++) {
        if (players_[i].id != id) continue;
        players_.erase(players_.begin() + static_cast<long>(i));
        return true;
    }
    return false;
}

bool PlayerWorld::SetInput(int id, int fwd, int side, int run, double yaw) {
    Player* p = Find(id);
    if (!p) return false;
    if (p->dead) { p->fwd = p->side = p->run = 0; return true; }   // 쓰러져 있는 동안은 움직일 수 없다
    p->fwd = fwd > 0 ? 1 : (fwd < 0 ? -1 : 0);
    p->side = side > 0 ? 1 : (side < 0 ? -1 : 0);
    p->run = run ? 1 : 0;
    if (yaw == yaw && fabs(yaw) < 1e6) p->inYaw = yaw;   // NaN 과 거대한 값은 버린다
    return true;
}

// ---------------------------------------------------------------------------------------------
// game2 (PvP 파밍 게임): 직업 3종과 동작. 시간은 tools/make_game2_rigs.js 의 동작 길이와 맞춘다

const PlayerWorld::ActSpec& PlayerWorld::SpecOf(int cls, int act) {
    //  길이, 판정 시각(-1 없음), 가는 거리, 닿는 거리, 앞쪽 cos, 피해, 무적 시작, 무적 끝
    static const ActSpec kNone = {0, -1, 0, 0, 0, 0, 0, 0};
    static const ActSpec kTable[kClasses][kActKinds] = {
        {   // 암살자: 단검 2연타(칠 때마다 반 걸음), 낮췄다 뛰어들며 깊게 찌르는 강공격, 달려와 내디디며 찌르는 대시 공격
            kNone,
            {0.50, 0.19, 0.30, 1.9, 0.50, 10, 0, 0, 0.06, 0.30},     // 평타 (1타/2타): 0.06~0.30 초에 반 걸음
            {1.00, 0.56, 1.00, 2.2, 0.60, 18, 0, 0, 0.34, 0.62},     // 강공격: 낮췄다가(0.34 초까지 제자리) 뛰어들며 찌르기
            {0.55, -1.0, 3.00, 0.0, 0.00, 0, 0.00, 0.40},   // 회피
            {0.45, -1.0, 3.20, 0.0, 0.00, 0, 0.02, 0.30, 0.02, 0.32},   // 대시 (예전 구르기 자리): 누른 방향으로, 앞 3.2 / 옆 2.7 / 뒤 2.2 m
            {0.80, 0.36, 1.80, 2.0, 0.60, 14, 0, 0},     // 대시 공격
            {0.95, 0.65, 3.50, 2.0, 0.50, 12, 0.00, 0.45},  // 구르기 공격 (지금은 쓰지 않음)
            {0.50, 0.30, 0.00, 0.0, 0.00, 0, 0, 0},      // 기술1 은신: 몸을 낮추고 숨는다 (5 초)
            {0.35, 0.12, 0.00, 0.0, 0.00, 0, 0.00, 0.20},   // 기술2 그림자 도약: 앞으로 8 m 순간 이동
            {0.45, 0.20, 0.00, 0.0, 0.00, 0, 0, 0},      // 견제 투척 단검: 왼손으로 던진다
        },
        {   // 창병: 찌르기, 쓸어 치기, 내지르기
            kNone,
            {0.80, 0.30, 0.30, 2.9, 0.85, 9, 0, 0, 0.10, 0.42},     // 찌르기: 반 걸음 들어가며
            {1.30, 0.72, 0.50, 3.0, 0.00, 16, 0, 0, 0.50, 0.82},    // 쓸어 치기: 오른발을 내디디며
            {0.55, -1.0, 3.00, 0.0, 0.00, 0, 0.00, 0.40},
            {0.45, -1.0, 3.20, 0.0, 0.00, 0, 0.02, 0.30, 0.02, 0.32},
            {0.90, 0.42, 2.50, 3.0, 0.80, 12, 0, 0, 0.00, 0.50},    // 대시 찌르기: 0.5 초 동안 뛰어든다
            {1.00, 0.70, 3.50, 3.0, 0.80, 10, 0.00, 0.45},
            {0.70, 0.35, 0.30, 4.0, 0.20, 6, 0, 0, 0.10, 0.35},   // 기술1 밀쳐내기: 앞 4 m 를 쓸어 3 m 밀어내고 0.5 초 비틀
            {2.00, -1.0, 0.00, 0.0, 0.00, 0, 0, 0},      // 기술2 방패 막기 (동작이 아니라 상태: 2 초)
            {0.80, 0.42, 0.00, 0.0, 0.00, 0, 0, 0},      // 견제 투창
        },
        {   // 궁수: 연발 석궁(가까운 거리), 특대궁(먼 거리, 오래 당긴다)
            kNone,
            {0.90, 0.30, 0.00, 15.0, 0.97, 8, 0, 0},
            {2.40, 1.45, 0.00, 40.0, 0.985, 30, 0, 0},
            {0.55, -1.0, 3.00, 0.0, 0.00, 0, 0.00, 0.40},
            {0.45, -1.0, 3.20, 0.0, 0.00, 0, 0.02, 0.30, 0.02, 0.32},
            {0.90, 0.50, 2.50, 12.0, 0.95, 7, 0, 0},
            {1.00, 0.70, 3.50, 12.0, 0.95, 7, 0.00, 0.45},
            {1.00, 0.70, 0.00, 0.0, 0.00, 0, 0, 0},      // 기술1 표식 화살: 특대궁을 빨리 당겨 쏜다 (맞은 사람 위치 10 초 공개)
            {0.60, 0.40, 0.00, 0.0, 0.00, 0, 0, 0},      // 기술2 덫 놓기 (2 개까지)
            {0.45, 0.28, 2.24, 0.0, 0.00, 0, 0.02, 0.25, 0.02, 0.32},   // 견제 뒤로 뛰며 쏘기: 뒤 대시(2.2 m)하며 석궁 한 발
        },
    };
    if (cls < 0 || cls >= kClasses || act <= 0 || act >= kActKinds) return kNone;
    return kTable[cls][act];
}

double PlayerWorld::SkillCooldown(int cls, int slot) {
    static const double kCd[kClasses][3] = {{20, 10, 6}, {8, 12, 12}, {25, 12, 7}};
    if (cls < 0 || cls >= kClasses || slot < 0 || slot > 2) return 0;
    return kCd[cls][slot];
}

const char* PlayerWorld::SkillName(int cls, int slot) {
    static const char* kNames[kClasses][3] = {{"은신", "그림자 도약", "투척 단검"}, {"밀쳐내기", "방패 막기", "투창"}, {"표식 화살", "덫", "뒤로 뛰며 쏘기"}};
    if (cls < 0 || cls >= kClasses || slot < 0 || slot > 2) return "";
    return kNames[cls][slot];
}

const char* PlayerWorld::ActClip(int cls, int act, int combo, bool twoHand) {
    const bool two = twoHand && cls == 1;   // 양손잡기는 창병만: 찌르기·강공격·대시 공격을 두 손 동작으로
    switch (act) {
        case kActAttack: return cls == 0 ? (combo % 2 ? "Attack2" : "Attack1") : (two ? "Attack_2H" : "Attack");
        case kActHeavy: return two ? "HeavyAttack_2H" : "HeavyAttack";
        case kActDodge: return "Dodge";
        case kActRoll: {   // 대시: combo 에 방향 (0 앞, 1 뒤, 2 왼쪽, 3 오른쪽)
            static const char* kDash[4] = {"DashF", "DashB", "DashL", "DashR"};
            return kDash[(combo >= 0 && combo < 4) ? combo : 0];
        }
        case kActDash: return two ? "DashAttack_2H" : "DashAttack";
        case kActRollAttack: return "RollAttack";
        case kActSkill1: case kActSkill2: case kActSkill3: {
            static const char* kSkill[kClasses][3] = {{"Skill_Stealth", "Skill_Blink", "Skill_Throw"}, {"Skill_Push", "Skill_Block", "Skill_Javelin"}, {"Skill_Mark", "Skill_Trap", "Skill_BackShot"}};
            return (cls >= 0 && cls < kClasses) ? kSkill[cls][act - kActSkill1] : "";
        }
        default: return "";
    }
}

bool PlayerWorld::SetClass(int id, int cls) {
    Player* p = Find(id);
    if (!p || cls < 0 || cls >= kClasses) return false;
    p->cls = cls;
    p->act = kActNone;
    return true;
}

bool PlayerWorld::ParseStarts(const String& text, String* error) {
    starts_.clear();
    nextStart_ = 0;
    size_t pos = 0;
    String line;
    while (NextLine(text, &pos, &line)) {
        if (strncmp(line.c_str(), "start ", 6) != 0) continue;
        char nm[32];
        double x, y;
        if (sscanf(line.c_str() + 6, "%31s %lf %lf", nm, &x, &y) != 3) { if (error) *error = "start 줄이 이상합니다: " + line; return false; }
        starts_.push_back(x);
        starts_.push_back(y);
    }
    return true;
}

void PlayerWorld::nextStart() {
    const int n = StartCount();
    if (n <= 0) return;
    const int k = nextStart_ % n;
    nextStart_++;
    SetSpawn(starts_[static_cast<size_t>(k) * 2], starts_[static_cast<size_t>(k) * 2 + 1]);
}

bool PlayerWorld::invulnerable(const Player& p) const {
    if (p.act == kActNone || p.cls < 0) return false;
    const ActSpec& s = SpecOf(p.cls, p.act);
    return s.invTo > 0 && p.actT >= s.invFrom && p.actT < s.invTo;
}

bool PlayerWorld::Act(int id, int act) {
    Player* p = Find(id);
    const bool airborne = p && (p->jumpH > 0 || p->jumpV > 0);
    if (airborne && act != kActAttack && act != kActHeavy) return false;   // 공중에서는 평타·강공격만 (다리는 점프, 상체는 공격). 대시·기술은 땅에서
    if (!p || p->dead || p->stun > 0 || p->cls < 0 || act < kActAttack || (act > kActRoll && act < kActSkill1) || act > kActSkill3) return false;
    if (act >= kActSkill1) {   // 기술: 다시 쓰기 시간이 남았으면 못 쓴다. 다른 동작 중에도 못 쓴다
        const int slot = act - kActSkill1;
        if (p->skillCd[slot] > 0 || p->act != kActNone) return false;
        p->skillCd[slot] = SkillCooldown(p->cls, slot);
        if (!(p->cls == 0 && slot == 0)) p->stealth = 0;   // 은신 말고 다른 기술을 쓰면 은신이 풀린다
        if (p->cls == 1 && slot == 1) { p->blockT = 2.0; return true; }   // 방패 막기: 동작 없이 2 초 동안 (걸을 수 있다, 절반 속도)
    }
    if (act == kActAttack || act == kActHeavy) p->stealth = 0;   // 공격하면 은신이 풀린다
    int k = act;
    bool chain = false;
    if (k == kActAttack) {
        if (p->act == kActRoll && p->actT >= p->actLen * 0.6) p->act = kActNone;                  // 대시 끝무렵에 치면 대시를 끊고 바로 평타
        else if (p->act == kActAttack && p->actT >= p->actLen * 0.55) chain = true;               // 평타 이어 치기 (암살자 1타 -> 2타)
        else if (p->act != kActNone) return false;
        else if (p->run && p->fwd > 0 && !airborne) k = kActDash;                                 // 달리면서 치면 대시 공격
    } else if (k == kActRoll && p->act != kActNone && recoverable(*p)) {
        p->act = kActNone;                                                                        // 공격이 끝나 가면 대시로 끊고 빠진다
    } else if (p->act != kActNone) {
        return false;
    }
    if ((k == kActDodge || k == kActRoll) && p->actCd > 0) return false;
    const ActSpec& s = SpecOf(p->cls, k);
    const double fx = sin(p->inYaw), fy = -cos(p->inYaw), rx = -cos(p->inYaw), ry = -sin(p->inYaw);
    double dx = fx, dy = fy;
    if (k == kActDodge) {   // 회피: 옆 입력이 있으면 그쪽으로, 없으면 뒤로
        if (p->side != 0) { dx = rx * p->side; dy = ry * p->side; } else { dx = -fx; dy = -fy; }
    } else if (k == kActSkill3 && p->cls == 2) {   // 궁수 뒤로 뛰며 쏘기: 뒤로 간다 (앞을 보며 쏜다)
        dx = -fx; dy = -fy;
    } else if (k == kActRoll && p->fwd == 0 && p->side == 0) {   // 대시: 방향 입력이 없으면 뒤로
        dx = -fx; dy = -fy;
    } else if (k == kActRoll) {   // 대시: 누르고 있는 방향으로
        dx = fx * p->fwd + rx * p->side; dy = fy * p->fwd + ry * p->side;
        const double n = sqrt(dx * dx + dy * dy);
        dx /= n; dy /= n;
    } else if (k == kActRollAttack) {   // 구르던 방향 그대로
        dx = p->actDx; dy = p->actDy;
    }
    p->combo = chain ? p->combo + 1 : 0;
    double dist = s.dist;
    if (k == kActRoll) {   // 대시는 몸이 보는 쪽 기준 가는 방향으로 동작(앞/뒤/옆)과 거리가 다르다. combo 에 방향을 적어 둔다
        const double af = dx * fx + dy * fy, ar = dx * rx + dy * ry;
        if (fabs(af) >= fabs(ar)) { p->combo = af >= 0 ? 0 : 1; dist *= af >= 0 ? 1.0 : 0.7; }
        else { p->combo = ar > 0 ? 3 : 2; dist *= 0.85; }
    }
    if (airborne) dist = 0;   // 공중 공격은 미끄러지지 않는다 (뛰던 속도로 날아간다)
    p->act = k;
    p->actId++;
    p->actT = 0;
    p->actLen = s.len;
    p->actDx = dx; p->actDy = dy;
    p->actDist = dist;
    p->actYaw = atan2(dx, -dy);
    p->actHit = s.hitAt < 0;
    if (k == kActDodge || k == kActRoll) p->actCd = s.len + 0.35;
    if (s.hitAt >= 0) p->atkId++;
    if (k == kActRoll || k == kActDash || (k == kActSkill3 && p->cls == 2)) emitFx(Particles::kDust, p->id, p->x, p->y, p->z + 0.05, -dx, -dy, 0);   // 박차고 나가는 발밑 먼지
    return true;
}

void PlayerWorld::stepAct(Player& p, size_t i, double dt) {
    const ActSpec& s = SpecOf(p.cls, p.act);
    const double t0 = p.actT, t1 = t0 + dt < p.actLen ? t0 + dt : p.actLen;
    if (p.actDist > 0 && p.actLen > 0) {   // 미끄러져 간다: 처음에 빠르고 끝에서 느려진다 (진행 u(2-u)). 구간을 정한 동작은 그 사이에서만 부드럽게 (smoothstep)
        double f;
        if (s.moveTo > s.moveFrom) {
            double a0 = (t0 - s.moveFrom) / (s.moveTo - s.moveFrom), a1 = (t1 - s.moveFrom) / (s.moveTo - s.moveFrom);
            a0 = a0 < 0 ? 0 : (a0 > 1 ? 1 : a0);
            a1 = a1 < 0 ? 0 : (a1 > 1 ? 1 : a1);
            f = a1 * a1 * (3 - 2 * a1) - a0 * a0 * (3 - 2 * a0);
        } else {
            const double u0 = t0 / p.actLen, u1 = t1 / p.actLen;
            f = u1 * (2 - u1) - u0 * (2 - u0);
        }
        moveBy(i, p.actDx * p.actDist * f, p.actDy * p.actDist * f);
    }
    p.actT = t1;
    if (!p.actHit && t1 >= s.hitAt) {
        p.actHit = true;
        if (p.act >= kActSkill1) doSkill(p, i, p.act - kActSkill1);
        else Strike(&players_[i], s.reach, s.cosCone, s.damage);
    }
    if (t1 >= p.actLen) { p.act = kActNone; p.actT = 0; }
}

void PlayerWorld::doSkill(Player& p, size_t i, int slot) {
    const double fx = p.actDx, fy = p.actDy;   // 동작을 시작할 때 본 방향 (뒤로 뛰며 쏘기는 뒤쪽)
    const double ax = sin(p.inYaw), ay = -cos(p.inYaw);   // 겨누는 쪽 (앞)
    Missile m;
    m.x = p.x + ax * 0.5; m.y = p.y + ay * 0.5; m.z = p.z + 1.3; m.owner = p.id;
    if (p.cls == 0) {
        if (slot == 0) { p.stealth = 5.0; emitFx(Particles::kSmoke, p.id, p.x, p.y, p.z + 0.9, 0, 0, 1); return; }   // 은신 5 초 (연기 속으로 사라진다)
        if (slot == 1) {   // 그림자 도약: 앞으로 8 m (조금씩 옮겨 벽·나무에서 멈춘다)
            emitFx(Particles::kSmoke, p.id, p.x, p.y, p.z + 0.9, 0, 0, 1);
            for (int k = 0; k < 16; k++) moveBy(i, fx * 0.5, fy * 0.5);
            emitFx(Particles::kSmoke, p.id, players_[i].x, players_[i].y, players_[i].z + 0.9, 0, 0, 1);
            return;
        }
        m.vx = ax * 28; m.vy = ay * 28; m.left = 20; m.kind = 0; m.damage = 6;   // 투척 단검
        missiles_.push_back(m);
        return;
    }
    if (p.cls == 1) {
        if (slot == 0) {   // 밀쳐내기: 앞 4 m 넓게, 맞은 사람을 3 m 밀어내고 0.5 초 비틀
            const ActSpec& s = SpecOf(1, kActSkill1);
            emitFx(Particles::kShock, p.id, p.x + ax * 0.8, p.y + ay * 0.8, p.z + 0.25, ax, ay, 0);
            for (size_t k = 0; k < players_.size(); k++) {
                Player& t = players_[k];
                if (t.id == p.id || t.dead || fabs(t.z - p.z) > 1.5) continue;
                const double dx = t.x - p.x, dy = t.y - p.y, d = sqrt(dx * dx + dy * dy);
                if (d > s.reach || d < 1e-6 || (dx * ax + dy * ay) / d < s.cosCone) continue;
                if (!hitPlayer(&p, &t, s.damage)) continue;
                for (int j = 0; j < 12; j++) moveBy(k, dx / d * 0.25, dy / d * 0.25);
                if (t.stun < 0.5) t.stun = 0.5;
            }
            return;
        }
        m.vx = ax * 30; m.vy = ay * 30; m.left = 22; m.kind = 1; m.damage = 10;   // 투창
        missiles_.push_back(m);
        return;
    }
    if (slot == 0) { m.vx = ax * 45; m.vy = ay * 45; m.left = 60; m.kind = 2; m.damage = 4; missiles_.push_back(m); return; }   // 표식 화살
    if (slot == 1) {   // 덫: 발 앞에 놓는다. 한 사람에 2 개까지 (넘으면 오래된 것부터 없앤다)
        int mine = 0, oldest = -1;
        for (size_t k = 0; k < traps_.size(); k++) if (traps_[k].owner == p.id) { if (oldest < 0) oldest = static_cast<int>(k); mine++; }
        if (mine >= 2 && oldest >= 0) traps_.erase(traps_.begin() + oldest);
        Trap t;
        t.x = p.x + ax * 0.7; t.y = p.y + ay * 0.7; t.z = p.z; t.arm = 0.5; t.owner = p.id;
        traps_.push_back(t);
        emitFx(Particles::kDust, p.id, t.x, t.y, t.z + 0.05, -ax, -ay, 0);
        return;
    }
    m.vx = ax * 40; m.vy = ay * 40; m.left = 15; m.kind = 3; m.damage = 6;   // 뒤로 뛰며 쏘는 석궁 한 발
    missiles_.push_back(m);
}

void PlayerWorld::stepSkills(double dt) {
    for (size_t i = 0; i < players_.size(); i++) {
        Player& p = players_[i];
        for (int k = 0; k < 3; k++) if (p.skillCd[k] > 0) p.skillCd[k] = p.skillCd[k] > dt ? p.skillCd[k] - dt : 0;
        if (p.slowT > 0) p.slowT = p.slowT > dt ? p.slowT - dt : 0;
        if (p.stealth > 0) p.stealth = p.stealth > dt ? p.stealth - dt : 0;
        if (p.blockT > 0) p.blockT = p.blockT > dt ? p.blockT - dt : 0;
        if (p.markT > 0) p.markT = p.markT > dt ? p.markT - dt : 0;
        if (p.dead) { p.stealth = p.blockT = p.slowT = 0; }
    }
    // 날아가는 것: 0.25 m 씩 나아가며 벽·나무에 막히면 사라지고, 사람(세운 원기둥, 반지름 0.4 m)에 닿으면 맞힌다
    for (size_t m = 0; m < missiles_.size();) {
        Missile& s = missiles_[m];
        const double sp = sqrt(s.vx * s.vx + s.vy * s.vy), dist = sp * dt;
        const int n = static_cast<int>(dist / 0.25) + 1;
        bool gone = false;
        Player* owner = Find(s.owner);
        for (int k = 0; k < n && !gone; k++) {
            s.x += s.vx * dt / n; s.y += s.vy * dt / n; s.left -= dist / n;
            if (s.left <= 0 || !rayFree(s.x, s.y, s.z - 1.3)) { if (s.left > 0) emitFx(Particles::kImpact, s.owner, s.x, s.y, s.z, -s.vx / (sp + 1e-9), -s.vy / (sp + 1e-9), 0.3); gone = true; break; }
            for (size_t j = 0; j < players_.size(); j++) {
                Player& t = players_[j];
                if (t.id == s.owner || t.dead || fabs((t.z + 0.9) - s.z) > 1.2) continue;
                const double dx = t.x - s.x, dy = t.y - s.y;
                if (dx * dx + dy * dy > 0.4 * 0.4) continue;
                if (hitPlayer(owner, &t, s.damage)) {
                    if (s.kind == 0) { t.slowT = 3.0; t.slowK = 0.3; }
                    else if (s.kind == 1) { t.slowT = 4.0; t.slowK = 0.4; }
                    else if (s.kind == 2) t.markT = 10.0;
                }
                gone = true;
                break;
            }
        }
        if (gone) missiles_.erase(missiles_.begin() + static_cast<long>(m)); else m++;
    }
    // 덫: 깔리고 0.5 초 뒤부터, 주인이 아닌 사람이 0.8 m 안에 들어오면 2 초 묶고 피해 5
    for (size_t k = 0; k < traps_.size();) {
        Trap& t = traps_[k];
        if (t.arm > 0) { t.arm -= dt; k++; continue; }
        bool fired = false;
        for (size_t j = 0; j < players_.size() && !fired; j++) {
            Player& q = players_[j];
            if (q.id == t.owner || q.dead || fabs(q.z - t.z) > 1.0) continue;
            const double dx = q.x - t.x, dy = q.y - t.y;
            if (dx * dx + dy * dy > 0.8 * 0.8) continue;
            emitFx(Particles::kTrapSnap, t.owner, t.x, t.y, t.z + 0.1, 0, 0, 1);
            hitPlayer(Find(t.owner), &q, 5);
            if (q.stun < 2.0) q.stun = 2.0;
            q.act = kActNone;
            fired = true;
        }
        if (fired) traps_.erase(traps_.begin() + static_cast<long>(k)); else k++;
    }
}

void PlayerWorld::moveBy(size_t i, double vx, double vy) {
    Player& p = players_[i];
    double x = p.x + vx, y = p.y + vy;
    const double zb = p.z - p.jumpH;   // 발 밑 면의 높이 (점프 높이는 뺀다)
    for (int it = 0; it < 2; it++) {   // 겹친 것이 둘이어도 밀려 나오도록 두 번
        for (size_t k = 0; k < obs_.size(); k++) PushOut(&x, &y, obs_[k].x, obs_[k].y, obs_[k].r + kBody);
        for (size_t k = 0; k < walls_.size(); k++)
            if (WallActive(walls_[k], zb)) PushOutSeg(&x, &y, walls_[k], kBody);
        for (size_t k = 0; k < players_.size(); k++)
            if (k != i && !players_[k].dead && fabs(players_[k].z - players_[k].jumpH - zb) < 1.5) PushOut(&x, &y, players_[k].x, players_[k].y, kPlayerGap);
        for (size_t k = 0; k < external_.size(); k++) PushOut(&x, &y, external_[k].x, external_[k].y, external_[k].r);
    }
    if (SurfaceAt(x, y, zb) >= kMinGround) {
        p.x = x;
        p.y = y;
    } else if (SurfaceAt(p.x + vx, p.y, zb) >= kMinGround && isFree(p.x + vx, p.y, p.id, 0, zb)) {   // 물가/난간: 한 축씩만 가 본다
        p.x += vx;
    } else if (SurfaceAt(p.x, p.y + vy, zb) >= kMinGround && isFree(p.x, p.y + vy, p.id, 0, zb)) {
        p.y += vy;
    }
}

void PlayerWorld::Step(double dt) {
    stepEnemies(dt);
    stepEffects(dt);
    stepSkills(dt);
    for (size_t k = 0; k < packs_.size(); k++) if (packs_[k].cd > 0) { packs_[k].cd -= dt; if (packs_[k].cd < 0) packs_[k].cd = 0; }
    for (size_t i = 0; i < players_.size(); i++) {
        Player& p = players_[i];
        if (p.dead) {   // 누워 있다가 시간이 되면 일어난다
            p.respawnLeft -= dt;
            if (p.respawnLeft <= 0) {
                double x = spawnX_, y = spawnY_;
                p.x = -1e9;   // 자기 자신에게 막히지 않게 잠시 치워 둔다
                if (!starts_.empty()) { nextStart(); x = spawnX_; y = spawnY_; if (!findSpawn(&x, &y)) { x = spawnX_; y = spawnY_; } }   // game2: 시작 자리 중 하나에서
                else if (!randomSpawn(p.id, &x, &y) && !findSpawn(&x, &y)) { x = spawnX_; y = spawnY_; }
                p.x = x; p.y = y; p.z = GroundAt(x, y);
                p.jumpH = 0; p.jumpV = 0; p.hp = kMaxHp; p.dead = false; p.respawnLeft = 0; p.sinceHit = 99;
            }
            continue;
        }
        if (p.cls >= 0) {   // game2: 몸은 바라볼 방향으로 빠르게 돌지만 한 번에 휙 돌지는 않는다 (초당 12 라디안까지)
            double d = p.inYaw - p.yaw;
            while (d > kPi) d -= 2 * kPi;
            while (d < -kPi) d += 2 * kPi;
            const double lim = 12.0 * dt;
            p.yaw += d > lim ? lim : (d < -lim ? -lim : d);
        } else {
            p.yaw = p.inYaw;
        }
        for (int k = 0; k < kWeapons; k++) if (p.cd[k] > 0) p.cd[k] -= dt;
        if (p.swing > 0) { p.swing -= dt; if (p.swing < 0) p.swing = 0; }
        p.sinceHit += dt;
        if (p.hp < kMaxHp) {   // 치료 상자: 다친 사람이 같은 층에서 가까이 오면 체력을 채워 주고 상자는 한동안 사라진다
            for (size_t k = 0; k < packs_.size(); k++) {
                Pack& pk = packs_[k];
                if (pk.cd > 0) continue;
                const double dx = p.x - pk.x, dy = p.y - pk.y;
                if (dx * dx + dy * dy > 1.0 || fabs((p.z - p.jumpH) - pk.z) > 1.0) continue;
                p.hp += PackHeal(pk.kind);
                if (p.hp > kMaxHp) p.hp = kMaxHp;
                pk.cd = PackRespawn(pk.kind);
                break;
            }
        }
        if (p.sayLeft > 0) { p.sayLeft -= dt; if (p.sayLeft <= 0) { p.sayLeft = 0; p.say.clear(); } }
        if (p.stun > 0) { p.stun -= dt; p.fwd = p.side = p.run = 0; }
        if (p.actCd > 0) p.actCd -= dt;
        if (p.act != kActNone && p.cls >= 0) {   // game2 동작 중: 입력 대신 동작이 몸을 옮긴다
            if (p.act == kActRollAttack) p.yaw = p.actYaw;   // (대시는 몸 방향을 그대로 둔다: 뒤·옆 대시)
            if (p.jumpH > 0 || p.jumpV > 0) moveBy(i, p.mvx * dt, p.mvy * dt);   // 공중 공격: 뛰던 속도 그대로 날아간다
            else p.mvx = p.mvy = 0;
            stepAct(p, i, dt);
        } else if (p.cls >= 0) {   // game2: 입력 속도로 서서히 다가간다 (출발 약 0.15 초, 멈춤 약 0.1 초)
            double wx = 0, wy = 0;
            if (p.fwd != 0 || p.side != 0) {
                const double fx = sin(p.yaw), fy = -cos(p.yaw), rx = -cos(p.yaw), ry = -sin(p.yaw);
                wx = fx * p.fwd + rx * p.side; wy = fy * p.fwd + ry * p.side;
                const double n = sqrt(wx * wx + wy * wy);
                double sp = p.run ? run_ : 1.4;   // 걷기는 사람 걸음 빠르기 (걷기 동작의 보폭과 맞춤)
                if (p.fwd <= 0) sp *= p.run ? 0.6 : 0.7;   // 뒤·옆은 느리게
                if (p.slowT > 0) sp *= 1.0 - p.slowK;   // 투척 단검·투창에 맞아 느려짐
                if (p.blockT > 0) sp *= 0.5;            // 방패를 든 동안 절반
                wx = wx / n * sp; wy = wy / n * sp;
            }
            const bool speedUp = wx * wx + wy * wy > p.mvx * p.mvx + p.mvy * p.mvy;
            const double k = 1.0 - exp(-dt / (speedUp ? 0.07 : 0.045));
            p.mvx += (wx - p.mvx) * k; p.mvy += (wy - p.mvy) * k;
            if (wx == 0 && wy == 0 && p.mvx * p.mvx + p.mvy * p.mvy < 0.01) p.mvx = p.mvy = 0;
            if (p.mvx != 0 || p.mvy != 0) moveBy(i, p.mvx * dt, p.mvy * dt);
        } else if (p.fwd != 0 || p.side != 0) {
            const double fx = sin(p.yaw), fy = -cos(p.yaw), rx = -cos(p.yaw), ry = -sin(p.yaw);
            double vx = fx * p.fwd + rx * p.side, vy = fy * p.fwd + ry * p.side;
            const double n = sqrt(vx * vx + vy * vy);
            double step = (p.run ? run_ : walk_) * dt;
            vx = vx / n * step;
            vy = vy / n * step;
            moveBy(i, vx, vy);
        }
        if (p.jumpV != 0 || p.jumpH > 0) {   // 점프: 위로 던져 올리고 중력으로 떨어진다 (이동은 공중에서도 그대로)
            p.jumpV -= kGravity() * dt;
            p.jumpH += p.jumpV * dt;
            p.airT += dt;
            if (p.jumpH <= 0) { p.jumpH = 0; p.jumpV = 0; p.airT = 0; p.landT = kLandTime(); if (p.cls >= 0) emitFx(Particles::kLandDust, p.id, p.x, p.y, SurfaceAt(p.x, p.y, p.z) + 0.05, 0, 0, 0); }   // 내려앉으면 잠깐 무릎을 굽혀 받는다
        } else if (p.landT > 0) {
            p.landT = p.landT > dt ? p.landT - dt : 0;
        }
        {
            const double zb = p.z - p.jumpH, s = SurfaceAt(p.x, p.y, zb);
            p.z = (s > -50 ? s : zb) + p.jumpH;
        }
    }
}

// ---------------------------------------------------------------------------------------------

Players::Players() : spawner_(NULL), next_(NULL), time_(0), haveHand_(false) { hand_[0] = hand_[1] = hand_[2] = 0; }

bool Players::LoadPuppet(const String& text) {
    Puppet pu;
    if (!parsePuppet(text, &pu)) return false;
    puppet_ = pu;
    return true;
}

bool Players::SetTwoHand(int id, bool on) {
    Player* p = world_.Find(id);
    if (!p) return false;
    p->twoHand = on;
    return true;
}

bool Players::SetHold(int id, const String& clip) {
    Player* p = world_.Find(id);
    if (!p) return false;
    p->hold = clip;
    return true;
}

bool Players::LoadClassPuppet(int cls, const String& text, const String& partDir) {
    if (cls < 0 || cls >= PlayerWorld::kClasses) return false;
    Puppet pu;
    if (!parsePuppet(text, &pu)) return false;
    classPuppet_[cls] = pu;
    classDir_[cls] = partDir;
    return true;
}

bool Players::parsePuppet(const String& text, Puppet* out) {
    Puppet pu;
    size_t pos = 0;
    PuppetClip* cur = NULL;
    int need = 0;
    while (pos < text.size()) {
        size_t nl = text.find('\n', pos);
        if (nl == String::npos) nl = text.size();
        const String line = text.substr(pos, nl - pos);
        pos = nl + 1;
        if (line.empty() || line[0] == '#') continue;
        if (strncmp(line.c_str(), "parts ", 6) == 0) { pu.parts = atoi(line.c_str() + 6); continue; }
        if (strncmp(line.c_str(), "parents ", 8) == 0 || strncmp(line.c_str(), "rest ", 5) == 0) {   // 뼈대: 부모 번호, 서 있는 자세
            const bool par = line[0] == 'p';
            const char* q = line.c_str() + (par ? 8 : 5);
            char* end = NULL;
            for (;;) {
                const double v = strtod(q, &end);
                if (end == q) break;
                if (par) pu.parent.push_back(static_cast<int>(v)); else pu.rest.push_back(v);
                q = end;
            }
            continue;
        }
        if (strncmp(line.c_str(), "clip ", 5) == 0) {
            char nm[32] = "";
            PuppetClip c;
            if (sscanf(line.c_str() + 5, "%31s %d %lf", nm, &c.frames, &c.length) != 3 || c.frames < 2) return false;
            c.name = nm;
            pu.clips.push_back(c);
            cur = &pu.clips.back();
            need = c.frames;
            continue;
        }
        if (!cur || need <= 0 || pu.parts <= 0) return false;
        const char* q = line.c_str();
        for (int k = 0; k < pu.parts * 7; k++) {
            char* end = NULL;
            const double v = strtod(q, &end);
            if (end == q) return false;
            cur->data.push_back(v);
            q = end;
        }
        need--;
    }
    if (pu.parts <= 0 || pu.clips.empty() || need != 0) return false;
    if (pu.parent.size() != static_cast<size_t>(pu.parts) || pu.rest.size() != static_cast<size_t>(pu.parts) * 7) { pu.parent.clear(); pu.rest.clear(); }
    *out = pu;
    return true;
}

namespace {
// 자세 = 이동 t(3) + 회전 q(4: x y z w). p 에 놓으면 q*p + t
void qmul(const double* a, const double* b, double* o) {
    const double x = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    const double y = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    const double z = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    const double w = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
    o[0] = x; o[1] = y; o[2] = z; o[3] = w;
}
void qrot(const double* q, const double* v, double* o) {
    const double p[4] = {v[0], v[1], v[2], 0}, qi[4] = {-q[0], -q[1], -q[2], q[3]};
    double t[4], r[4];
    qmul(q, p, t); qmul(t, qi, r);
    o[0] = r[0]; o[1] = r[1]; o[2] = r[2];
}
void tmul(const double* A, const double* B, double* O) {   // O = A * B
    double r[3], q[4];
    qrot(A + 3, B, r);
    qmul(A + 3, B + 3, q);
    for (int k = 0; k < 3; k++) O[k] = A[k] + r[k];
    for (int k = 0; k < 4; k++) O[3 + k] = q[k];
}
void tinv(const double* A, double* O) {
    const double qi[4] = {-A[3], -A[4], -A[5], A[6]};
    double r[3];
    qrot(qi, A, r);
    for (int k = 0; k < 3; k++) O[k] = -r[k];
    for (int k = 0; k < 4; k++) O[3 + k] = qi[k];
}
void tlerp(double* a, const double* b, double u) {   // 이동은 직선, 회전은 짧은 쪽으로 정규화 직선 보간
    for (int k = 0; k < 3; k++) a[k] += (b[k] - a[k]) * u;
    const double dot = a[3] * b[3] + a[4] * b[4] + a[5] * b[5] + a[6] * b[6], sg = dot < 0 ? -1.0 : 1.0;
    double n = 0;
    for (int k = 3; k < 7; k++) { a[k] += (b[k] * sg - a[k]) * u; n += a[k] * a[k]; }
    n = sqrt(n);
    if (n > 1e-12) for (int k = 3; k < 7; k++) a[k] /= n;
}
}  // namespace

// 두 자세를 섞는다. 뼈대 정보가 있으면 마디마다 부모 기준(관절 각도)으로 바꿔 섞은 뒤 다시 이어 붙인다:
// 팔이 앞에서 뒤로 크게 돌아도 어깨에서 떨어지지 않는다 (마디마다 따로 섞으면 이동과 회전이 따로 놀아 팔이 빠져 보인다)
void Players::blendPose(const Puppet& pu, double* a, const double* b, double mix, const bool* mask) const {
    const int n = pu.parts;
    if (pu.parent.empty()) {
        for (int k = 0; k < n; k++) if (!mask || mask[k]) tlerp(a + k * 7, b + k * 7, mix);
        return;
    }
    Array<double> wa(static_cast<size_t>(n) * 7), wb(static_cast<size_t>(n) * 7), out(static_cast<size_t>(n) * 7);
    for (int k = 0; k < n; k++) {   // 월드 = (동작 표 값) * (서 있는 월드)
        tmul(a + k * 7, &pu.rest[static_cast<size_t>(k) * 7], &wa[static_cast<size_t>(k) * 7]);
        tmul(b + k * 7, &pu.rest[static_cast<size_t>(k) * 7], &wb[static_cast<size_t>(k) * 7]);
    }
    for (int k = 0; k < n; k++) {
        const int pa = pu.parent[static_cast<size_t>(k)];
        double la[7], lb[7], inv[7];
        if (pa < 0) { for (int c = 0; c < 7; c++) { la[c] = wa[static_cast<size_t>(k) * 7 + c]; lb[c] = wb[static_cast<size_t>(k) * 7 + c]; } }
        else {
            tinv(&wa[static_cast<size_t>(pa) * 7], inv); tmul(inv, &wa[static_cast<size_t>(k) * 7], la);
            tinv(&wb[static_cast<size_t>(pa) * 7], inv); tmul(inv, &wb[static_cast<size_t>(k) * 7], lb);
        }
        if (!mask || mask[k]) tlerp(la, lb, mix);
        double* w = &out[static_cast<size_t>(k) * 7];
        if (pa < 0) for (int c = 0; c < 7; c++) w[c] = la[c];
        else tmul(&out[static_cast<size_t>(pa) * 7], la, w);   // 부모는 앞 번호라 이미 섞여 있다
    }
    for (int k = 0; k < n; k++) {   // 다시 (월드) * (서 있는 월드)^-1
        double inv[7];
        tinv(&pu.rest[static_cast<size_t>(k) * 7], inv);
        tmul(&out[static_cast<size_t>(k) * 7], inv, a + k * 7);
    }
}

bool Players::puppetPose(const Puppet& pu, const PuppetClip& c, double t, bool loop, int part, double* o) const {
    double f;
    if (loop) {
        f = fmod(t / c.length, 1.0);
        if (f < 0) f += 1.0;
    } else {   // 한 번만 하는 동작: 끝에서 멈춘다 (마지막 프레임에서 첫 프레임으로 넘어가지 않게)
        f = t / c.length;
        if (f < 0) f = 0;
        if (f > 0.9999) f = 0.9999;
    }
    f *= c.frames;
    int i0 = static_cast<int>(f) % c.frames, i1 = (i0 + 1) % c.frames;
    if (!loop && i1 == 0) i1 = i0;
    const double u = f - floor(f);
    const double* a = &c.data[(static_cast<size_t>(i0) * pu.parts + part) * 7];
    const double* b = &c.data[(static_cast<size_t>(i1) * pu.parts + part) * 7];
    for (int k = 0; k < 3; k++) o[k] = a[k] + (b[k] - a[k]) * u;
    const double dot = a[3] * b[3] + a[4] * b[4] + a[5] * b[5] + a[6] * b[6], sg = dot < 0 ? -1.0 : 1.0;
    double n = 0;
    for (int k = 0; k < 4; k++) { o[3 + k] = a[3 + k] + (b[3 + k] * sg - a[3 + k]) * u; n += o[3 + k] * o[3 + k]; }
    n = sqrt(n);
    for (int k = 0; k < 4; k++) o[3 + k] /= n;
    return true;
}

void Players::posePuppet(Engine& e, Player* p, double dt) {
    // 속도: game2 는 서버가 쓰는 속도(mvx, mvy)를 그대로 쓴다. 틱마다 위치 차이로 재면 틱 길이가 들쭉날쭉해 걷기·서기가 번갈아 골라져 떨린다
    const bool g2 = p->cls >= 0;
    const double vx = g2 ? p->mvx : (dt > 1e-6 ? (p->x - p->lastX) / dt : 0), vy = g2 ? p->mvy : (dt > 1e-6 ? (p->y - p->lastY) / dt : 0);
    p->lastX = p->x; p->lastY = p->y;
    double speed = sqrt(vx * vx + vy * vy);
    const double vf = vx * sin(p->yaw) + vy * -cos(p->yaw);
    const bool game2 = p->cls >= 0 && p->cls < PlayerWorld::kClasses && classPuppet_[p->cls].parts > 0;
    const Puppet& pu = game2 ? classPuppet_[p->cls] : puppet_;
    const bool acting = game2 && p->act != PlayerWorld::kActNone && !p->dead;
    // game2 점프: 공중이면 JumpAir 를 뛰어오른 뒤 시간으로, 내려앉은 직후(뛰지 않을 때)는 JumpLand 를 한 번 튼다
    const bool air = game2 && !acting && !p->dead && (p->jumpH > 0 || p->jumpV > 0);
    const bool landing = game2 && !acting && !p->dead && !air && p->landT > 0 && speed < 3.5;
    const char* want = acting ? PlayerWorld::ActClip(p->cls, p->act, p->combo, p->twoHand) : air ? "JumpAir" : landing ? "JumpLand" : ((p->dead || speed < 0.4) ? "Idle" : (speed < 3.5 ? "Walk" : "Run"));
    if (acting) speed = 0;
    const PuppetClip* clip = &pu.clips[0];
    for (size_t i = 0; i < pu.clips.size(); i++) if (pu.clips[i].name == want) clip = &pu.clips[i];
    // game2 8 방향 걸음: 몸 기준 가는 방향(앞 0, 오른쪽 90도, 뒤 180도, 왼쪽 -90도)으로 이웃한 두 동작(앞/뒤/왼/오른)을 섞는다
    const PuppetClip* clip2 = NULL;
    double mix = 0;
    if (game2 && !acting && !air && !landing && !p->dead && speed >= 0.4) {
        const double vs = vx * -cos(p->yaw) + vy * -sin(p->yaw);   // 오른쪽 성분
        const double a = atan2(vs, vf);                              // -pi..pi
        const char* fam = p->run ? "Run" : "Walk";
        static const char* kSuf[4] = {"", "R", "B", "L"};            // 0, 90, 180, -90(=270) 도
        double u = a / 1.5707963267949;
        if (u < 0) u += 4.0;
        const int s0 = static_cast<int>(floor(u)) % 4, s1 = (s0 + 1) % 4;
        mix = u - floor(u);
        char n0[16], n1[16];
        snprintf(n0, sizeof(n0), "%s%s", fam, kSuf[s0]);
        snprintf(n1, sizeof(n1), "%s%s", fam, kSuf[s1]);
        const PuppetClip *c0 = NULL, *c1 = NULL;
        for (size_t i = 0; i < pu.clips.size(); i++) { if (pu.clips[i].name == n0) c0 = &pu.clips[i]; if (pu.clips[i].name == n1) c1 = &pu.clips[i]; }
        if (c0 && c1) { clip = c0; clip2 = c1; }
    }
    // 동작(공격·대시·착지)이 끝나고 걷기·뛰기로 넘어갈 때: 걸음 위상을 지금 발 자리와 가장 비슷한 곳에서 시작한다 (발이 휙 바뀌지 않게)
    const bool loco = game2 && !acting && !air && !landing && !p->dead && speed >= 0.4;
    if (loco && p->wasActing && p->poseOut.size() == static_cast<size_t>(pu.parts) * 7 && pu.parts >= 20) {
        static const int kLegParts[4] = {14, 17, 13, 16};   // 발목, 무릎 (왼·오른)
        double bestT = p->animT, bestD = 1e30;
        for (int s = 0; s < 32; s++) {
            const double t = clip->length * s / 32.0;
            double d = 0, o[7];
            for (int j = 0; j < 4; j++) {
                puppetPose(pu, *clip, t, true, kLegParts[j], o);
                const double* q = &p->poseOut[static_cast<size_t>(kLegParts[j]) * 7];
                d += (o[0] - q[0]) * (o[0] - q[0]) + (o[1] - q[1]) * (o[1] - q[1]) + (o[2] - q[2]) * (o[2] - q[2]);
            }
            if (d < bestD) { bestD = d; bestT = t; }
        }
        p->animT = bestT;
    }
    p->wasActing = game2 && (acting || air || landing);
    p->animT += (!clip2 && vf < -0.2 && speed >= 0.4 ? -dt : dt);   // (뒤 걸음 동작이 없으면) 뒤로 걸을 때는 거꾸로 재생
    // game2 인형은 앞이 GLB -Z (엔진 +Y) 로 만들어져 있어 반 바퀴 돌린다
    dhQuat base = dhQuat::FromAxisAngle(static_cast<float>(p->yaw + (game2 ? 3.14159265358979 : 0.0)), dhVector(0, 0, 1));
    // game2: 출발하면 몸이 앞으로 쏠리고 멈추면 뒤로 버틴다 (앞쪽 가속도에 비례, 발을 축으로 몸 전체를 기울인다)
    if (game2 && dt > 1e-6) {
        const double acc = acting || p->dead ? 0 : (vf - p->lastVf) / dt;
        double want = acc * 0.022;   // 가속 1 m/s^2 당 약 1.3 도
        if (want > 0.26) want = 0.26;
        if (want < -0.2) want = -0.2;
        p->leanAng += (want - p->leanAng) * (1.0 - exp(-dt / 0.12));
        p->lastVf = vf;
        if (fabs(p->leanAng) > 1e-4) {
            const dhVector right(static_cast<float>(-cos(p->yaw)), static_cast<float>(-sin(p->yaw)), 0.0f);
            base = dhQuat::FromAxisAngle(static_cast<float>(-p->leanAng), right) * base;
        }
    }
    double lift = 0;
    if (p->dead) { base = base * dhQuat::FromAxisAngle(1.5707963f, dhVector(1, 0, 0)); lift = 0.2; }   // 쓰러지면 눕는다
    haveHand_ = false;
    // game2: 동작이 바뀌면(서기→걷기, 걷기→뛰기, 공격 시작 등) 지난 자세에서 새 동작으로 잠깐 섞어 넘어간다 (뚝 끊기지 않게)
    if (game2) {
        if (p->poseKey != want) { p->poseKey = want; p->poseBlend = acting ? 0.12 : 0.25; }
        if (p->poseOut.size() != static_cast<size_t>(pu.parts) * 7) { p->poseOut.resize(static_cast<size_t>(pu.parts) * 7, 0.0); p->poseBlend = 0; }
    }
    const bool fading = game2 && p->poseBlend > 0;
    const double fadeK = fading ? 1.0 - exp(-dt / (acting ? 0.035 : 0.07)) : 1.0;
    if (game2 && p->poseBlend > 0) p->poseBlend -= dt;
    const int handPart = game2 ? 11 : 7;   // 오른손 마디 번호 (game2 인형은 배·가슴·빗장뼈 마디가 더 있다)
    // 모든 마디의 자세를 먼저 구하고(방향 섞기, 동작 바뀔 때 섞기), 그다음 화면에 놓는다
    Array<double> pose(static_cast<size_t>(pu.parts) * 7);
    for (int k = 0; k < pu.parts; k++) {
        if (acting) puppetPose(pu, *clip, p->actT, false, k, &pose[static_cast<size_t>(k) * 7]);
        else if (air) puppetPose(pu, *clip, p->airT, false, k, &pose[static_cast<size_t>(k) * 7]);
        else if (landing) puppetPose(pu, *clip, PlayerWorld::kLandTime() - p->landT, false, k, &pose[static_cast<size_t>(k) * 7]);
        else puppetPose(pu, *clip, p->animT, true, k, &pose[static_cast<size_t>(k) * 7]);
    }
    // 공중 공격: 상체는 공격 동작, 다리(허벅지~발가락)는 점프 동작 (blendPose 가 골반 기준으로 다리를 붙인다)
    if (acting && !p->dead && (p->jumpH > 0 || p->jumpV > 0) && pu.parts >= 20 && !pu.parent.empty()) {
        const PuppetClip* jc = NULL;
        for (size_t i = 0; i < pu.clips.size(); i++) if (pu.clips[i].name == "JumpAir") jc = &pu.clips[i];
        if (jc) {
            Array<double> jp(static_cast<size_t>(pu.parts) * 7);
            Array<bool> legs(static_cast<size_t>(pu.parts), false);
            for (int k = 12; k < 20; k++) legs[static_cast<size_t>(k)] = true;
            for (int k = 0; k < pu.parts; k++) puppetPose(pu, *jc, p->airT, false, k, &jp[static_cast<size_t>(k) * 7]);
            blendPose(pu, &pose[0], &jp[0], 1.0, &legs[0]);
        }
    }
    if (clip2 && mix > 1e-3) {   // 두 방향 동작을 섞는다
        Array<double> pose2(static_cast<size_t>(pu.parts) * 7);
        for (int k = 0; k < pu.parts; k++) puppetPose(pu, *clip2, p->animT * clip2->length / clip->length, true, k, &pose2[static_cast<size_t>(k) * 7]);
        blendPose(pu, &pose[0], &pose2[0], mix);
    }
    if (game2) {
        if (fading) {   // 지난 자세에서 새 자세 쪽으로 (관절 기준으로) 다가간다
            Array<double> next = pose;
            for (size_t c = 0; c < pose.size(); c++) pose[c] = p->poseOut[c];
            blendPose(pu, &pose[0], &next[0], fadeK);
        }
        for (size_t c = 0; c < pose.size(); c++) p->poseOut[c] = pose[c];
        // 팔 층: 무언가를 들고 있으면 팔 마디만 드는 자세로 덮어쓴다 (다리·골반·몸통은 걷기·뛰기 그대로, 팔은 가슴을 따라간다).
        //   공격·회피 중이나 쓰러지면 팔 층을 내려 동작이 팔을 쓰게 한다. 들고 내릴 때는 0.2 초쯤 섞는다
        //   양손잡기(창병)는 빈손일 때 두 팔을 창을 두 손으로 쥔 자세(Hold2_Spear2H)로 덮는다
        //   방패 막기(창병) 동안은 왼팔이 방패를 앞으로 든 자세(HoldL_Block)
        const String holdName = (p->blockT > 0 && p->cls == 1) ? String("HoldL_Block") : (p->hold.empty() && p->twoHand && p->cls == 1) ? String("Hold2_Spear2H") : p->hold;
        const PuppetClip* hc = NULL;
        if (!holdName.empty()) for (size_t i = 0; i < pu.clips.size(); i++) if (pu.clips[i].name == holdName) hc = &pu.clips[i];
        const double holdWant = (hc && !acting && !p->dead) ? 1.0 : 0.0;
        p->holdW += (holdWant - p->holdW) * (1.0 - exp(-dt / 0.07));
        if (hc && p->holdW > 1e-3 && pu.parts >= 12) {
            const bool two = holdName.compare(0, 6, "Hold2_") == 0, left = two || holdName.compare(0, 6, "HoldL_") == 0, right = two || holdName.compare(0, 6, "HoldR_") == 0;
            Array<bool> mask(static_cast<size_t>(pu.parts), false);
            for (int k = 4; k <= 7; k++) mask[static_cast<size_t>(k)] = left;    // 왼 빗장뼈·위팔·아래팔·손
            for (int k = 8; k <= 11; k++) mask[static_cast<size_t>(k)] = right;  // 오른 빗장뼈·위팔·아래팔·손
            Array<double> hp(static_cast<size_t>(pu.parts) * 7);
            for (int k = 0; k < pu.parts; k++) puppetPose(pu, *hc, p->animT, true, k, &hp[static_cast<size_t>(k) * 7]);
            blendPose(pu, &pose[0], &hp[0], p->holdW, &mask[0]);
        }
    }
    if (game2 && pu.parts >= 20 && !pu.parent.empty()) footIK(pu, p, &pose[0], base, dt);
    double hide = 0;   // 은신: 이 화면 주인이 아니고 3 m 밖이면 몸을 땅속 깊이 숨긴다
    if (p->stealth > 0 && p->id != viewerId_) {
        const Player* v = world_.Find(viewerId_);
        if (!v || (v->x - p->x) * (v->x - p->x) + (v->y - p->y) * (v->y - p->y) > 9.0) hide = 500;
    }
    for (int k = 0; k < pu.parts && k <= static_cast<int>(p->partModels.size()); k++) {
        const Handle h = e.Find(k == 0 ? p->model : p->partModels[static_cast<size_t>(k - 1)]);
        if (h.slot < 0) continue;
        const double* o = &pose[static_cast<size_t>(k) * 7];
        // GLB 좌표(위 +Y, 앞 +Z) -> 엔진 좌표(위 +Z, 앞 -Y): (x, y, z) -> (x, -z, y)
        const dhVector t = base.Rotate(dhVector(static_cast<float>(o[0]), static_cast<float>(-o[2]), static_cast<float>(o[1])));
        const dhQuat q = base * dhQuat(static_cast<float>(o[3]), static_cast<float>(-o[5]), static_cast<float>(o[4]), static_cast<float>(o[6]));
        const double px = p->x + t.x, py = p->y + t.y, pz = p->z + t.z + lift - hide;
        e.SetPose(h, dhPose(dhVector(static_cast<float>(px), static_cast<float>(py), static_cast<float>(pz)), q));
        if (k == handPart) {   // 오른손 마디: 무기를 쥐는 자리 (손목 근처에서 손바닥 쪽으로 조금)
            const dhVector grip = q.Rotate(dhVector(0.0f, 0.0f, -0.12f));
            hand_[0] = px + grip.x; hand_[1] = py + grip.y; hand_[2] = pz + grip.z;
            haveHand_ = true;
        }
    }
}

// game2 발 IK (화면에서만, 판정과 무관): 동작이 정한 발 자리를 실제 땅에 맞춘다.
//   1) 마디마다 지금 자세의 월드(GLB, 몸 기준)를 구하고, 발목 아래 땅 높이를 엔진 SurfaceAt 으로 잰다 (몸 기준 땅 = p.z)
//   2) 발목 높이 = 0.08 + (동작의 발목 높이 - 0.08) * 발 들림 배수 + 그 자리 땅 높이 차 (0.08 = 발바닥을 댄 발목 높이)
//   3) 낮은 쪽 땅에 발이 닿도록 몸 전체를 내리고(골반), 허벅지-정강이 두 마디 IK 로 발목을 목표에 놓는다 (무릎은 원래 굽는 쪽)
//   4) 발과 발가락은 동작의 방향 그대로 따라 옮긴다
//   땅 높이 차와 골반은 부드럽게 따라가서 계단에서 튀지 않는다
void Players::footIK(const Puppet& pu, Player* p, double* pose, const dhQuat& base, double dt) {
    static const int kUp[2] = {12, 15}, kLeg[2] = {13, 16}, kFoot[2] = {14, 17}, kToe[2] = {18, 19};
    const int n = pu.parts;
    const bool on = footIK_ && !p->dead && p->jumpH <= 0 && p->jumpV <= 0;
    Array<double> W(static_cast<size_t>(n) * 7);
    for (int k = 0; k < n; k++) tmul(pose + k * 7, &pu.rest[static_cast<size_t>(k) * 7], &W[static_cast<size_t>(k) * 7]);
    // 땅 높이 차 (몸 기준)
    double want[2] = {0, 0};
    for (int s = 0; s < 2 && on; s++) {
        const double* a = &W[static_cast<size_t>(kFoot[s]) * 7];
        const dhVector w = base.Rotate(dhVector(static_cast<float>(a[0]), static_cast<float>(-a[2]), static_cast<float>(a[1])));
        const double g = world_.SurfaceAt(p->x + w.x, p->y + w.y, p->z + 0.45);
        double d = g > -50 ? g - p->z : 0;
        if (d > 0.45) d = 0.45;
        if (d < -0.45) d = -0.45;
        want[s] = d;
    }
    const double k = dt > 0 ? 1.0 - exp(-dt / 0.035) : 1.0;
    p->ikL += (want[0] - p->ikL) * k;
    p->ikR += (want[1] - p->ikR) * k;
    const double dz[2] = {p->ikL, p->ikR};
    double hipWant = dz[0] < dz[1] ? dz[0] : dz[1];
    if (hipWant > 0) hipWant = 0;
    p->ikHip += (hipWant - p->ikHip) * k;
    double off = p->ikHip;
    // 다리가 닿지 않으면(목표가 다리 길이보다 멀면) 그만큼은 바로 더 내린다 (무릎이 쭉 펴져 발이 땅에 못 닿는 일이 없게)
    for (int s = 0; s < 2; s++) {
        const double* H = &W[static_cast<size_t>(kUp[s]) * 7];
        const double* K = &W[static_cast<size_t>(kLeg[s]) * 7];
        const double* A = &W[static_cast<size_t>(kFoot[s]) * 7];
        const double l1 = sqrt((K[0] - H[0]) * (K[0] - H[0]) + (K[1] - H[1]) * (K[1] - H[1]) + (K[2] - H[2]) * (K[2] - H[2]));
        const double l2 = sqrt((A[0] - K[0]) * (A[0] - K[0]) + (A[1] - K[1]) * (A[1] - K[1]) + (A[2] - K[2]) * (A[2] - K[2]));
        double lift = A[1] - 0.08;
        if (lift > 0) lift *= footLift_;
        const double ty = 0.08 + lift + dz[s], R = (l1 + l2) * 0.985;
        const double h2 = (A[0] - H[0]) * (A[0] - H[0]) + (A[2] - H[2]) * (A[2] - H[2]);
        if (h2 >= R * R) continue;
        const double need = (H[1] - ty) - sqrt(R * R - h2);   // 골반을 이만큼 내려야 닿는다
        if (need > 0 && -need < off) off = -need;
    }
    if (off < -0.5) off = -0.5;
    if (fabs(off) < 1e-5 && fabs(dz[0]) < 1e-5 && fabs(dz[1]) < 1e-5 && fabs(footLift_ - 1.0) < 1e-6) return;
    // 몸 전체를 내린다 (GLB 위 = +y)
    for (int c = 0; c < n; c++) { pose[c * 7 + 1] += off; W[static_cast<size_t>(c) * 7 + 1] += off; }
    for (int s = 0; s < 2; s++) {
        double* H = &W[static_cast<size_t>(kUp[s]) * 7];
        double* K = &W[static_cast<size_t>(kLeg[s]) * 7];
        double* A = &W[static_cast<size_t>(kFoot[s]) * 7];
        double* T0 = &W[static_cast<size_t>(kToe[s]) * 7];
        const double restY = 0.08;   // 발바닥을 땅에 댄 발목 높이 (make_game2_rigs.js ANK)
        // 목표 발목 (몸을 내리기 전 동작 기준 높이로 계산)
        const double animY = A[1] - off;
        double lift = animY - restY;
        if (lift > 0) lift *= footLift_;
        const double T[3] = {A[0], restY + lift + dz[s], A[2]};
        double hk[3], ha[3], ht[3];
        for (int c = 0; c < 3; c++) { hk[c] = K[c] - H[c]; ha[c] = A[c] - H[c]; ht[c] = T[c] - H[c]; }
        const double l1 = sqrt(hk[0] * hk[0] + hk[1] * hk[1] + hk[2] * hk[2]);
        double ka[3] = {A[0] - K[0], A[1] - K[1], A[2] - K[2]};
        const double l2 = sqrt(ka[0] * ka[0] + ka[1] * ka[1] + ka[2] * ka[2]);
        double d = sqrt(ht[0] * ht[0] + ht[1] * ht[1] + ht[2] * ht[2]);
        if (l1 < 1e-4 || l2 < 1e-4 || d < 1e-4) continue;
        const double dmax = (l1 + l2) * 0.999, dmin = fabs(l1 - l2) + 1e-3;
        if (d > dmax) d = dmax;
        if (d < dmin) d = dmin;
        double u[3] = {ht[0], ht[1], ht[2]};
        const double un = sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
        for (int c = 0; c < 3; c++) u[c] /= un;
        // 무릎이 굽는 쪽: 지금 무릎이 엉덩이-발목 선에서 벗어난 쪽 (거의 펴져 있으면 몸 앞쪽)
        double v[3], pr = hk[0] * u[0] + hk[1] * u[1] + hk[2] * u[2];
        for (int c = 0; c < 3; c++) v[c] = hk[c] - pr * u[c];
        double vn = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (vn < 1e-3) {   // 몸 앞쪽 = 골반 회전의 -Z (GLB 앞 -Z)
            const double fwd[3] = {0, 0, -1};
            qrot(&W[3], fwd, v);
            pr = v[0] * u[0] + v[1] * u[1] + v[2] * u[2];
            for (int c = 0; c < 3; c++) v[c] -= pr * u[c];
            vn = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            if (vn < 1e-6) continue;
        }
        for (int c = 0; c < 3; c++) v[c] /= vn;
        double ca = (l1 * l1 + d * d - l2 * l2) / (2 * l1 * d);
        ca = ca > 1 ? 1 : (ca < -1 ? -1 : ca);
        const double sa = sqrt(1 - ca * ca);
        double Kn[3], Tn[3];
        for (int c = 0; c < 3; c++) { Kn[c] = H[c] + l1 * (ca * u[c] + sa * v[c]); Tn[c] = H[c] + d * u[c]; }
        // 허벅지: (K - H) -> (Kn - H) 로 돌린다. 정강이: 돌린 뒤의 (A - K) -> (Tn - Kn)
        auto fromTo = [](const double* a, const double* b, double* q) {
            double an = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]), bn = sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
            const double x[3] = {a[0] / an, a[1] / an, a[2] / an}, y[3] = {b[0] / bn, b[1] / bn, b[2] / bn};
            const double dt2 = x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
            q[0] = x[1] * y[2] - x[2] * y[1]; q[1] = x[2] * y[0] - x[0] * y[2]; q[2] = x[0] * y[1] - x[1] * y[0]; q[3] = 1 + dt2;
            const double qn = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
            if (qn < 1e-9) { q[0] = 1; q[1] = q[2] = q[3] = 0; return; }   // 정반대 (일어나지 않는다)
            for (int c = 0; c < 4; c++) q[c] /= qn;
        };
        double q1[4], q2[4], tmp[4], kaR[3];
        const double hkn[3] = {Kn[0] - H[0], Kn[1] - H[1], Kn[2] - H[2]};
        fromTo(hk, hkn, q1);
        qrot(q1, ka, kaR);
        const double kt[3] = {Tn[0] - Kn[0], Tn[1] - Kn[1], Tn[2] - Kn[2]};
        fromTo(kaR, kt, q2);
        qmul(q1, H + 3, tmp); for (int c = 0; c < 4; c++) H[3 + c] = tmp[c];
        double q21[4]; qmul(q2, q1, q21);
        qmul(q21, K + 3, tmp); for (int c = 0; c < 4; c++) K[3 + c] = tmp[c];
        for (int c = 0; c < 3; c++) K[c] = Kn[c];
        const double mv[3] = {Tn[0] - A[0], Tn[1] - A[1], Tn[2] - A[2]};
        for (int c = 0; c < 3; c++) { A[c] = Tn[c]; T0[c] += mv[c]; }   // 발·발가락은 방향 그대로 옮긴다
        const int js[4] = {kUp[s], kLeg[s], kFoot[s], kToe[s]};
        for (int j = 0; j < 4; j++) {   // 다시 동작 값으로: pose = W * rest^-1
            double inv[7];
            tinv(&pu.rest[static_cast<size_t>(js[j]) * 7], inv);
            tmul(&W[static_cast<size_t>(js[j]) * 7], inv, pose + js[j] * 7);
        }
    }
}

namespace {
struct SpawnBatch {   // 범위 안의 모델 추가/제거를 한 번의 재구성으로 묶는다
    PlayerSpawner* s;
    explicit SpawnBatch(PlayerSpawner* sp) : s(sp) { if (s) s->BeginBatch(); }
    ~SpawnBatch() { if (s) s->EndBatch(); }
};
}  // namespace

bool Players::addBody(Player* p) {
    String model;
    Array<String> parts;
    const bool game2 = p->cls >= 0 && p->cls < PlayerWorld::kClasses && classPuppet_[p->cls].parts > 0;
    const Puppet& pu = game2 ? classPuppet_[p->cls] : puppet_;
    if (spawner_ && pu.parts > 0 && (game2 || spawner_->UsesPuppet())) {   // 마디 인형: 몸을 마디 모델들로 올린다
        bool ok = true;
        for (int k = 0; k < pu.parts && ok; k++) {
            char file[96];
            if (game2) snprintf(file, sizeof(file), "%sp%d.glb", classDir_[p->cls].c_str(), k);
            else snprintf(file, sizeof(file), "human_parts/p%d.glb", k);
            String name;
            if (!spawner_->AddPart(file, &name)) { ok = false; break; }
            if (k == 0) model = name; else parts.push_back(name);
        }
        if (!ok) {
            if (!model.empty()) spawner_->RemoveModel(model);
            for (size_t k = 0; k < parts.size(); k++) spawner_->RemoveModel(parts[k]);
            return false;
        }
    } else if (spawner_ && !spawner_->AddModel(p->id, &model)) {
        return false;
    }
    p->model = model;
    p->partModels = parts;
    p->weaponShown = -1;
    attachFighter(p);
    return true;
}

void Players::removeBody(Player* p) {
    for (size_t k = 0; spawner_ && k < p->partModels.size(); k++) spawner_->RemoveModel(p->partModels[k]);
    if (spawner_ && !p->model.empty()) spawner_->RemoveModel(p->model);
    if (spawner_ && !p->armModel.empty()) spawner_->RemoveModel(p->armModel);
    if (spawner_ && !p->weaponModel.empty()) spawner_->RemoveModel(p->weaponModel);
    p->model.clear(); p->partModels.clear(); p->armModel.clear(); p->weaponModel.clear();
    p->weaponShown = -1;
}

bool Players::Join(int id, const String& name) {
    if (!world_.Join(id, name)) return false;
    SpawnBatch batch(spawner_);
    Player* p = world_.Find(id);
    if (!p || !addBody(p)) { world_.Leave(id); return false; }
    return true;
}

void Players::Leave(int id) {
    Player* p = world_.Find(id);
    if (!p) return;
    const String model = p->model;
    const String arm = p->armModel, weapon = p->weaponModel;
    const Array<String> parts = p->partModels;
    world_.Leave(id);
    SpawnBatch batch(spawner_);
    for (size_t k = 0; spawner_ && k < parts.size(); k++) spawner_->RemoveModel(parts[k]);
    if (spawner_ && !model.empty()) spawner_->RemoveModel(model);
    if (spawner_ && !arm.empty()) spawner_->RemoveModel(arm);
    if (spawner_ && !weapon.empty()) spawner_->RemoveModel(weapon);
}

bool Players::Command(const String& line) {
    char cmd[16] = "";
    int id = 0;
    if (sscanf(line.c_str(), "%15s", cmd) != 1) return false;
    if (strcmp(cmd, "join") == 0) {
        char name[64] = "";
        if (sscanf(line.c_str(), "%*s %d %63s", &id, name) >= 1) return Join(id, name);
    } else if (strcmp(cmd, "leave") == 0) {
        if (sscanf(line.c_str(), "%*s %d", &id) == 1) { Leave(id); return true; }
    } else if (strcmp(cmd, "chat") == 0) {
        int n = 0;
        if (sscanf(line.c_str(), "%*s %d %n", &id, &n) >= 1 && n > 0) return world_.Say(id, line.substr(static_cast<size_t>(n)));
    } else if (strcmp(cmd, "input") == 0) {
        int fwd = 0, side = 0, run = 0;
        double yaw = 0;
        if (sscanf(line.c_str(), "%*s %d %d %d %d %lf", &id, &fwd, &side, &run, &yaw) == 5) return world_.SetInput(id, fwd, side, run, yaw);
    } else if (strcmp(cmd, "jump") == 0) {
        if (sscanf(line.c_str(), "%*s %d", &id) == 1) return world_.Jump(id);
    } else if (strcmp(cmd, "weapon") == 0) {
        int w = 0;
        if (sscanf(line.c_str(), "%*s %d %d", &id, &w) == 2) {
            const bool ok = world_.SetWeapon(id, w);
            SpawnBatch batch(spawner_);
            if (ok) attachFighter(world_.Find(id));
            return ok;
        }
    } else if (strcmp(cmd, "attack") == 0) {
        int melee = 0;
        if (sscanf(line.c_str(), "%*s %d %d", &id, &melee) >= 1) return world_.Attack(id, melee != 0);
    } else if (strcmp(cmd, "enter") == 0) {
        if (sscanf(line.c_str(), "%*s %d", &id) == 1) return world_.Enter(id);
    } else if (strcmp(cmd, "class") == 0) {   // game2: 직업을 바꾸면 몸(마디 인형)도 바꿔 올린다
        int c = 0;
        if (sscanf(line.c_str(), "%*s %d %d", &id, &c) == 2) {
            Player* p = world_.Find(id);
            if (!p || p->cls == c) return p != NULL;
            if (!world_.SetClass(id, c)) return false;
            SpawnBatch batch(spawner_);
            removeBody(p);
            return addBody(p);
        }
    } else if (strcmp(cmd, "grip") == 0) {   // game2: 양손잡기 켜기/끄기 (창병)
        int on = 0;
        if (sscanf(line.c_str(), "%*s %d %d", &id, &on) == 2) return SetTwoHand(id, on != 0);
    } else if (strcmp(cmd, "act") == 0) {
        int k = 0;
        if (sscanf(line.c_str(), "%*s %d %d", &id, &k) == 2) return world_.Act(id, k);
    }
    return false;
}

void Players::OnStart(Engine& e) {
    if (next_) next_->OnStart(e);
}

// 웹 화면과 같게: 몸에서 뺀 오른팔 대신, 어깨에 붙은 팔과 손에 쥔 무기를 따로 올려 매 틱 자세를 준다.
// 모델은 GLB 좌표(앞 +Z, 위 +Y)로 만들어 엔진에서는 앞 -Y, 위 +Z 가 된다. 팔은 어깨가 원점이고 아래로 늘어진 모양, 무기는 쥐는 자리가 원점이다.
// 팔/무기 모델을 올리고 바꾸는 일은 엔진이 도는 중(OnTick)이 아니라 접속/명령을 받을 때만 한다.
void Players::attachFighter(Player* p) {
    if (!spawner_ || !p || p->cls >= 0) return;   // game2 인형은 무기를 손 마디에 들고 있다
    if (p->armModel.empty() && !spawner_->UsesOwnArm()) spawner_->AddPart("arm.glb", &p->armModel);
    if (p->weaponShown != p->weapon) {
        if (!p->weaponModel.empty()) spawner_->RemoveModel(p->weaponModel);
        static const char* kFiles[PlayerWorld::kWeapons] = {"sword.glb", "spear.glb", "axe.glb", "spear.glb", "spear.glb"};
        p->weaponModel.clear();
        spawner_->AddPart(kFiles[p->weapon], &p->weaponModel);
        p->weaponShown = p->weapon;
    }
}

void Players::poseFighter(Engine& e, Player* p) {
    if (!spawner_ || !p) return;
    const double fx = sin(p->yaw), fy = -cos(p->yaw), rx = -cos(p->yaw), ry = -sin(p->yaw);
    const PlayerWorld::FighterPose fp = PlayerWorld::PoseOf(p->weapon, p->swing);
    const double sx = p->x + rx * PlayerWorld::kShoulderSide(), sy = p->y + ry * PlayerWorld::kShoulderSide(), sz = p->z + PlayerWorld::kShoulderUp();
    const double hx = sx + fx * PlayerWorld::kArm() * sin(fp.phi), hy = sy + fy * PlayerWorld::kArm() * sin(fp.phi), hz = sz - PlayerWorld::kArm() * cos(fp.phi);
    const dhQuat yaw = dhQuat::FromAxisAngle(static_cast<float>(p->yaw), dhVector(0, 0, 1));
    const dhVector X(1, 0, 0);
    double wx = hx, wy = hy, wz = hz;
    if (haveHand_ && !p->partModels.empty()) { wx = hand_[0]; wy = hand_[1]; wz = hand_[2]; }   // 마디 인형: 오른손 자리에서
    const Handle ha = e.Find(p->armModel);
    if (ha.slot >= 0) e.SetPose(ha, dhPose(dhVector(static_cast<float>(sx), static_cast<float>(sy), static_cast<float>(sz)), yaw * dhQuat::FromAxisAngle(static_cast<float>(-fp.phi), X)));
    const Handle hw = e.Find(p->weaponModel);
    if (hw.slot >= 0)
        e.SetPose(hw, dhPose(dhVector(static_cast<float>(wx + fx * fp.slide), static_cast<float>(wy + fy * fp.slide), static_cast<float>(wz)), yaw * dhQuat::FromAxisAngle(static_cast<float>(fp.rx), X)));
}

void Players::OnTick(Engine& e, double time, double dt) {
    time_ = time;
    Array<Circle2> ext;   // NPC 의 지금 위치: 접속자가 겹쳐 서지 않게 한다
    for (size_t i = 0; i < npcs_.size(); i++) {
        ObjectInfo info;
        const Handle h = e.Find(npcs_[i]);
        if (h.slot >= 0 && e.Info(h, &info)) ext.push_back(Circle2(static_cast<double>(info.pose.position.x), static_cast<double>(info.pose.position.y), 0.8));
    }
    world_.SetExternals(ext);
    world_.Step(dt);
    for (int i = 0; i < world_.Count(); i++) {
        const Player& p = world_.At(i);
        if (p.model.empty()) continue;
        const Handle h = e.Find(p.model);
        if (h.slot < 0) continue;   // 모델이 아직 엔진에 등록되기 전
        if (!p.partModels.empty()) {   // 마디 인형: 마디마다 동작 표대로
            posePuppet(e, world_.Find(p.id), dt);
            if (p.cls < 0) poseFighter(e, world_.Find(p.id));
            continue;
        }
        e.SetPose(h, dhPose(dhVector(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)),
                            dhQuat::FromAxisAngle(static_cast<float>(p.yaw), dhVector(0, 0, 1))));
        poseFighter(e, world_.Find(p.id));
    }
    if (next_) next_->OnTick(e, time, dt);
}

void Players::OnEvent(Engine& e, const Event& ev) {
    if (next_) next_->OnEvent(e, ev);
}

void Players::OnStop(Engine& e) {
    if (next_) next_->OnStop(e);
}

Array<Bubble> Players::Bubbles() const {
    Array<Bubble> out;
    for (int i = 0; i < world_.Count(); i++) {
        const Player& p = world_.At(i);
        if (p.sayLeft <= 0 || p.say.empty() || p.model.empty()) continue;
        Bubble b;
        b.id = p.model;
        b.text = p.say;
        b.until = time_ + p.sayLeft;
        out.push_back(b);
    }
    return out;
}

String Players::StateJson(Engine& e, double time) {
    String out;
    char buf[320];
    snprintf(buf, sizeof(buf), "{\"t\":%.3f,\"p\":[", time);
    out += buf;
    out += world_.StateItems();
    bool first = out.empty();
    for (size_t i = 0; i < npcs_.size(); i++) {   // NPC: id -1, -2, ... (웹은 -id 번째 주민 모델로 그린다)
        ObjectInfo info;
        const Handle h = e.Find(npcs_[i]);
        if (h.slot < 0 || !e.Info(h, &info)) continue;
        const dhVector f = info.pose.orientation.Rotate(dhVector(0, -1, 0));   // 모델 앞쪽
        const double yaw = atan2(static_cast<double>(f.x), -static_cast<double>(f.y));
        snprintf(buf, sizeof(buf), "%s{\"id\":%d,\"n\":\"%s\",\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,\"yaw\":%.4f}", first ? "" : ",", -static_cast<int>(i + 1),
                 PlayerWorld::CleanName(npcs_[i]).c_str(), static_cast<double>(info.pose.position.x), static_cast<double>(info.pose.position.y),
                 static_cast<double>(info.pose.position.z), yaw);
        out += buf;
        first = false;
    }
    out += "],\"k\":\"";   // 치료 상자: 순서대로 1 이면 놓여 있고 0 이면 쓰여서 사라진 상태
    out += world_.PackBits();
    out += "\",";
    out += world_.EffectJson();
    out += "}";
    return out;
}

}  // namespace sim
}  // namespace simul
