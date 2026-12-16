#include "CSimul/Particles.h"

#include <math.h>

namespace simul {
namespace sim {

namespace {

const float kPi = 3.14159265358979f;

// 모양 하나를 채운다 (색은 0..255 로 받아 0..1 로)
ParticleDesc desc(int count, float smin, float smax, float spread, float up, float jit, float lmin, float lmax, float s0, float s1, float sj,
                  int r0, int g0, int b0, int a0, int r1, int g1, int b1, int a1, float grav, float drag, float stretch, float bounce, float spin,
                  int blend, int shape, bool flat) {
    ParticleDesc d;
    d.count = count; d.speedMin = smin; d.speedMax = smax; d.spread = spread; d.up = up; d.posJitter = jit;
    d.lifeMin = lmin; d.lifeMax = lmax; d.size0 = s0; d.size1 = s1; d.sizeJitter = sj;
    d.c0[0] = static_cast<float>(r0) / 255.0f; d.c0[1] = static_cast<float>(g0) / 255.0f; d.c0[2] = static_cast<float>(b0) / 255.0f; d.c0[3] = static_cast<float>(a0) / 255.0f;
    d.c1[0] = static_cast<float>(r1) / 255.0f; d.c1[1] = static_cast<float>(g1) / 255.0f; d.c1[2] = static_cast<float>(b1) / 255.0f; d.c1[3] = static_cast<float>(a1) / 255.0f;
    d.grav = grav; d.drag = drag; d.stretch = stretch; d.bounce = bounce; d.spin = spin; d.blend = blend; d.shape = shape; d.flat = flat;
    return d;
}

struct Presets {
    ParticleDesc p[Particles::kKinds][2];
    Presets() {
        const ParticleDesc none = desc(0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, false);
        for (int k = 0; k < Particles::kKinds; k++) p[k][0] = p[k][1] = none;
        //                         개수 속력      퍼짐  위   흩음  수명        크기          색(처음)              색(끝)            중력 저항 늘임  튕김 회전 섞기 모양 눕힘
        p[Particles::kHitSpark][0] = desc(24, 3.5f, 8.0f, 0.9f, 0.8f, 0.05f, 0.18f, 0.4f, 0.1f, 0.03f, 0.4f, 255, 235, 170, 255, 255, 120, 30, 0, 1.0f, 2.5f, 0.05f, 0.3f, 0, 1, 0, false);
        p[Particles::kHitSpark][1] = desc(1, 0, 0, 0, 0, 0, 0.14f, 0.14f, 0.3f, 1.1f, 0, 255, 240, 200, 255, 255, 140, 60, 0, 0, 0, 0, 0, 0, 1, 2, false);
        p[Particles::kBlockSpark][0] = desc(30, 4.0f, 9.0f, 1.1f, 1.0f, 0.04f, 0.2f, 0.5f, 0.11f, 0.03f, 0.4f, 255, 255, 230, 255, 255, 190, 60, 0, 1.0f, 2.0f, 0.05f, 0.35f, 0, 1, 0, false);
        p[Particles::kBlockSpark][1] = desc(1, 0, 0, 0, 0, 0, 0.18f, 0.18f, 0.25f, 0.9f, 0, 255, 245, 200, 200, 255, 220, 120, 0, 0, 0, 0, 0, 0, 1, 1, false);
        p[Particles::kDust][0] = desc(16, 0.6f, 2.2f, 0.8f, 0.5f, 0.15f, 0.5f, 0.9f, 0.25f, 0.75f, 0.5f, 205, 190, 165, 200, 190, 180, 165, 0, -0.03f, 3.0f, 0, 0, 0.8f, 0, 0, true);
        p[Particles::kLandDust][0] = desc(20, 1.4f, 3.0f, 3.14159265f, 0.25f, 0.1f, 0.45f, 0.85f, 0.22f, 0.7f, 0.4f, 205, 190, 165, 190, 190, 180, 165, 0, -0.02f, 3.5f, 0, 0, 0.8f, 0, 0, true);
        p[Particles::kSmoke][0] = desc(34, 0.3f, 1.5f, 3.14159265f, 0.6f, 0.35f, 0.7f, 1.3f, 0.45f, 1.1f, 0.5f, 45, 35, 60, 235, 80, 70, 95, 0, -0.08f, 2.0f, 0, 0, 1.2f, 0, 0, false);
        p[Particles::kSmoke][1] = desc(10, 0.5f, 2.0f, kPi, 0.4f, 0.3f, 0.3f, 0.6f, 0.06f, 0.02f, 0.4f, 170, 120, 255, 255, 90, 40, 200, 0, -0.1f, 1.5f, 0, 0, 0, 1, 2, false);
        p[Particles::kShock][0] = desc(30, 3.0f, 6.5f, 0.75f, 0.3f, 0.2f, 0.35f, 0.7f, 0.3f, 0.85f, 0.5f, 210, 195, 170, 210, 200, 190, 175, 0, -0.02f, 3.5f, 0.02f, 0, 0.6f, 0, 0, true);
        p[Particles::kShock][1] = desc(1, 0, 0, 0, 0, 0, 0.3f, 0.3f, 0.4f, 2.6f, 0, 255, 255, 255, 160, 210, 220, 255, 0, 0, 0, 0, 0, 0, 1, 1, false);
        p[Particles::kTrapSnap][0] = desc(16, 2.0f, 5.0f, 1.0f, 1.5f, 0.1f, 0.2f, 0.45f, 0.05f, 0.02f, 0.4f, 230, 230, 240, 255, 200, 120, 60, 0, 1.0f, 2.0f, 0.03f, 0.3f, 0, 1, 0, false);
        p[Particles::kTrapSnap][1] = desc(12, 0.5f, 1.5f, kPi, 0.4f, 0.15f, 0.4f, 0.8f, 0.15f, 0.45f, 0.4f, 120, 105, 85, 150, 120, 110, 95, 0, -0.02f, 3.0f, 0, 0, 0.6f, 0, 0, true);
        p[Particles::kTrail][0] = desc(2, 0.0f, 0.3f, 3.14159265f, 0.0f, 0.03f, 0.2f, 0.35f, 0.12f, 0.03f, 0.3f, 235, 240, 250, 200, 200, 210, 230, 0, 0, 1.0f, 0, 0, 0, 1, 0, false);
        p[Particles::kMarkTrail][0] = desc(3, 0.0f, 0.4f, 3.14159265f, 0.0f, 0.03f, 0.3f, 0.5f, 0.16f, 0.04f, 0.3f, 255, 90, 60, 255, 200, 20, 20, 0, 0, 1.0f, 0, 0, 0, 1, 0, false);
        p[Particles::kImpact][0] = desc(10, 1.0f, 3.5f, 1.0f, 0.8f, 0.04f, 0.15f, 0.35f, 0.04f, 0.015f, 0.4f, 255, 220, 160, 255, 220, 120, 40, 0, 1.0f, 2.0f, 0.03f, 0.3f, 0, 1, 0, false);
        p[Particles::kImpact][1] = desc(6, 0.3f, 1.0f, kPi, 0.3f, 0.05f, 0.4f, 0.7f, 0.1f, 0.3f, 0.4f, 140, 125, 105, 130, 140, 130, 115, 0, -0.02f, 3.0f, 0, 0, 0.6f, 0, 0, false);
        p[Particles::kMarkGlow][0] = desc(1, 0.1f, 0.4f, kPi, 0.3f, 0.12f, 0.5f, 0.8f, 0.12f, 0.03f, 0.3f, 255, 70, 50, 255, 200, 20, 20, 0, -0.1f, 1.0f, 0, 0, 2.0f, 1, 2, false);
    }
};

const Presets& presets() {
    static const Presets P;
    return P;
}

inline float lerpf(float a, float b, float u) { return a + (b - a) * u; }

}  // namespace

Particles::Particles() : seed_(12345u), max_(4000) {}

float Particles::rand01() {
    seed_ = seed_ * 1664525u + 1013904223u;
    return static_cast<float>((seed_ >> 8) & 0xFFFFFFu) / 16777216.0f;
}

const ParticleDesc& Particles::Preset(int kind, int part) {
    const int k = kind < 0 ? 0 : (kind >= kKinds ? kKinds - 1 : kind);
    return presets().p[k][part ? 1 : 0];
}

void Particles::Burst(const ParticleDesc& d, float x, float y, float z, float dx, float dy, float dz, float floorZ) {
    if (d.count <= 0) return;
    if (d.flat) dz = 0;
    float n = sqrtf(dx * dx + dy * dy + dz * dz);
    if (n < 1e-6f) { dx = 0; dy = 0; dz = 1; n = 1; if (d.flat) { dx = 1; dz = 0; } }
    dx /= n; dy /= n; dz /= n;
    // dir 둘레의 직교 두 축
    float ax = 0, ay = 0, az = 1;
    if (fabsf(dz) > 0.9f) { ax = 1; az = 0; }
    float ux = ay * dz - az * dy, uy = az * dx - ax * dz, uz = ax * dy - ay * dx;
    const float un = sqrtf(ux * ux + uy * uy + uz * uz);
    ux /= un; uy /= un; uz /= un;
    const float wx = dy * uz - dz * uy, wy = dz * ux - dx * uz, wz = dx * uy - dy * ux;
    for (int i = 0; i < d.count; i++) {
        if (static_cast<int>(list_.size()) >= max_) return;
        Particle p;
        // 퍼짐: dir 에서 spread 안쪽으로 고르게
        const float th = d.spread * sqrtf(rand01()), ph = 2.0f * kPi * rand01();
        const float s = sinf(th), c = cosf(th);
        float vx = dx * c + (ux * cosf(ph) + wx * sinf(ph)) * s;
        float vy = dy * c + (uy * cosf(ph) + wy * sinf(ph)) * s;
        float vz = dz * c + (uz * cosf(ph) + wz * sinf(ph)) * s;
        if (d.flat) {   // 땅을 따라 퍼진다
            vz = 0;
            const float h = sqrtf(vx * vx + vy * vy);
            if (h > 1e-6f) { vx /= h; vy /= h; } else { vx = cosf(ph); vy = sinf(ph); }
        }
        const float sp = lerpf(d.speedMin, d.speedMax, rand01());
        p.vx = vx * sp; p.vy = vy * sp; p.vz = vz * sp + d.up * rand01();
        p.x = x + (rand01() * 2 - 1) * d.posJitter;
        p.y = y + (rand01() * 2 - 1) * d.posJitter;
        p.z = z + (rand01() * 2 - 1) * d.posJitter * (d.flat ? 0.3f : 1.0f);
        if (p.z < floorZ + 0.02f) p.z = floorZ + 0.02f;
        p.age = 0;
        p.life = lerpf(d.lifeMin, d.lifeMax, rand01());
        const float k = 1.0f + (rand01() * 2 - 1) * d.sizeJitter;
        p.size0 = d.size0 * k; p.size1 = d.size1 * k;
        for (int j = 0; j < 4; j++) { p.c0[j] = d.c0[j]; p.c1[j] = d.c1[j]; }
        p.grav = d.grav; p.drag = d.drag; p.stretch = d.stretch; p.bounce = d.bounce;
        p.floorZ = floorZ;
        p.rot = 2.0f * kPi * rand01();
        p.spin = d.spin * (rand01() * 2 - 1);
        p.blend = d.blend; p.shape = d.shape;
        list_.push_back(p);
    }
}

void Particles::Emit(int kind, float x, float y, float z, float dx, float dy, float dz, float floorZ) {
    if (kind < 0 || kind >= kKinds) return;
    Burst(Preset(kind, 0), x, y, z, dx, dy, dz, floorZ);
    Burst(Preset(kind, 1), x, y, z, dx, dy, dz, floorZ);
}

void Particles::Step(float dt) {
    if (dt <= 0) return;
    for (size_t i = 0; i < list_.size();) {
        Particle& p = list_[i];
        p.age += dt;
        if (p.age >= p.life) {   // 끝: 맨 뒤 것을 이 자리로 옮기고 줄인다 (순서는 상관없다)
            list_[i] = list_.back();
            list_.pop_back();
            continue;
        }
        const float k = expf(-p.drag * dt);
        p.vx *= k; p.vy *= k; p.vz *= k;
        p.vz -= 9.8f * p.grav * dt;
        p.x += p.vx * dt; p.y += p.vy * dt; p.z += p.vz * dt;
        if (p.floorZ > -1e8f && p.z < p.floorZ + 0.01f) {   // 바닥: 튕기거나 미끄러지며 멈춘다
            p.z = p.floorZ + 0.01f;
            if (p.vz < 0) p.vz = -p.vz * p.bounce;
            p.vx *= 0.6f; p.vy *= 0.6f;
        }
        p.rot += p.spin * dt;
        i++;
    }
}

float Particles::SizeOf(const Particle& p) {
    const float u = p.life > 0 ? p.age / p.life : 1.0f;
    return lerpf(p.size0, p.size1, u);
}

void Particles::ColorOf(const Particle& p, float out[4]) {
    const float u = p.life > 0 ? p.age / p.life : 1.0f;
    for (int j = 0; j < 3; j++) out[j] = lerpf(p.c0[j], p.c1[j], u);
    // 알파: 처음 10% 는 빠르게 나타나고, 그다음 끝 색 알파로
    const float in = u < 0.1f ? u / 0.1f : 1.0f;
    out[3] = lerpf(p.c0[3], p.c1[3], u) * in;
}

}  // namespace sim
}  // namespace simul
