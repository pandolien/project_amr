// 파티클 이펙트: 작은 점(빌보드)을 많이 뿌려 불꽃, 먼지, 연기 같은 효과를 낸다.
// (Qt 와 OpenGL 에 의존하지 않는다. 그리기는 화면 쪽(ModelViewer::SetParticles)이 이 목록을 읽어서 한다)
//
//   Particles      파티클 목록과 움직임. Step(dt) 마다 속도·중력·공기 저항으로 옮기고, 수명이 다하면 없앤다.
//                  바닥(태어난 자리의 땅 높이 floorZ)에 닿으면 튕기거나 멈춘다.
//   ParticleDesc   한 번 뿌릴 때의 모양: 개수, 속도, 퍼짐, 크기(처음→끝), 색(처음→끝), 수명, 섞는 방식.
//   Emit(kind)     게임에서 쓰는 이름 붙은 효과 (타격 불꽃, 먼지, 연기 ...). 내부에서 ParticleDesc 를 골라 Burst 한다.
//
//   좌표는 엔진 좌표(x, y, 높이 z; Z-up, m).
#ifndef CORE_CSIMUL_PARTICLES_H
#define CORE_CSIMUL_PARTICLES_H

#include "CBase/Array.h"

namespace simul {
namespace sim {

struct Particle {
    float x, y, z;          // 위치
    float vx, vy, vz;       // 속도 (m/s)
    float age, life;        // 지난 시간, 수명 (s)
    float size0, size1;     // 처음·끝 크기 (지름, m)
    float c0[4], c1[4];     // 처음·끝 색 (r g b a, 0..1)
    float grav;             // 중력 배수 (1 = 9.8 m/s^2 아래로, 음수면 떠오름)
    float drag;             // 공기 저항 (1/s): 속도가 exp(-drag t) 로 준다
    float stretch;          // 움직이는 방향으로 늘이기 (0 = 동그란 점, 0.03 = 속도 1 m/s 당 3 cm 꼬리)
    float floorZ;           // 바닥 높이 (이보다 내려가면 튕긴다). 아주 작으면 바닥 없음
    float bounce;           // 바닥에서 튕기는 정도 (0 = 멈춤)
    float rot, spin;        // 화면에서의 회전 (rad), 회전 속도 (rad/s)
    int blend;              // 0 = 반투명(연기, 먼지), 1 = 더해서 빛남(불꽃, 마법)
    int shape;              // 0 = 부드러운 원, 1 = 고리, 2 = 별 모양 반짝임
};

struct ParticleDesc {
    int count;                  // 개수
    float speedMin, speedMax;   // 처음 속력 (m/s)
    float spread;               // 퍼짐 각 (rad): 0 = dir 그대로, 3.14 = 모든 방향
    float up;                   // 위로 더하는 속력 (m/s)
    float posJitter;            // 태어나는 자리의 흩어짐 (m)
    float lifeMin, lifeMax;     // 수명 (s)
    float size0, size1;         // 크기 (처음 → 끝, m)
    float sizeJitter;           // 크기 흩어짐 (0..1)
    float c0[4], c1[4];         // 색 (처음 → 끝)
    float grav, drag, stretch, bounce, spin;
    int blend, shape;
    bool flat;                  // true 면 방향을 땅에 눕혀(z 성분 0) 퍼뜨린다 (땅을 따라 퍼지는 먼지 고리)
};

class Particles {
public:
    enum Kind {
        kHitSpark = 0,   // 칼에 맞음: 주황 불꽃이 맞은 방향으로 튀고 + 붉은 점
        kBlockSpark,     // 방패로 막음: 흰·노란 불꽃이 크게 튐
        kDust,           // 발밑 먼지 (대시 출발, 미끄러짐): dir 반대쪽으로
        kLandDust,       // 착지: 발밑에서 둥글게 퍼지는 먼지
        kSmoke,          // 연기 덩어리 (은신, 그림자 도약 출발·도착)
        kShock,          // 밀쳐내기: 앞쪽 부채꼴로 쓸려 나가는 먼지 + 고리
        kTrapSnap,       // 덫이 물었다: 쇳조각 불꽃 + 먼지
        kTrail,          // 날아가는 것의 꼬리 (한 틱에 몇 개씩)
        kMarkTrail,      // 표식 화살 꼬리 (붉게 빛남)
        kImpact,         // 투사체가 벽·땅에 박힘
        kMarkGlow,       // 표식이 붙은 사람 머리 위 (붉은 반짝임, 계속)
        kKinds
    };
    Particles();
    // 정해진 모양 하나를 (x, y, z) 에서 dir 쪽으로 뿌린다. floorZ: 그 자리 땅 높이 (먼지가 땅에서 멈추게)
    void Burst(const ParticleDesc& d, float x, float y, float z, float dx, float dy, float dz, float floorZ);
    // 이름 붙은 효과. dir 은 효과 종류마다 뜻이 다르다 (불꽃: 튀는 쪽, 먼지: 가는 쪽, 꼬리: 날아가는 쪽)
    void Emit(int kind, float x, float y, float z, float dx, float dy, float dz, float floorZ);
    void Step(float dt);
    void Clear() { list_.clear(); }
    int Count() const { return static_cast<int>(list_.size()); }
    const Particle& At(int i) const { return list_[static_cast<size_t>(i)]; }
    void SetMax(int n) { max_ = n; }   // 이만큼 차 있으면 새로 뿌리는 것은 버린다 (기본 4000)
    // 지금 크기와 색 (그리는 쪽이 쓴다)
    static float SizeOf(const Particle& p);
    static void ColorOf(const Particle& p, float out[4]);
    static const ParticleDesc& Preset(int kind, int part);   // part: 한 효과가 여러 겹이면 0, 1 (없으면 count 0)

private:
    float rand01();
    Array<Particle> list_;
    unsigned int seed_;
    int max_;
};

}  // namespace sim
}  // namespace simul

#endif
