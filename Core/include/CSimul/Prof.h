#pragma once
// 아주 가벼운 구간 시간 재기 (프레임이 어디서 느려지는지 보려고).
//   SIMUL_PROF("그림자");   // 이 줄부터 블록 끝까지 걸린 시간을 "그림자" 칸에 더한다
// 환경 변수 SIMUL_PROFILE=1 일 때만 잰다 (꺼져 있으면 bool 하나 읽고 끝난다).
// simul::prof::Report() 를 주기적으로 부르면 2 초마다 칸별 평균(ms)과 초당 횟수를 stderr 에 쓴다.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace simul {
namespace prof {

struct Slot {
    const char* name;
    double sumMs;
    long count;
};

inline bool Enabled() {
    static const bool on = [] { const char* v = getenv("SIMUL_PROFILE"); return v && *v && strcmp(v, "0") != 0; }();
    return on;
}

inline int& SlotCount() {
    static int count = 0;
    return count;
}

inline Slot* Table() {
    static Slot s[64];
    return s;
}

inline Slot* Find(const char* name) {
    Slot* t = Table();
    int& n = SlotCount();
    for (int i = 0; i < n; i++)
        if (t[i].name == name || strcmp(t[i].name, name) == 0) return &t[i];
    if (n >= 64) return nullptr;
    t[n].name = name;
    t[n].sumMs = 0;
    t[n].count = 0;
    return &t[n++];
}

double NowMs();   // 단조 증가 시계 (ms). Prof.cpp

inline void Add(const char* name, double ms) {
    if (Slot* s = Find(name)) {
        s->sumMs += ms;
        s->count++;
    }
}

class Scope {
public:
    explicit Scope(const char* name) : name_(name), t0_(Enabled() ? NowMs() : -1.0) {}
    ~Scope() {
        if (t0_ >= 0.0) Add(name_, NowMs() - t0_);
    }

private:
    const char* name_;
    double t0_;
};

// 2 초마다 표를 쓴다: 칸 이름, 한 번 평균 ms, 초당 횟수, 초당 쓴 ms (= 한 프레임 16.7 ms 중 얼마나 먹는지 가늠)
inline void Report() {
    if (!Enabled()) return;
    static double last = NowMs();
    const double now = NowMs(), el = now - last;
    if (el < 2000.0) return;
    last = now;
    Slot* t = Table();
    const int n = SlotCount();
    fprintf(stderr, "---- profile (%.1f s) ----\n", el / 1000.0);
    for (int i = 0; i < n; i++) {
        if (t[i].count == 0) continue;
        fprintf(stderr, "  %-28s %8.3f ms x %6.1f/s = %7.1f ms/s\n", t[i].name, t[i].sumMs / t[i].count, t[i].count * 1000.0 / el, t[i].sumMs * 1000.0 / el);
        t[i].sumMs = 0;
        t[i].count = 0;
    }
    fflush(stderr);
}

}  // namespace prof
}  // namespace simul

#define SIMUL_PROF_CAT2(a, b) a##b
#define SIMUL_PROF_CAT(a, b) SIMUL_PROF_CAT2(a, b)
#define SIMUL_PROF(name) ::simul::prof::Scope SIMUL_PROF_CAT(simulProf_, __LINE__)(name)
