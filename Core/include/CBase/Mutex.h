#ifndef CORE_CBASE_MUTEX_H
#define CORE_CBASE_MUTEX_H

// 표준 라이브러리의 뮤텍스 대체. POSIX 는 pthread, Windows 는 CRITICAL_SECTION 을 쓴다 (재귀 잠금 가능).
// 파일을 읽는 스레드와 화면 스레드가 같은 메시 캐시를 쓰므로 그 보호에 쓴다.
namespace simul {

class Mutex {
public:
    Mutex();
    ~Mutex();
    void Lock();
    void Unlock();

private:
    Mutex(const Mutex&);             // 복사 금지
    Mutex& operator=(const Mutex&);
    void* impl_;
};

class MutexLock {   // 범위를 벗어나면 풀린다
public:
    explicit MutexLock(Mutex& m) : m_(m) { m_.Lock(); }
    ~MutexLock() { m_.Unlock(); }

private:
    MutexLock(const MutexLock&);
    MutexLock& operator=(const MutexLock&);
    Mutex& m_;
};

}  // namespace simul

#endif  // CORE_CBASE_MUTEX_H
