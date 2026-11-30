#ifndef CORE_CURDF_PRELOAD_H
#define CORE_CURDF_PRELOAD_H

#include "CBase/String.h"
#include "CURDF/Urdf.h"

// 파일 미리 읽기: 화면(GUI) 스레드가 아닌 다른 스레드에서 느린 부분(파일 읽기, STEP 변환, 파싱)을 끝내 둔다.
// 결과는 메시 캐시(LoadMeshCached)에 남으므로, 뒤이어 화면 스레드가 같은 파일을 올릴 때는 다시 읽지 않는다.
// OpenGL 등 화면 자원은 건드리지 않으므로 어느 스레드에서 불러도 된다 (캐시는 잠금으로 보호된다).
namespace simul {

// 진행률 알림. fraction 은 0 ~ 1 (이 파일 하나의 미리 읽기), stage 는 사람이 읽는 단계 이름 (UTF-8).
// 호출한 스레드에서 호출된다. 외부 프로세스(STEP 변환)는 도중 진행률을 알 수 없어서 단계 경계에서만 알린다.
typedef void (*LoadProgressFn)(void* user, double fraction, const char* stage);

namespace urdf {

// 확장자로 판별: .urdf 는 URDF 를 읽고 메시를 모두 읽어 둔다, 그 밖에는 메시 파일(.step 포함)을 읽어 둔다.
bool PreloadModel(const simul::String& path, const LoadOptions& opt, LoadProgressFn progress, void* user, simul::String* error);

}  // namespace urdf
}  // namespace simul

#endif  // CORE_CURDF_PRELOAD_H
