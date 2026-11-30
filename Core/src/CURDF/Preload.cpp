#include "CURDF/Preload.h"

#include "CMesh/MeshLoader.h"

namespace simul {
namespace urdf {
namespace {

void Report(LoadProgressFn fn, void* user, double f, const char* stage) {
    if (fn) fn(user, f, stage);
}

simul::String LowerExt(const simul::String& path) {
    const size_t slash = path.find_last_of("/\\");
    const size_t dot = path.find_last_of('.');
    if (dot == simul::String::npos || (slash != simul::String::npos && dot < slash)) return simul::String();
    simul::String ext = path.substr(dot + 1);
    for (size_t i = 0; i < ext.size(); i++)
        if (ext[i] >= 'A' && ext[i] <= 'Z') ext[i] = static_cast<char>(ext[i] - 'A' + 'a');
    return ext;
}

}  // namespace

bool PreloadModel(const simul::String& path, const LoadOptions& opt, LoadProgressFn progress, void* user, simul::String* error) {
    const simul::String ext = LowerExt(path);
    Report(progress, user, 0.0, "시작");
    if (ext == "urdf") {
        Robot robot;
        Report(progress, user, 0.05, "URDF 읽는 중");
        if (!LoadUrdf(path, &robot, error)) return false;
        Report(progress, user, 0.3, "메시 읽는 중");
        RobotMeshes meshes;
        LoadRobotMeshes(robot, opt, &meshes);   // 읽은 파일이 캐시에 남는다. 일부 실패는 화면 스레드의 본 읽기에서 경고로 나온다
    } else if (ext == "step" || ext == "stp") {
        Report(progress, user, 0.05, "STEP 변환 중 (CAD 파일은 오래 걸릴 수 있습니다)");
        simul::String glb;
        if (!ConvertStepToGlb(path, &glb, error)) return false;
        Report(progress, user, 0.6, "변환 결과 읽는 중");
        if (!LoadMeshCached(path, NULL, error)) return false;
    } else {
        Report(progress, user, 0.05, "파일 읽는 중");
        if (!LoadMeshCached(path, NULL, error)) return false;
    }
    Report(progress, user, 1.0, "읽기 완료");
    return true;
}

}  // namespace urdf
}  // namespace simul
