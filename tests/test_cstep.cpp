// STEP 로더 테스트. 외부 변환기(tools/step2glb.py, python + cascadio)가 있어야 읽기까지 확인한다.
// 환경에 python/cascadio 가 없으면 변환이 필요한 검사는 건너뛰고 오류 경로만 확인한다 (SKIP).
#include <stdio.h>
#include <stdlib.h>

#include "CBase/Math.h"
#include "CMesh/MeshLoader.h"
#include "TestUtil.h"

using namespace simul;

namespace {

int g_fail = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        printf("FAIL: %s\n", what);
        ++g_fail;
    }
}

void SetEnv(const char* k, const char* v) {
#ifdef _WIN32
    _putenv_s(k, v);
#else
    setenv(k, v, 1);
#endif
}

bool nearly(double a, double b, double eps) { return simul::Abs(a - b) <= eps; }

}  // namespace

int main() {
    const simul::String step = simul::String(SIMUL_TEST_DATA_DIR) + "/Object/samples/cylinder.step";
    const simul::String script = simul::String(SIMUL_TEST_TOOLS_DIR) + "/step2glb.py";
    SetEnv("SIMUL_STEP2GLB", script.c_str());
    SetEnv("SIMUL_TMP", tu::Tmp("simul_step_test").c_str());
    tu::MkDir(tu::Tmp("simul_step_test"));

    // 오류 경로: 없는 파일
    {
        Scene sc;
        simul::String err;
        check(!LoadMesh("no_such_file.step", &sc, &err), "없는 STEP 은 실패");
        check(!err.empty(), "없는 STEP 은 오류 메시지가 있다");
    }
    // 오류 경로: 변환 도구를 못 찾음
    {
        SetEnv("SIMUL_STEP2GLB", "no_such_script.py");
        Scene sc;
        simul::String err;
        check(!LoadMesh(step, &sc, &err), "변환 도구가 없으면 실패");
        check(err.find("step2glb") != simul::String::npos, "도구가 없다는 안내가 있다");
        SetEnv("SIMUL_STEP2GLB", script.c_str());
    }
    // 오류 경로: 확장자 대소문자 (.STP 도 STEP 으로 취급되어 '지원하지 않는 형식' 이 아니어야 한다)
    {
        Scene sc;
        simul::String err;
        check(!LoadMesh("x.STP", &sc, &err), "없는 .STP 는 실패");
        check(err.find("지원하지 않는") == simul::String::npos, ".STP 는 지원 형식");
    }

    // 정상 경로: 변환이 가능한 환경에서만
    {
        Scene sc;
        simul::String err;
        if (!LoadMesh(step, &sc, &err)) {
            if (err.find("cascadio") != simul::String::npos || err.find("python") != simul::String::npos) {
                printf("SKIP: 변환 환경 없음 (%s)\n", err.c_str());
                return g_fail ? 1 : 0;
            }
            printf("FAIL: STEP 읽기: %s\n", err.c_str());
            return 1;
        }
        check(sc.IsValid(), "장면이 유효하다");
        check(sc.TriangleCount() > 0, "삼각형이 있다");
        dhVector mn, mx;
        check(sc.ComputeBounds(&mn, &mx), "경계 상자");
        // 반지름 30 mm, 높이 100 mm 원기둥 -> 미터 단위로 0.06 x 0.06 x 0.1 (축은 로더가 정한 대로 한 축이 0.1)
        double ext[3] = {mx.x - mn.x, mx.y - mn.y, mx.z - mn.z};
        int tall = 0, wide = 0;
        for (int i = 0; i < 3; i++) {
            if (nearly(ext[i], 0.1, 1e-3)) tall++;
            else if (nearly(ext[i], 0.06, 1e-3)) wide++;
        }
        check(tall == 1 && wide == 2, "크기가 미터 단위 0.06 x 0.06 x 0.1");

        // 두 번째 읽기(변환 결과 재사용)도 같은 결과
        Scene sc2;
        check(LoadMesh(step, &sc2, &err), "다시 읽기");
        check(sc2.TriangleCount() == sc.TriangleCount(), "다시 읽어도 삼각형 수가 같다");
    }

    if (g_fail == 0) printf("test_cstep OK\n");
    return g_fail ? 1 : 0;
}
