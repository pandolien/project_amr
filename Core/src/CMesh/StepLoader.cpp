// STEP(.step .stp) 읽기. STEP 은 곡면(B-rep) 형식이라 OpenCASCADE 같은 CAD 커널이 있어야 읽을 수 있는데,
// Core 는 표준 라이브러리 금지(no_std)라 커널을 링크하지 않는다. 대신 tools/step2glb.py 를 외부 프로세스로 불러
// GLB 로 바꾼 뒤 LoadGlb 로 읽는다. 변환 결과는 임시 폴더에 두었다가 같은 파일(크기와 수정 시각이 같음)이면 다시 쓴다.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>

#include "CBase/File.h"
#include "CMesh/MeshLoader.h"
#include "FileUtil.h"

namespace simul {
namespace {

#ifdef _WIN32
const char kPythonDefault[] = "python";
#else
const char kPythonDefault[] = "python3";
#endif

bool FileExists(const simul::String& path) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) return false;
    fclose(f);
    return true;
}

bool FileStamp(const simul::String& path, long long* size, long long* mtime) {
#ifdef _WIN32
    struct _stat64 st;
    if (_stat64(path.c_str(), &st) != 0) return false;
#else
    struct stat st;
    if (stat(path.c_str(), &st) != 0) return false;
#endif
    *size = static_cast<long long>(st.st_size);
    *mtime = static_cast<long long>(st.st_mtime);
    return true;
}

// FNV-1a 64비트. 변환 결과 파일 이름에만 쓴다.
uint64_t Fnv(uint64_t h, const void* data, size_t n) {
    const unsigned char* p = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < n; i++) {
        h ^= p[i];
        h *= 1099511628211ULL;
    }
    return h;
}

simul::String TempDir() {
    const char* names[] = {"SIMUL_TMP", "TMPDIR", "TEMP", "TMP"};
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        const char* v = getenv(names[i]);
        if (v && v[0]) return simul::String(v);
    }
#ifdef _WIN32
    return simul::String(".");
#else
    return simul::String("/tmp");
#endif
}

// 명령줄에 넣어도 안전한 인자인지. 따옴표로 감싸는 것만으로는 막을 수 없는 문자를 거부한다.
bool SafeArg(const simul::String& s) {
    if (s.empty()) return false;
    for (size_t i = 0; i < s.size(); i++) {
        const char c = s[i];
        if (c == '\n' || c == '\r') return false;
#ifdef _WIN32
        if (c == '"' || c == '%') return false;
#endif
    }
    return true;
}

simul::String Quote(const simul::String& s) {
    simul::String q;
#ifdef _WIN32
    q += '"';
    q += s;
    q += '"';
#else
    q += '\'';
    for (size_t i = 0; i < s.size(); i++) {
        if (s[i] == '\'') q += "'\\''";
        else q += s[i];
    }
    q += '\'';
#endif
    return q;
}

// 변환 스크립트를 찾는다: 환경변수 SIMUL_STEP2GLB, 없으면 현재 폴더 기준 tools/step2glb.py (위로 두 단계까지)
bool FindScript(simul::String* script) {
    const char* env = getenv("SIMUL_STEP2GLB");
    if (env && env[0]) {
        *script = env;
        return FileExists(*script);
    }
    const char* cands[] = {"tools/step2glb.py", "../tools/step2glb.py", "../../tools/step2glb.py"};
    for (size_t i = 0; i < sizeof(cands) / sizeof(cands[0]); i++) {
        if (FileExists(cands[i])) {
            *script = cands[i];
            return true;
        }
    }
    return false;
}

}  // namespace

bool ConvertStepToGlb(const simul::String& path, simul::String* glbPath, simul::String* error) {
    long long size = 0, mtime = 0;
    if (!FileStamp(path, &size, &mtime)) {
        detail::SetError(error, "파일을 열 수 없습니다: " + path);
        return false;
    }
    simul::String script;
    if (!FindScript(&script)) {
        detail::SetError(error, "STEP 변환 도구(tools/step2glb.py)를 찾을 수 없습니다. 저장소 폴더에서 실행하거나 환경변수 SIMUL_STEP2GLB 에 경로를 지정하세요");
        return false;
    }

    uint64_t h = 1469598103934665603ULL;
    h = Fnv(h, path.c_str(), path.size());
    h = Fnv(h, &size, sizeof(size));
    h = Fnv(h, &mtime, sizeof(mtime));
    char hex[17];
    snprintf(hex, sizeof(hex), "%016llx", static_cast<unsigned long long>(h));
    const simul::String base = detail::JoinPath(TempDir(), simul::String("simul_step_") + hex);
    const simul::String glb = base + ".glb";

    if (!FileExists(glb)) {
        const simul::String tmp = base + ".tmp.glb";
        const simul::String log = base + ".log";
        const char* pyEnv = getenv("SIMUL_PYTHON");
        const simul::String python = (pyEnv && pyEnv[0]) ? simul::String(pyEnv) : simul::String(kPythonDefault);
        if (!SafeArg(path) || !SafeArg(script) || !SafeArg(tmp) || !SafeArg(log) || !SafeArg(python)) {
            detail::SetError(error, "경로에 사용할 수 없는 문자가 있습니다: " + path);
            return false;
        }
        simul::String cmd = Quote(python) + " " + Quote(script) + " " + Quote(path) + " " + Quote(tmp) + " 2> " + Quote(log);
#ifdef _WIN32
        cmd = "\"" + cmd + "\"";   // cmd /c 는 바깥 따옴표 한 쌍을 벗긴다
#endif
        simul::RemoveFile(tmp);
        const int rc = system(cmd.c_str());
        if (rc != 0 || !FileExists(tmp)) {
            simul::String why;
            simul::Array<char> text;
            if (detail::ReadFileBytes(log, &text, NULL) && !text.empty()) why = simul::String(text.begin(), text.end());
            while (!why.empty() && (why.back() == '\n' || why.back() == '\r')) why.resize(why.size() - 1);
            if (why.empty()) why = "python 을 실행하지 못했습니다 (SIMUL_PYTHON 으로 python 경로를 지정할 수 있습니다)";
            simul::RemoveFile(tmp);
            simul::RemoveFile(log);
            detail::SetError(error, "STEP 변환 실패: " + path + "\n" + why);
            return false;
        }
        simul::RemoveFile(log);
        if (rename(tmp.c_str(), glb.c_str()) != 0) {
            simul::RemoveFile(tmp);
            detail::SetError(error, "변환 결과를 저장하지 못했습니다: " + glb);
            return false;
        }
    }
    if (glbPath) *glbPath = glb;
    return true;
}

bool LoadStep(const simul::String& path, Scene* out, simul::String* error) {
    if (out) out->Clear();
    simul::String glb;
    if (!ConvertStepToGlb(path, &glb, error)) return false;
    if (!LoadGlb(glb, out, error)) {
        simul::RemoveFile(glb);   // 깨진 결과를 남겨 두면 계속 같은 오류가 난다
        return false;
    }
    return true;
}

}  // namespace simul
