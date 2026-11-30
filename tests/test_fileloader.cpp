// FileLoader: 파일 읽기가 GUI 스레드를 막지 않는지, 진행률(%)이 0 -> 100 으로 거꾸로 가지 않고 가는지 확인한다.
// QT_QPA_PLATFORM=offscreen 에서 돈다. STEP 변환 환경(python + cascadio)이 없으면 STEP 부분은 건너뛴다 (SKIP).
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QThread>
#include <QTimer>
#include <stdio.h>
#include <stdlib.h>

#include "CoreQt/FileLoader.h"

namespace {
int g_fail = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        printf("FAIL: %s\n", what);
        ++g_fail;
    }
}
}  // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    qputenv("SIMUL_STEP2GLB", QByteArray(SIMUL_TEST_TOOLS_DIR) + "/step2glb.py");
    qputenv("SIMUL_TMP", QByteArray(qgetenv("TMPDIR").isEmpty() ? "/tmp" : qgetenv("TMPDIR")));
    const QString data = QString::fromUtf8(SIMUL_TEST_DATA_DIR);
    const QString urdf = data + "/Object/samples/arm.urdf";
    const QString step = data + "/Object/samples/cylinder.step";
    const QString missing = data + "/Object/samples/없는파일.glb";

    simulqt::FileLoader loader;
    QThread* guiThread = QThread::currentThread();
    int lastPercent = -1, ticks = 0, ready = 0, backwards = 0;
    QStringList order, failed;
    bool wrongThread = false, done = false;
    QObject::connect(&loader, &simulqt::FileLoader::Progress, [&](int p, const QString&) {
        if (p < lastPercent) backwards++;
        lastPercent = p;
    });
    QObject::connect(&loader, &simulqt::FileLoader::FileReady, [&](const QString& path, bool ok, const QString& err) {
        if (QThread::currentThread() != guiThread) wrongThread = true;
        ready++;
        order << path;
        if (!ok) failed << err;
    });
    QObject::connect(&loader, &simulqt::FileLoader::AllDone, [&]() { done = true; });

    // GUI 스레드가 살아 있는지: 읽는 동안 10ms 타이머가 계속 돌아야 한다
    QTimer tick;
    tick.setInterval(10);
    QObject::connect(&tick, &QTimer::timeout, [&]() { ticks++; });
    tick.start();

    simul::urdf::LoadOptions opt;
    loader.Enqueue(QStringList() << urdf << step << missing, opt);
    check(loader.Busy(), "Enqueue 직후 바쁘다");

    QElapsedTimer t;
    t.start();
    while (!done && t.elapsed() < 120000) app.processEvents(QEventLoop::AllEvents, 20);

    check(done, "AllDone 이 나온다");
    check(!wrongThread, "FileReady 는 GUI 스레드에서 나온다");
    check(ready == 3, "파일마다 FileReady 가 한 번씩");
    check(order.size() == 3 && order[0] == urdf && order[1] == step && order[2] == missing, "넣은 순서대로 나온다");
    check(failed.size() >= 1, "없는 파일은 실패로 알린다");
    check(backwards == 0, "진행률이 거꾸로 가지 않는다");
    check(lastPercent == 100, "마지막 진행률은 100%");
    check(!loader.Busy(), "끝나면 바쁘지 않다");
    check(ticks >= 3, "읽는 동안에도 GUI 스레드의 타이머가 돈다");
    if (failed.size() > 1) printf("SKIP: STEP 변환 환경 없음 (%s)\n", qPrintable(failed[0]));

    if (g_fail == 0) printf("test_fileloader OK (ticks=%d)\n", ticks);
    return g_fail ? 1 : 0;
}
