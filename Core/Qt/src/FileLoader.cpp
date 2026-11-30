#include "CoreQt/FileLoader.h"

#include <QCoreApplication>
#include <QEventLoop>
#include <QFileInfo>
#include <QPointer>
#include <QRunnable>
#include <QTimer>

#include "CoreQt/QtString.h"
#include "CURDF/Preload.h"

namespace simulqt {
namespace {

// 읽기 단계는 파일 하나 진행의 85% 까지로 보고, 나머지 15% 는 장면에 올리는 단계(받는 쪽의 처리)로 둔다.
const double kReadShare = 0.85;

struct StageCtx {
    QPointer<FileLoader> loader;
    QString path;
};

}  // namespace

// 읽기 스레드에서 도는 일. 화면 자원은 건드리지 않는다.
class LoadJob : public QRunnable {
public:
    LoadJob(FileLoader* l, const QString& path, const simul::urdf::LoadOptions& opt) : loader_(l), path_(path), opt_(opt) { setAutoDelete(true); }

    static void Stage(void* user, double fraction, const char* stage) {
        StageCtx* c = static_cast<StageCtx*>(user);
        const QString s = QString::fromUtf8(stage ? stage : "");
        FileLoader* l = c->loader.data();
        if (!l) return;
        const QString path = c->path;
        QMetaObject::invokeMethod(l, [l, path, fraction, s]() { l->onStage(path, fraction, s); }, Qt::QueuedConnection);
    }

    void run() override {
        StageCtx ctx;
        ctx.loader = loader_;
        ctx.path = path_;
        simul::String err;
        const bool ok = simul::urdf::PreloadModel(simulqt::FromQLocal8Bit(path_), opt_, &LoadJob::Stage, &ctx, &err);
        FileLoader* l = loader_.data();
        if (!l) return;
        const QString path = path_;
        const QString msg = ok ? QString() : simulqt::ToQ(err);
        QMetaObject::invokeMethod(l, [l, path, ok, msg]() { l->onFinished(path, ok, msg); }, Qt::QueuedConnection);
    }

private:
    QPointer<FileLoader> loader_;
    QString path_;
    simul::urdf::LoadOptions opt_;
};

FileLoader::FileLoader(QObject* parent) : QObject(parent), total_(0), done_(0), cur_(0.0), percent_(0), applying_(false) {
    pool_.setMaxThreadCount(1);
}

FileLoader::~FileLoader() { pool_.waitForDone(); }

void FileLoader::Enqueue(const QStringList& paths, const simul::urdf::LoadOptions& opt) {
    if (paths.isEmpty()) return;
    if (total_ == done_) {   // 새 묶음
        total_ = 0;
        done_ = 0;
        cur_ = 0.0;
        percent_ = 0;
    }
    total_ += paths.size();
    if (curName_.isEmpty()) curName_ = QFileInfo(paths[0]).fileName();
    emitProgress(QString::fromUtf8("대기 중"));
    for (int i = 0; i < paths.size(); i++) pool_.start(new LoadJob(this, paths[i], opt));
}

void FileLoader::emitProgress(const QString& stage) {
    const double overall = total_ > 0 ? (static_cast<double>(done_) + cur_) / static_cast<double>(total_) : 0.0;
    int p = static_cast<int>(overall * 100.0 + 0.5);
    if (p > 100) p = 100;
    if (p < percent_ && Busy()) p = percent_;   // 거꾸로 가지 않는다 (새 묶음은 Enqueue 에서 0 으로 되돌린다)
    percent_ = p;
    const int shown = done_ + 1 > total_ ? total_ : done_ + 1;
    emit Progress(p, QString::fromUtf8("(%1/%2) %3 - %4").arg(shown).arg(total_).arg(curName_, stage));
}

void FileLoader::onStage(const QString& path, double fraction, const QString& stage) {
    curName_ = QFileInfo(path).fileName();
    const double f = fraction * kReadShare;
    if (f > cur_) cur_ = f;
    emitProgress(stage);
}

void FileLoader::onFinished(const QString& path, bool ok, const QString& error) {
    Done d;
    d.path = path;
    d.ok = ok;
    d.error = error;
    pending_.push_back(d);
    drain();
}

// 읽기를 마친 파일을 한 번에 하나씩 장면에 올린다. 올리는 동안 GUI 스레드가 잠시 바쁘므로, 먼저 메시지를 갱신하고
// 이벤트 루프가 한 바퀴 돌아 화면에 그린 뒤에 올린다 (processEvents 로 억지로 돌리면 다음 파일의 알림이 끼어든다).
void FileLoader::drain() {
    if (applying_ || pending_.isEmpty()) return;
    applying_ = true;
    const Done d = pending_.takeFirst();
    curName_ = QFileInfo(d.path).fileName();
    cur_ = kReadShare;
    emitProgress(d.ok ? QString::fromUtf8("장면에 올리는 중") : QString::fromUtf8("읽기 실패"));
    QPointer<FileLoader> self(this);
    QTimer::singleShot(15, this, [self, d]() {
        if (self) self->apply(d);
    });
}

void FileLoader::apply(const Done& d) {
    emit FileReady(d.path, d.ok, d.error);   // 받는 쪽이 여기서 장면에 올린다
    done_++;
    cur_ = 0.0;
    applying_ = false;
    if (done_ >= total_) {
        percent_ = 100;
        emit Progress(100, QString::fromUtf8("완료 (%1개)").arg(total_));
        emit AllDone();
        curName_.clear();
        return;
    }
    emitProgress(QString::fromUtf8("대기 중"));
    drain();
}

}  // namespace simulqt
