#ifndef CORESQT_FILELOADER_H
#define CORESQT_FILELOADER_H

#include <QObject>
#include <QString>
#include <QStringList>
#include <QList>
#include <QThreadPool>

#include "CURDF/Urdf.h"

namespace simulqt {

class LoadJob;

// 파일 읽기를 화면(GUI) 스레드와 나눈다.
//   - 느린 부분(파일 읽기, STEP 변환, 파싱)은 읽기 전용 스레드 하나에서 순서대로 하고, 결과는 메시 캐시에 남는다.
//   - 읽기가 끝난 파일마다 GUI 스레드에서 FileReady 가 나온다. 받는 쪽이 그 안에서 장면에 올리면(AddFile) 캐시를 쓰므로 빠르다.
//     (OpenGL 자원은 GUI 스레드에서만 만들어야 해서, 장면에 올리는 일은 GUI 스레드에 남는다.)
//   - Progress 는 전체 진행률(%)이다: 파일 개수와 파일 안의 단계(변환 -> 읽기 -> 장면에 올리기)를 합쳐 계산한다.
//     외부 프로세스(STEP 변환)는 도중의 진행률을 알 수 없어 단계 경계에서 갱신된다. 값은 거꾸로 가지 않는다.
// 모든 시그널은 이 객체가 속한 스레드(보통 GUI 스레드)에서 나온다.
class FileLoader : public QObject {
    Q_OBJECT
public:
    explicit FileLoader(QObject* parent = nullptr);
    ~FileLoader() override;   // 진행 중인 읽기가 끝날 때까지 기다린다

    // 읽을 파일을 줄에 넣는다. 읽는 중에 더 넣어도 된다 (전체 진행률의 분모가 늘어난다). opt 는 이때의 값을 복사해 쓴다.
    void Enqueue(const QStringList& paths, const simul::urdf::LoadOptions& opt);
    bool Busy() const { return total_ > done_; }
    int Percent() const { return percent_; }

signals:
    void Progress(int percent, const QString& text);   // 전체 진행률 0~100 과 "(2/3) model.step - STEP 변환 중" 같은 설명
    void FileReady(const QString& path, bool ok, const QString& error);   // 한 파일을 읽었다. 이 시그널의 처리가 끝나야 그 파일이 끝난 것으로 센다
    void AllDone();                                    // 줄이 비었다

private:
    friend class LoadJob;
    struct Done {
        QString path;
        bool ok;
        QString error;
    };
    void onStage(const QString& path, double fraction, const QString& stage);
    void onFinished(const QString& path, bool ok, const QString& error);
    void emitProgress(const QString& stage);
    void drain();
    void apply(const Done& d);

    QThreadPool pool_;   // 스레드 하나: 파일을 순서대로 읽는다
    int total_;          // 이번 묶음에서 줄에 넣은 파일 수
    int done_;           // 끝난 파일 수 (장면에 올리기까지)
    double cur_;         // 지금 파일의 진행 (0~1)
    int percent_;
    QString curName_;
    QList<Done> pending_;   // 읽기를 마쳤지만 아직 장면에 올리지 않은 파일 (순서대로 하나씩 올린다)
    bool applying_;
};

}  // namespace simulqt

#endif  // CORESQT_FILELOADER_H
