// main.cpp - 인체공학 데이터 기반 차량 인테리어 구조 가상 시뮬레이션 검증 프로그램 (C++ · Qt6 Widgets · VTK)
#include "MainWindow.h"

#include <QApplication>
#include <QFile>
#include <QFont>
#include <QScreen>
#include <QSurfaceFormat>
#include <QTimer>
#include <QVTKOpenGLNativeWidget.h>

int main(int argc, char* argv[])
{
    QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());
    QApplication app(argc, argv);
    QFont f;
    f.setFamilies({ "Segoe UI", "Malgun Gothic", "Noto Sans CJK KR", "Apple SD Gothic Neo" });
    f.setPixelSize(14);
    app.setFont(f);
    QFile qss(":/res/style.qss");
    if (qss.open(QIODevice::ReadOnly)) app.setStyleSheet(QString::fromUtf8(qss.readAll()));

    const QStringList args = app.arguments();
    MainWindow w(args);
    const int si = args.indexOf("--size");
    if (si >= 0 && si + 1 < args.size())
    {
        const auto wh = args[si + 1].split('x');
        w.resize(wh[0].toInt(), wh[1].toInt());
        w.show();
    }
    else w.showMaximized();
    QTimer::singleShot(50, &w, [&w]() { w.boot(); });

    // 화면 캡처 모드: --shot 파일.png [--wait ms]
    const int shot = args.indexOf("--shot");
    if (shot >= 0 && shot + 1 < args.size())
    {
        const int wi = args.indexOf("--wait");
        const int ms = wi >= 0 ? args[wi + 1].toInt() : 6000;
        const QString path = args[shot + 1];
        QTimer::singleShot(ms, &w, [&w, path]() {
            w.grab().save(path);
            QApplication::quit();
        });
    }
    return app.exec();
}
