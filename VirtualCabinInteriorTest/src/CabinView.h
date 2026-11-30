// CabinView.h - 3D 뷰 위젯 (QVTKOpenGLNativeWidget): 마우스 조작 · 프레임 루프 · 화면 위 라벨
#pragma once
#include <QVTKOpenGLNativeWidget.h>

#include <QElapsedTimer>
#include <QPoint>
#include <QTimer>
#include <vector>

class QLabel;
class CabinScene;

class CabinView : public QVTKOpenGLNativeWidget
{
    Q_OBJECT
public:
    explicit CabinView(CabinScene* scene, QWidget* parent = nullptr);
    void showToast(const QString& msg);
    void setLoading(const QString& msg);   // 빈 문자열이면 숨김
    void setHint(const QString& msg);
    void start();

protected:
    void mousePressEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    void resizeEvent(QResizeEvent* e) override;

private:
    void frame();
    void updateOverlays();
    CabinScene* scene;
    QTimer timer, toastTimer;
    QElapsedTimer clock;
    qint64 last = 0;
    bool dragging = false;
    Qt::MouseButton btn = Qt::NoButton;
    QPoint lastPos;
    QLabel* hint = nullptr;
    QLabel* pipL = nullptr;
    QLabel* toast = nullptr;
    QWidget* loading = nullptr;
    QLabel* loadingTxt = nullptr;
    std::vector<QLabel*> dimLabels;
};
