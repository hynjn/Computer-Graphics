#include "CabinView.h"
#include "CabinScene.h"

#include <QLabel>
#include <QMouseEvent>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkInteractorStyleUser.h>
#include <vtkRenderWindowInteractor.h>

namespace
{
const char* COLS[] = { "#3fb950", "#d29922", "#f85149" };
QString colOf(const std::string& st) { return st == "ok" ? COLS[0] : st == "wa" ? COLS[1] : COLS[2]; }
}

CabinView::CabinView(CabinScene* s, QWidget* parent) : QVTKOpenGLNativeWidget(parent), scene(s)
{
    vtkNew<vtkGenericOpenGLRenderWindow> rw;
    setRenderWindow(rw);
    // VTK 기본 카메라 조작은 끄고, 원본과 같은 궤도 카메라를 직접 구현
    vtkNew<vtkInteractorStyleUser> style;
    rw->GetInteractor()->SetInteractorStyle(style);
    setMouseTracking(false);

    hint = new QLabel(this);
    hint->setObjectName("hint");
    hint->move(14, 12);
    hint->setAttribute(Qt::WA_TransparentForMouseEvents);
    setHint("드래그 회전 · 우클릭 드래그 이동 · 휠 확대/축소");

    pipL = new QLabel(this);
    pipL->setObjectName("pipL");
    pipL->setAttribute(Qt::WA_TransparentForMouseEvents);

    toast = new QLabel(this);
    toast->setObjectName("toast");
    toast->setAttribute(Qt::WA_TransparentForMouseEvents);
    toast->hide();
    toastTimer.setSingleShot(true);
    connect(&toastTimer, &QTimer::timeout, toast, &QWidget::hide);

    loading = new QWidget(this);
    loading->setObjectName("loading");
    auto* lv = new QVBoxLayout(loading);
    lv->setAlignment(Qt::AlignCenter);
    auto* lt = new QLabel("<b style='font-size:18px'>3D 데이터 불러오는 중</b>", loading);
    lt->setAlignment(Qt::AlignCenter);
    loadingTxt = new QLabel("차량 모델", loading);
    loadingTxt->setObjectName("muted");
    loadingTxt->setAlignment(Qt::AlignCenter);
    lv->addWidget(lt);
    lv->addWidget(loadingTxt);

    connect(&timer, &QTimer::timeout, this, &CabinView::frame);
}

void CabinView::start()
{
    clock.start();
    last = clock.elapsed();
    timer.start(16);
}

void CabinView::setHint(const QString& m) { hint->setText(m); hint->adjustSize(); }

void CabinView::setLoading(const QString& m)
{
    if (m.isEmpty()) { loading->hide(); return; }
    loadingTxt->setText(m);
    loading->setGeometry(rect());
    loading->show();
    loading->raise();
}

void CabinView::showToast(const QString& m)
{
    toast->setText(m);
    toast->adjustSize();
    toast->move((width() - toast->width()) / 2, 18);
    toast->show();
    toast->raise();
    toastTimer.start(2600);
}

void CabinView::resizeEvent(QResizeEvent* e)
{
    QVTKOpenGLNativeWidget::resizeEvent(e);
    const double r = devicePixelRatioF();
    scene->resize(int(width() * r), int(height() * r), r);
    if (loading->isVisible()) loading->setGeometry(rect());
}

void CabinView::mousePressEvent(QMouseEvent* e)
{
    lastPos = e->position().toPoint();
    btn = e->button();
    if (btn == Qt::LeftButton && scene->beginPartDrag(lastPos.x(), lastPos.y())) return;
    dragging = true;
}

void CabinView::mouseMoveEvent(QMouseEvent* e)
{
    const QPoint p = e->position().toPoint();
    if (scene->draggingPart()) { scene->partDrag(p.x(), p.y()); return; }
    if (!dragging) return;
    const double dx = p.x() - lastPos.x(), dy = p.y() - lastPos.y();
    lastPos = p;
    if (scene->view == "eye") { scene->eyeLook(dx, dy); return; }
    if (btn == Qt::RightButton || (e->modifiers() & Qt::ShiftModifier)) scene->panDrag(dx, dy);
    else scene->orbitDrag(dx, dy);
}

void CabinView::mouseReleaseEvent(QMouseEvent*)
{
    dragging = false;
    if (scene->draggingPart()) scene->endPartDrag(nullptr);
}

void CabinView::wheelEvent(QWheelEvent* e)
{
    const int s = e->angleDelta().y() > 0 ? -1 : 1;   // 휠 위로 = 확대
    if (scene->view == "eye") scene->eyeZoom(s);
    else scene->wheel(s);
}

void CabinView::frame()
{
    const qint64 now = clock.elapsed();
    const double dt = std::min(.05, (now - last) / 1000.0);
    last = now;
    scene->tick(dt);
    scene->render();
    updateOverlays();
}

void CabinView::updateOverlays()
{
    const bool eye = scene->view == "eye";
    pipL->setVisible(!eye);
    if (!eye)
    {
        pipL->setText(QString::fromStdString(scene->pipLabel()));
        pipL->adjustSize();
        pipL->move(14, height() - 254 - pipL->height());
        pipL->raise();
    }
    const auto& dims = scene->dims;
    while (dimLabels.size() < dims.size())
    {
        auto* l = new QLabel(this);
        l->setObjectName("dim");
        l->setAttribute(Qt::WA_TransparentForMouseEvents);
        dimLabels.push_back(l);
    }
    for (size_t i = 0; i < dimLabels.size(); ++i)
    {
        QLabel* l = dimLabels[i];
        double sx, sy;
        if (i >= dims.size() || !scene->showDim || eye || !scene->worldToScreen(dims[i].p, sx, sy)) { l->hide(); continue; }
        l->setText(QString::fromStdString(dims[i].txt));
        l->setStyleSheet(QString("border-color:%1").arg(colOf(dims[i].st)));
        l->adjustSize();
        l->move(int(sx - l->width() / 2.0), int(sy - l->height() / 2.0));
        l->show();
    }
    if (toast->isVisible()) toast->raise();
    if (loading->isVisible()) loading->raise();
}
