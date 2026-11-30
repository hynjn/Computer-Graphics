// MainWindow.h - 상단 메뉴 · 3D 뷰 · 우측 패널(인체공학 / 시야 / 디자인 / 조립)
#pragma once
#include <QMainWindow>
#include <QMap>
#include <QStringList>

#include <memory>

class QButtonGroup;
class QComboBox;
class QFrame;
class QGridLayout;
class QLabel;
class QPushButton;
class QSlider;
class QStackedWidget;
class QTableWidget;
class QVBoxLayout;
class CabinScene;
class CabinView;

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(const QStringList& args, QWidget* parent = nullptr);
    ~MainWindow() override;
    void boot();   // 3D 데이터 생성 · 로드 (창 표시 후 호출)

private:
    QWidget* buildTop();
    QWidget* buildSide();
    QWidget* paneErgo();
    QWidget* paneVis();
    QWidget* paneDesign();
    QWidget* paneAsm();
    QFrame* seg(const QStringList& labels, QButtonGroup*& group, int checked);
    QPushButton* toggle(const QString& text, bool on);
    QLabel* h3(const QString& t);
    QLabel* note(const QString& t);
    QLabel* row(QVBoxLayout* v, const QString& label, QWidget* w, const QString& out = QString());
    QSlider* slider(int mn, int mx, int val);

    void setView(const QString& v);
    void setTab(int i);
    void evaluate();
    void refreshResults();
    void refreshVision();
    void refreshParts();
    void syncSeatSliders();
    void applyArgs();
    QString arg(const QString& key) const;

    std::unique_ptr<CabinScene> scene;
    CabinView* view = nullptr;
    QStringList args;

    // 상단
    QButtonGroup* gView = nullptr;
    QButtonGroup* gLight = nullptr;
    QPushButton* bRoof = nullptr;
    QPushButton* bVR = nullptr;
    // KPI
    QLabel* kVal[4]{};
    QLabel* kDot[4]{};
    // 탭
    QButtonGroup* gTab = nullptr;
    QStackedWidget* stack = nullptr;
    // 인체공학
    QComboBox *cPct = nullptr, *cSeat = nullptr, *cReach = nullptr;
    QButtonGroup* gRep = nullptr;
    QSlider *sTrack = nullptr, *sHeight = nullptr, *sRecline = nullptr, *sFoot = nullptr;
    QLabel *oTrack = nullptr, *oHeight = nullptr, *oRecline = nullptr, *oFoot = nullptr, *oReach = nullptr;
    QPushButton *bEnv = nullptr, *bDim = nullptr;
    QTableWidget* jt = nullptr;
    // 시야
    QLabel* vmap = nullptr;
    QLabel* vv[5]{};
    // 디자인
    QButtonGroup* gTrim = nullptr;
    QComboBox* cCut = nullptr;
    QSlider *sCut = nullptr, *sAmb = nullptr;
    QLabel *oCut = nullptr, *oAmb = nullptr;
    // 조립
    QSlider* sExp = nullptr;
    QLabel* oExp = nullptr;
    QVBoxLayout* partsBox = nullptr;
    QLabel* pathRes = nullptr;
    bool booted = false;
};
