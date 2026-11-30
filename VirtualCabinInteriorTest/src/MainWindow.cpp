#include "MainWindow.h"
#include "CabinScene.h"
#include "CabinView.h"

#include <QApplication>
#include <QButtonGroup>
#include <QComboBox>
#include <QFrame>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPainter>
#include <QPushButton>
#include <QScrollArea>
#include <QSlider>
#include <QStackedWidget>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>

namespace
{
QString stCol(const std::string& st) { return st == "ok" ? "#3fb950" : st == "wa" ? "#d29922" : st == "ng" ? "#f85149" : "#8b949e"; }
QString Q(const std::string& s) { return QString::fromStdString(s); }
void fitCombo(QComboBox* c)
{
    c->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    c->setMinimumContentsLength(6);
    c->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
}
const char* VIEWS[] = { "ext", "side", "top", "eye" };
}

MainWindow::MainWindow(const QStringList& a, QWidget* parent) : QMainWindow(parent), scene(std::make_unique<CabinScene>()), args(a)
{
    setWindowTitle("인체공학 데이터 기반 차량 인테리어 구조 가상 시뮬레이션 검증 프로그램");
    auto* central = new QWidget(this);
    central->setObjectName("central");
    auto* v = new QVBoxLayout(central);
    v->setContentsMargins(0, 0, 0, 0);
    v->setSpacing(0);
    v->addWidget(buildTop());
    auto* h = new QHBoxLayout();
    h->setContentsMargins(0, 0, 0, 0);
    h->setSpacing(0);
    view = new CabinView(scene.get(), central);
    h->addWidget(view, 1);
    h->addWidget(buildSide());
    v->addLayout(h, 1);
    setCentralWidget(central);
    scene->attach(view->renderWindow());
    scene->onToast = [this](const std::string& m) { view->showToast(Q(m)); };
    scene->onPartsChanged = [this]() { refreshParts(); };
    scene->onVision = [this]() { refreshVision(); };
    view->setLoading("차량 모델");
}

MainWindow::~MainWindow() = default;

QString MainWindow::arg(const QString& key) const
{
    const int i = args.indexOf("--" + key);
    return i >= 0 && i + 1 < args.size() ? args[i + 1] : QString();
}

// ---------------- 공통 위젯 ----------------
QFrame* MainWindow::seg(const QStringList& labels, QButtonGroup*& group, int checked)
{
    auto* f = new QFrame();
    f->setObjectName("seg");
    auto* h = new QHBoxLayout(f);
    h->setContentsMargins(2, 2, 2, 2);
    h->setSpacing(0);
    group = new QButtonGroup(f);
    group->setExclusive(true);
    for (int i = 0; i < labels.size(); ++i)
    {
        auto* b = new QPushButton(labels[i]);
        b->setCheckable(true);
        b->setChecked(i == checked);
        b->setCursor(Qt::PointingHandCursor);
        group->addButton(b, i);
        h->addWidget(b);
    }
    f->setSizePolicy(QSizePolicy::Maximum, QSizePolicy::Fixed);
    return f;
}

QPushButton* MainWindow::toggle(const QString& text, bool on)
{
    auto* b = new QPushButton(text);
    b->setProperty("cls", "tg");
    b->setCheckable(true);
    b->setChecked(on);
    b->setCursor(Qt::PointingHandCursor);
    return b;
}

QLabel* MainWindow::h3(const QString& t)
{
    auto* l = new QLabel(t);
    l->setProperty("cls", "h3");
    l->setWordWrap(true);
    return l;
}

QLabel* MainWindow::note(const QString& t)
{
    auto* l = new QLabel(t);
    l->setProperty("cls", "note");
    l->setWordWrap(true);
    return l;
}

QLabel* MainWindow::row(QVBoxLayout* v, const QString& label, QWidget* w, const QString& out)
{
    auto* r = new QWidget();
    auto* g = new QGridLayout(r);
    g->setContentsMargins(0, 3, 0, 3);
    g->setHorizontalSpacing(8);
    auto* l = new QLabel(label);
    l->setProperty("cls", "rowlab");
    l->setFixedWidth(96);
    g->addWidget(l, 0, 0);
    if (auto* cb = qobject_cast<QComboBox*>(w)) fitCombo(cb);
    g->addWidget(w, 0, 1);
    auto* o = new QLabel(out);
    o->setProperty("cls", "out");
    o->setFixedWidth(64);
    o->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    g->addWidget(o, 0, 2);
    g->setColumnStretch(1, 1);
    v->addWidget(r);
    return o;
}

QSlider* MainWindow::slider(int mn, int mx, int val)
{
    auto* s = new QSlider(Qt::Horizontal);
    s->setRange(mn, mx);
    s->setValue(val);
    return s;
}

// ---------------- 상단 메뉴 ----------------
QWidget* MainWindow::buildTop()
{
    auto* top = new QFrame();
    top->setObjectName("top");
    top->setFixedHeight(52);
    auto* h = new QHBoxLayout(top);
    h->setContentsMargins(14, 0, 14, 0);
    h->setSpacing(10);
    auto* title = new QLabel("<b>Virtual Cabin Review</b> <span style='color:#2dd4bf'>· 인체공학 데이터 기반 차량 인테리어 구조 가상 시뮬레이션 검증 프로그램</span>");
    title->setObjectName("title");
    h->addWidget(title);
    h->addSpacing(2);
    h->addWidget(seg({ "외부 3/4", "측면", "상면", "탑승자 시점" }, gView, 0));
    connect(gView, &QButtonGroup::idClicked, this, [this](int i) { setView(VIEWS[i]); });
    bRoof = toggle("루프 컷어웨이", true);
    connect(bRoof, &QPushButton::toggled, this, [this](bool on) { scene->roofCut = on; scene->applyClip(); });
    h->addWidget(bRoof);
    h->addWidget(seg({ "스튜디오", "야간" }, gLight, 0));
    connect(gLight, &QButtonGroup::idClicked, this, [this](int i) { scene->night = i == 1; scene->applyLight(); });
    h->addStretch(1);
    // VR 품평: 원본(WebXR)은 HMD 연결 시 활성화. 데스크톱 버전은 VTK OpenXR 모듈이 있는 빌드에서만 사용
    bVR = new QPushButton("VR 헤드셋 미연결 (OpenXR)");
    bVR->setObjectName("vr");
    bVR->setEnabled(false);
    h->addWidget(bVR);
    return top;
}

// ---------------- 우측 패널 ----------------
QWidget* MainWindow::buildSide()
{
    auto* side = new QFrame();
    side->setObjectName("side");
    side->setFixedWidth(380);
    auto* v = new QVBoxLayout(side);
    v->setContentsMargins(0, 0, 0, 0);
    v->setSpacing(0);

    auto* sum = new QFrame();
    sum->setObjectName("sum");
    auto* g = new QGridLayout(sum);
    g->setContentsMargins(14, 12, 14, 12);
    g->setSpacing(6);
    const char* K[] = { "머리 여유 (8° 후방선)", "무릎 여유 (전방)", "관절 편안 범위", "전방 시야 확보율" };
    for (int i = 0; i < 4; ++i)
    {
        auto* k = new QFrame();
        k->setProperty("cls", "kpi");
        auto* kv = new QVBoxLayout(k);
        kv->setContentsMargins(9, 7, 9, 7);
        kv->setSpacing(0);
        auto* top = new QHBoxLayout();
        auto* sm = new QLabel(K[i]);
        sm->setProperty("cls", "kpis");
        top->addWidget(sm, 1);
        kDot[i] = new QLabel();
        kDot[i]->setFixedSize(9, 9);
        kDot[i]->setStyleSheet("background:#8b949e;border-radius:4px");
        top->addWidget(kDot[i], 0, Qt::AlignTop);
        kv->addLayout(top);
        kVal[i] = new QLabel("-");
        kVal[i]->setProperty("cls", "kpib");
        kv->addWidget(kVal[i]);
        g->addWidget(k, i / 2, i % 2);
    }
    v->addWidget(sum);

    auto* tabs = new QFrame();
    tabs->setObjectName("tabs");
    auto* th = new QHBoxLayout(tabs);
    th->setContentsMargins(0, 0, 0, 0);
    th->setSpacing(0);
    gTab = new QButtonGroup(tabs);
    const char* T[] = { "인체공학", "시야", "디자인", "조립" };
    for (int i = 0; i < 4; ++i)
    {
        auto* b = new QPushButton(T[i]);
        b->setCheckable(true);
        b->setChecked(i == 0);
        b->setCursor(Qt::PointingHandCursor);
        gTab->addButton(b, i);
        th->addWidget(b);
    }
    connect(gTab, &QButtonGroup::idClicked, this, &MainWindow::setTab);
    v->addWidget(tabs);

    stack = new QStackedWidget();
    for (QWidget* p : { paneErgo(), paneVis(), paneDesign(), paneAsm() })
    {
        auto* sa = new QScrollArea();
        sa->setWidgetResizable(true);
        sa->setFrameShape(QFrame::NoFrame);
        sa->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        sa->setWidget(p);
        stack->addWidget(sa);
    }
    v->addWidget(stack, 1);
    return side;
}

QWidget* MainWindow::paneErgo()
{
    auto* w = new QWidget();
    w->setProperty("cls", "pane");
    auto* v = new QVBoxLayout(w);
    v->setContentsMargins(14, 12, 14, 12);
    v->setSpacing(2);
    v->addWidget(h3("인체 모델 · 좌석"));
    cPct = new QComboBox();
    cPct->addItem("AF05 · 여성 5% (SID-IIs 체격, 152cm)", "AF05");
    cPct->addItem("AM50 · 남성 50% (Hybrid III 체격, 175cm)", "AM50");
    cPct->addItem("AM95 · 남성 95% (188cm)", "AM95");
    cPct->setCurrentIndex(1);
    row(v, "인체 모델", cPct);
    QFrame* rep = seg({ "실제 인체", "충돌 더미" }, gRep, 0);
    auto* repW = new QWidget();
    auto* rh = new QHBoxLayout(repW);
    rh->setContentsMargins(0, 0, 0, 0);
    rh->addWidget(rep);
    rh->addStretch(1);
    row(v, "표현", repW);
    cSeat = new QComboBox();
    for (auto [k, n] : std::vector<std::pair<const char*, const char*>>{ { "drv", "운전석" }, { "fp", "조수석" }, { "rl", "뒷좌석 좌측" }, { "rr", "뒷좌석 우측" }, { "rc", "뒷좌석 중앙" } })
        cSeat->addItem(n, k);
    row(v, "좌석", cSeat);
    sTrack = slider(-150, 100, 0);
    oTrack = row(v, "시트 전후", sTrack, "0 mm");
    sHeight = slider(-20, 50, 0);
    oHeight = row(v, "시트 높이", sHeight, "0 mm");
    sRecline = slider(15, 40, 24);
    oRecline = row(v, "등받이 각", sRecline, "24°");
    sFoot = slider(0, 100, 55);
    oFoot = row(v, "발 위치", sFoot, "55%");
    cReach = new QComboBox();
    for (auto [k, n] : std::vector<std::pair<const char*, const char*>>{ { "none", "없음 (손 무릎 위)" }, { "steer", "스티어링 휠" }, { "display", "파노라믹 디스플레이" }, { "handle", "도어 트림 손잡이" }, { "buckle", "안전벨트 버클" } })
        cReach->addItem(n, k);
    oReach = row(v, "도달 목표", cReach, "-");
    bEnv = toggle("도달 범위", true);
    bDim = toggle("치수선", true);
    auto* tw = new QWidget();
    auto* thh = new QHBoxLayout(tw);
    thh->setContentsMargins(0, 0, 0, 0);
    thh->addWidget(bEnv);
    thh->addWidget(bDim);
    thh->addStretch(1);
    row(v, "표시", tw);
    v->addSpacing(8);
    v->addWidget(h3("관절 각도 · 가동범위(ROM) · 편안 범위"));
    jt = new QTableWidget(0, 4);
    jt->setHorizontalHeaderLabels({ "관절 (포함각)", "현재", "편안", "ROM" });
    jt->verticalHeader()->hide();
    jt->setShowGrid(false);
    jt->setSelectionMode(QAbstractItemView::NoSelection);
    jt->setFocusPolicy(Qt::NoFocus);
    jt->setEditTriggers(QAbstractItemView::NoEditTriggers);
    jt->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    for (int c = 1; c < 4; ++c) jt->horizontalHeader()->setSectionResizeMode(c, QHeaderView::ResizeToContents);
    jt->horizontalHeader()->setDefaultAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    jt->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    jt->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    v->addWidget(jt);
    v->addWidget(note("편안 범위: Rebiffé(1969), Porter & Gyi(1998) 착석 자세 연구값. ROM: AAOS 정상 가동범위. 체격은 공개 인체측정 비율 기반 근사치이며, 충돌 해석·인증용 더미 모델을 대체하지 않습니다."));
    v->addStretch(1);

    connect(cPct, &QComboBox::currentIndexChanged, this, [this]() {
        scene->cur.pct = cPct->currentData().toString().toStdString();
        scene->autoSeat();
        syncSeatSliders();
        scene->buildDummy();
        evaluate();
        scene->applyClip();
    });
    connect(cSeat, &QComboBox::currentIndexChanged, this, [this]() {
        scene->cur.seat = cSeat->currentData().toString().toStdString();
        scene->seatState.track = 0;
        scene->seatState.height = 0;
        scene->autoSeat();
        syncSeatSliders();
        evaluate();
    });
    connect(cReach, &QComboBox::currentIndexChanged, this, [this]() { scene->cur.reach = cReach->currentData().toString().toStdString(); evaluate(); });
    connect(gRep, &QButtonGroup::idClicked, this, [this](int i) { scene->cur.rep = i == 0 ? "human" : "dummy"; evaluate(); scene->applyClip(); });
    connect(sTrack, &QSlider::valueChanged, this, [this](int x) { scene->seatState.track = x; oTrack->setText(QString("%1 mm").arg(x)); evaluate(); });
    connect(sHeight, &QSlider::valueChanged, this, [this](int x) { scene->seatState.height = x; oHeight->setText(QString("%1 mm").arg(x)); evaluate(); });
    connect(sRecline, &QSlider::valueChanged, this, [this](int x) { scene->seatState.recline = x; oRecline->setText(QString("%1°").arg(x)); evaluate(); });
    connect(sFoot, &QSlider::valueChanged, this, [this](int x) { scene->cur.foot = x / 100.0; oFoot->setText(QString("%1%").arg(x)); evaluate(); });
    connect(bEnv, &QPushButton::toggled, this, [this](bool on) { scene->showEnv = on; evaluate(); });
    connect(bDim, &QPushButton::toggled, this, [this](bool on) { scene->showDim = on; evaluate(); });
    return w;
}

QWidget* MainWindow::paneVis()
{
    auto* w = new QWidget();
    auto* v = new QVBoxLayout(w);
    v->setContentsMargins(14, 12, 14, 12);
    v->setSpacing(6);
    v->addWidget(h3("시야 장애 지도 (눈 위치 360° 큐브맵 → 등장방형 투영)"));
    vmap = new QLabel();
    vmap->setObjectName("vmap");
    vmap->setFixedSize(352, 176);
    vmap->setScaledContents(true);
    v->addWidget(vmap);
    v->addWidget(note("파랑: 유리 너머로 보이는 영역 · 회색: 필러·루프·차체·시트에 가려지는 영역 · 노란 사각형: 전방 평가 구역(좌우 ±60°, 상하 −10°~+20°)"));
    auto* t = new QFrame();
    t->setProperty("cls", "vt");
    auto* g = new QGridLayout(t);
    g->setContentsMargins(0, 0, 0, 0);
    g->setVerticalSpacing(0);
    const char* N[] = { "전방 시야 확보율", "좌측 A필러 사각 폭", "우측 A필러 사각 폭", "정면 상향 시야각", "정면 하향 시야각" };
    for (int i = 0; i < 5; ++i)
    {
        auto* a = new QLabel(N[i]);
        a->setProperty("cls", "td");
        vv[i] = new QLabel("-");
        vv[i]->setProperty("cls", "td");
        vv[i]->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        g->addWidget(a, i, 0);
        g->addWidget(vv[i], i, 1);
    }
    v->addWidget(t);
    auto* b = new QPushButton("현재 자세로 다시 분석");
    b->setProperty("cls", "btn");
    connect(b, &QPushButton::clicked, this, [this]() { scene->visionPass(); view->showToast("시야 분석 갱신 (큐브맵 6면 렌더 → 등장방형 변환)"); });
    v->addWidget(b);
    v->addStretch(1);
    return w;
}

QWidget* MainWindow::paneDesign()
{
    auto* w = new QWidget();
    auto* v = new QVBoxLayout(w);
    v->setContentsMargins(14, 12, 14, 12);
    v->setSpacing(4);
    v->addWidget(h3("외장 컬러 · 인테리어 트림"));
    auto* tg = new QWidget();
    auto* g = new QGridLayout(tg);
    g->setContentsMargins(0, 0, 0, 0);
    g->setSpacing(8);
    gTrim = new QButtonGroup(tg);
    const auto& T = CabinScene::trims();
    for (int i = 0; i < int(T.size()); ++i)
    {
        auto* b = new QPushButton();
        b->setProperty("cls", "sw");
        b->setCheckable(true);
        b->setChecked(i == 0);
        b->setCursor(Qt::PointingHandCursor);
        auto* bv = new QVBoxLayout(b);
        bv->setContentsMargins(8, 8, 8, 8);
        bv->setSpacing(4);
        auto* sw = new QHBoxLayout();
        sw->setSpacing(3);
        for (unsigned c : T[i].sw)
        {
            auto* f = new QLabel();
            f->setFixedHeight(18);
            f->setStyleSheet(QString("background:#%1;border-radius:3px").arg(c, 6, 16, QChar('0')));
            f->setAttribute(Qt::WA_TransparentForMouseEvents);
            sw->addWidget(f);
        }
        bv->addLayout(sw);
        auto* l = new QLabel(QString("<b>%1</b><br>%2").arg(Q(T[i].n), Q(T[i].d)));
        l->setWordWrap(true);
        l->setProperty("cls", "swl");
        l->setAttribute(Qt::WA_TransparentForMouseEvents);
        bv->addWidget(l);
        b->setMinimumHeight(104);
        gTrim->addButton(b, i);
        g->addWidget(b, 0, i);
    }
    connect(gTrim, &QButtonGroup::idClicked, this, [this](int i) { scene->applyTrim(i); });
    v->addWidget(tg);
    v->addSpacing(8);
    v->addWidget(h3("단면 보기 (클리핑 평면)"));
    cCut = new QComboBox();
    for (auto [k, n] : std::vector<std::pair<const char*, const char*>>{ { "none", "없음" }, { "x", "좌우 (X축 단면)" }, { "z", "전후 (Z축 단면)" }, { "y", "높이 (Y축 단면)" } })
        cCut->addItem(n, k);
    row(v, "단면 방향", cCut);
    sCut = slider(-100, 100, 38);
    oCut = row(v, "단면 위치", sCut, "-");
    auto applyCut = [this]() {
        scene->cutAxis = cCut->currentData().toString().toStdString();
        const double x = sCut->value() / 100.0;
        scene->cutPos = x;
        scene->applyCut();
        const std::string a = scene->cutAxis;
        oCut->setText(a == "x" ? QString("x=%1").arg(std::lround(x * 900)) : a == "z" ? QString("z=%1").arg(std::lround(x * 2000))
                      : a == "y" ? QString("y=%1").arg(std::lround((.6 + x * .5) * 1000)) : "-");
    };
    connect(cCut, &QComboBox::currentIndexChanged, this, applyCut);
    connect(sCut, &QSlider::valueChanged, this, applyCut);
    v->addSpacing(8);
    v->addWidget(h3("조명"));
    sAmb = slider(0, 100, 60);
    oAmb = row(v, "환경광 반사", sAmb, "60%");
    connect(sAmb, &QSlider::valueChanged, this, [this](int x) { scene->ambPct = x; oAmb->setText(QString("%1%").arg(x)); scene->applyLight(); });
    v->addWidget(note("클리어코트 도장·가죽·카본 등 PBR 재질을 스튜디오 환경맵(IBL)으로 반사시키고, 스튜디오 키라이트 섀도맵으로 형상과 실내 마감을 확인합니다."));
    v->addStretch(1);
    return w;
}

QWidget* MainWindow::paneAsm()
{
    auto* w = new QWidget();
    auto* v = new QVBoxLayout(w);
    v->setContentsMargins(14, 12, 14, 12);
    v->setSpacing(4);
    v->addWidget(h3("부품 조립성 검증"));
    sExp = slider(0, 100, 0);
    oExp = row(v, "분해도", sExp, "0%");
    connect(sExp, &QSlider::valueChanged, this, [this](int x) { scene->explodeT = x / 100.0; oExp->setText(QString("%1%").arg(x)); scene->applyExplode(); });
    auto* pw = new QWidget();
    partsBox = new QVBoxLayout(pw);
    partsBox->setContentsMargins(0, 0, 0, 0);
    partsBox->setSpacing(0);
    v->addWidget(pw);
    auto* b1 = new QPushButton("조립 경로 간섭 검사 (분해 → 장착)");
    b1->setProperty("cls", "btn");
    auto* b2 = new QPushButton("부품 위치 초기화");
    b2->setProperty("cls", "btn");
    v->addWidget(b1);
    v->addWidget(b2);
    v->addWidget(note("부품을 마우스로 끌어 옮길 수 있습니다. 장착 위치 30mm 이내에서 놓으면 체결되고, 부품 경계 상자의 모서리가 다른 구조물 표면을 관통하면 간섭으로 표시합니다(모서리 레이 교차 검사)."));
    pathRes = note("");
    v->addWidget(pathRes);
    v->addStretch(1);
    connect(b1, &QPushButton::clicked, this, [this]() {
        view->showToast("조립 경로 검사 중…");
        QTimer::singleShot(30, this, [this]() {
            const auto out = scene->pathCheck();
            QStringList l;
            for (const auto& s : out) l << Q(s);
            pathRes->setText(l.join("<br>"));
            view->showToast("조립 경로 검사 완료 (부품당 16단계 × 16개 모서리 레이)");
        });
    });
    connect(b2, &QPushButton::clicked, this, [this]() {
        sExp->blockSignals(true);
        sExp->setValue(0);
        sExp->blockSignals(false);
        oExp->setText("0%");
        scene->resetParts();
    });
    return w;
}

// ---------------- 동작 ----------------
void MainWindow::setView(const QString& v)
{
    scene->setView(v.toStdString());
    for (int i = 0; i < 4; ++i) if (v == VIEWS[i]) gView->button(i)->setChecked(true);
    view->setHint(v == "eye" ? "드래그로 고개 돌리기 · 휠로 시야각 · 탑승자 눈 위치 시점" : "드래그 회전 · 우클릭 드래그 이동 · 휠 확대/축소");
}

void MainWindow::setTab(int i)
{
    static const char* K[] = { "ergo", "vis", "design", "asm" };
    scene->tab = K[i];
    gTab->button(i)->setChecked(true);
    stack->setCurrentIndex(i);
    if (i == 1) scene->visDirty = true;
}

void MainWindow::syncSeatSliders()
{
    for (auto [s, o, val] : std::vector<std::tuple<QSlider*, QLabel*, double>>{ { sTrack, oTrack, scene->seatState.track }, { sHeight, oHeight, scene->seatState.height } })
    {
        s->blockSignals(true);
        s->setValue(int(val));
        s->blockSignals(false);
        o->setText(QString("%1 mm").arg(int(val)));
    }
}

void MainWindow::evaluate()
{
    if (!booted) return;
    scene->evaluate();
    refreshResults();
}

void MainWindow::refreshResults()
{
    const auto& R = scene->R;
    auto setK = [&](int i, const QString& t, const std::string& st) {
        kVal[i]->setText(t);
        kDot[i]->setStyleSheet(QString("background:%1;border-radius:4px").arg(stCol(st)));
    };
    setK(0, R.head >= 999 ? "충분" : QString("%1 mm").arg(std::lround(R.head)), R.headSt);
    setK(1, R.knee >= 999 ? "충분" : QString("%1 mm").arg(std::lround(R.knee)), R.kneeSt);
    setK(2, QString("%1 / 6").arg(R.jointOk), R.jointSt);
    oReach->setText(Q(R.reachTxt));
    oReach->setStyleSheet(R.reachSt.empty() ? "" : QString("color:%1").arg(stCol(R.reachSt)));
    jt->setRowCount(0);
    auto item = [](const QString& t, bool right) {
        auto* it = new QTableWidgetItem(t);
        it->setTextAlignment((right ? Qt::AlignRight : Qt::AlignLeft) | Qt::AlignVCenter);
        return it;
    };
    for (const auto& j : R.joints)
    {
        const int r = jt->rowCount();
        jt->insertRow(r);
        auto* lbl = new QLabel(QString("<span style='color:%1'>●</span>&nbsp; %2").arg(stCol(j.st), Q(j.name)));
        lbl->setProperty("cls", "cell");
        jt->setCellWidget(r, 0, lbl);
        jt->setItem(r, 1, item(QString("%1°").arg(std::lround(j.v)), true));
        jt->setItem(r, 2, item(QString("%1–%2°").arg(j.c0).arg(j.c1), true));
        jt->setItem(r, 3, item(QString("%1–%2°").arg(j.r0).arg(j.r1), true));
    }
    if (!R.footOk)
    {
        const int r = jt->rowCount();
        jt->insertRow(r);
        auto* l = new QLabel("<span style='color:#f85149'>발이 바닥에 닿지 않습니다 (다리 길이 부족)</span>");
        jt->setCellWidget(r, 0, l);
        jt->setSpan(r, 0, 1, 4);
    }
    int h = jt->horizontalHeader()->height() + 4;
    for (int r = 0; r < jt->rowCount(); ++r) { jt->setRowHeight(r, 28); h += 28; }
    jt->setFixedHeight(h);
}

void MainWindow::refreshVision()
{
    const auto& R = scene->R;
    kVal[3]->setText(QString::number(R.vis, 'f', 1) + " %");
    kDot[3]->setStyleSheet(QString("background:%1;border-radius:4px").arg(stCol(R.visSt)));
    vv[0]->setText(QString::number(R.vis, 'f', 1) + " %");
    vv[1]->setText(QString("%1°").arg(R.lBand));
    vv[2]->setText(QString("%1°").arg(R.rBand));
    vv[3]->setText(R.hasUp ? QString("+%1°").arg(R.upA) : "가림");
    vv[4]->setText(R.hasDn ? QString("%1°").arg(R.dnA) : "가림");
    // 시야 지도 그리기 (원본 canvas 그리기와 같은 구성)
    const int VW = 360, VH = 180, W = 720, H = 360;
    QImage img(VW, VH, QImage::Format_RGB32);
    for (int y = 0; y < VH; ++y)
        for (int x = 0; x < VW; ++x)
        {
            const bool v = scene->visBuf.size() == size_t(VW * VH) && scene->visBuf[(VH - 1 - y) * VW + x] > 128;
            img.setPixel(x, y, v ? qRgb(70, 140, 235) : qRgb(38, 42, 50));
        }
    QPixmap pm(W, H);
    QPainter g(&pm);
    g.drawImage(QRect(0, 0, W, H), img);
    auto X = [&](double az) { return (az + 180) / 360 * W; };
    auto Y = [&](double el) { return (90 - el) / 180 * H; };
    g.setPen(QPen(QColor(255, 255, 255, 46), 1));
    for (int az = -180; az <= 180; az += 30) g.drawLine(QPointF(X(az), 0), QPointF(X(az), H));
    for (int el = -60; el <= 60; el += 30) g.drawLine(QPointF(0, Y(el)), QPointF(W, Y(el)));
    QFont f = font();
    f.setPixelSize(13);
    f.setWeight(QFont::DemiBold);
    g.setFont(f);
    g.setPen(QColor(255, 255, 255, 191));
    for (auto [az, t] : std::vector<std::pair<int, const char*>>{ { 0, "전방" }, { -90, "좌측" }, { 90, "우측" }, { 180, "후방" } })
        g.drawText(QPointF(std::min(W - 34.0, X(az) + 4), 16), QString::fromUtf8(t));
    for (int el : { -60, -30, 30, 60 }) g.drawText(QPointF(4, Y(el) - 3), (el > 0 ? "+" : "") + QString::number(el) + "°");
    g.setPen(QPen(QColor("#e3b341"), 2));
    g.drawRect(QRectF(X(-60), Y(20), X(60) - X(-60), Y(-10) - Y(20)));
    g.end();
    vmap->setPixmap(pm);
}

void MainWindow::refreshParts()
{
    while (QLayoutItem* it = partsBox->takeAt(0)) { delete it->widget(); delete it; }
    for (const auto& p : scene->parts)
    {
        auto* r = new QFrame();
        r->setProperty("cls", "partrow");
        auto* h = new QHBoxLayout(r);
        h->setContentsMargins(0, 7, 0, 7);
        h->addWidget(new QLabel(Q(p->name)), 1);
        std::string col;
        const std::string st = scene->partStatus(*p, col);
        auto* s = new QLabel(Q(st));
        s->setStyleSheet(QString("color:%1;font-weight:700;font-size:12px").arg(Q(col)));
        h->addWidget(s);
        partsBox->addWidget(r);
    }
}

void MainWindow::applyArgs()
{
    auto pick = [&](QComboBox* c, const QString& key) {
        const QString v = arg(key);
        if (v.isEmpty()) return;
        const int i = c->findData(v);
        if (i >= 0) c->setCurrentIndex(i);
    };
    pick(cPct, "pct");
    pick(cSeat, "seat");
    pick(cReach, "reach");
    if (arg("rep") == "dummy") { gRep->button(1)->setChecked(true); scene->cur.rep = "dummy"; evaluate(); }
    if (!arg("trim").isEmpty()) { const int i = arg("trim").toInt(); gTrim->button(i)->setChecked(true); scene->applyTrim(i); }
    if (!arg("track").isEmpty()) sTrack->setValue(arg("track").toInt());
    if (!arg("recline").isEmpty()) sRecline->setValue(arg("recline").toInt());
    if (!arg("cut").isEmpty()) pick(cCut, "cut");
    if (!arg("exp").isEmpty()) sExp->setValue(arg("exp").toInt());
    if (args.contains("--night")) { gLight->button(1)->setChecked(true); scene->night = true; scene->applyLight(); }
    setView(arg("view").isEmpty() ? "ext" : arg("view"));
    if (args.contains("--nodim")) bDim->setChecked(false);
    if (!arg("orbit").isEmpty())   // 화면 캡처용 카메라 지정: th,ph,r,tx,ty,tz
    {
        const auto o = arg("orbit").split(',');
        if (o.size() == 6) scene->setOrbit(o[0].toDouble(), o[1].toDouble(), o[2].toDouble(), { o[3].toDouble(), o[4].toDouble(), o[5].toDouble() });
    }
    if (!arg("tab").isEmpty()) { static const QStringList K = { "ergo", "vis", "design", "asm" }; setTab(std::max(0, int(K.indexOf(arg("tab"))))); }
}

void MainWindow::boot()
{
    view->start();
    QApplication::processEvents();
    try
    {
        scene->build([this](const std::string& s) { view->setLoading(Q(s)); QApplication::processEvents(); });
    }
    catch (const std::exception& e)
    {
        view->setLoading(QString("로드 실패: ") + e.what());
        return;
    }
    booted = true;
    scene->autoSeat();
    syncSeatSliders();
    evaluate();
    refreshParts();
    applyArgs();
    scene->applyClip();
    view->setLoading("");
}
