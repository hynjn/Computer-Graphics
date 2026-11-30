// CabinScene.h - VTK 장면: 차량 · 인체 모델 · 평가(머리/무릎 여유, 관절, 도달, 시야) · 조립 검증
#pragma once
#include "Math3.h"
#include "Geom.h"

#include <vtkSmartPointer.h>

#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

class vtkActor;
class vtkCellLocator;
class vtkCamera;
class vtkLight;
class vtkPlane;
class vtkPolyData;
class vtkRenderer;
class vtkRenderWindow;
class vtkTexture;
class vtkUnsignedCharArray;

// 장면 그래프 노드 (그룹 변환)
struct SNode
{
    Mat4 local;
    SNode* parent = nullptr;
    bool visible = true;
    Mat4 world() const { return parent ? parent->world() * local : local; }
    bool visibleChain() const { return visible && (!parent || parent->visibleChain()); }
};

// 재질 정의 (PBR: 색 · 금속도 · 거칠기, 또는 발광체는 조명 없이 단색)
struct MatDef
{
    Vec3 color{ 1, 1, 1 };     // sRGB 0~1
    double metallic = 0, roughness = .5, opacity = 1;
    bool unlit = false;        // 발광체 (LED · 디스플레이 · 앰비언트)
    double coat = 0;           // 클리어코트 강도
    bool vertexColors = false;
};

enum class Kind { Car, Glass, Part, Manikin, Helper, Studio };

struct Part;

// 장면 오브젝트 1개 = 메시 1개 + VTK 액터 (메인 / 탑승자 PiP / 시야 분석용)
struct Obj
{
    std::string name, mat, seat;
    Kind kind = Kind::Car;
    Part* part = nullptr;
    SNode* node = nullptr;
    Mat4 offset;
    bool hidden = false;       // 처음부터 숨김
    bool visible = true;       // 런타임 표시 여부
    bool castShadow = true;
    bool headPart = false;     // 탑승자 시점에서 숨기는 머리 부위
    Vec3 tint{ -1, -1, -1 };   // 조립 상태 강조색 (음수면 없음)
    vtkSmartPointer<vtkPolyData> poly;
    vtkSmartPointer<vtkActor> actor, pipActor, visActor;
    vtkSmartPointer<vtkCellLocator> locator;
    Mat4 worldM() const { return node ? node->world() * offset : offset; }
    bool shown() const { return !hidden && visible && (!node || node->visibleChain()); }
};

struct Part
{
    std::string name;
    SNode* g = nullptr;
    Vec3 nom, dir;
    std::vector<std::string> mount;
    std::string state = "체결", hit;
    std::vector<Obj*> objs;
    Vec3 pos() const { return g->local.position(); }
    void setPos(const Vec3& p) { g->local.e[12] = p.x; g->local.e[13] = p.y; g->local.e[14] = p.z; }
};

struct Seat
{
    std::string key, name;
    Vec3 hp0, hp;
    double rc = 24;
    SNode* g = nullptr;
    SNode* back = nullptr;
    Obj* leg = nullptr;
};

// glTF 스키닝 인체 모델
struct Avatar
{
    struct Node { std::string name; int parent = -1; Vec3 t; Quat r; Vec3 s{ 1, 1, 1 }; Mat4 world; bool joint = false; };
    struct SkinMesh
    {
        std::string name;
        std::vector<Vec3> P, N;
        std::vector<std::array<int, 4>> J;      // 노드 인덱스(관절)
        std::vector<std::array<double, 4>> W;
        std::vector<Mat4> invBind;              // 관절별 역바인드 행렬 (J 인덱스와 같은 순서: skin joint 번호)
        std::vector<int> jointNodes;
        std::vector<std::array<int, 4>> JS;     // skin joint 번호
        Obj* obj = nullptr;
    };
    std::string sex;
    std::vector<Node> nodes;
    std::map<std::string, int> idx;
    std::vector<Node> rest;
    std::vector<SkinMesh> skins;
    std::vector<Obj*> objs;                   // 표시 메시 (body, socks, 머리 셸, 목)
    Obj* headShell = nullptr;
    Obj* headNeck = nullptr;
    Mat4 shellOff, neckOff;
    Vec3 rootPos; Quat rootRot; double rootScale = 1;
    double H = 1.75;
    std::map<std::string, double> L;
    SNode* root = nullptr;
    bool visible = false;

    void updateWorld();
    Mat4 rootM() const { return Mat4::compose(rootPos, rootRot, { rootScale, rootScale, rootScale }); }
    Vec3 wp(const std::string& n) const { return nodes[idx.at(n)].world.position(); }
    Quat wq(int i) const { return i < 0 ? rootRot : nodes[i].world.rotation(); }
    void aimBone(const std::string& b, const std::string& child, const Vec3& target);
    void skin();
};

struct Pose
{
    bool valid = false;
    std::map<std::string, Vec3> pts;     // hipl, knel, ankl, shol, elbl, nek ...
    Vec3 eye, headTop, knee, up, fwd;
    double s = 1;
    std::map<std::string, double> J;
    bool footOk = true;
    bool hasReach = false;
    double rDist = 0, rMax = 0;
    int lean = 0;
    Vec3 rSho;
};

struct DimLabel { Vec3 p; std::string txt; std::string st; };

class CabinScene
{
public:
    CabinScene();
    ~CabinScene();

    // ---- 구성 ----
    void attach(vtkRenderWindow* rw);
    void build(const std::function<void(const std::string&)>& progress);

    // ---- 상태 ----
    struct Cur { std::string pct = "AM50", seat = "drv", reach = "none", rep = "human"; double foot = .55; } cur;
    struct SeatState { double track = 0, height = 0, recline = 24; } seatState;
    bool showEnv = true, showDim = true, roofCut = true, night = false;
    std::string view = "ext", tab = "ergo";
    double ambPct = 60;
    int trimI = 0;
    std::string cutAxis = "none";
    double cutPos = .38;
    double explodeT = 0;

    // ---- 결과 ----
    struct Result
    {
        double head = 999, knee = 999, vis = 0;
        std::string headSt = "ok", kneeSt = "ok", jointSt = "ok", visSt = "ok";
        int jointOk = 0;
        std::string reachTxt = "-", reachSt;
        struct JRow { std::string name, st; double v; int c0, c1, r0, r1; };
        std::vector<JRow> joints;
        bool footOk = true;
        int lBand = 0, rBand = 0;
        bool hasUp = false, hasDn = false;
        int upA = 0, dnA = 0;
    } R;
    std::vector<unsigned char> visBuf;       // 360x180 시야 지도 (흰색=보임)
    std::vector<DimLabel> dims;
    Pose pose;
    std::vector<std::unique_ptr<Part>> parts;
    std::map<std::string, Seat> seats;
    std::vector<std::string> seatOrder{ "drv", "fp", "rl", "rr", "rc" };

    // ---- 동작 ----
    void evaluate();
    void visionPass();
    void applyTrim(int i);
    void applyLight();
    void applyCut();
    void applyClip();
    void applyExplode();
    void setView(const std::string& v);
    void autoSeat();
    void resetParts();
    std::vector<std::string> pathCheck();
    void buildDummy();

    // ---- 카메라 / 프레임 ----
    void tick(double dt);                    // 애니메이션 · 카메라 보간
    void render();
    void resize(int w, int h, double dpr);
    void orbitDrag(double dx, double dy);
    void panDrag(double dx, double dy);
    void wheel(int sign);
    void setOrbit(double th, double ph, double r, const Vec3& tgt) { goal.th = orb.th = th; goal.ph = orb.ph = ph; goal.r = orb.r = r; goal.tgt = orb.tgt = tgt; }
    // 조립 부품 드래그
    bool beginPartDrag(int x, int y);
    void partDrag(int x, int y);
    void endPartDrag(std::string* toastMsg);
    bool draggingPart() const { return dragPart != nullptr; }
    bool worldToScreen(const Vec3& p, double& sx, double& sy) const;   // 위젯 좌표 (논리 픽셀)
    std::string pipLabel() const;
    bool visDirty = true;
    std::function<void(const std::string&)> onToast;
    std::function<void()> onPartsChanged;
    std::function<void()> onVision;
    std::string partStatus(const Part& p, std::string& color) const;

    static const std::vector<struct TrimDef>& trims();

private:
    // 구성 요소
    Obj* addObj(const std::string& name, const Mesh& m, const std::string& mat, Kind kind, SNode* node, const Mat4& off = Mat4());
    Obj* addPoly(const std::string& name, vtkSmartPointer<vtkPolyData> pd, const std::string& mat, Kind kind, SNode* node, const Mat4& off = Mat4());
    SNode* newNode(SNode* parent, const Mat4& local = Mat4());
    void buildStudio();
    void buildSedan();
    void buildHelpers();
    void loadAvatar(const std::string& sex, const std::string& path);
    void applyMaterial(Obj* o);
    void syncActors();
    void setupEnvironment();
    void updateEnvTexture();

    // 인체 · 평가
    void placeSeats();
    void solveHuman();
    void solveDummy();
    bool reachTarget(Vec3& out) const;
    Vec3 heelFor(const Vec3& hp, double th, double sh, double ankH) const;
    struct CastHit { bool hit = false; double d = 0; Vec3 p; std::string name; };
    CastHit cast(const Vec3& o, const Vec3& dir, const std::vector<Obj*>& list, double maxD);
    void dimLine(const Vec3& a, const Vec3& b, const std::string& txt, const std::string& st);
    void clearDims();

    // 조립
    std::string interf(Part* p);
    void checkPart(Part* p);
    void paintPart(Part* p, const std::string& st);
    void release(Part* p, std::string* toastMsg);

    // VTK
    vtkRenderWindow* rw = nullptr;
    vtkSmartPointer<vtkRenderer> ren, renHelp, renPip;
    vtkSmartPointer<vtkRenderWindow> visWin;
    vtkSmartPointer<vtkRenderer> visRen;
    vtkSmartPointer<vtkLight> keyL, rimL, hemiL, hemiL2, cabinL;
    vtkSmartPointer<vtkTexture> envTex;
    vtkSmartPointer<class vtkToneMappingPass> toneMain, tonePip;
    vtkSmartPointer<vtkPlane> roofP, secP;
    bool secOn = false;
    int vw = 1, vh = 1;
    double dpr = 1;

    std::vector<std::unique_ptr<Obj>> objs;
    std::vector<std::unique_ptr<SNode>> nodes;
    std::map<std::string, MatDef> mats;
    SNode* world = nullptr;
    std::map<std::string, Vec3> RT;
    std::map<std::string, std::unique_ptr<Avatar>> avatars;
    Avatar* avatar = nullptr;

    // 더미
    SNode* dummyRoot = nullptr;
    std::map<std::string, Obj*> seg;
    std::map<std::string, SNode*> segN;

    // 보조 표시
    std::map<std::string, Obj*> jointBalls;
    Obj* envSphere = nullptr;
    Obj* tgtMark = nullptr;
    std::vector<vtkSmartPointer<vtkActor>> dimActors;

    // 카메라
    struct Orb { Vec3 tgt{ 0, .55, 0 }; double th = 2.4, ph = 1.12, r = 7.2; } orb, goal;
    double lookYaw = 0, lookPitch = -.08, eyeFov = 78;
public:
    void eyeLook(double dx, double dy) { lookYaw -= dx * .005; lookPitch = clampd(lookPitch - dy * .005, -1.3, 1.3); }
    void eyeZoom(int s) { eyeFov = clampd(eyeFov + s * 4, 40, 100); }
private:
    // 부품 드래그
    Part* dragPart = nullptr;
    Vec3 dragN, dragP0, dragOff;
    double lastChk = 0, clock = 0;
    struct Anim { Part* p; Vec3 from, to; double t = 0; std::function<void()> cb; };
    std::vector<Anim> anims;
    double visT = 0;

    std::vector<Obj*> carObjs() const;
    std::vector<Obj*> byKind(Kind k) const;
    bool screenRay(int x, int y, Vec3& o, Vec3& d) const;
};

struct TrimDef
{
    std::string n, d;
    unsigned paint, seat, dash, amb;
    std::array<unsigned, 3> sw;
};
