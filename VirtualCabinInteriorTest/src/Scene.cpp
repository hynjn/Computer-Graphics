// Scene.cpp - 렌더러 · 조명 · 환경맵 · 재질 · 카메라 · 클리핑 · 프레임 갱신
#include "CabinScene.h"

#include <vtkActor.h>
#include <vtkCamera.h>
#include <vtkCameraPass.h>
#include <vtkCellArray.h>
#include <vtkFloatArray.h>
#include <vtkUnsignedCharArray.h>
#include <vtkImageData.h>
#include <vtkLight.h>
#include <vtkLightsPass.h>
#include <vtkMatrix4x4.h>
#include <vtkOpaquePass.h>
#include <vtkPlane.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderPassCollection.h>
#include <vtkRenderWindow.h>
#include <vtkRenderer.h>
#include <vtkSequencePass.h>
#include <vtkShaderProperty.h>
#include <vtkShadowMapBakerPass.h>
#include <vtkShadowMapPass.h>
#include <vtkTexture.h>
#include <vtkToneMappingPass.h>
#include <vtkTranslucentPass.h>

namespace
{
Vec3 hexC(unsigned h) { return { ((h >> 16) & 255) / 255.0, ((h >> 8) & 255) / 255.0, (h & 255) / 255.0 }; }
double toLin(double c) { return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4); }

void setMatrix(vtkActor* a, const Mat4& m)
{
    vtkNew<vtkMatrix4x4> vm;
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) vm->SetElement(r, c, m.at(r, c));
    a->SetUserMatrix(vm);
}
}

const std::vector<TrimDef>& CabinScene::trims()
{
    static const std::vector<TrimDef> T = {
        { "화이트 펄", "블랙 가죽 인테리어", 0xe9e9e6, 0x26272b, 0x1d1e21, 0x4fa3ff, { 0xe9e9e6, 0x26272b, 0x1d1e21 } },
        { "그레이 메탈릭", "브라운 가죽 인테리어", 0x6b7078, 0x6b4a36, 0x2e2622, 0xffa94d, { 0x6b7078, 0x6b4a36, 0x2e2622 } },
        { "딥 블루", "베이지 인테리어", 0x1f3150, 0xcdbfa8, 0x3a3630, 0x8ce99a, { 0x1f3150, 0xcdbfa8, 0x3a3630 } },
    };
    return T;
}

CabinScene::CabinScene()
{
    world = newNode(nullptr);
    auto M = [&](const std::string& k, unsigned c, double metal, double rough, double op = 1, double coat = 0) {
        MatDef d; d.color = hexC(c); d.metallic = metal; d.roughness = rough; d.opacity = op; d.coat = coat; mats[k] = d;
    };
    auto U = [&](const std::string& k, Vec3 c) { MatDef d; d.color = c; d.unlit = true; mats[k] = d; };
    // sedan.js 재질과 같은 값
    M("paint", 0xe9e9e6, .45, .32, 1, 1);
    M("glass", 0x5a6b7a, 0, .03, .28);
    M("black", 0x0c0d0f, .2, .45);
    M("trim", 0x1d1e21, 0, .75);
    M("dash", 0x1d1e21, 0, .55);
    M("seat", 0x26272b, 0, .62);
    M("soft", 0x26272b, 0, .9);
    M("head", 0xb9b4aa, 0, .95);
    M("carpet", 0x17181a, 0, 1);
    M("chrome", 0xcfd3d8, 1, .12);
    M("tire", 0x161718, 0, .85);
    M("rim", 0x8a8f96, .9, .28);
    U("led", { 1, 1, 1 });
    U("tail", { 1, .16, .16 });
    U("screen", hexC(0x6fa3d6));
    U("amb", hexC(0x4fa3ff));
    M("floor", 0x34383f, .1, .55);
    M("turn", 0x2a2d33, .4, .35);
    M("dummy", 0xf2c14e, .05, .5);
    M("dummyDark", 0x1c1f24, 0, .6);
    M("shell", 0xb9a37c, .05, .45);
    { MatDef d; d.vertexColors = true; d.roughness = .88; mats["cloth"] = d; }
    M("shoe_man", 0x26262a, 0, .7);
    M("shoe_woman", 0x3a2b24, 0, .7);
    U("helper", { 1, 1, 1 });

    roofP = vtkSmartPointer<vtkPlane>::New();
    roofP->SetNormal(0, -1, 0);
    roofP->SetOrigin(0, 1.02, 0);
    secP = vtkSmartPointer<vtkPlane>::New();

    const std::vector<std::tuple<std::string, std::string, Vec3>> S = {
        { "drv", "운전석", { -.37, .50, -.10 } }, { "fp", "조수석", { .37, .50, -.10 } }, { "rl", "뒷좌석 좌측", { -.40, .51, .80 } },
        { "rr", "뒷좌석 우측", { .40, .51, .80 } }, { "rc", "뒷좌석 중앙", { 0, .53, .80 } } };
    for (const auto& [k, n, p] : S) { Seat s; s.key = k; s.name = n; s.hp0 = p; s.hp = p; seats[k] = s; }
}

CabinScene::~CabinScene() = default;

SNode* CabinScene::newNode(SNode* parent, const Mat4& local)
{
    nodes.push_back(std::make_unique<SNode>());
    nodes.back()->parent = parent;
    nodes.back()->local = local;
    return nodes.back().get();
}

void CabinScene::attach(vtkRenderWindow* w)
{
    rw = w;
    ren = vtkSmartPointer<vtkRenderer>::New();
    renHelp = vtkSmartPointer<vtkRenderer>::New();
    renPip = vtkSmartPointer<vtkRenderer>::New();
    rw->SetNumberOfLayers(3);
    ren->SetLayer(0);
    renHelp->SetLayer(1);
    renPip->SetLayer(2);
    renHelp->SetActiveCamera(ren->GetActiveCamera());
    renHelp->InteractiveOff();
    renPip->InteractiveOff();
    renPip->PreserveColorBufferOff();
    rw->AddRenderer(ren);
    rw->AddRenderer(renHelp);
    rw->AddRenderer(renPip);
    rw->SetMultiSamples(8);
    ren->SetBackground(hexC(0x24282e).x, hexC(0x24282e).y, hexC(0x24282e).z);
    renPip->SetBackground(ren->GetBackground());

    // ---- 조명: 키라이트(섀도) · 림라이트 · 반구광(위/아래 2개로 근사) · 실내등 ----
    for (vtkRenderer* r : { ren.Get(), renPip.Get() }) r->AutomaticLightCreationOff();
    auto dirL = [](Vec3 pos, unsigned col, double I) {
        auto l = vtkSmartPointer<vtkLight>::New();
        l->SetLightTypeToSceneLight();
        l->PositionalOff();
        l->SetPosition(pos.x, pos.y, pos.z);
        l->SetFocalPoint(0, 0, 0);
        const Vec3 c = hexC(col);
        l->SetColor(c.x, c.y, c.z);
        l->SetIntensity(I);
        return l;
    };
    keyL = dirL({ 3.5, 7, -3 }, 0xfff6ea, 1);
    rimL = dirL({ -5, 3, 5 }, 0xcfe0ff, 1);
    hemiL = dirL({ 0, 10, 0 }, 0xdfe8ff, 1);
    hemiL2 = dirL({ 0, -10, 0 }, 0x1e1c1a, 1);
    cabinL = vtkSmartPointer<vtkLight>::New();
    cabinL->SetLightTypeToSceneLight();
    cabinL->PositionalOn();
    cabinL->SetConeAngle(180);
    cabinL->SetPosition(0, .95, 0);
    cabinL->SetFocalPoint(0, 0, 0);
    cabinL->SetColor(hexC(0xffe6c8).x, hexC(0xffe6c8).y, hexC(0xffe6c8).z);
    cabinL->SetAttenuationValues(0, 0, 1);
    for (vtkRenderer* r : { ren.Get(), renPip.Get() })
        for (vtkLight* l : { keyL.Get(), rimL.Get(), hemiL.Get(), hemiL2.Get(), cabinL.Get() }) r->AddLight(l);

    // ---- 렌더 패스: 섀도맵(베이커 → 그림자 적용) → 반투명 → 톤 매핑(ACES) ----
    {
        vtkNew<vtkShadowMapPass> shadows;
        shadows->GetShadowMapBakerPass()->SetResolution(2048);
        vtkNew<vtkTranslucentPass> trans;
        vtkNew<vtkRenderPassCollection> passes;
        passes->AddItem(shadows->GetShadowMapBakerPass());
        passes->AddItem(shadows);
        passes->AddItem(trans);
        vtkNew<vtkSequencePass> seq;
        seq->SetPasses(passes);
        vtkNew<vtkCameraPass> camP;
        camP->SetDelegatePass(seq);
        toneMain = vtkSmartPointer<vtkToneMappingPass>::New();
        toneMain->SetToneMappingType(vtkToneMappingPass::GenericFilmic);
        toneMain->SetGenericFilmicDefaultPresets();
        toneMain->SetUseACES(true);
        toneMain->SetDelegatePass(camP);
        ren->SetPass(toneMain);
    }
    {
        vtkNew<vtkLightsPass> lights;
        vtkNew<vtkOpaquePass> opaque;
        vtkNew<vtkTranslucentPass> trans;
        vtkNew<vtkRenderPassCollection> passes;
        passes->AddItem(lights);
        passes->AddItem(opaque);
        passes->AddItem(trans);
        vtkNew<vtkSequencePass> seq;
        seq->SetPasses(passes);
        vtkNew<vtkCameraPass> camP;
        camP->SetDelegatePass(seq);
        tonePip = vtkSmartPointer<vtkToneMappingPass>::New();
        tonePip->SetToneMappingType(vtkToneMappingPass::GenericFilmic);
        tonePip->SetGenericFilmicDefaultPresets();
        tonePip->SetUseACES(true);
        tonePip->SetDelegatePass(camP);
        renPip->SetPass(tonePip);
    }
    setupEnvironment();

    // ---- 시야 분석용 오프스크린 창 (차체=검정 / 유리 너머=흰색) ----
    visWin = vtkSmartPointer<vtkRenderWindow>::New();
    visWin->SetOffScreenRendering(1);
    visWin->SetSize(256, 256);
    visWin->SetMultiSamples(0);
    visRen = vtkSmartPointer<vtkRenderer>::New();
    visRen->SetBackground(1, 1, 1);
    visWin->AddRenderer(visRen);

    vtkCamera* cam = ren->GetActiveCamera();
    cam->SetViewAngle(40);
    renPip->GetActiveCamera()->SetViewAngle(72);
}

// ---- 스튜디오 환경맵: 그라데이션 돔 + 소프트박스 5개 (원본 PMREM 장면과 같은 배치) ----
void CabinScene::setupEnvironment()
{
    envTex = vtkSmartPointer<vtkTexture>::New();
    envTex->InterpolateOn();
    envTex->MipmapOn();
    updateEnvTexture();
    for (vtkRenderer* r : { ren.Get(), renPip.Get() })
    {
        r->UseImageBasedLightingOn();
        r->SetEnvironmentTexture(envTex, true);
        r->SetEnvironmentUp(0, 1, 0);
        r->SetEnvironmentRight(1, 0, 0);
    }
}

void CabinScene::updateEnvTexture()
{
    const double envK = .3 + ambPct / 100.0 * 1.4;
    const double k = night ? envK * .25 : envK;
    const int W = 512, H = 256;
    vtkNew<vtkImageData> img;
    img->SetDimensions(W, H, 1);
    vtkNew<vtkUnsignedCharArray> px;
    px->SetNumberOfComponents(3);
    px->SetNumberOfTuples(W * H);
    struct Panel { Vec3 c; double w, h; Vec3 col; bool overhead; };
    const Panel P[] = { { { 0, 22, 0 }, 26, 8, hexC(0xffffff), true }, { { 24, 9, -6 }, 5, 16, hexC(0xfff4e6), false },
                        { { -24, 9, 6 }, 5, 16, hexC(0xe6f0ff), false }, { { 0, 7, -26 }, 18, 3, hexC(0xffffff), false },
                        { { 0, 4, 26 }, 12, 2, hexC(0x9aa4b0), false } };
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x)
        {
            // 등장방형: u → 방위각, v → 고도 (VTK 규약: +Y 위, -Z 가 u=0.5 근처)
            const double phi = (x + .5) / W * 2 * PI, th = ((y + .5) / H - .5) * PI;
            const Vec3 d(std::sin(phi) * std::cos(th), std::sin(th), -std::cos(phi) * std::cos(th));
            const double t = clampd(d.y * .8 + .25, 0, 1);
            Vec3 c(.05 + .35 * t, .055 + .37 * t, .06 + .4 * t);
            double best = 1e9;
            for (const Panel& p : P)
            {
                Vec3 n, ax, ay;
                if (p.overhead) { n = { 0, -1, 0 }; ax = { 1, 0, 0 }; ay = { 0, 0, 1 }; }
                else
                {
                    n = (Vec3(0, p.c.y * .3, 0) - p.c).normalized();
                    ax = Vec3(0, 1, 0).cross(n).normalized();
                    ay = n.cross(ax);
                }
                const double dn = d.dot(n);
                if (std::abs(dn) < 1e-6) continue;
                const double tt = p.c.dot(n) / dn;
                if (tt <= 0 || tt > best) continue;
                const Vec3 q = d * tt - p.c;
                if (std::abs(q.dot(ax)) <= p.w / 2 && std::abs(q.dot(ay)) <= p.h / 2) { best = tt; c = { toLin(p.col.x), toLin(p.col.y), toLin(p.col.z) }; }
            }
            auto enc = [](double v) { v = clampd(v, 0, 1); return 255.0 * (v <= .0031308 ? v * 12.92 : 1.055 * std::pow(v, 1 / 2.4) - .055); };
            px->SetTuple3(y * W + x, enc(c.x * k), enc(c.y * k), enc(c.z * k));
        }
    img->GetPointData()->SetScalars(px);
    envTex->SetInputData(img);
    envTex->Modified();
}

Obj* CabinScene::addObj(const std::string& name, const Mesh& m, const std::string& mat, Kind kind, SNode* node, const Mat4& off)
{
    return addPoly(name, m.toPolyData(), mat, kind, node, off);
}

Obj* CabinScene::addPoly(const std::string& name, vtkSmartPointer<vtkPolyData> pd, const std::string& mat, Kind kind, SNode* node, const Mat4& off)
{
    objs.push_back(std::make_unique<Obj>());
    Obj* o = objs.back().get();
    o->name = name;
    o->mat = mat;
    o->kind = kind;
    o->node = node ? node : world;
    o->offset = off;
    o->poly = pd;
    auto mk = [&](vtkSmartPointer<vtkActor>& a) {
        a = vtkSmartPointer<vtkActor>::New();
        vtkNew<vtkPolyDataMapper> mp;
        mp->SetInputData(pd);
        mp->ScalarVisibilityOff();
        a->SetMapper(mp);
    };
    mk(o->actor);
    if (kind == Kind::Helper)
    {
        if (name == "ReachEnvelope") ren->AddActor(o->actor);
        else renHelp->AddActor(o->actor);
    }
    else
    {
        ren->AddActor(o->actor);
        mk(o->pipActor);
        renPip->AddActor(o->pipActor);
    }
    if (kind == Kind::Car || kind == Kind::Part)
    {
        mk(o->visActor);
        o->visActor->GetProperty()->LightingOff();
        o->visActor->GetProperty()->SetColor(0, 0, 0);
        visRen->AddActor(o->visActor);
    }
    applyMaterial(o);
    return o;
}

void CabinScene::applyMaterial(Obj* o)
{
    if (o->name == "ReachEnvelope") return;   // 프레넬 셰이더 전용 설정 유지
    const MatDef& d = mats[o->mat];
    for (vtkActor* a : { o->actor.Get(), o->pipActor.Get() })
    {
        if (!a) continue;
        vtkProperty* p = a->GetProperty();
        auto* mp = vtkPolyDataMapper::SafeDownCast(a->GetMapper());
        Vec3 c = d.color;
        if (o->tint.x >= 0) c = o->kind == Kind::Helper ? o->tint : c.lerp(o->tint, .55);
        if (d.unlit || o->kind == Kind::Helper)
        {
            // 발광체: 조명 영향 없이 단색 (섀도맵 패스와 호환되도록 앰비언트 100%로 표현)
            p->SetInterpolationToGouraud();
            p->LightingOn();
            p->SetAmbient(1);
            p->SetDiffuse(0);
            p->SetSpecular(0);
            p->SetColor(c.x, c.y, c.z);
            p->SetAmbientColor(c.x, c.y, c.z);
        }
        else
        {
            p->SetInterpolationToPBR();
            p->LightingOn();
            p->SetAmbient(0);
            p->SetDiffuse(1);
            p->SetColor(c.x, c.y, c.z);
            p->SetMetallic(d.metallic);
            p->SetRoughness(d.roughness);
            if (d.coat > 0) { p->SetCoatStrength(d.coat); p->SetCoatRoughness(.06); p->SetCoatColor(1, 1, 1); }
        }
        p->SetOpacity(d.opacity);
        if (mp)
        {
            if (d.vertexColors) { mp->ScalarVisibilityOn(); mp->SetColorModeToDirectScalars(); mp->SetScalarModeToUsePointData(); }
            else mp->ScalarVisibilityOff();
        }
    }
}

std::vector<Obj*> CabinScene::byKind(Kind k) const
{
    std::vector<Obj*> v;
    for (const auto& o : objs) if (o->kind == k && !o->hidden) v.push_back(o.get());
    return v;
}
std::vector<Obj*> CabinScene::carObjs() const { return byKind(Kind::Car); }

// 장면 그래프 → VTK 액터 행렬 · 표시 동기화
void CabinScene::syncActors()
{
    const bool eye = view == "eye";
    for (const auto& up : objs)
    {
        Obj* o = up.get();
        const Mat4 M = o->worldM();
        const bool sh = o->shown();
        setMatrix(o->actor, M);
        bool mainVis = sh;
        if (eye && o->headPart) mainVis = false;
        o->actor->SetVisibility(mainVis);
        if (o->pipActor) { setMatrix(o->pipActor, M); o->pipActor->SetVisibility(sh && !o->headPart && view != "eye"); }
        if (o->visActor) { setMatrix(o->visActor, M); o->visActor->SetVisibility(!o->hidden); }
    }
}

// ---- 클리핑: 루프 컷어웨이(y ≤ 1.02 m) + 단면 평면 ----
void CabinScene::applyCut()
{
    const double v = cutPos;
    secOn = cutAxis != "none";
    if (cutAxis == "x") { secP->SetNormal(-1, 0, 0); secP->SetOrigin(v * .9, 0, 0); }
    else if (cutAxis == "z") { secP->SetNormal(0, 0, 1); secP->SetOrigin(0, 0, 2 * v); }
    else if (cutAxis == "y") { secP->SetNormal(0, -1, 0); secP->SetOrigin(0, .6 + v * .5, 0); }
    applyClip();
}

void CabinScene::applyClip()
{
    const bool roof = roofCut && view != "eye";
    for (const auto& up : objs)
    {
        Obj* o = up.get();
        const bool carLike = o->kind == Kind::Car || o->kind == Kind::Glass || o->kind == Kind::Part;
        const bool man = o->kind == Kind::Manikin;
        if (!carLike && !man) continue;
        auto* m1 = o->actor->GetMapper();
        m1->RemoveAllClippingPlanes();
        if (carLike && roof) m1->AddClippingPlane(roofP);
        if (secOn) m1->AddClippingPlane(secP);
        if (o->pipActor)
        {
            auto* m2 = o->pipActor->GetMapper();
            m2->RemoveAllClippingPlanes();
            if (secOn) m2->AddClippingPlane(secP);   // 탑승자 시점은 루프를 자르지 않음
        }
    }
}

void CabinScene::applyTrim(int i)
{
    trimI = i;
    const TrimDef& t = trims()[i];
    mats["paint"].color = hexC(t.paint);
    mats["seat"].color = hexC(t.seat);
    mats["soft"].color = hexC(t.seat);
    mats["trim"].color = hexC(t.dash);
    mats["dash"].color = hexC(t.dash);
    mats["amb"].color = hexC(t.amb);
    for (const auto& o : objs) applyMaterial(o.get());
}

void CabinScene::applyLight()
{
    // 원본(Three.js) 값 × π : Three.js 비물리 조명 모드의 강도 규약을 VTK PBR(물리 단위)로 환산
    const double K = PI;
    keyL->SetIntensity(night ? 0 : 2.4 * K * .55);
    rimL->SetIntensity(night ? .05 * K : .8 * K * .5);
    hemiL->SetIntensity(night ? .04 * K * .5 : .35 * K * .5);
    hemiL2->SetIntensity(night ? 0 : .35 * K * .2);
    cabinL->SetIntensity(night ? 2.2 * K * .35 : 0);
    const Vec3 bg = hexC(night ? 0x07090c : 0x24282e);
    ren->SetBackground(bg.x, bg.y, bg.z);
    renPip->SetBackground(bg.x, bg.y, bg.z);
    toneMain->SetExposure(night ? 1.3f * 1.4f : 1.4f);
    tonePip->SetExposure(night ? 1.3f * 1.4f : 1.4f);
    updateEnvTexture();
}

// ---- 카메라 ----
void CabinScene::setView(const std::string& v)
{
    view = v;
    if (v == "ext") { goal.th = 2.4; goal.ph = 1.12; goal.r = 7.2; goal.tgt = { 0, .55, 0 }; }
    else if (v == "side") { goal.th = PI / 2; goal.ph = 1.45; goal.r = 6.4; goal.tgt = { 0, .55, 0 }; }
    else if (v == "top") { goal.th = 0; goal.ph = .02; goal.r = 5.6; goal.tgt = { 0, .5, 0 }; }
    else { lookYaw = 0; lookPitch = -.08; }
    applyClip();
}

void CabinScene::orbitDrag(double dx, double dy)
{
    goal.th -= dx * .006;
    goal.ph = clampd(goal.ph - dy * .005, .02, 1.55);
}

void CabinScene::panDrag(double dx, double dy)
{
    vtkCamera* c = ren->GetActiveCamera();
    double vu[3], dop[3];
    c->GetViewUp(vu);
    c->GetDirectionOfProjection(dop);
    const Vec3 up(vu[0], vu[1], vu[2]), f(dop[0], dop[1], dop[2]);
    const Vec3 right = f.cross(up).normalized();
    const Vec3 upv = right.cross(f).normalized();
    goal.tgt = goal.tgt.addScaled(right, -dx * .003 * orb.r / 5).addScaled(upv, dy * .003 * orb.r / 5);
}

void CabinScene::wheel(int s) { goal.r = clampd(goal.r * (1 + s * .1), .6, 16); }

void CabinScene::resize(int w, int h, double r)
{
    vw = std::max(1, w);
    vh = std::max(1, h);
    dpr = r;
    const double W = 380 * dpr, H = 230 * dpr, x = 14 * dpr, y = 14 * dpr;
    renPip->SetViewport(x / vw, y / vh, std::min(1.0, (x + W) / vw), std::min(1.0, (y + H) / vh));
}

void CabinScene::tick(double dt)
{
    clock += dt;
    for (int i = int(anims.size()) - 1; i >= 0; --i)
    {
        Anim& a = anims[i];
        a.t = std::min(1.0, a.t + dt * 4);
        a.p->setPos(a.from.lerp(a.to, smoothstep01(a.t)));
        if (a.t >= 1)
        {
            auto cb = a.cb;
            anims.erase(anims.begin() + i);
            if (cb) cb();
        }
    }
    if (view != "eye")
    {
        const double k = std::min(1.0, dt * 8);
        orb.th += (goal.th - orb.th) * k;
        orb.ph += (goal.ph - orb.ph) * k;
        orb.r += (goal.r - orb.r) * k;
        orb.tgt = orb.tgt.lerp(goal.tgt, k);
    }
    if (visDirty && (visT += dt) > .3) { visT = 0; visDirty = false; visionPass(); }
}

void CabinScene::render()
{
    if (!rw) return;
    vtkCamera* cam = ren->GetActiveCamera();
    const bool eye = view == "eye";
    if (eye && pose.valid)
    {
        const Vec3 d(std::sin(lookYaw) * std::cos(lookPitch), std::sin(lookPitch), -std::cos(lookYaw) * std::cos(lookPitch));
        cam->SetPosition(pose.eye.x, pose.eye.y, pose.eye.z);
        cam->SetFocalPoint(pose.eye.x + d.x, pose.eye.y + d.y, pose.eye.z + d.z);
        cam->SetViewUp(0, 1, 0);
        cam->SetViewAngle(eyeFov);
    }
    else
    {
        const Vec3 p(orb.tgt.x + orb.r * std::sin(orb.ph) * std::sin(orb.th), orb.tgt.y + orb.r * std::cos(orb.ph),
                     orb.tgt.z + orb.r * std::sin(orb.ph) * std::cos(orb.th));
        cam->SetPosition(p.x, p.y, p.z);
        cam->SetFocalPoint(orb.tgt.x, orb.tgt.y, orb.tgt.z);
        if (orb.ph < .05) cam->SetViewUp(0, 0, -1);
        else cam->SetViewUp(0, 1, 0);
        cam->OrthogonalizeViewUp();
        cam->SetViewAngle(40);
    }
    cam->SetClippingRange(.02, 200);

    // 탑승자 PiP: 눈 위치에서 전방 6° 아래를 바라봄
    if (pose.valid)
    {
        vtkCamera* ec = renPip->GetActiveCamera();
        ec->SetPosition(pose.eye.x, pose.eye.y, pose.eye.z);
        ec->SetFocalPoint(pose.eye.x, pose.eye.y - std::tan(6 * D2R), pose.eye.z - 1);
        ec->SetViewUp(0, 1, 0);
        ec->SetViewAngle(72);
        ec->SetClippingRange(.02, 200);
    }
    renPip->SetDraw(!eye);
    for (auto& [k, o] : jointBalls) o->visible = !eye && pose.valid && pose.pts.count(k);
    for (auto& a : dimActors) a->SetVisibility(showDim && !eye);
    syncActors();
    rw->Render();
}

std::string CabinScene::pipLabel() const
{
    return "탑승자 시점 · " + cur.pct + " · " + seats.at(cur.seat).name;
}

bool CabinScene::worldToScreen(const Vec3& p, double& sx, double& sy) const
{
    vtkCamera* cam = ren->GetActiveCamera();
    double pos[3], fp[3];
    cam->GetPosition(pos);
    cam->GetFocalPoint(fp);
    const Vec3 dir = (Vec3(fp[0], fp[1], fp[2]) - Vec3(pos[0], pos[1], pos[2])).normalized();
    if ((p - Vec3(pos[0], pos[1], pos[2])).dot(dir) <= 0) return false;
    ren->SetWorldPoint(p.x, p.y, p.z, 1);
    ren->WorldToDisplay();
    double d[3];
    ren->GetDisplayPoint(d);
    sx = d[0] / dpr;
    sy = (vh - d[1]) / dpr;
    return true;
}

bool CabinScene::screenRay(int x, int y, Vec3& o, Vec3& d) const
{
    const double dx = x * dpr, dy = vh - y * dpr;
    double a[4], b[4];
    ren->SetDisplayPoint(dx, dy, 0);
    ren->DisplayToWorld();
    ren->GetWorldPoint(a);
    ren->SetDisplayPoint(dx, dy, 1);
    ren->DisplayToWorld();
    ren->GetWorldPoint(b);
    if (a[3] == 0 || b[3] == 0) return false;
    o = Vec3(a[0] / a[3], a[1] / a[3], a[2] / a[3]);
    d = (Vec3(b[0] / b[3], b[1] / b[3], b[2] / b[3]) - o).normalized();
    return true;
}


void CabinScene::build(const std::function<void(const std::string&)>& progress)
{
    progress("스튜디오 · 조명");
    buildStudio();
    progress("차량 모델 생성 (로프트 곡면)");
    buildSedan();
    buildHelpers();
    progress("인체 모델 (스키닝 메시)");
    loadAvatar("man", ":/res/man.glb");
    loadAvatar("woman", ":/res/woman.glb");
    buildDummy();
    // 그림자: 섀도맵 패스가 불투명 물체 전체를 그림자 생성(occluder) · 수신(receiver) 대상으로 처리
    applyTrim(0);
    applyLight();
    applyCut();
}
