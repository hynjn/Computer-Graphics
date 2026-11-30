// Ergo.cpp - 착석 자세 생성(IK) · 머리/무릎 여유(레이캐스트) · 관절 각도 판정 · 도달 평가
#include "CabinScene.h"

#include <vtkActor.h>
#include <vtkCellArray.h>
#include <vtkCellLocator.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderer.h>
#include <vtkShaderProperty.h>

#include <sstream>

namespace
{
constexpr double FLOOR = .24;
constexpr double BASE_RC = 24;
struct PctDef { double H; const char* sex; };
const std::map<std::string, PctDef> PCT = { { "AF05", { 1.517, "woman" } }, { "AM50", { 1.753, "man" } }, { "AM95", { 1.871, "man" } } };
Vec3 colOf(const std::string& st)
{
    if (st == "ok") return { 0x3f / 255.0, 0xb9 / 255.0, 0x50 / 255.0 };
    if (st == "wa") return { 0xd2 / 255.0, 0x99 / 255.0, 0x22 / 255.0 };
    return { 0xf8 / 255.0, 0x51 / 255.0, 0x49 / 255.0 };
}
std::string fmt0(double v) { std::ostringstream s; s << std::lround(v); return s.str(); }

struct LegIK { Vec3 knee, ankle; bool ok; };
LegIK legIK(const Vec3& hip, const Vec3& ankleT, double L1, double L2)
{
    const double dF = -(ankleT.z - hip.z), dY = ankleT.y - hip.y;
    double d = std::hypot(dF, dY);
    const bool ok = d <= (L1 + L2) * .999;
    d = std::min(d, (L1 + L2) * .999);
    const double phi = std::atan2(dY, dF);
    const double al = std::acos(clampd((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d), -1, 1));
    const double ta = phi + al;
    return { hip + Vec3(0, std::sin(ta) * L1, -std::cos(ta) * L1), hip + Vec3(0, dY, -dF).normalized() * d, ok };
}
struct ArmIK { Vec3 elb, wr, dir; double dist, max; };
ArmIK armIK(const Vec3& sho, const Vec3& T, double L1, double L2, double hand, double side)
{
    const double dist = sho.distanceTo(T);
    const Vec3 dir = (T - sho).normalized();
    const double d = std::min(std::max(.05, dist - hand), (L1 + L2) * .999);
    const double a = (L1 * L1 + d * d - L2 * L2) / (2 * d), h = std::sqrt(std::max(0.0, L1 * L1 - a * a));
    Vec3 pole(side * .6, -1, .35);
    pole = (pole - dir * pole.dot(dir)).normalized();
    return { sho + dir * a + pole * h, sho + dir * d, dir, dist, L1 + L2 + hand };
}
// 발: 정강이 방향에서 약 100° 꺾인 방향(페달·발판 자세), 발끝이 바닥 아래로 내려가지 않게 제한
Vec3 footDir(const Vec3& knee, const Vec3& ankle)
{
    Vec3 f = applyAxisAngle((knee - ankle).normalized(), { 1, 0, 0 }, -100 * D2R);
    if (f.y < -.25) f.y = -.25;
    return f.normalized();
}
struct JDef { const char* k; const char* n; int c0, c1, r0, r1; };
const JDef JDEF[] = { { "hip", "엉덩이 (몸통-허벅지)", 90, 115, 60, 180 }, { "knee", "무릎", 99, 138, 45, 180 }, { "ankle", "발목", 80, 113, 70, 140 },
                      { "elbow", "팔꿈치", 80, 165, 30, 180 }, { "shoulder", "어깨 굴곡", 0, 50, -50, 180 }, { "neck", "목 굴곡", 0, 25, -60, 45 } };
const std::map<std::string, std::vector<std::string>> JMAP = { { "hip", { "hipl", "hipr" } }, { "knee", { "knel", "kner" } }, { "ankle", { "ankl", "ankr" } },
                                                               { "elbow", { "elbl", "elbr" } }, { "shoulder", { "shol", "shor" } }, { "neck", { "nek" } } };
std::string judge(double v, const JDef& d)
{
    if (v < d.r0 || v > d.r1) return "ng";
    if (v < d.c0 || v > d.c1) return "wa";
    return "ok";
}
Mat4 segM(const Vec3& a, const Vec3& b)
{
    const Vec3 d = b - a;
    return Mat4::compose((a + b) * .5, Quat::fromUnitVectors({ 0, 1, 0 }, d.normalized()), { 1, d.length(), 1 });
}
}

Vec3 CabinScene::heelFor(const Vec3& hp, double th, double sh, double ankH) const
{
    return { hp.x, FLOOR + ankH * 1.05, hp.z - (.58 + .3 * cur.foot) * (th + sh) };
}

bool CabinScene::reachTarget(Vec3& out) const
{
    const Seat& S = seats.at(cur.seat);
    const bool front = S.hp0.z < .3;
    if (cur.reach == "steer") out = RT.at("steer") + Vec3(-.15, .04, -.03);
    else if (cur.reach == "display") out = RT.at("display");
    else if (cur.reach == "handle") out = front ? (S.hp.x <= 0 ? RT.at("handleL") : RT.at("handleR")) : (S.hp.x <= 0 ? RT.at("handleRL") : RT.at("handleRR"));
    else if (cur.reach == "buckle") out = { S.hp.x + (S.hp.x > 0 ? -.24 : .24), S.hp.y - .04, S.hp.z + .02 };
    else return false;
    return true;
}

void CabinScene::placeSeats()
{
    for (auto& [k, S] : seats)
    {
        const bool sel = k == cur.seat;
        S.hp = S.hp0 + (sel ? Vec3(0, seatState.height / 1000, seatState.track / 1000) : Vec3());
        S.rc = sel ? seatState.recline : BASE_RC;
        S.g->local = Mat4::compose(S.hp, Quat(), { 1, 1, 1 });
        S.back->local = Mat4::compose({ 0, -.05, .11 }, Quat::axisAngle({ 1, 0, 0 }, S.rc * D2R), { 1, 1, 1 });
        if (S.leg)
            S.leg->offset = Mat4::compose({ S.hp.x, (S.hp.y - .29 + FLOOR) / 2, S.hp.z - .15 }, Quat(), { 1, std::max(.2, (S.hp.y - .29 - FLOOR) / .1), 1 });
    }
}

// ---- 실제 인체(스키닝 메시) 자세 ----
void CabinScene::solveHuman()
{
    Avatar* A = avatars[PCT.at(cur.pct).sex].get();
    if (avatar && avatar != A) for (Obj* o : avatar->objs) o->visible = false;
    avatar = A;
    for (Obj* o : A->objs) o->visible = cur.rep == "human";
    const double s = PCT.at(cur.pct).H / A->H;
    const Seat& S = seats[cur.seat];
    const Vec3 hp = S.hp;
    A->nodes = A->rest;
    A->rootScale = s;
    A->rootRot = Quat::axisAngle({ 0, 1, 0 }, PI);
    A->rootPos = {};
    A->updateWorld();
    auto wp = [&](const std::string& n) { return A->wp(n); };
    auto align = [&]() {
        A->updateWorld();
        const Vec3 m = (wp("lThigh") + wp("rThigh")) * .5;
        A->rootPos += hp - m;
        A->updateWorld();
    };
    align();
    const double beta = (S.rc + 1) * D2R;
    const Vec3 up(0, std::cos(beta), std::sin(beta)), fwd(0, -std::sin(beta), -std::cos(beta));
    const double hb = beta * .3;
    const Vec3 hup(0, std::cos(hb), std::sin(hb));
    // 몸통: 척추 체인을 등받이 각에 맞춰 정렬 (머리는 덜 기울여 시선 유지)
    auto spine = [&](const Vec3& u) {
        const std::vector<std::tuple<std::string, std::string, Vec3>> ch = { { "abdomen", "abdomen2", u }, { "abdomen2", "chest", u },
            { "chest", "neck", u.lerp(hup, .3).normalized() }, { "neck", "head", hup }, { "head", "End_head", hup } };
        for (const auto& [b, c, v] : ch) A->aimBone(b, c, wp(b) + v);
    };
    spine(up);
    align();
    std::map<std::string, double> L;
    for (const auto& [k, v] : A->L) L[k] = v * s;
    Pose P;
    P.valid = true;
    // 다리
    for (const std::string sd : { "l", "r" })
    {
        const Vec3 hip = wp(sd + "Thigh");
        Vec3 heel = heelFor(hp, L["th"], L["sh"], L["ankH"]);
        heel.x = hip.x;
        const LegIK ik = legIK(hip, heel, L["th"], L["sh"]);
        A->aimBone(sd + "Thigh", sd + "Shin", ik.knee);
        A->aimBone(sd + "Shin", sd + "Foot", ik.ankle);
        const Vec3 an = wp(sd + "Foot");
        A->aimBone(sd + "Foot", sd + "Toes", an + footDir(wp(sd + "Shin"), an) * L["foot"]);
        if (sd == "r")
        {
            const Vec3 kn = wp("rShin"), ak = wp("rFoot"), to = wp("rToes");
            P.J["hip"] = angleDeg(up, kn - hip);
            P.J["knee"] = angleDeg(hip - kn, ak - kn);
            P.J["ankle"] = angleDeg(kn - ak, to - ak);
            P.footOk = ik.ok;
            P.knee = kn;
        }
        P.pts["hip" + sd] = hip;
        P.pts["kne" + sd] = wp(sd + "Shin");
        P.pts["ank" + sd] = wp(sd + "Foot");
    }
    // 팔 (팔만으로 닿지 않으면 상체를 최대 30°까지 숙여 확장 도달 - SAE J287 확장 도달 개념)
    Vec3 tgt;
    const bool hasT = reachTarget(tgt);
    const double side = hasT ? (tgt.x > hp.x ? 1 : -1) : 1;
    int lean = 0;
    if (hasT)
    {
        const double maxR = L["ua"] + L["fa"] + L["hand"];
        std::string shN = "r";
        for (const std::string n : { "l", "r" })
        {
            const double d = wp(n + "Shldr").x - hp.x;
            if ((d > 0 ? 1 : d < 0 ? -1 : 0) == side) { shN = n; break; }
        }
        for (lean = 0; lean <= 30; lean += 2)
        {
            const double b2 = beta - lean * D2R;
            spine(Vec3(0, std::cos(b2), std::sin(b2)));
            if (wp(shN + "Shldr").distanceTo(tgt) <= maxR * .97) break;
        }
        lean = std::min(lean, 30);
    }
    for (int sd : { -1, 1 })
    {
        const std::string n = sd < 0 ? "l" : "r";   // 아바타는 180° 회전 → 모델의 l(왼쪽)은 월드 +x 쪽
        const Vec3 sho = wp(n + "Shldr");
        const double dx = sho.x - hp.x;
        const double sideW = dx > 0 ? 1 : dx < 0 ? -1 : sd;
        const bool active = hasT && sideW == side;
        const Vec3 T = active ? tgt : P.pts["kne" + n].lerp(P.pts["hip" + n], .12) + Vec3(0, .075 * s, 0);   // 두 손을 무릎 위에
        const ArmIK ik = armIK(sho, T, L["ua"], L["fa"], L["hand"], sideW);
        A->aimBone(n + "Shldr", n + "ForeArm", ik.elb);
        A->aimBone(n + "ForeArm", n + "Hand", ik.wr);
        A->aimBone(n + "Hand", n + "Mid3", ik.wr + ik.dir * L["hand"]);
        P.pts["sho" + n] = sho;
        P.pts["elb" + n] = ik.elb;
        if (active || (!hasT && sideW > 0))
        {
            P.J["elbow"] = angleDeg(sho - ik.elb, ik.wr - ik.elb);
            const Vec3 u = (ik.elb - sho).normalized();
            P.J["shoulder"] = std::atan2(u.dot(fwd), u.dot(-up)) * R2D;
        }
        if (active) { P.hasReach = true; P.rDist = ik.dist; P.rMax = ik.max; P.rSho = sho; P.lean = lean; }
    }
    P.J["neck"] = (beta - hb) * R2D;
    P.eye = (wp("EL") + wp("ER")) * .5;
    P.headTop = wp("End_head") + Vec3(0, .012 * s, 0);
    P.pts["nek"] = wp("neck");
    P.s = s;
    P.up = up;
    P.fwd = fwd;
    pose = P;
    A->skin();
    const Mat4 hw = A->nodes[A->idx.at("head")].world;
    A->headShell->offset = hw * A->shellOff;
    A->headNeck->offset = hw * A->neckOff;
}

// ---- 충돌 더미(파라메트릭) ----
void CabinScene::buildDummy()
{
    const double s = PCT.at(cur.pct).H / 1.753;
    if (!dummyRoot) dummyRoot = newNode(world);
    auto put = [&](const std::string& k, const Mesh& m, const std::string& mat) {
        if (!seg.count(k))
        {
            segN[k] = newNode(dummyRoot);
            seg[k] = addObj("Dummy_" + k, m, mat, Kind::Manikin, segN[k]);
        }
        else seg[k]->poly->DeepCopy(m.toPolyData());
    };
    auto cap = [&](double r) { return Geom::cylinder(r, r, 1, 18, true); };
    auto ball = [&](double r) { return Geom::sphere(r, 20, 14); };
    put("torso", cap(.13 * s), "dummy");
    put("pelvis", ball(.15 * s), "dummy");
    put("chest", ball(.15 * s), "dummy");
    put("neck", cap(.045 * s), "dummyDark");
    put("head", ball(.105 * s), "dummy");
    put("visor", ball(.03 * s), "dummyDark");
    for (const std::string n : { "l", "r" })
    {
        put("ua" + n, cap(.045 * s), "dummy");
        put("fa" + n, cap(.038 * s), "dummy");
        put("hd" + n, ball(.045 * s), "dummyDark");
        put("th" + n, cap(.075 * s), "dummy");
        put("sh" + n, cap(.055 * s), "dummy");
        put("ft" + n, Geom::box(.09 * s, .07 * s, .26 * s), "dummyDark");
    }
    seg["head"]->headPart = seg["visor"]->headPart = true;
}

void CabinScene::solveDummy()
{
    const double s = PCT.at(cur.pct).H / 1.753, H = PCT.at(cur.pct).H;
    const Seat& S = seats[cur.seat];
    const Vec3 hp = S.hp;
    const double torso = .288 * H, eyeUp = .105 * H, ua = .186 * H, fa = .146 * H, hand = .05 * H, th = .245 * H, sh = .246 * H,
                 ankH = .039 * H, foot = .152 * H, shW = .1 * H, hipW = .05 * H;
    const double beta0 = (S.rc + 1) * D2R;
    Vec3 tgt0;
    const bool has0 = reachTarget(tgt0);
    int lean = 0;
    if (has0)
    {
        const double sd0 = tgt0.x > hp.x ? 1 : -1;
        for (lean = 0; lean <= 30; lean += 2)
        {
            const double b = beta0 - lean * D2R;
            const Vec3 shp = hp + Vec3(0, std::cos(b), std::sin(b)) * torso + Vec3(sd0 * shW, 0, 0);
            if (shp.distanceTo(tgt0) <= (ua + fa + hand) * .97) break;
        }
        lean = std::min(lean, 30);
    }
    const double beta = beta0 - lean * D2R;
    const Vec3 up(0, std::cos(beta), std::sin(beta)), fwd(0, -std::sin(beta), -std::cos(beta));
    const Vec3 shC = hp + up * torso;
    const double hb = beta0 * .35;
    const Vec3 hup(0, std::cos(hb), std::sin(hb));
    const Vec3 nb = hp + up * (torso * 1.04);
    const Vec3 eye = nb + hup * eyeUp + Vec3(0, 0, -.075 * s);
    const Vec3 headC = eye + hup * (.03 * s) + Vec3(0, 0, .07 * s);
    auto set = [&](const std::string& k, const Mat4& m) { segN[k]->local = m; };
    set("torso", segM(hp + up * .05, shC));
    set("pelvis", Mat4::compose(hp, Quat(), { 1.15, .7, .9 }));
    set("chest", Mat4::compose(hp + up * (torso * .72), Quat::fromUnitVectors({ 0, 1, 0 }, up), { 1.25, 1, .85 }));
    set("neck", segM(shC, nb + hup * (.06 * s)));
    set("head", Mat4::compose(headC, Quat::fromUnitVectors({ 0, 1, 0 }, hup), { .88, 1.12, 1.02 }));
    set("visor", Mat4::compose(eye + Vec3(0, 0, -.02 * s), Quat(), { 3.6, .9, .6 }));
    Pose P;
    P.valid = true;
    for (int sd : { -1, 1 })
    {
        const std::string n = sd < 0 ? "l" : "r";
        const Vec3 hip = hp + Vec3(sd * hipW, 0, 0);
        Vec3 heel = heelFor(hp, th, sh, ankH);
        heel.x = hip.x;
        const LegIK ik = legIK(hip, heel, th, sh);
        set("th" + n, segM(hip, ik.knee));
        set("sh" + n, segM(ik.knee, ik.ankle));
        const Vec3 fd = footDir(ik.knee, ik.ankle);
        const Vec3 fp = ik.ankle + Vec3(0, -ankH * .55, 0) + fd * (foot * .35);
        // Object3D.lookAt: 로컬 +Z 가 목표 방향
        const Vec3 z = fd, x = Vec3(0, 1, 0).cross(z).normalized(), y = z.cross(x);
        Mat4 m;
        m.e = { x.x, x.y, x.z, 0, y.x, y.y, y.z, 0, z.x, z.y, z.z, 0, fp.x, fp.y, fp.z, 1 };
        set("ft" + n, m);
        P.pts["hip" + n] = hip;
        P.pts["kne" + n] = ik.knee;
        P.pts["ank" + n] = ik.ankle;
        if (sd > 0)
        {
            P.J["hip"] = angleDeg(up, ik.knee - hip);
            P.J["knee"] = angleDeg(hip - ik.knee, ik.ankle - ik.knee);
            P.J["ankle"] = angleDeg(ik.knee - ik.ankle, fd);
            P.footOk = ik.ok;
            P.knee = ik.knee;
        }
    }
    Vec3 tgt;
    const bool hasT = reachTarget(tgt);
    const double side = hasT ? (tgt.x > hp.x ? 1 : -1) : 1;
    for (int sd : { -1, 1 })
    {
        const std::string n = sd < 0 ? "l" : "r";
        const Vec3 sho = shC + Vec3(sd * shW, -.02 * s, 0);
        const bool active = hasT && sd == side;
        const Vec3 T = active ? tgt : P.pts["kne" + n].lerp(P.pts["hip" + n], .12) + Vec3(0, .1 * s, 0);
        const ArmIK ik = armIK(sho, T, ua, fa, hand, sd);
        set("ua" + n, segM(sho, ik.elb));
        set("fa" + n, segM(ik.elb, ik.wr));
        set("hd" + n, Mat4::compose(ik.wr + ik.dir * (hand * .5), Quat(), { .8, .8, 1.5 }));
        P.pts["sho" + n] = sho;
        P.pts["elb" + n] = ik.elb;
        if (active || (!hasT && sd > 0))
        {
            P.J["elbow"] = angleDeg(sho - ik.elb, ik.wr - ik.elb);
            const Vec3 u = (ik.elb - sho).normalized();
            P.J["shoulder"] = std::atan2(u.dot(fwd), u.dot(-up)) * R2D;
        }
        if (active) { P.hasReach = true; P.rDist = ik.dist; P.rMax = ik.max; P.rSho = sho; P.lean = lean; }
    }
    P.J["neck"] = (beta - hb) * R2D;
    P.pts["nek"] = shC;
    P.eye = eye;
    P.headTop = headC + hup * (.118 * s);
    P.s = s;
    P.up = up;
    P.fwd = fwd;
    pose = P;
}

// ---- 보조 표시: 관절 점 · 도달 범위 구(프레넬 셰이더) · 목표 표시 ----
void CabinScene::buildHelpers()
{
    for (const char* k : { "hipl", "hipr", "knel", "kner", "ankl", "ankr", "elbl", "elbr", "shol", "shor", "nek" })
        jointBalls[k] = addObj(std::string("Joint_") + k, Geom::sphere(.015, 16, 12), "helper", Kind::Helper, world);
    envSphere = addObj("ReachEnvelope", Geom::sphere(1, 48, 32), "helper", Kind::Helper, world);
    {
        vtkProperty* p = envSphere->actor->GetProperty();
        p->SetInterpolationToPhong();
        p->LightingOn();
        p->SetOpacity(.5);   // 반투명 패스에서 그리도록 (실제 알파는 셰이더에서 결정)
        envSphere->actor->GetShaderProperty()->AddFragmentShaderReplacement("//VTK::Light::Impl", true,
            "//VTK::Light::Impl\n"
            "  {\n"
            "    // 프레넬 항: 법선과 시선이 수직에 가까울수록 1 → 윤곽만 진하게\n"
            "    vec3 fN = normalize(normalVCVSOutput);\n"
            "    vec3 fV = normalize(-vertexVC.xyz);\n"
            "    float fr = pow(max(1.0 - abs(dot(fN, fV)), 0.0), 2.5);\n"
            "    gl_FragData[0] = vec4(diffuseColorUniform, 0.04 + 0.5 * fr);\n"
            "  }\n",
            false);
    }
    tgtMark = addObj("ReachTarget", Geom::sphere(.02, 16, 12), "helper", Kind::Helper, world);
}

void CabinScene::clearDims()
{
    for (auto& a : dimActors) renHelp->RemoveActor(a);
    dimActors.clear();
    dims.clear();
}

void CabinScene::dimLine(const Vec3& a, const Vec3& b, const std::string& txt, const std::string& st)
{
    const Vec3 c = colOf(st);
    vtkNew<vtkPoints> pts;
    pts->InsertNextPoint(a.x, a.y, a.z);
    pts->InsertNextPoint(b.x, b.y, b.z);
    vtkNew<vtkCellArray> ln;
    const vtkIdType ids[2] = { 0, 1 };
    ln->InsertNextCell(2, ids);
    vtkNew<vtkPolyData> pd;
    pd->SetPoints(pts);
    pd->SetLines(ln);
    auto mkActor = [&](vtkPolyData* d, const Mat4* m) {
        auto act = vtkSmartPointer<vtkActor>::New();
        vtkNew<vtkPolyDataMapper> mp;
        mp->SetInputData(d);
        act->SetMapper(mp);
        act->GetProperty()->LightingOff();
        act->GetProperty()->SetColor(c.x, c.y, c.z);
        act->GetProperty()->SetLineWidth(1.6f);
        if (m) act->SetPosition(m->position().x, m->position().y, m->position().z);
        renHelp->AddActor(act);
        dimActors.push_back(act);
    };
    mkActor(pd, nullptr);
    static vtkSmartPointer<vtkPolyData> tip = Geom::sphere(.008, 8, 6).toPolyData();
    for (const Vec3& p : { a, b }) { const Mat4 m = Mat4::translation(p); mkActor(tip, &m); }
    dims.push_back({ (a + b) * .5, txt, st });
}

CabinScene::CastHit CabinScene::cast(const Vec3& o, const Vec3& dirIn, const std::vector<Obj*>& list, double maxD)
{
    CastHit best;
    const Vec3 d = dirIn.normalized();
    double bestD = 1e9;
    for (Obj* ob : list)
    {
        if (!ob->locator)
        {
            ob->locator = vtkSmartPointer<vtkCellLocator>::New();
            ob->locator->SetDataSet(ob->poly);
            ob->locator->BuildLocator();
        }
        const Mat4 M = ob->worldM(), Mi = M.inverse();
        const Vec3 a = Mi.apply(o), b = Mi.apply(o + d * maxD);
        double p1[3] = { a.x, a.y, a.z }, p2[3] = { b.x, b.y, b.z }, t, x[3], pc[3];
        int sub;
        vtkIdType cid;
        if (ob->locator->IntersectWithLine(p1, p2, 1e-7, t, x, pc, sub, cid))
        {
            const Vec3 hw = M.apply({ x[0], x[1], x[2] });
            const double dist = hw.distanceTo(o);
            if (dist < bestD) { bestD = dist; best = { true, dist, hw, ob->name }; }
        }
    }
    return best;
}

void CabinScene::evaluate()
{
    placeSeats();
    if (cur.rep == "human")
    {
        dummyRoot->visible = false;
        solveHuman();
    }
    else
    {
        dummyRoot->visible = true;
        if (avatar) for (Obj* o : avatar->objs) o->visible = false;
        solveDummy();
    }
    clearDims();
    std::vector<Obj*> others;
    for (const auto& up : objs)
    {
        Obj* o = up.get();
        if ((o->kind == Kind::Car && o->seat != cur.seat) || o->kind == Kind::Glass || o->kind == Kind::Part) others.push_back(o);
    }
    // 머리 여유: 정수리에서 8° 후방으로 기운 선 (SAE 헤드룸 측정 방식)
    const Vec3 hd(0, std::cos(8 * D2R), std::sin(8 * D2R));
    CastHit h1 = cast(pose.headTop, hd, others, 1);
    R.head = h1.hit ? h1.d * 1000 : 999;
    if (!h1.hit)
    {
        const Vec3 top = pose.headTop + hd * .4;
        const CastHit h2 = cast(top, -hd, others, .7);
        if (h2.hit && h2.d > .4) { R.head = -(h2.d - .4) * 1000; h1 = h2; h1.hit = true; }   // 머리가 내장재를 관통한 경우 음수
    }
    R.headSt = R.head >= 50 ? "ok" : R.head >= 20 ? "wa" : "ng";
    if (h1.hit) dimLine(pose.headTop, h1.p, "머리 여유 " + fmt0(R.head) + " mm", R.headSt);
    // 무릎 여유: 무릎 앞면에서 전방(-Z)
    const double kr = .07 * pose.s;
    const CastHit k1 = cast(pose.knee, { 0, 0, -1 }, others, 1.4);
    R.knee = k1.hit ? (k1.d - kr) * 1000 : 999;
    R.kneeSt = R.knee >= 50 ? "ok" : R.knee >= 10 ? "wa" : "ng";
    if (k1.hit) dimLine(pose.knee + Vec3(0, 0, -kr), k1.p, "무릎 여유 " + fmt0(R.knee) + " mm", R.kneeSt);
    // 도달
    Vec3 t;
    const bool hasT = reachTarget(t);
    tgtMark->visible = hasT;
    if (hasT) tgtMark->offset = Mat4::translation(t);
    if (pose.hasReach)
    {
        const double ratio = pose.rDist / pose.rMax;
        const std::string st = ratio > 1 ? "ng" : (ratio <= .85 && !pose.lean) ? "ok" : "wa";
        R.reachSt = st;
        R.reachTxt = ratio > 1 ? "도달 불가" : pose.lean ? "상체 " + std::to_string(pose.lean) + "° 숙여 도달" : fmt0(ratio * 100) + "%";
        dimLine(pose.rSho, t, "도달 " + fmt0(pose.rDist * 1000) + " / " + fmt0(pose.rMax * 1000) + " mm" + (pose.lean ? " · 상체 " + std::to_string(pose.lean) + "°" : ""), st);
        tgtMark->tint = colOf(st);
        tgtMark->mat = "helper";
    }
    else { R.reachTxt = "-"; R.reachSt.clear(); tgtMark->tint = { 1, 1, 1 }; }
    applyMaterial(tgtMark);
    envSphere->visible = showEnv && pose.hasReach;
    if (pose.hasReach)
    {
        envSphere->offset = Mat4::compose(pose.rSho, Quat(), { pose.rMax, pose.rMax, pose.rMax });
        const Vec3 c = colOf(R.reachSt);
        envSphere->actor->GetProperty()->SetColor(c.x, c.y, c.z);
    }
    // 관절 각도 판정
    R.joints.clear();
    R.jointOk = 0;
    for (const JDef& d : JDEF)
    {
        const double v = pose.J[d.k];
        const std::string st = judge(v, d);
        if (st == "ok") R.jointOk++;
        for (const auto& b : JMAP.at(d.k))
        {
            Obj* m = jointBalls[b];
            if (pose.pts.count(b)) m->offset = Mat4::translation(pose.pts[b]);
            m->tint = colOf(st);
            applyMaterial(m);
        }
        R.joints.push_back({ d.n, st, v, d.c0, d.c1, d.r0, d.r1 });
    }
    R.footOk = pose.footOk;
    R.jointSt = R.jointOk == 6 ? "ok" : R.jointOk >= 4 ? "wa" : "ng";
    visDirty = true;
}

void CabinScene::autoSeat()
{
    if (cur.seat != "drv" && cur.seat != "fp") return;
    static const std::map<std::string, std::pair<double, double>> AUTO = { { "AF05", { -90, 25 } }, { "AM50", { 0, 0 } }, { "AM95", { 70, -10 } } };
    seatState.track = AUTO.at(cur.pct).first;
    seatState.height = AUTO.at(cur.pct).second;
}
