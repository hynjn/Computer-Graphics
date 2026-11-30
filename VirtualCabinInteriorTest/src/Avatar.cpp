// Avatar.cpp - glTF(GLB) 스키닝 인체 모델 로드 · 뼈대 자세 · CPU 스키닝 · 일상복 정점 색
//   원본 인체 모델: lo-th/phy avatar (MIT License)
#include "CabinScene.h"

#include <QByteArray>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>

#include <vtkCellArray.h>
#include <vtkFloatArray.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkUnsignedCharArray.h>

#include <cstring>
#include <stdexcept>

namespace
{
struct Glb
{
    QJsonObject js;
    QByteArray bin;

    // accessor → double 배열 (정규화 없는 float / ushort / ubyte / uint)
    std::vector<double> acc(int i, int& comps) const
    {
        const QJsonObject a = js["accessors"].toArray()[i].toObject();
        const QJsonObject bv = js["bufferViews"].toArray()[a["bufferView"].toInt()].toObject();
        const QString type = a["type"].toString();
        comps = type == "SCALAR" ? 1 : type == "VEC2" ? 2 : type == "VEC3" ? 3 : type == "VEC4" ? 4 : type == "MAT4" ? 16 : 1;
        const int ct = a["componentType"].toInt(), count = a["count"].toInt();
        const int csz = (ct == 5126 || ct == 5125) ? 4 : ct == 5123 ? 2 : 1;
        const int stride = bv["byteStride"].toInt(comps * csz);
        const int off = bv["byteOffset"].toInt() + a["byteOffset"].toInt();
        std::vector<double> out(size_t(count) * comps);
        const char* base = bin.constData() + off;
        for (int k = 0; k < count; ++k)
            for (int c = 0; c < comps; ++c)
            {
                const char* p = base + size_t(k) * stride + size_t(c) * csz;
                double v = 0;
                if (ct == 5126) { float f; std::memcpy(&f, p, 4); v = f; }
                else if (ct == 5125) { uint32_t u; std::memcpy(&u, p, 4); v = u; }
                else if (ct == 5123) { uint16_t u; std::memcpy(&u, p, 2); v = u; }
                else { v = static_cast<unsigned char>(*p); }
                out[size_t(k) * comps + c] = v;
            }
        return out;
    }
};

Glb readGlb(const QString& path)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) throw std::runtime_error(("GLB 파일 열기 실패: " + path).toStdString());
    const QByteArray d = f.readAll();
    auto u32 = [&](int o) { uint32_t v; std::memcpy(&v, d.constData() + o, 4); return v; };
    if (u32(0) != 0x46546C67) throw std::runtime_error("GLB 형식 아님");
    Glb g;
    int o = 12;
    while (o + 8 <= d.size())
    {
        const uint32_t len = u32(o), type = u32(o + 4);
        if (type == 0x4E4F534A) g.js = QJsonDocument::fromJson(d.mid(o + 8, int(len))).object();
        else if (type == 0x004E4942) g.bin = d.mid(o + 8, int(len));
        o += 8 + int(len);
    }
    return g;
}

Vec3 hexC(unsigned h) { return { ((h >> 16) & 255) / 255.0, ((h >> 8) & 255) / 255.0, (h & 255) / 255.0 }; }
}

void Avatar::updateWorld()
{
    const Mat4 R = rootM();
    std::vector<int> done(nodes.size(), 0);
    std::function<void(int)> calc = [&](int i) {
        if (done[i]) return;
        Node& n = nodes[i];
        const Mat4 L = Mat4::compose(n.t, n.r, n.s);
        if (n.parent >= 0) { calc(n.parent); n.world = nodes[n.parent].world * L; }
        else n.world = R * L;
        done[i] = 1;
    };
    for (size_t i = 0; i < nodes.size(); ++i) calc(int(i));
}

// Three.js 원본 aimBone 과 같은 계산: 현재 뼈 방향 → 목표 방향 최소 회전을 월드 공간에서 구해 로컬로 환산
void Avatar::aimBone(const std::string& b, const std::string& child, const Vec3& target)
{
    const int bi = idx.at(b), ci = idx.at(child);
    const Vec3 bp = nodes[bi].world.position(), cp = nodes[ci].world.position();
    const Vec3 cur = (cp - bp).normalized(), want = (target - bp).normalized();
    if ((target - bp).lengthSq() < 1e-8) return;
    const Quat q = Quat::fromUnitVectors(cur, want);
    const Quat wqb = nodes[bi].world.rotation();
    const Quat pq = this->wq(nodes[bi].parent);
    nodes[bi].r = (pq.inverse() * (q * wqb)).normalized();
    updateWorld();
}

// 선형 블렌드 스키닝: v' = Σ w · (관절 월드 행렬 · 역바인드 행렬) · v
void Avatar::skin()
{
    for (auto& sm : skins)
    {
        if (!sm.obj) continue;
        std::vector<Mat4> J(sm.jointNodes.size());
        for (size_t j = 0; j < J.size(); ++j) J[j] = nodes[sm.jointNodes[j]].world * sm.invBind[j];
        vtkPoints* pts = sm.obj->poly->GetPoints();
        vtkDataArray* nr = sm.obj->poly->GetPointData()->GetNormals();
        for (size_t i = 0; i < sm.P.size(); ++i)
        {
            Vec3 p, n;
            for (int k = 0; k < 4; ++k)
            {
                const double w = sm.W[i][k];
                if (w <= 0) continue;
                const Mat4& M = J[sm.JS[i][k]];
                p += M.apply(sm.P[i]) * w;
                n += M.applyDir(sm.N[i]) * w;
            }
            pts->SetPoint(vtkIdType(i), p.x, p.y, p.z);
            n = n.normalized();
            nr->SetTuple3(vtkIdType(i), n.x, n.y, n.z);
        }
        pts->Modified();
        nr->Modified();
        sm.obj->poly->Modified();
    }
}

// ---- 인체 모델 로드: 몸(body) · 양말(socks)만 표시, 얼굴 세부는 숨기고 마네킹형 머리로 대체 ----
void CabinScene::loadAvatar(const std::string& sex, const std::string& path)
{
    const Glb g = readGlb(QString::fromStdString(path));
    auto A = std::make_unique<Avatar>();
    A->sex = sex;
    const QJsonArray N = g.js["nodes"].toArray();
    A->nodes.resize(N.size());
    for (int i = 0; i < N.size(); ++i)
    {
        const QJsonObject n = N[i].toObject();
        auto& d = A->nodes[i];
        d.name = n["name"].toString().toStdString();
        if (n.contains("translation")) { auto t = n["translation"].toArray(); d.t = { t[0].toDouble(), t[1].toDouble(), t[2].toDouble() }; }
        if (n.contains("rotation")) { auto r = n["rotation"].toArray(); d.r = Quat(r[0].toDouble(), r[1].toDouble(), r[2].toDouble(), r[3].toDouble()); }
        if (n.contains("scale")) { auto s = n["scale"].toArray(); d.s = { s[0].toDouble(), s[1].toDouble(), s[2].toDouble() }; }
        for (const auto& c : n["children"].toArray()) A->nodes[c.toInt()].parent = i;
        A->idx[d.name] = i;
    }
    // 이름 중복 방지: 관절 노드 이름을 우선
    const QJsonArray skinsJ = g.js["skins"].toArray();
    for (const auto& sk : skinsJ)
        for (const auto& j : sk.toObject()["joints"].toArray()) { A->nodes[j.toInt()].joint = true; A->idx[A->nodes[j.toInt()].name] = j.toInt(); }

    A->rootRot = Quat();
    A->rootScale = 1;
    A->rootPos = {};
    A->updateWorld();

    // 일상복: 스킨 가중치(뼈 영향도)로 정점마다 상의/하의/신발/피부 색을 정해 정점 색으로 칠함
    std::map<std::string, unsigned> CL = sex == "man"
        ? std::map<std::string, unsigned>{ { "shirt", 0x2c4a7a }, { "pants", 0x3c4250 }, { "shoe", 0x26262a }, { "skin", 0xb9a37c }, { "belt", 0x1b1a19 } }
        : std::map<std::string, unsigned>{ { "shirt", 0x8a3b4a }, { "pants", 0x2f3440 }, { "shoe", 0x3a2b24 }, { "skin", 0xb9a37c }, { "belt", 0x1b1a19 } };
    const QRegularExpression rePants("Thigh|Shin|^hip$"), reShoe("Foot|Toes"), reShirt("abdomen|chest|Collar|Shldr|Breast");
    auto REG = [&](const QString& n) -> std::string {
        if (rePants.match(n).hasMatch()) return "pants";
        if (reShoe.match(n).hasMatch()) return "shoe";
        if (reShirt.match(n).hasMatch()) return "shirt";
        return "skin";
    };

    const QJsonArray meshes = g.js["meshes"].toArray();
    for (int i = 0; i < N.size(); ++i)
    {
        const QJsonObject n = N[i].toObject();
        if (!n.contains("mesh") || !n.contains("skin")) continue;
        const QString mname = meshes[n["mesh"].toInt()].toObject()["name"].toString();
        if (mname != "body" && mname != "socks") continue;
        const QJsonObject skin = skinsJ[n["skin"].toInt()].toObject();
        const QJsonObject prim = meshes[n["mesh"].toInt()].toObject()["primitives"].toArray()[0].toObject();
        const QJsonObject at = prim["attributes"].toObject();
        int c = 0;
        const auto P = g.acc(at["POSITION"].toInt(), c);
        const auto Nn = g.acc(at["NORMAL"].toInt(), c);
        const auto Jt = g.acc(at["JOINTS_0"].toInt(), c);
        const auto Wt = g.acc(at["WEIGHTS_0"].toInt(), c);
        const auto IX = g.acc(prim["indices"].toInt(), c);
        const auto IB = g.acc(skin["inverseBindMatrices"].toInt(), c);
        Avatar::SkinMesh sm;
        sm.name = mname.toStdString();
        for (const auto& j : skin["joints"].toArray()) sm.jointNodes.push_back(j.toInt());
        for (size_t k = 0; k < sm.jointNodes.size(); ++k)
        {
            Mat4 m;
            for (int e = 0; e < 16; ++e) m.e[e] = IB[k * 16 + e];
            sm.invBind.push_back(m);
        }
        const size_t nv = P.size() / 3;
        for (size_t v = 0; v < nv; ++v)
        {
            sm.P.push_back({ P[v * 3], P[v * 3 + 1], P[v * 3 + 2] });
            sm.N.push_back({ Nn[v * 3], Nn[v * 3 + 1], Nn[v * 3 + 2] });
            sm.JS.push_back({ int(Jt[v * 4]), int(Jt[v * 4 + 1]), int(Jt[v * 4 + 2]), int(Jt[v * 4 + 3]) });
            sm.W.push_back({ Wt[v * 4], Wt[v * 4 + 1], Wt[v * 4 + 2], Wt[v * 4 + 3] });
        }
        Mesh m;
        m.P = sm.P;
        m.N = sm.N;
        for (size_t t = 0; t + 2 < IX.size(); t += 3) m.T.push_back({ int(IX[t]), int(IX[t + 1]), int(IX[t + 2]) });
        auto pd = m.toPolyData();
        std::string mat = "shoe_" + sex;
        if (mname == "body")
        {
            mat = "cloth";
            vtkNew<vtkUnsignedCharArray> col;
            col->SetName("Colors");
            col->SetNumberOfComponents(3);
            col->SetNumberOfTuples(vtkIdType(nv));
            for (size_t v = 0; v < nv; ++v)
            {
                std::map<std::string, double> w;
                for (int k = 0; k < 4; ++k)
                {
                    const double wt = sm.W[v][k];
                    if (wt <= 0) continue;
                    const int jn = sm.jointNodes[sm.JS[v][k]];
                    w[REG(QString::fromStdString(A->nodes[jn].name))] += wt;
                }
                std::string best = "skin";
                double bw = -1;
                for (const auto& [r, x] : w) if (x > bw) { bw = x; best = r; }
                if (best != "skin" && w.count("shirt") && w.count("pants") && std::min(w["shirt"], w["pants"]) > .28) best = "belt";   // 상의-하의 경계 = 벨트
                // 정점 색은 선형 색공간 값으로 전달 (원본의 convertSRGBToLinear 와 같은 처리)
                const unsigned h = CL[best];
                auto lin = [](unsigned c) { const double x = c / 255.0; return 255.0 * (x <= .04045 ? x / 12.92 : std::pow((x + .055) / 1.055, 2.4)); };
                col->SetTuple3(vtkIdType(v), lin((h >> 16) & 255), lin((h >> 8) & 255), lin(h & 255));
            }
            pd->GetPointData()->SetScalars(col);
        }
        Obj* o = addPoly("avatar_" + sm.name, pd, mat, Kind::Manikin, world);
        sm.obj = o;
        A->objs.push_back(o);
        A->skins.push_back(std::move(sm));
    }

    // 마네킹형 머리: head 뼈에 타원체를 붙여 스키닝과 함께 움직이게 함
    {
        const int hb = A->idx.at("head"), eb = A->idx.at("End_head");
        const Vec3 ws = A->nodes[hb].world.scale();
        const double len = A->nodes[hb].world.position().distanceTo(A->nodes[eb].world.position());
        const Vec3 ep = A->nodes[eb].t;
        const Quat q = Quat::fromUnitVectors({ 0, 1, 0 }, ep.normalized());
        A->shellOff = Mat4::compose(ep * .5 + Vec3(0, 0, len * .06 / ws.z), q, { len * .43 / ws.x, len * .56 / ws.y, len * .5 / ws.z });
        A->neckOff = Mat4::compose(ep * -.1, q, { len * .2 / ws.x, len * .45 / ws.y, len * .2 / ws.z });
        A->headShell = addObj("HeadShell", Geom::sphere(1, 40, 28), "shell", Kind::Manikin, world);
        A->headNeck = addObj("HeadNeck", Geom::cylinder(1, 1.1, 1, 20), "shell", Kind::Manikin, world);
        A->headShell->headPart = A->headNeck->headPart = true;
        A->objs.push_back(A->headShell);
        A->objs.push_back(A->headNeck);
    }

    // 치수 측정 (휴지 자세, 축척 1)
    auto wp = [&](const char* n) { return A->wp(n); };
    const double minY = std::min({ wp("lToes").y, wp("rToes").y, wp("lFoot").y }) - .02;
    A->H = wp("End_head").y - minY + .01;
    A->L["th"] = wp("lThigh").distanceTo(wp("lShin"));
    A->L["sh"] = wp("lShin").distanceTo(wp("lFoot"));
    A->L["foot"] = wp("lFoot").distanceTo(wp("lToes")) * 1.25;
    A->L["ua"] = wp("lShldr").distanceTo(wp("lForeArm"));
    A->L["fa"] = wp("lForeArm").distanceTo(wp("lHand"));
    A->L["hand"] = wp("lHand").distanceTo(wp("lMid3")) * 1.05;
    A->L["ankH"] = wp("lFoot").y - minY;
    A->rest = A->nodes;
    for (Obj* o : A->objs) o->visible = false;
    avatars[sex] = std::move(A);
}
