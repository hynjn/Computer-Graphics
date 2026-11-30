// Sedan.cpp - 일반 중형 세단 (전장 4.9 m, 전폭 1.86 m, 전고 1.445 m, 휠베이스 2.84 m)
//   차체: 단면(초타원)을 길이 방향으로 이어 붙이는 로프트(lofting) 곡면
//   그린하우스(유리+필러+루프): 같은 로프트에서 쿼드 단위로 유리/도장 영역을 분류
#include "CabinScene.h"

#include <functional>

namespace
{
constexpr double FLOOR = .24;
constexpr double AXF = -1.42, AXR = 1.42, WR = .34;
using Tab = std::vector<std::array<double, 2>>;
const Tab BODY_W = { { -2.45, .62 }, { -2.38, .80 }, { -2.2, .89 }, { -1.8, .925 }, { -1.0, .93 }, { 1.2, .93 }, { 2.0, .915 }, { 2.32, .86 }, { 2.45, .70 } };
const Tab BODY_T = { { -2.45, .60 }, { -2.38, .70 }, { -2.2, .77 }, { -1.7, .82 }, { -1.08, .93 }, { -1.0, .985 }, { 1.85, 1.0 }, { 2.2, 1.03 }, { 2.36, .98 }, { 2.45, .84 } };
const Tab BODY_B = { { -2.45, .32 }, { -2.35, .22 }, { -2.0, .19 }, { 2.0, .19 }, { 2.35, .25 }, { 2.45, .36 } };
const Tab ROOF = { { -1.06, .99 }, { -.75, 1.2 }, { -.4, 1.37 }, { -.15, 1.43 }, { .2, 1.445 }, { .8, 1.44 }, { 1.18, 1.425 }, { 1.55, 1.26 }, { 1.88, 1.0 } };

double lerpTab(const Tab& t, double z)
{
    if (z <= t[0][0]) return t[0][1];
    for (size_t i = 1; i < t.size(); ++i)
        if (z <= t[i][0])
        {
            const auto& a = t[i - 1];
            const auto& b = t[i];
            const double u = (z - a[0]) / (b[0] - a[0]);
            return a[1] + (b[1] - a[1]) * smoothstep01(u);
        }
    return t.back()[1];
}

double archY(double z)
{
    double y = 0;
    for (double ax : { AXF, AXR })
    {
        const double d = std::abs(z - ax);
        if (d < .43) y = std::max(y, WR + std::sqrt(.43 * .43 - d * d) * .98);
    }
    return y;
}

double sgn(double v) { return v > 0 ? 1 : v < 0 ? -1 : 0; }

using Ring = std::vector<std::array<double, 2>>;

Ring superRing(double W, double B, double T, int N, double n, double z)
{
    Ring r;
    const double yc = (T + B) / 2, hh = (T - B) / 2, ay = archY(z);
    for (int j = 0; j < N; ++j)
    {
        const double t = double(j) / N * 2 * PI, c = std::cos(t), s = std::sin(t);
        double x = W * sgn(c) * std::pow(std::abs(c), 2 / n);
        double y = yc + hh * sgn(s) * std::pow(std::abs(s), 2 / n);
        x *= 1 - .05 * std::max(0.0, s);
        if (ay > 0 && std::abs(x) > W - .3 && y < ay) y = std::max(y, ay);
        r.push_back({ x, y });
    }
    return r;
}

// 로프트: 스테이션별 단면 링을 이어 쿼드 → 삼각형, 분류 함수로 재질 영역 분리
std::map<std::string, Mesh> sedanLoft(const std::vector<double>& st, const std::function<Ring(double)>& ring, int N,
                                      const std::function<std::string(double, double, double, double)>& classify)
{
    Mesh all;
    std::vector<Ring> rings;
    for (double z : st)
    {
        rings.push_back(ring(z));
        for (const auto& p : rings.back()) all.add({ p[0], p[1], z }, {});
    }
    std::map<std::string, std::vector<std::array<int, 3>>> idx;
    for (size_t i = 0; i + 1 < st.size(); ++i)
        for (int j = 0; j < N; ++j)
        {
            const int a = int(i) * N + j, b = int(i) * N + (j + 1) % N, c = int(i + 1) * N + (j + 1) % N, d = int(i + 1) * N + j;
            const double zc = (st[i] + st[i + 1]) / 2, t = (j + .5) / N * 2 * PI;
            const auto& pa = rings[i][j];
            const auto& pb = rings[i][(j + 1) % N];
            const std::string cls = classify ? classify(zc, t, (pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2) : "paint";
            if (cls == "skip") continue;
            idx[cls].push_back({ a, b, c });
            idx[cls].push_back({ a, c, d });
        }
    for (const auto& [k, v] : idx) all.T.insert(all.T.end(), v.begin(), v.end());
    all.computeSmoothNormals();
    std::map<std::string, Mesh> out;
    for (const auto& [k, v] : idx)
    {
        Mesh m;
        m.P = all.P;
        m.N = all.N;
        m.T = v;
        out[k] = m;
    }
    return out;
}

std::vector<double> range(double a, double b, double step)
{
    std::vector<double> v;
    for (double z = a; z <= b + 1e-4; z += step) v.push_back(std::round(z * 1000) / 1000);
    return v;
}

Mat4 TRS(Vec3 p, Quat q = Quat(), Vec3 s = { 1, 1, 1 }) { return Mat4::compose(p, q, s); }
Quat RX(double a) { return Quat::axisAngle({ 1, 0, 0 }, a); }
Quat RY(double a) { return Quat::axisAngle({ 0, 1, 0 }, a); }
Quat RZ(double a) { return Quat::axisAngle({ 0, 0, 1 }, a); }
Mesh RB(double w, double h, double d, double r) { return Geom::roundedBox(w, h, d, std::min(r, std::min({ w, h, d }) / 2 - 1e-4), 4); }
}

void CabinScene::buildSedan()
{
    SNode* root = newNode(world);
    auto add = [&](const std::string& name, const Mesh& m, const std::string& mat, SNode* n, const Mat4& off = Mat4(), Kind k = Kind::Car) {
        Obj* o = addObj(name, m, mat, k, n, off);
        o->castShadow = k != Kind::Glass;
        return o;
    };

    // 하부 차체(후드·도어·트렁크): 초타원 단면 로프트, 휠 아치는 측면 하단만 들어 올림
    const auto ST = range(-2.45, 2.45, .05);
    auto bodyRing = [](double z) { return superRing(lerpTab(BODY_W, z), lerpTab(BODY_B, z), lerpTab(BODY_T, z), 56, 3.4, z); };
    {
        auto body = sedanLoft(ST, bodyRing, 56, [](double z, double t, double, double) {
            return (z > -1.0 && z < 1.84 && std::sin(t) > 0 && std::abs(std::cos(t)) < .9) ? std::string("skip") : std::string("paint");
        });
        add("BodyLower", body["paint"], "paint", root);
        for (double z : { -2.45, 2.45 })
        {
            Mesh cap = Geom::shape(bodyRing(z));
            add("BodyCap", cap, "paint", root, TRS({ 0, 0, z }));
        }
    }
    // 그린하우스: 유리 / 필러 / 루프 분류
    {
        const auto GS = range(-1.06, 1.88, .03);
        auto gh = sedanLoft(GS, [](double z) {
            const double Wb = lerpTab(BODY_W, z) * .935, R = lerpTab(ROOF, z), Wr = Wb * .74;
            Ring r;
            const int N = 48;
            for (int j = 0; j < N; ++j)
            {
                const double t = double(j) / N * 2 * PI;
                if (t <= PI)
                {
                    const double c = std::cos(t), s = std::sin(t);
                    const double w = Wr + (Wb - Wr) * (1 - std::pow(s, 1.4));
                    r.push_back({ w * sgn(c) * std::pow(std::abs(c), .6), .985 + (R - .985) * std::pow(s, .45) });
                }
                else
                {
                    const double u = (t - PI) / PI;
                    r.push_back({ -Wb + 2 * Wb * u, .96 });
                }
            }
            return r;
        }, 48, [](double z, double t, double, double y) -> std::string {
            if (t > PI) return "skip";
            const double c = std::abs(std::cos(t));
            const bool side = c > .62;
            if (side)
            {
                if (z < -.82 || (z > .12 && z < .3) || z > 1.22) return "paint";
                if (y < 1.0) return "paint";
                return "glass";
            }
            if (c > .5 && (z < -.12 || z > 1.15)) return "paint";
            if (z > -.12 && z < 1.17) return "paint";
            return "glass";
        });
        add("Greenhouse", gh["paint"], "paint", root);
        add("Greenhouse_glass", gh["glass"], "glass", root, Mat4(), Kind::Glass);
    }
    // 실내 헤드라이너 (루프 안쪽)
    {
        const auto HL = range(-.14, 1.25, .05);
        auto hl = sedanLoft(HL, [](double z) {
            const double R = lerpTab(ROOF, z) - .012, Wb = lerpTab(BODY_W, z) * .82;
            Ring r;
            for (int j = 0; j < 24; ++j)
            {
                const double t = j / 24.0 * 2 * PI;
                if (t <= PI) r.push_back({ Wb * .74 * std::cos(t), R - .012 - .03 * std::pow(std::cos(t), 2) });
                else { const double u = (t - PI) / PI, xx = -1 + 2 * u; r.push_back({ Wb * .74 * xx, R - .024 - .03 * xx * xx }); }
            }
            return r;
        }, 24, nullptr);
        add("Headliner", hl["paint"], "head", root);
    }
    // 휠 · 타이어 · 휠하우스
    {
        Mesh tireG = Geom::torus(WR - .085, .085, 16, 48);
        tireG.rotateY(PI / 2);
        Mesh rimG = Geom::cylinder(.23, .23, .22, 40);
        rimG.rotateZ(PI / 2);
        for (double z : { AXF, AXR })
            for (int s : { -1, 1 })
            {
                SNode* w = newNode(root, TRS({ s * .79, WR, z }));
                add("Tire", tireG, "tire", w);
                add("Rim", rimG, "rim", w);
                for (int k = 0; k < 5; ++k)
                {
                    const Quat q = RX(k / 5.0 * PI * 2);
                    const Vec3 p = Vec3(s * .115, 0, 0) + q.rotate({ 0, .1, 0 });
                    add("Spoke", Geom::box(.03, .2, .05), "chrome", w, TRS(p, q));
                }
                Mesh hub = Geom::cylinder(.05, .05, .04, 20);
                hub.rotateZ(PI / 2);
                add("Hub", hub, "black", w, TRS({ s * .125, 0, 0 }));
            }
    }
    // 램프 · 그릴 · 미러 · 도어 라인
    auto strip = [&](double w, double h, double d, const std::string& mat, double x, double y, double z, double ry, const std::string& name) {
        return add(name, Geom::box(w, h, d), mat, root, TRS({ x, y, z }, RY(ry)));
    };
    strip(1.52, .018, .03, "led", 0, .735, -2.405, 0, "DRL");
    for (int s : { -1, 1 })
    {
        strip(.32, .06, .05, "black", s * .62, .69, -2.37, s * .25, "BodyTrim");
        strip(.3, .012, .04, "led", s * .62, .71, -2.385, s * .25, "BodyTrim");
    }
    strip(1.05, .2, .05, "black", 0, .5, -2.43, 0, "Grille");
    strip(1.5, .03, .04, "tail", 0, .93, 2.425, 0, "TailLamp");
    for (int s : { -1, 1 }) strip(.25, .07, .06, "tail", s * .68, .9, 2.395, -s * .3, "TailLamp");
    for (int s : { -1, 1 })
    {
        add("Mirror", RB(.16, .1, .2, .03), "paint", root, TRS({ s * 1.0, 1.03, -.86 }));
        for (double z : { -.92, .18, 1.15 }) strip(.006, .42, .006, "black", s * .935, .72, z, 0, "DoorLine");
        strip(.05, .025, .17, "chrome", s * .94, .9, -.25, 0, "DoorHandle");
        strip(.05, .025, .17, "chrome", s * .94, .9, .75, 0, "DoorHandle");
        strip(.012, .012, 2.6, "chrome", s * .9, .99, .4, 0, "BeltTrim");
    }

    // ---- 실내 ----
    SNode* IN = newNode(root);
    auto ibox = [&](double w, double h, double d, const std::string& mat, double x, double y, double z, const std::string& name, double r = 0, Quat q = Quat()) {
        return add(name, r > 0 ? RB(w, h, d, r) : Geom::box(w, h, d), mat, IN, TRS({ x, y, z }, q));
    };
    ibox(1.6, .04, 2.5, "carpet", 0, FLOOR - .02, .2, "Floor");
    ibox(.2, .12, 1.9, "carpet", 0, FLOOR + .05, .35, "Tunnel");
    ibox(1.6, .6, .05, "trim", 0, FLOOR + .25, -1.12, "Firewall");
    ibox(1.7, .5, .06, "trim", 0, .98, 1.34, "RearShelfBack");
    ibox(1.62, .03, .55, "trim", 0, 1.0, 1.55, "ParcelShelf");
    {
        // 대시보드: 측면 프로파일 다각형을 차폭 방향으로 돌출 (베벨 0.02 m 포함)
        const std::vector<std::array<double, 2>> s = { { -1.1, .5 }, { -.84, .56 }, { -.72, .74 }, { -.70, .86 }, { -.78, .95 }, { -.98, 1.0 }, { -1.12, .99 } };
        // 베벨 크기 0.02 m 만큼 외곽선을 바깥으로 확장 (Three.js ExtrudeGeometry bevelSize)
        std::vector<std::array<double, 2>> so;
        const int n = int(s.size());
        double area = 0;
        for (int i = 0; i < n; ++i) area += s[i][0] * s[(i + 1) % n][1] - s[(i + 1) % n][0] * s[i][1];
        for (int i = 0; i < n; ++i)
        {
            const auto& a = s[(i + n - 1) % n];
            const auto& b = s[i];
            const auto& c = s[(i + 1) % n];
            auto nrm = [&](const std::array<double, 2>& p, const std::array<double, 2>& q) {
                Vec3 e(q[1] - p[1], -(q[0] - p[0]), 0);
                return (area < 0 ? -e : e).normalized();
            };
            const Vec3 bis = (nrm(a, b) + nrm(b, c)).normalized();
            const double k = .02 / std::max(.3, bis.dot(nrm(a, b)));
            so.push_back({ b[0] + bis.x * k, b[1] + bis.y * k });
        }
        Mesh g = Geom::extrude(so, 1.58 + .04);
        g.translate(0, 0, -.79 - .02);
        g.rotateY(-PI / 2);
        add("Dashboard", g, "dash", IN);
        ibox(1.5, .012, .012, "amb", 0, .865, -.705, "DashAmbient");
        ibox(1.4, .05, .04, "chrome", 0, .80, -.71, "DashTrim");
    }
    for (int s : { -1, 1 })
        for (double z : { -.45, .58 })
        {
            if (s < 0 && z < 0) continue;   // 앞 좌측 도어 트림은 조립 부품
            const std::string tag = std::string(s < 0 ? "L" : "R") + (z < 0 ? "F" : "R");
            ibox(.06, .5, 1.0, "trim", s * .79, .66, z, "DoorTrim" + tag, .02);
            ibox(.09, .045, .42, "soft", s * .74, .80, z + .05, "DoorArm" + tag, .015);
            ibox(.02, .03, .12, "chrome", s * .755, .89, z - .25, "DoorHandleIn" + tag);
            ibox(.012, .012, .9, "amb", s * .755, .94, z, "DoorAmbient");
        }

    // 시트 (모서리 둥근 박스 조합)
    auto seatMesh = [&](const std::string& k, double w, bool rear) {
        Seat& S = seats[k];
        S.g = newNode(world, TRS(S.hp0));
        S.back = newNode(S.g, TRS({ 0, -.05, .11 }));
        auto mk = [&](const Mesh& m, const std::string& mat, SNode* parent, double x, double y, double z, double rx, const std::string& name) {
            Obj* o = add(name, m, mat, parent, TRS({ x, y, z }, RX(rx)));
            o->seat = k;
            return o;
        };
        mk(RB(w, .13, .52, .045), "seat", S.g, 0, -.15, -.15, -.08, "시트쿠션 " + k);
        if (!rear)
            for (int s : { -1, 1 }) mk(RB(.07, .1, .48, .03), "seat", S.g, s * (w / 2 - .03), -.1, -.15, -.08, "시트볼스터 " + k);
        mk(RB(w * .92, .08, .5, .02), "trim", S.g, 0, -.25, -.15, 0, "시트프레임 " + k);
        mk(RB(w, .68, .12, .05), "seat", S.back, 0, .34, .02, 0, "시트백 " + k);
        if (!rear)
            for (int s : { -1, 1 }) mk(RB(.07, .5, .13, .03), "seat", S.back, s * (w / 2 - .03), .3, -.02, 0, "시트백볼스터 " + k);
        mk(RB(rear ? .22 : .26, .18, .1, .04), "seat", S.back, 0, .78, .03, 0, "헤드레스트 " + k);
        if (!rear)
        {
            S.leg = add("시트레일 " + k, Geom::box(.36, .1, .42), "trim", IN);
            S.leg->seat = k;
        }
    };
    seatMesh("drv", .52, false);
    seatMesh("fp", .52, false);
    seatMesh("rl", .5, true);
    seatMesh("rr", .5, true);
    seatMesh("rc", .38, true);

    // 조립 부품: 스티어링 휠 / 파노라믹 디스플레이 / 센터 콘솔 / 앞 좌측 도어 트림
    auto part = [&](const std::string& name, const Mat4& gl, Vec3 dir, std::vector<std::string> mount,
                    const std::function<void(SNode*, std::function<Obj*(const std::string&, const Mesh&, const std::string&, const Mat4&)>)>& build) {
        auto p = std::make_unique<Part>();
        p->name = name;
        p->g = newNode(world, gl);
        p->nom = gl.position();
        p->dir = dir;
        p->mount = mount;
        Part* pp = p.get();
        build(p->g, [&](const std::string& n, const Mesh& m, const std::string& mat, const Mat4& off) {
            Obj* o = add(n, m, mat, pp->g, off, Kind::Part);
            o->part = pp;
            pp->objs.push_back(o);
            return o;
        });
        parts.push_back(std::move(p));
    };
    part("스티어링 휠", TRS({ -.37, .80, -.52 }, RX(-.42)), { 0, .12, .38 }, { "Dashboard", "DashTrim" }, [&](SNode*, auto mk) {
        mk("SteeringRim", Geom::torus(.185, .018, 14, 48), "soft", Mat4());
        mk("SteeringHub", RB(.15, .1, .06, .025), "trim", Mat4());
        for (double a0 : { 0.0, PI * .95, -PI * .95 })
        {
            const double a = a0 - PI / 2;
            mk("SteeringSpoke", Geom::box(.02, .17, .015), "trim", TRS({ std::cos(a) * .09, std::sin(a) * .09, 0 }, RZ(a + PI / 2)));
        }
        mk("SteeringColumn", Geom::cylinder(.03, .035, .3, 14), "trim", TRS({ 0, 0, -.17 }, RX(PI / 2)));
    });
    part("파노라믹 디스플레이", TRS({ -.2, .975, -.70 }, RX(-.25)), { 0, .25, .25 }, { "Dashboard", "DashAmbient", "DashTrim" }, [&](SNode*, auto mk) {
        mk("Display", RB(.86, .13, .025, .01), "screen", Mat4());
        mk("DisplayFrame", RB(.88, .15, .02, .01), "trim", TRS({ 0, 0, -.012 }));
    });
    part("센터 콘솔", TRS({ 0, FLOOR + .18, -.42 }), { 0, .5, 0 }, { "Floor", "Tunnel", "Dashboard" }, [&](SNode*, auto mk) {
        mk("Console", RB(.24, .3, .72, .03), "trim", Mat4());
        mk("ConsoleArm", RB(.22, .05, .3, .02), "soft", TRS({ 0, .17, .18 }));
        mk("", RB(.12, .03, .1, .01), "chrome", TRS({ 0, .16, -.2 }));
    });
    part("도어 트림 (앞 좌측)", TRS({ -.79, .66, -.45 }), { -.45, 0, 0 }, { "BodyLower", "Greenhouse", "Dashboard", "Floor" }, [&](SNode*, auto mk) {
        mk("DoorTrimLF", RB(.06, .5, 1.0, .02), "trim", Mat4());
        mk("", RB(.09, .045, .42, .015), "soft", TRS({ .05, .14, .05 }));
        mk("DoorHandleInLF", Geom::box(.02, .03, .12), "chrome", TRS({ .035, .23, -.25 }));
        mk("", Geom::box(.012, .012, .9), "amb", TRS({ .035, .28, 0 }));
    });
    // 페달
    for (auto [x, w] : std::vector<std::pair<double, double>>{ { -.46, .06 }, { -.34, .1 } })
        ibox(w, .1, .02, "chrome", x, FLOOR + .12, -.98, "Pedal", 0, RX(-.5));

    RT["steer"] = { -.37, .80, -.52 };
    RT["display"] = { .0, .975, -.69 };
    RT["handleL"] = { -.75, .89, -.70 };
    RT["handleR"] = { .75, .89, -.70 };
    RT["handleRL"] = { -.75, .89, .33 };
    RT["handleRR"] = { .75, .89, .33 };
}

void CabinScene::buildStudio()
{
    Mesh floor = Geom::circle(40, 72);
    floor.rotateX(-PI / 2);
    Obj* f = addObj("StudioFloor", floor, "floor", Kind::Studio, world);
    f->castShadow = false;
    Obj* t = addObj("Turntable", Geom::cylinder(3.6, 3.6, .02, 96), "turn", Kind::Studio, world, Mat4::translation({ 0, -.004, 0 }));
    t->castShadow = false;
}
