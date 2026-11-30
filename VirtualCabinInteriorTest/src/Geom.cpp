#include "Geom.h"

#include <vtkCellArray.h>
#include <vtkFloatArray.h>
#include <vtkPointData.h>
#include <vtkPoints.h>

void Mesh::append(const Mesh& o)
{
    const int base = int(P.size());
    P.insert(P.end(), o.P.begin(), o.P.end());
    N.insert(N.end(), o.N.begin(), o.N.end());
    for (const auto& t : o.T) T.push_back({ t[0] + base, t[1] + base, t[2] + base });
}

Mesh& Mesh::transform(const Mat4& m)
{
    const Mat4 nm = m.inverse();   // 법선은 역전치 행렬로 변환
    for (auto& p : P) p = m.apply(p);
    for (auto& n : N)
        n = Vec3(nm.at(0, 0) * n.x + nm.at(1, 0) * n.y + nm.at(2, 0) * n.z,
                 nm.at(0, 1) * n.x + nm.at(1, 1) * n.y + nm.at(2, 1) * n.z,
                 nm.at(0, 2) * n.x + nm.at(1, 2) * n.y + nm.at(2, 2) * n.z).normalized();
    return *this;
}

void Mesh::computeSmoothNormals()
{
    N.assign(P.size(), Vec3());
    for (const auto& t : T)
    {
        const Vec3 fn = (P[t[1]] - P[t[0]]).cross(P[t[2]] - P[t[0]]);
        for (int k = 0; k < 3; ++k) N[t[k]] += fn;
    }
    for (auto& n : N) n = n.normalized();
}

vtkSmartPointer<vtkPolyData> Mesh::toPolyData() const
{
    auto pts = vtkSmartPointer<vtkPoints>::New();
    pts->SetDataTypeToFloat();
    pts->SetNumberOfPoints(vtkIdType(P.size()));
    auto nrm = vtkSmartPointer<vtkFloatArray>::New();
    nrm->SetName("Normals");
    nrm->SetNumberOfComponents(3);
    nrm->SetNumberOfTuples(vtkIdType(P.size()));
    for (size_t i = 0; i < P.size(); ++i)
    {
        pts->SetPoint(vtkIdType(i), P[i].x, P[i].y, P[i].z);
        const Vec3 n = i < N.size() ? N[i] : Vec3(0, 1, 0);
        nrm->SetTuple3(vtkIdType(i), n.x, n.y, n.z);
    }
    auto polys = vtkSmartPointer<vtkCellArray>::New();
    for (const auto& t : T)
    {
        const vtkIdType ids[3] = { t[0], t[1], t[2] };
        polys->InsertNextCell(3, ids);
    }
    auto pd = vtkSmartPointer<vtkPolyData>::New();
    pd->SetPoints(pts);
    pd->SetPolys(polys);
    pd->GetPointData()->SetNormals(nrm);
    return pd;
}

namespace
{
// 원하는 법선 방향과 같은 감김(CCW)으로 삼각형 추가
void triOriented(Mesh& m, int a, int b, int c, const Vec3& want)
{
    const Vec3 fn = (m.P[b] - m.P[a]).cross(m.P[c] - m.P[a]);
    if (fn.dot(want) >= 0) m.tri(a, b, c);
    else m.tri(a, c, b);
}
}

namespace Geom
{
Mesh box(double w, double h, double d)
{
    Mesh m;
    const double X = w / 2, Y = h / 2, Z = d / 2;
    const Vec3 n[6] = { { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 } };
    for (const Vec3& f : n)
    {
        // 면의 두 접선 축
        const Vec3 u = std::abs(f.y) > .5 ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
        const Vec3 v = f.cross(u);
        Vec3 c(f.x * X, f.y * Y, f.z * Z);
        auto ext = [&](const Vec3& a) { return Vec3(a.x * X, a.y * Y, a.z * Z); };
        const Vec3 U = ext(u), Vv = ext(v);
        const int i0 = m.add(c - U - Vv, f), i1 = m.add(c + U - Vv, f), i2 = m.add(c + U + Vv, f), i3 = m.add(c - U + Vv, f);
        triOriented(m, i0, i1, i2, f);
        triOriented(m, i0, i2, i3, f);
    }
    return m;
}

Mesh roundedBox(double w, double h, double d, double r, int seg)
{
    r = std::min(r, std::min({ w, h, d }) / 2 - 1e-4);
    if (r <= 0) return box(w, h, d);
    const double H[3] = { w / 2, h / 2, d / 2 };
    const double A[3] = { H[0] - r, H[1] - r, H[2] - r };
    // 축별 좌표: 모서리 구간은 원호 각도 균등 분포
    auto coords = [&](int ax) {
        std::vector<double> c;
        for (int k = 0; k <= seg; ++k) c.push_back(-A[ax] - r * std::cos(k * PI / (2 * seg)));
        for (int k = 0; k <= seg; ++k) c.push_back(A[ax] + r * std::sin(k * PI / (2 * seg)));
        return c;
    };
    Mesh m;
    for (int ax = 0; ax < 3; ++ax)
        for (int s : { -1, 1 })
        {
            const int a1 = (ax + 1) % 3, a2 = (ax + 2) % 3;
            const auto c1 = coords(a1), c2 = coords(a2);
            const int n1 = int(c1.size()), n2 = int(c2.size());
            std::vector<int> idx(n1 * n2);
            for (int i = 0; i < n1; ++i)
                for (int j = 0; j < n2; ++j)
                {
                    double p[3];
                    p[ax] = s * H[ax];
                    p[a1] = c1[i];
                    p[a2] = c2[j];
                    double q[3];
                    for (int k = 0; k < 3; ++k) q[k] = clampd(p[k], -A[k], A[k]);
                    Vec3 dn(p[0] - q[0], p[1] - q[1], p[2] - q[2]);
                    dn = dn.normalized();
                    const Vec3 pos = Vec3(q[0], q[1], q[2]) + dn * r;
                    idx[i * n2 + j] = m.add(pos, dn);
                }
            Vec3 fn;
            (ax == 0 ? fn.x : ax == 1 ? fn.y : fn.z) = s;
            for (int i = 0; i + 1 < n1; ++i)
                for (int j = 0; j + 1 < n2; ++j)
                {
                    const int a = idx[i * n2 + j], b = idx[(i + 1) * n2 + j], c = idx[(i + 1) * n2 + j + 1], d = idx[i * n2 + j + 1];
                    triOriented(m, a, b, c, fn);
                    triOriented(m, a, c, d, fn);
                }
        }
    return m;
}

Mesh sphere(double r, int wSeg, int hSeg)
{
    Mesh m;
    std::vector<std::vector<int>> g(hSeg + 1);
    for (int iy = 0; iy <= hSeg; ++iy)
    {
        const double v = double(iy) / hSeg;
        for (int ix = 0; ix <= wSeg; ++ix)
        {
            const double u = double(ix) / wSeg;
            const Vec3 p(-r * std::cos(u * 2 * PI) * std::sin(v * PI), r * std::cos(v * PI), r * std::sin(u * 2 * PI) * std::sin(v * PI));
            g[iy].push_back(m.add(p, p.normalized()));
        }
    }
    for (int iy = 0; iy < hSeg; ++iy)
        for (int ix = 0; ix < wSeg; ++ix)
        {
            const int a = g[iy][ix + 1], b = g[iy][ix], c = g[iy + 1][ix], d = g[iy + 1][ix + 1];
            if (iy != 0) m.tri(a, b, d);
            if (iy != hSeg - 1) m.tri(b, c, d);
        }
    return m;
}

Mesh cylinder(double rTop, double rBot, double h, int radial, bool open, double t0, double tl)
{
    Mesh m;
    const double hh = h / 2, slope = (rBot - rTop) / h;
    std::vector<int> top, bot;
    for (int y = 0; y <= 1; ++y)
        for (int x = 0; x <= radial; ++x)
        {
            const double th = double(x) / radial * tl + t0;
            const double rad = y * (rBot - rTop) + rTop;
            const Vec3 p(rad * std::sin(th), -y * h + hh, rad * std::cos(th));
            const int i = m.add(p, Vec3(std::sin(th), slope, std::cos(th)).normalized());
            (y == 0 ? top : bot).push_back(i);
        }
    for (int x = 0; x < radial; ++x)
    {
        const int a = top[x], b = bot[x], c = bot[x + 1], d = top[x + 1];
        m.tri(a, b, d);
        m.tri(b, c, d);
    }
    if (!open)
        for (int capTop : { 1, 0 })
        {
            const double rr = capTop ? rTop : rBot;
            if (rr <= 0) continue;
            const Vec3 n(0, capTop ? 1 : -1, 0);
            const int c = m.add(Vec3(0, capTop ? hh : -hh, 0), n);
            std::vector<int> ring;
            for (int x = 0; x <= radial; ++x)
            {
                const double th = double(x) / radial * tl + t0;
                ring.push_back(m.add(Vec3(rr * std::sin(th), capTop ? hh : -hh, rr * std::cos(th)), n));
            }
            for (int x = 0; x < radial; ++x) triOriented(m, c, ring[x], ring[x + 1], n);
        }
    return m;
}

Mesh torus(double R, double tube, int radialSeg, int tubularSeg)
{
    Mesh m;
    for (int j = 0; j <= radialSeg; ++j)
        for (int i = 0; i <= tubularSeg; ++i)
        {
            const double u = double(i) / tubularSeg * 2 * PI, v = double(j) / radialSeg * 2 * PI;
            const Vec3 p((R + tube * std::cos(v)) * std::cos(u), (R + tube * std::cos(v)) * std::sin(u), tube * std::sin(v));
            const Vec3 c(R * std::cos(u), R * std::sin(u), 0);
            m.add(p, (p - c).normalized());
        }
    for (int j = 1; j <= radialSeg; ++j)
        for (int i = 1; i <= tubularSeg; ++i)
        {
            const int a = (tubularSeg + 1) * j + i - 1, b = (tubularSeg + 1) * (j - 1) + i - 1,
                      c = (tubularSeg + 1) * (j - 1) + i, d = (tubularSeg + 1) * j + i;
            m.tri(a, b, d);
            m.tri(b, c, d);
        }
    return m;
}

Mesh circle(double r, int seg)
{
    Mesh m;
    const Vec3 n(0, 0, 1);
    const int c = m.add({}, n);
    for (int i = 0; i <= seg; ++i)
    {
        const double t = double(i) / seg * 2 * PI;
        m.add({ r * std::cos(t), r * std::sin(t), 0 }, n);
    }
    for (int i = 1; i <= seg; ++i) m.tri(c, i, i + 1);
    return m;
}

std::vector<int> triangulate(const std::vector<std::array<double, 2>>& poly)
{
    const int n = int(poly.size());
    std::vector<int> out, V(n);
    double area = 0;
    for (int i = 0; i < n; ++i)
    {
        const auto& a = poly[i];
        const auto& b = poly[(i + 1) % n];
        area += a[0] * b[1] - b[0] * a[1];
    }
    for (int i = 0; i < n; ++i) V[i] = area > 0 ? i : n - 1 - i;   // CCW 로 정렬
    auto cross = [&](int a, int b, int c) {
        return (poly[b][0] - poly[a][0]) * (poly[c][1] - poly[a][1]) - (poly[b][1] - poly[a][1]) * (poly[c][0] - poly[a][0]);
    };
    auto inside = [&](int a, int b, int c, int p) {
        return cross(a, b, p) >= 0 && cross(b, c, p) >= 0 && cross(c, a, p) >= 0;
    };
    int guard = 0;
    while (V.size() > 2 && guard++ < 10000)
    {
        bool cut = false;
        const int m = int(V.size());
        for (int i = 0; i < m; ++i)
        {
            const int a = V[(i + m - 1) % m], b = V[i], c = V[(i + 1) % m];
            if (cross(a, b, c) <= 1e-14) continue;
            bool ear = true;
            for (int k = 0; k < m && ear; ++k)
            {
                const int p = V[k];
                if (p == a || p == b || p == c) continue;
                if (inside(a, b, c, p)) ear = false;
            }
            if (!ear) continue;
            out.insert(out.end(), { a, b, c });
            V.erase(V.begin() + i);
            cut = true;
            break;
        }
        if (!cut)   // 퇴화 다각형: 남은 부분은 부채꼴로
        {
            for (size_t i = 1; i + 1 < V.size(); ++i) out.insert(out.end(), { V[0], V[i], V[i + 1] });
            break;
        }
    }
    return out;
}

Mesh shape(const std::vector<std::array<double, 2>>& poly)
{
    Mesh m;
    const Vec3 n(0, 0, 1);
    for (const auto& p : poly) m.add({ p[0], p[1], 0 }, n);
    const auto t = triangulate(poly);
    for (size_t i = 0; i + 2 < t.size(); i += 3) triOriented(m, t[i], t[i + 1], t[i + 2], n);
    return m;
}

Mesh extrude(const std::vector<std::array<double, 2>>& poly, double depth)
{
    Mesh m;
    const auto t = triangulate(poly);
    for (int side : { 0, 1 })
    {
        const Vec3 n(0, 0, side ? 1 : -1);
        const int base = int(m.P.size());
        for (const auto& p : poly) m.add({ p[0], p[1], side ? depth : 0.0 }, n);
        for (size_t i = 0; i + 2 < t.size(); i += 3) triOriented(m, base + t[i], base + t[i + 1], base + t[i + 2], n);
    }
    // 측면 (외곽선 방향으로 바깥 법선)
    double area = 0;
    const int n = int(poly.size());
    for (int i = 0; i < n; ++i) area += poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1];
    for (int i = 0; i < n; ++i)
    {
        const auto& a = poly[i];
        const auto& b = poly[(i + 1) % n];
        Vec3 out(b[1] - a[1], -(b[0] - a[0]), 0);
        if (area < 0) out = -out;
        out = out.normalized();
        const int i0 = m.add({ a[0], a[1], 0 }, out), i1 = m.add({ b[0], b[1], 0 }, out), i2 = m.add({ b[0], b[1], depth }, out),
                  i3 = m.add({ a[0], a[1], depth }, out);
        triOriented(m, i0, i1, i2, out);
        triOriented(m, i0, i2, i3, out);
    }
    return m;
}
}
