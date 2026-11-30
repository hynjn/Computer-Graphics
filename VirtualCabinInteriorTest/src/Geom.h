// Geom.h - 삼각형 메시 생성기 (Three.js 기본 도형과 같은 규약: Y축 위, 중심 원점)
#pragma once
#include "Math3.h"

#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include <array>
#include <vector>

struct Mesh
{
    std::vector<Vec3> P;                 // 정점 위치
    std::vector<Vec3> N;                 // 정점 법선
    std::vector<std::array<int, 3>> T;   // 삼각형 인덱스

    int add(const Vec3& p, const Vec3& n) { P.push_back(p); N.push_back(n); return int(P.size()) - 1; }
    void tri(int a, int b, int c) { T.push_back({ a, b, c }); }
    void append(const Mesh& o);
    Mesh& transform(const Mat4& m);
    Mesh& translate(double x, double y, double z) { return transform(Mat4::translation({ x, y, z })); }
    Mesh& rotateX(double a) { return transform(Mat4::compose({}, Quat::axisAngle({ 1, 0, 0 }, a), { 1, 1, 1 })); }
    Mesh& rotateY(double a) { return transform(Mat4::compose({}, Quat::axisAngle({ 0, 1, 0 }, a), { 1, 1, 1 })); }
    Mesh& rotateZ(double a) { return transform(Mat4::compose({}, Quat::axisAngle({ 0, 0, 1 }, a), { 1, 1, 1 })); }
    void computeSmoothNormals();   // 인덱스 공유 정점 기준 면 법선 평균
    vtkSmartPointer<vtkPolyData> toPolyData() const;
};

namespace Geom
{
Mesh box(double w, double h, double d);
Mesh roundedBox(double w, double h, double d, double r, int seg = 4);
Mesh sphere(double r, int wSeg, int hSeg);
Mesh cylinder(double rTop, double rBot, double h, int radial, bool open = false,
              double thetaStart = 0, double thetaLen = 2 * PI);
Mesh torus(double R, double tube, int radialSeg, int tubularSeg);
Mesh circle(double r, int seg);
Mesh shape(const std::vector<std::array<double, 2>>& poly);                 // XY 평면 다각형 채우기 (+Z 법선)
Mesh extrude(const std::vector<std::array<double, 2>>& poly, double depth);  // +Z 방향 돌출
std::vector<int> triangulate(const std::vector<std::array<double, 2>>& poly); // 귀 자르기(ear clipping)
}
