// Math3.h - 3D 벡터 / 쿼터니언 / 4x4 행렬 (열 우선, Three.js 와 같은 규약)
#pragma once
#include <algorithm>
#include <array>
#include <cmath>

constexpr double PI = 3.14159265358979323846;
constexpr double D2R = PI / 180.0;
constexpr double R2D = 180.0 / PI;

struct Vec3
{
    double x = 0, y = 0, z = 0;
    Vec3() = default;
    Vec3(double X, double Y, double Z) : x(X), y(Y), z(Z) {}
    Vec3 operator+(const Vec3& o) const { return { x + o.x, y + o.y, z + o.z }; }
    Vec3 operator-(const Vec3& o) const { return { x - o.x, y - o.y, z - o.z }; }
    Vec3 operator*(double s) const { return { x * s, y * s, z * s }; }
    Vec3 operator/(double s) const { return { x / s, y / s, z / s }; }
    Vec3 operator-() const { return { -x, -y, -z }; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const { return { y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x }; }
    double lengthSq() const { return dot(*this); }
    double length() const { return std::sqrt(lengthSq()); }
    Vec3 normalized() const { const double l = length(); return l > 1e-12 ? *this / l : Vec3(); }
    double distanceTo(const Vec3& o) const { return (*this - o).length(); }
    Vec3 lerp(const Vec3& o, double t) const { return *this + (o - *this) * t; }
    Vec3 addScaled(const Vec3& v, double s) const { return *this + v * s; }
};

struct Quat
{
    double x = 0, y = 0, z = 0, w = 1;
    Quat() = default;
    Quat(double X, double Y, double Z, double W) : x(X), y(Y), z(Z), w(W) {}

    static Quat axisAngle(const Vec3& axis, double a)
    {
        const Vec3 n = axis.normalized();
        const double s = std::sin(a / 2);
        return { n.x * s, n.y * s, n.z * s, std::cos(a / 2) };
    }
    // Three.js Quaternion.setFromUnitVectors 와 동일 (최소 회전)
    static Quat fromUnitVectors(const Vec3& f, const Vec3& t)
    {
        double r = f.dot(t) + 1;
        Quat q;
        if (r < 1e-9)
        {
            r = 0;
            if (std::abs(f.x) > std::abs(f.z)) q = { -f.y, f.x, 0, r };
            else q = { 0, -f.z, f.y, r };
        }
        else
        {
            const Vec3 c = f.cross(t);
            q = { c.x, c.y, c.z, r };
        }
        return q.normalized();
    }
    Quat normalized() const
    {
        const double l = std::sqrt(x * x + y * y + z * z + w * w);
        return l > 0 ? Quat(x / l, y / l, z / l, w / l) : Quat();
    }
    Quat inverse() const { return Quat(-x, -y, -z, w).normalized(); }
    Quat operator*(const Quat& b) const
    {
        return { x * b.w + w * b.x + y * b.z - z * b.y,
                 y * b.w + w * b.y + z * b.x - x * b.z,
                 z * b.w + w * b.z + x * b.y - y * b.x,
                 w * b.w - x * b.x - y * b.y - z * b.z };
    }
    Vec3 rotate(const Vec3& v) const
    {
        const double ix = w * v.x + y * v.z - z * v.y, iy = w * v.y + z * v.x - x * v.z,
                     iz = w * v.z + x * v.y - y * v.x, iw = -x * v.x - y * v.y - z * v.z;
        return { ix * w + iw * -x + iy * -z - iz * -y, iy * w + iw * -y + iz * -x - ix * -z,
                 iz * w + iw * -z + ix * -y - iy * -x };
    }
    static Quat fromEulerXYZ(double ax, double ay, double az)
    {
        return Quat::axisAngle({ 1, 0, 0 }, ax) * Quat::axisAngle({ 0, 1, 0 }, ay) * Quat::axisAngle({ 0, 0, 1 }, az);
    }
};

// 열 우선(column-major) 4x4 행렬: e[col*4+row]
struct Mat4
{
    std::array<double, 16> e{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
    static Mat4 identity() { return Mat4(); }
    double& at(int r, int c) { return e[c * 4 + r]; }
    double at(int r, int c) const { return e[c * 4 + r]; }
    Mat4 operator*(const Mat4& b) const
    {
        Mat4 m;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
            {
                double s = 0;
                for (int k = 0; k < 4; ++k) s += at(r, k) * b.at(k, c);
                m.at(r, c) = s;
            }
        return m;
    }
    static Mat4 compose(const Vec3& p, const Quat& q, const Vec3& s)
    {
        Mat4 m;
        const double x2 = q.x + q.x, y2 = q.y + q.y, z2 = q.z + q.z;
        const double xx = q.x * x2, xy = q.x * y2, xz = q.x * z2, yy = q.y * y2, yz = q.y * z2, zz = q.z * z2;
        const double wx = q.w * x2, wy = q.w * y2, wz = q.w * z2;
        m.e = { (1 - (yy + zz)) * s.x, (xy + wz) * s.x, (xz - wy) * s.x, 0,
                (xy - wz) * s.y, (1 - (xx + zz)) * s.y, (yz + wx) * s.y, 0,
                (xz + wy) * s.z, (yz - wx) * s.z, (1 - (xx + yy)) * s.z, 0,
                p.x, p.y, p.z, 1 };
        return m;
    }
    static Mat4 translation(const Vec3& p) { return compose(p, Quat(), { 1, 1, 1 }); }
    Vec3 position() const { return { e[12], e[13], e[14] }; }
    Vec3 apply(const Vec3& v) const
    {
        const double w = at(3, 0) * v.x + at(3, 1) * v.y + at(3, 2) * v.z + at(3, 3);
        return Vec3(at(0, 0) * v.x + at(0, 1) * v.y + at(0, 2) * v.z + at(0, 3),
                    at(1, 0) * v.x + at(1, 1) * v.y + at(1, 2) * v.z + at(1, 3),
                    at(2, 0) * v.x + at(2, 1) * v.y + at(2, 2) * v.z + at(2, 3)) / (w == 0 ? 1 : w);
    }
    Vec3 applyDir(const Vec3& v) const
    {
        return { at(0, 0) * v.x + at(0, 1) * v.y + at(0, 2) * v.z, at(1, 0) * v.x + at(1, 1) * v.y + at(1, 2) * v.z,
                 at(2, 0) * v.x + at(2, 1) * v.y + at(2, 2) * v.z };
    }
    Vec3 scale() const
    {
        return { Vec3(e[0], e[1], e[2]).length(), Vec3(e[4], e[5], e[6]).length(), Vec3(e[8], e[9], e[10]).length() };
    }
    // 회전 성분만 쿼터니언으로 (Three.js Matrix4.decompose 와 동일한 방식)
    Quat rotation() const
    {
        const Vec3 s = scale();
        const double m11 = e[0] / s.x, m21 = e[1] / s.x, m31 = e[2] / s.x;
        const double m12 = e[4] / s.y, m22 = e[5] / s.y, m32 = e[6] / s.y;
        const double m13 = e[8] / s.z, m23 = e[9] / s.z, m33 = e[10] / s.z;
        const double tr = m11 + m22 + m33;
        Quat q;
        if (tr > 0) { const double S = 0.5 / std::sqrt(tr + 1.0); q = { (m32 - m23) * S, (m13 - m31) * S, (m21 - m12) * S, 0.25 / S }; }
        else if (m11 > m22 && m11 > m33) { const double S = 2.0 * std::sqrt(1.0 + m11 - m22 - m33); q = { 0.25 * S, (m12 + m21) / S, (m13 + m31) / S, (m32 - m23) / S }; }
        else if (m22 > m33) { const double S = 2.0 * std::sqrt(1.0 + m22 - m11 - m33); q = { (m12 + m21) / S, 0.25 * S, (m23 + m32) / S, (m13 - m31) / S }; }
        else { const double S = 2.0 * std::sqrt(1.0 + m33 - m11 - m22); q = { (m13 + m31) / S, (m23 + m32) / S, 0.25 * S, (m21 - m12) / S }; }
        return q.normalized();
    }
    Mat4 inverse() const
    {
        const auto& m = e;
        Mat4 r;
        auto& inv = r.e;
        inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] + m[9] * m[7] * m[14] + m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
        inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15] - m[8] * m[7] * m[14] - m[12] * m[6] * m[11] + m[12] * m[7] * m[10];
        inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] + m[8] * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
        inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14] - m[8] * m[6] * m[13] - m[12] * m[5] * m[10] + m[12] * m[6] * m[9];
        inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15] - m[9] * m[3] * m[14] - m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
        inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] + m[8] * m[3] * m[14] + m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
        inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15] - m[8] * m[3] * m[13] - m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
        inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] + m[8] * m[2] * m[13] + m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
        inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] + m[5] * m[3] * m[14] + m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
        inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] - m[4] * m[3] * m[14] - m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
        inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] + m[4] * m[3] * m[13] + m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
        inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14] - m[4] * m[2] * m[13] - m[12] * m[1] * m[6] + m[12] * m[2] * m[5];
        inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] - m[5] * m[3] * m[10] - m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
        inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] + m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
        inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] - m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
        inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] + m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];
        double det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
        if (std::abs(det) < 1e-18) return Mat4();
        det = 1.0 / det;
        for (double& v : inv) v *= det;
        return r;
    }
};

inline double clampd(double v, double a, double b) { return std::max(a, std::min(b, v)); }
inline double angleDeg(const Vec3& a, const Vec3& b) { return std::acos(clampd(a.normalized().dot(b.normalized()), -1, 1)) * R2D; }
inline Vec3 applyAxisAngle(const Vec3& v, const Vec3& axis, double a) { return Quat::axisAngle(axis, a).rotate(v); }
inline double smoothstep01(double t) { return t * t * (3 - 2 * t); }
