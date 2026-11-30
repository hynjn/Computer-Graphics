// Vision.cpp - 시야 장애 분석: 눈 위치에서 6방향(큐브맵) 렌더 → 등장방형(360°×180°) 지도 → 픽셀 판독
//   차체·부품 = 검정, 그 밖(유리 너머 · 배경) = 흰색 (유리 · 인체 · 보조 표시는 제외)
#include "CabinScene.h"

#include <vtkActor.h>
#include <vtkCamera.h>
#include <vtkRenderWindow.h>
#include <vtkRenderer.h>
#include <vtkUnsignedCharArray.h>

void CabinScene::visionPass()
{
    if (!pose.valid || !visWin) return;
    syncActors();
    const int S = 256;
    struct Face { Vec3 f, u; };
    const Face F[6] = { { { 1, 0, 0 }, { 0, 1, 0 } }, { { -1, 0, 0 }, { 0, 1, 0 } }, { { 0, 1, 0 }, { 0, 0, 1 } },
                        { { 0, -1, 0 }, { 0, 0, -1 } }, { { 0, 0, 1 }, { 0, 1, 0 } }, { { 0, 0, -1 }, { 0, 1, 0 } } };
    std::vector<std::vector<unsigned char>> img(6);
    vtkCamera* cam = visRen->GetActiveCamera();
    cam->SetViewAngle(90);
    for (int i = 0; i < 6; ++i)
    {
        const Vec3 e = pose.eye, t = pose.eye + F[i].f;
        cam->SetPosition(e.x, e.y, e.z);
        cam->SetFocalPoint(t.x, t.y, t.z);
        cam->SetViewUp(F[i].u.x, F[i].u.y, F[i].u.z);
        cam->SetClippingRange(.03, 60);
        visWin->Render();
        vtkNew<vtkUnsignedCharArray> px;
        visWin->GetRGBACharPixelData(0, 0, S - 1, S - 1, 0, px);
        img[i].assign(px->GetPointer(0), px->GetPointer(0) + S * S * 4);
    }
    // 등장방형 변환 (원본 GLSL 셰이더와 같은 식: lon=(u-.5)·2π, lat=(v-.5)·π, d=(sin lon·cos lat, sin lat, -cos lon·cos lat))
    const int VW = 360, VH = 180;
    visBuf.assign(VW * VH, 0);
    for (int y = 0; y < VH; ++y)
        for (int x = 0; x < VW; ++x)
        {
            const double lon = ((x + .5) / VW - .5) * 2 * PI, lat = ((y + .5) / VH - .5) * PI;
            const Vec3 d(std::sin(lon) * std::cos(lat), std::sin(lat), -std::cos(lon) * std::cos(lat));
            int best = 0;
            double bd = -2;
            for (int i = 0; i < 6; ++i) { const double v = d.dot(F[i].f); if (v > bd) { bd = v; best = i; } }
            const Face& f = F[best];
            const Vec3 right = f.f.cross(f.u);
            const double sx = d.dot(right) / bd, sy = d.dot(f.u) / bd;
            const int px = std::min(S - 1, std::max(0, int((sx + 1) / 2 * S))), py = std::min(S - 1, std::max(0, int((sy + 1) / 2 * S)));
            visBuf[y * VW + x] = img[best][(py * S + px) * 4] > 128 ? 255 : 0;
        }
    auto vis = [&](int az, int el) {
        const int x = az + 180, y = el + 90;
        if (x < 0 || x >= VW || y < 0 || y >= VH) return 0;
        return visBuf[y * VW + x] > 128 ? 1 : 0;
    };
    int n = 0, c = 0;
    for (int az = -60; az <= 60; ++az)
        for (int el = -10; el <= 20; ++el) { ++n; c += vis(az, el); }
    R.vis = double(c) / n * 100;
    R.visSt = R.vis >= 80 ? "ok" : R.vis >= 65 ? "wa" : "ng";
    auto band = [&](int a0, int a1) {
        std::vector<int> w;
        for (int el = 0; el <= 10; el += 2)
        {
            int best = 0, run = 0;
            for (int az = a0; az <= a1; ++az)
            {
                if (!vis(az, el)) ++run;
                else { if (run < a1 - a0) best = std::max(best, run); run = 0; }
            }
            w.push_back(best);
        }
        std::sort(w.begin(), w.end());
        return w[w.size() >> 1];
    };
    R.lBand = band(-85, -5);
    R.rBand = band(5, 85);
    R.hasUp = R.hasDn = false;
    for (int el = 0; el <= 89; ++el) { if (vis(0, el)) { R.upA = el; R.hasUp = true; } else if (R.hasUp) break; }
    for (int el = 0; el >= -89; --el) { if (vis(0, el)) { R.dnA = el; R.hasDn = true; } else if (R.hasDn) break; }
    if (onVision) onVision();
}
