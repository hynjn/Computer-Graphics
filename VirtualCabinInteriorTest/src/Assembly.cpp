// Assembly.cpp - 부품 조립성 검증: 분해도 · 드래그 이동 · 모서리 레이 간섭 검사 · 조립 경로 스윕
#include "CabinScene.h"

#include <vtkCamera.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkRenderer.h>

namespace
{
Vec3 colOf(const std::string& st)
{
    if (st == "ok") return { 0x3f / 255.0, 0xb9 / 255.0, 0x50 / 255.0 };
    if (st == "wa") return { 0xd2 / 255.0, 0x99 / 255.0, 0x22 / 255.0 };
    return { 0xf8 / 255.0, 0x51 / 255.0, 0x49 / 255.0 };
}
}

// 부품 경계 상자(1.2 cm 축소)의 모서리 12개 + 대각선 4개를 레이로 쏴서 다른 구조물 표면 관통 여부 확인
std::string CabinScene::interf(Part* p)
{
    Vec3 mn(1e9, 1e9, 1e9), mx(-1e9, -1e9, -1e9);
    for (Obj* o : p->objs)
    {
        const Mat4 M = o->worldM();
        vtkPoints* pts = o->poly->GetPoints();
        for (vtkIdType i = 0; i < pts->GetNumberOfPoints(); ++i)
        {
            double q[3];
            pts->GetPoint(i, q);
            const Vec3 w = M.apply({ q[0], q[1], q[2] });
            mn = { std::min(mn.x, w.x), std::min(mn.y, w.y), std::min(mn.z, w.z) };
            mx = { std::max(mx.x, w.x), std::max(mx.y, w.y), std::max(mx.z, w.z) };
        }
    }
    mn += Vec3(.012, .012, .012);
    mx -= Vec3(.012, .012, .012);
    std::vector<Vec3> C;
    for (int i = 0; i < 8; ++i) C.push_back({ (i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y, (i & 4) ? mx.z : mn.z });
    const int E[16][2] = { { 0, 1 }, { 2, 3 }, { 4, 5 }, { 6, 7 }, { 0, 2 }, { 1, 3 }, { 4, 6 }, { 5, 7 },
                           { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 }, { 0, 7 }, { 1, 6 }, { 2, 5 }, { 3, 4 } };
    std::vector<Obj*> list;
    for (const auto& up : objs)
    {
        Obj* o = up.get();
        const bool cand = o->kind == Kind::Car || o->kind == Kind::Glass || (o->kind == Kind::Part && o->part != p);
        if (!cand) continue;
        bool mounted = false;
        for (const auto& n : p->mount) if (o->name.rfind(n, 0) == 0) mounted = true;
        if (!mounted) list.push_back(o);
    }
    for (const auto& e : E)
    {
        const Vec3 A = C[e[0]], B = C[e[1]];
        const CastHit h = cast(A, B - A, list, (B - A).length());
        if (h.hit) return h.name.empty() ? "구조물" : h.name;
    }
    return "";
}

void CabinScene::paintPart(Part* p, const std::string& st)
{
    for (Obj* o : p->objs)
    {
        o->tint = st == "ok" ? Vec3(-1, -1, -1) : colOf(st);
        applyMaterial(o);
    }
}

void CabinScene::checkPart(Part* p)
{
    const double off = p->pos().distanceTo(p->nom);
    p->hit = off > .004 ? interf(p) : "";
    paintPart(p, !p->hit.empty() ? "ng" : off < .03 ? "ok" : "wa");
    if (onPartsChanged) onPartsChanged();
}

void CabinScene::release(Part* p, std::string* toastMsg)
{
    const double off = p->pos().distanceTo(p->nom);
    if (off < .03)
    {
        anims.push_back({ p, p->pos(), p->nom, 0, [this, p]() {
                              p->state = "체결";
                              p->hit.clear();
                              paintPart(p, "ok");
                              if (onPartsChanged) onPartsChanged();
                              if (onToast) onToast(p->name + " 체결 완료");
                          } });
    }
    else
    {
        p->state = p->hit.empty() ? "미체결" : "간섭";
        if (onPartsChanged) onPartsChanged();
    }
    (void)toastMsg;
}

void CabinScene::applyExplode()
{
    for (auto& up : parts)
    {
        Part* p = up.get();
        p->setPos(p->nom + p->dir * explodeT);
        p->state = explodeT < .003 ? "체결" : "분해";
        p->hit.clear();
        paintPart(p, "ok");
    }
    if (onPartsChanged) onPartsChanged();
}

void CabinScene::resetParts()
{
    explodeT = 0;
    for (auto& up : parts) { up->state = "체결"; up->setPos(up->nom); }
    applyExplode();
}

// 조립 경로 간섭 검사: 분해 위치 → 장착 위치를 16단계로 나눠 단계마다 모서리 레이 검사
std::vector<std::string> CabinScene::pathCheck()
{
    std::vector<std::string> out;
    for (auto& up : parts)
    {
        Part* p = up.get();
        std::vector<std::string> hits;
        const Vec3 start = p->nom + p->dir * 1.0;
        for (int i = 0; i <= 16; ++i)
        {
            p->setPos(start.lerp(p->nom, i / 16.0));
            if (i < 15)
            {
                const std::string h = interf(p);
                if (!h.empty() && std::find(hits.begin(), hits.end(), h) == hits.end()) hits.push_back(h);
            }
        }
        p->setPos(p->nom + p->dir * explodeT);
        std::string s = p->name + ": ";
        if (hits.empty()) s += "경로 간섭 없음";
        else
        {
            s += "간섭 ";
            for (size_t k = 0; k < hits.size() && k < 3; ++k) s += (k ? ", " : "") + hits[k];
        }
        out.push_back(s);
    }
    return out;
}

std::string CabinScene::partStatus(const Part& p, std::string& color) const
{
    const std::string st = !p.hit.empty() ? "간섭" : p.state;
    color = st == "체결" ? "#3fb950" : st == "간섭" ? "#f85149" : "#d29922";
    return st + (!p.hit.empty() ? " · " + p.hit : "");
}

bool CabinScene::beginPartDrag(int x, int y)
{
    if (tab != "asm" || view == "eye") return false;
    Vec3 o, d;
    if (!screenRay(x, y, o, d)) return false;
    std::vector<Obj*> list;
    for (auto& up : parts) for (Obj* ob : up->objs) list.push_back(ob);
    const CastHit h = cast(o, d, list, 100);
    if (!h.hit) return false;
    Part* p = nullptr;
    for (Obj* ob : list)
        if (ob->name == h.name) p = ob->part;
    // 같은 이름의 하위 메시가 여러 부품에 있을 수 있으므로 최근접 부품을 다시 확인
    double bestD = 1e9;
    for (auto& up : parts)
    {
        const CastHit hp = cast(o, d, up->objs, 100);
        if (hp.hit && hp.d < bestD) { bestD = hp.d; p = up.get(); }
    }
    if (!p) return false;
    double dop[3];
    ren->GetActiveCamera()->GetDirectionOfProjection(dop);
    dragN = -Vec3(dop[0], dop[1], dop[2]);
    dragP0 = o + d * bestD;
    dragOff = dragP0 - p->pos();
    dragPart = p;
    p->state = "이동 중";
    if (onPartsChanged) onPartsChanged();
    return true;
}

void CabinScene::partDrag(int x, int y)
{
    if (!dragPart) return;
    Vec3 o, d;
    if (!screenRay(x, y, o, d)) return;
    const double dn = d.dot(dragN);
    if (std::abs(dn) < 1e-9) return;
    const double t = (dragP0 - o).dot(dragN) / dn;
    dragPart->setPos(o + d * t - dragOff);
    if (clock - lastChk > .16) { lastChk = clock; checkPart(dragPart); }
}

void CabinScene::endPartDrag(std::string* toastMsg)
{
    if (!dragPart) return;
    checkPart(dragPart);
    release(dragPart, toastMsg);
    dragPart = nullptr;
}
