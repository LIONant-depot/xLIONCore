// Self-registration entry points - same ABI Game.dll implements (xecs_plugin_api.h) plus
// XScript_GetComponentDisplayInfo so the editor can sort/filter inspector categories/priorities.
// Components/systems announce via XSCRIPT_REGISTER_* in their headers; this TU walks the lists.
#include <algorithm>
#include <cfloat>
#include <vector>
#include "xlioncore_physics_system.h"
#include "xlioncore_physics_api.h"
#include "xlioncore_ragdoll_api.h"
#include "xlioncore_physics_queries.h"
#include "../transform/xlioncore_transform.h"
#include "../transform/xlioncore_locomotion.h"           // (2026-11-17: the game <-> animation meeting point)
#include "../game/xlioncore_camera_follow.h"             // (2026-12-19: the Play camera follows it; the host reads it)
#include "../tags/xlioncore_tags.h"
#include "../demo/xlioncore_demo_share.h"
#include "../demo/xlioncore_demo_systems.h"
#include "xecs_plugin_api.h"
#include "plugins/xscript_module.plugin/source/Runtime/xscript_registration.h"

using physics_system = xlioncore::physics::system;
XSCRIPT_REGISTER_SYSTEM(physics_system)

using physics_destroy_notify = xlioncore::physics::destroy_notify;
XSCRIPT_REGISTER_SYSTEM(physics_destroy_notify)

using physics_body_builder = xlioncore::physics::body_builder;
XSCRIPT_REGISTER_SYSTEM(physics_body_builder)

extern "C" __declspec(dllexport)
void XecsPlugin_RegisterComponents(xecs::game_mgr::instance& GameMgr, xecs::plugin::token Token) noexcept
{
    for (auto* p = xscript::self_registration<xscript::component_entry>::s_pHead; p; p = p->m_pNext)
        p->m_Value.m_pRegisterFn(GameMgr, Token);
}

extern "C" __declspec(dllexport)
void XecsPlugin_RegisterSystems(xecs::game_mgr::instance& GameMgr) noexcept
{
    // Same cross-module BitID lesson as LIONRender: Lock may have assigned BitIDs onto a different
    // info_v* than this DLL's own copies (ptrEq==0). Physics Search uses raw info_v<T>.m_BitID -
    // sync from the registry by GUID before any system is created/queries.
    GameMgr.m_ComponentMgr.LockComponentTypes();
    xecs::component::mgr::SyncLocalBitIDs
        < xlioncore::transform
        , xlioncore::render_transform
        , xlioncore::physics::physics_body_properties
        , xlioncore::physics::physics_collider_box
        , xlioncore::physics::physics_collider_sphere
        , xlioncore::physics::physics_collider_capsule
        , xlioncore::physics::physics_collider_cylinder
        , xlioncore::physics::physics_collider_mesh
        , xlioncore::physics::physics_dynamics
        , xlioncore::physics::physics_body
        , xlioncore::physics::physics_joint
        , xlioncore::physics::character_controller
        , xlioncore::physics::world_bounds
        , xlioncore::demo_share
        >();

    // The events of the physics are registered before any system (a system that listens to one finds it there).
    GameMgr.RegisterGlobalEvents<xlioncore::physics::sensor_begin_event, xlioncore::physics::sensor_end_event, xlioncore::physics::contact_begin_event, xlioncore::physics::contact_end_event, xlioncore::physics::contact_hit_event>();

    for (auto* p = xscript::self_registration<xscript::system_entry>::s_pHead; p; p = p->m_pNext)
        p->m_Value.m_pRegisterFn(GameMgr);
}

extern "C" __declspec(dllexport)
void XecsPlugin_Unregister(xecs::plugin::token /*Token*/) noexcept
{
}

extern "C" __declspec(dllexport)
void XScript_GetComponentDisplayInfo(xscript::pfn_component_display_visitor pVisitor, void* pUserData) noexcept
{
    for (auto* p = xscript::self_registration<xscript::component_entry>::s_pHead; p; p = p->m_pNext)
        pVisitor(pUserData, p->m_Value.m_Guid, p->m_Value.m_pName, p->m_Value.m_pCategory, p->m_Value.m_Priority);

    // The hierarchy is xECS's own (it registers parent and children itself), so it announces itself here: with the Transform it belongs to, in the Basics.
    const auto& Parent   = xecs::component::type::info_v<xecs::component::parent>;
    const auto& Children = xecs::component::type::info_v<xecs::component::children>;
    pVisitor(pUserData, Parent.m_Guid.m_Value,   Parent.m_pName,   "Basics", 2);
    pVisitor(pUserData, Children.m_Guid.m_Value, Children.m_pName, "Basics", 3);

    // The state of the entity in the editor (the Level Tree's power and eye): in the Basics too, after the runtime ones.
    const auto& EditorDisable  = xecs::component::type::info_v<xecs::editor::disable_tag>;
    const auto& EditorNoRender = xecs::component::type::info_v<xecs::editor::no_render_tag>;
    pVisitor(pUserData, EditorDisable.m_Guid.m_Value,  EditorDisable.m_pName,  "Basics", 6);
    pVisitor(pUserData, EditorNoRender.m_Guid.m_Value, EditorNoRender.m_pName, "Basics", 7);
}

namespace xlioncore::physics
{
    static b3QueryFilter QueryFilter( bool bNoParts ) noexcept { auto F = b3DefaultQueryFilter(); if (bNoParts) F.maskBits &= ~kRagdollCategoryBit; return F; }

    ray_hit CastRayClosest( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const xmath::fvec3& Translation, bool bNoParts ) noexcept
    {
        ray_hit Out;
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return Out;
        const auto R = b3World_CastRayClosest(pSystem->m_Backend.World(), b3Pos{ Origin.m_X, Origin.m_Y, Origin.m_Z }, b3Vec3{ Translation.m_X, Translation.m_Y, Translation.m_Z }, QueryFilter(bNoParts));
        if (!R.hit) return Out;
        Out.m_bHit = true;
        Out.m_Point = xmath::fvec3(float(R.point.x), float(R.point.y), float(R.point.z));
        Out.m_Normal = xmath::fvec3(R.normal.x, R.normal.y, R.normal.z);
        Out.m_Fraction = R.fraction;
        Out.m_Entity = static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(b3Body_GetUserData(b3Shape_GetBody(R.shapeId))));
        return Out;
    }

    ray_hit CastRayColliders( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const xmath::fvec3& Translation ) noexcept
    {
        ray_hit Out; auto* pGame = game::From(GameMgr); auto* pSystem = pGame ? pGame->m_pPhysics : nullptr; const float Long = Translation.Length(); if (!pSystem || Long < 1e-6f) return Out;
        xecs::query::instance Query; Query.m_Must.AddFromComponents<transform, physics_body_properties>(); Query.m_NoneOf.AddFromComponents<physics_dynamics, character_controller, xecs::component::parent>(); auto S = pSystem->Search(Query);
        pSystem->Foreach(S, [&](const xecs::component::entity& Entity, const transform& T, const physics_collider_box* pBoxes, const physics_collider_sphere* pSpheres, const physics_collider_capsule* pCapsules, const physics_collider_cylinder* pCylinders, const physics_collider_mesh* pMeshes) noexcept
        {
            if (!pBoxes && !pSpheres && !pCapsules && !pCylinders && !pMeshes) return; const auto Qi = T.m_Rotation.ConjugateCopy(); const auto O = Qi * (Origin - T.m_Position), D = Qi * Translation;
            const auto Take = [&](const b3CastOutput& R, const xmath::fquat& Q) { if (R.hit && R.fraction < Out.m_Fraction) { Out.m_bHit = true; Out.m_Fraction = R.fraction; Out.m_Point = Origin + Translation * R.fraction; Out.m_Normal = T.m_Rotation * (Q * xmath::fvec3(R.normal.x, R.normal.y, R.normal.z)); Out.m_Entity = Entity.m_Value; } };
            // (a shape at C, turned by Q, all of it within Far of C: the ray in its own space)
            const auto Ray = [&](const xmath::fvec3& C, const xmath::fquat& Q, float Far, auto&& Cast)
            {
                const float t = std::clamp((C - O).Dot(D) / (Long * Long), 0.0f, 1.0f); if ((O + D * t - C).Length() > Far) return;
                const auto q = Q.ConjugateCopy(); const auto o = q * (O - C), d = q * D; const b3RayCastInput In{ { o.m_X, o.m_Y, o.m_Z }, { d.m_X, d.m_Y, d.m_Z }, 1.0f }; Take(Cast(In), Q);
            };
            constexpr float Least = 1e-4f;      // (as the bodies are made: a shape without extent touches nothing)
            if (pBoxes) for (const auto& B : pBoxes->m_Boxes) if (const auto H = (B.m_Size * T.m_Scale * 0.5f).AbsCopy(); !B.m_IsSensor && std::min({ H.m_X, H.m_Y, H.m_Z }) > Least) Ray(B.m_Center * T.m_Scale, B.m_Orientation, H.Length(), [&](const b3RayCastInput& In) { const auto Hull = b3MakeBoxHull(H.m_X, H.m_Y, H.m_Z); return b3RayCastHull(&Hull.base, &In); });
            if (pSpheres) for (const auto& B : pSpheres->m_Spheres) if (const float r = collider_scale::Sphere(B, T.m_Scale); !B.m_IsSensor && r > Least) Ray(B.m_Center * T.m_Scale, xmath::fquat::fromIdentity(), r, [&](const b3RayCastInput& In) { const b3Sphere X{ { 0, 0, 0 }, r }; return b3RayCastSphere(&X, &In); });
            if (pCapsules) for (const auto& B : pCapsules->m_Capsules) if (const auto Z = collider_scale::Capsule(B, T.m_Scale); !B.m_IsSensor && Z.m_Radius > Least) Ray(B.m_Center * T.m_Scale, B.m_Orientation, Z.m_Radius + Z.m_HalfSpine, [&](const b3RayCastInput& In) { const b3Capsule X{ { 0, -Z.m_HalfSpine, 0 }, { 0, Z.m_HalfSpine, 0 }, Z.m_Radius }; return b3RayCastCapsule(&X, &In); });
            if (pCylinders) for (const auto& B : pCylinders->m_Cylinders) if (const auto Z = collider_scale::Cylinder(B, T.m_Scale); !B.m_IsSensor && Z.m_Radius > Least && Z.m_HalfHeight > Least) Ray(B.m_Center * T.m_Scale, B.m_Orientation, std::hypot(Z.m_Radius, Z.m_HalfHeight), [&](const b3RayCastInput& In) { b3HullData* p = b3CreateCylinder(2 * Z.m_HalfHeight, Z.m_Radius, -Z.m_HalfHeight, 24); b3CastOutput R{}; if (p) { R = b3RayCastHull(p, &In); b3DestroyHull(p); } return R; });
            if (pMeshes) for (const auto& M : pMeshes->m_Meshes)
            {   // (the collision mesh the body will have, made on first use)
                const std::uint64_t Key = M.m_Geom.m_Instance.m_Value; if (!Key || std::min({ std::fabs(T.m_Scale.m_X), std::fabs(T.m_Scale.m_Y), std::fabs(T.m_Scale.m_Z) }) < Least) continue; const b3MeshData* pMesh = nullptr;
                if (pSystem->m_Backend.HasMesh(Key)) pMesh = pSystem->m_Backend.Mesh(Key, {}, {});
                else if (auto* pGeom = static_cast<const xgeom_static::geom*>(xlioncore::resources::GetResource(geom_static_type_guid_v.m_Value, Key))) { std::vector<std::array<float, 3>> Pos; std::vector<std::uint32_t> Tri; xgeom_static::LOD0Triangles(*pGeom, Pos, Tri); pMesh = pSystem->m_Backend.Mesh(Key, Pos, Tri); }
                if (pMesh) { const b3Mesh X{ pMesh, { T.m_Scale.m_X, T.m_Scale.m_Y, T.m_Scale.m_Z } }; const b3RayCastInput In{ { O.m_X, O.m_Y, O.m_Z }, { D.m_X, D.m_Y, D.m_Z }, 1.0f }; Take(b3RayCastMesh(&X, &In), xmath::fquat::fromIdentity()); }
            }
        });
        return Out;
    }

    void HandRelease( xecs::game_mgr::instance& GameMgr ) noexcept
    {
        auto* pGame = game::From(GameMgr); auto* pS = pGame ? pGame->m_pPhysics : nullptr; if (!pS) return;
        if (b3Joint_IsValid(pS->m_HandJoint)) b3DestroyJoint(pS->m_HandJoint, true);
        if (b3Body_IsValid(pS->m_HandAnchor)) b3DestroyBody(pS->m_HandAnchor);
        pS->m_HandJoint = b3_nullJointId; pS->m_HandAnchor = pS->m_HandBody = b3_nullBodyId;
    }

    bool HandGrab( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const xmath::fvec3& Translation, float& OutFraction ) noexcept
    {
        HandRelease(GameMgr);
        auto* pGame = game::From(GameMgr); auto* pS = pGame ? pGame->m_pPhysics : nullptr; if (!pS) return false;
        const auto R = b3World_CastRayClosest(pS->m_Backend.World(), b3Pos{ Origin.m_X, Origin.m_Y, Origin.m_Z }, b3Vec3{ Translation.m_X, Translation.m_Y, Translation.m_Z }, b3DefaultQueryFilter());
        if (!R.hit) return false;
        const auto Id = b3Shape_GetBody(R.shapeId);
        if (b3Body_GetType(Id) != b3_dynamicBody) return false;
        OutFraction = R.fraction;
        const auto Local = b3Body_GetLocalPoint(Id, R.point);
        b3BodyDef AD = b3DefaultBodyDef();
        pS->m_HandAnchor = b3CreateBody(pS->m_Backend.World(), &AD);
        b3MotorJointDef JD = b3DefaultMotorJointDef();
        JD.base.bodyIdA = pS->m_HandAnchor; JD.base.bodyIdB = Id;
        JD.base.localFrameA = { { float(R.point.x), float(R.point.y), float(R.point.z) }, { { 0, 0, 0 }, 1 } };
        JD.base.localFrameB = { Local, { { 0, 0, 0 }, 1 } };
        JD.linearHertz = 8; JD.linearDampingRatio = 0.7f; JD.maxSpringForce = 4.0f * std::max(60.0f, b3Body_GetMass(Id)) * 9.81f;
        JD.angularHertz = 0; JD.maxSpringTorque = 0; JD.maxVelocityForce = 0; JD.maxVelocityTorque = 0;
        pS->m_HandJoint = b3CreateMotorJoint(pS->m_Backend.World(), &JD);
        pS->m_HandBody = Id;
        b3Body_SetAwake(Id, true);
        return true;
    }

    void HandPull( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Target, float Hertz ) noexcept
    {
        auto* pGame = game::From(GameMgr); auto* pS = pGame ? pGame->m_pPhysics : nullptr; if (!pS) return;
        if (!b3Joint_IsValid(pS->m_HandJoint) || !b3Body_IsValid(pS->m_HandBody)) { HandRelease(GameMgr); return; }
        b3Joint_SetLocalFrameA(pS->m_HandJoint, { { Target.m_X, Target.m_Y, Target.m_Z }, { { 0, 0, 0 }, 1 } });
        b3MotorJoint_SetLinearHertz(pS->m_HandJoint, Hertz);
        b3Body_SetAwake(pS->m_HandBody, true);
    }

    ray_hit CastShapeClosest( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const query_shape& Shape, const xmath::fvec3& Translation, std::uint64_t SkipEntity, bool bNoParts ) noexcept
    {
        ray_hit Out;
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return Out;
        const auto EntityOf = [](b3ShapeId S) noexcept { return static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(b3Body_GetUserData(b3Shape_GetBody(S)))); };
        const auto H = physics::CastShapeClosest(pSystem->m_Backend.World(), Origin, Shape, Translation, QueryFilter(bNoParts), [&](b3ShapeId S) { return SkipEntity && EntityOf(S) == SkipEntity; });
        if (!H.m_bHit) return Out;
        Out = { true, H.m_Point, H.m_Normal, H.m_Fraction, EntityOf(H.m_Shape) };
        return Out;
    }

    int TakeImpacts( xecs::game_mgr::instance& GameMgr, impact* pOut, int MaxOut ) noexcept
    {
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return 0;
        const int n = int(pSystem->m_HitsUnread.size());
        for (int i = 0; i < n; ++i)
        {
            const auto& H = pSystem->m_HitsUnread[std::size_t(i)];
            const std::uint64_t Id = ++pSystem->m_nHits;
            const auto Mass = [](b3ShapeId S) noexcept { if (!b3Shape_IsValid(S)) return 0.0f; const auto B = b3Shape_GetBody(S); return b3Body_GetType(B) == b3_dynamicBody ? b3Body_GetMass(B) : 0.0f; };
            if (pOut && i < MaxOut) pOut[i] = { Id, H.m_A.m_Value, H.m_B.m_Value, xmath::fvec3(float(H.m_Point.x), float(H.m_Point.y), float(H.m_Point.z)), xmath::fvec3(H.m_Normal.x, H.m_Normal.y, H.m_Normal.z), H.m_ApproachSpeed, Mass(H.m_ShapeA), Mass(H.m_ShapeB) };
        }
        pSystem->m_HitsUnread.clear();
        return n;
    }

    int OverlapShape( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const query_shape& Shape, std::uint64_t* pOut, int MaxOut, bool bNoParts ) noexcept
    {
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return 0;
        std::vector<b3BodyId> Bodies;
        physics::OverlapShape(pSystem->m_Backend.World(), Origin, Shape, Bodies, QueryFilter(bNoParts));
        for (int i = 0; i < int(Bodies.size()) && pOut && i < MaxOut; ++i) pOut[i] = static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(b3Body_GetUserData(Bodies[std::size_t(i)])));
        return int(Bodies.size());
    }

    // The box round the corners a shape has in its body, lying as the body's most level long side does
    static void LieOver( seen_shape& S, const xmath::fvec3* pCorner, int n, float r, const xmath::fvec3& P, const xmath::fquat& Q, bool bFlat ) noexcept
    {
        const xmath::fvec3 Ax[3]{ Q * xmath::fvec3(1, 0, 0), Q * xmath::fvec3(0, 1, 0), Q * xmath::fvec3(0, 0, 1) }; int Up = 0; for (int i = 1; i < 3; ++i) if (std::fabs(Ax[i].m_Y) > std::fabs(Ax[Up].m_Y)) Up = i;
        if (bFlat) S.m_Tilt = std::acos(std::min(1.0f, std::fabs(Ax[Up].m_Y)));
        const auto& L = Ax[Up == 0 ? 2 : 0]; S.m_Yaw = std::atan2(-L.m_Z, L.m_X); const float s = std::sin(S.m_Yaw), c = std::cos(S.m_Yaw); float x0 = 1e9f, x1 = -1e9f, z0 = 1e9f, z1 = -1e9f; S.m_Low = 1e9f; S.m_High = -1e9f;
        for (int i = 0; i < n; ++i)
        {
            const auto W = P + Q * pCorner[i]; const float x = W.m_X * c - W.m_Z * s, z = W.m_X * s + W.m_Z * c;
            x0 = std::min(x0, x - r); x1 = std::max(x1, x + r); z0 = std::min(z0, z - r); z1 = std::max(z1, z + r); S.m_Low = std::min(S.m_Low, W.m_Y - r); S.m_High = std::max(S.m_High, W.m_Y + r);
        }
        const float x = 0.5f * (x0 + x1), z = 0.5f * (z0 + z1); S.m_HalfX = 0.5f * (x1 - x0); S.m_HalfZ = 0.5f * (z1 - z0); S.m_At = xmath::fvec3(x * c + z * s, 0.5f * (S.m_Low + S.m_High), -x * s + z * c);
    }
    static void LieOver( seen_shape& S, const b3AABB& B ) noexcept
    {
        S.m_bMesh = true; S.m_At = xmath::fvec3(0.5f * (B.lowerBound.x + B.upperBound.x), 0.5f * (B.lowerBound.y + B.upperBound.y), 0.5f * (B.lowerBound.z + B.upperBound.z));
        S.m_HalfX = 0.5f * (B.upperBound.x - B.lowerBound.x); S.m_HalfZ = 0.5f * (B.upperBound.z - B.lowerBound.z); S.m_Low = B.lowerBound.y; S.m_High = B.upperBound.y;
    }
    static void Corners( const xmath::fvec3& Lo, const xmath::fvec3& Hi, xmath::fvec3 (&Out)[8] ) noexcept { for (int i = 0; i < 8; ++i) Out[i] = xmath::fvec3(i & 1 ? Hi.m_X : Lo.m_X, i & 2 ? Hi.m_Y : Lo.m_Y, i & 4 ? Hi.m_Z : Lo.m_Z); }

    int ShapesAround( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Min, const xmath::fvec3& Max, seen_shape* pOut, int MaxOut ) noexcept
    {
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return 0;
        struct ctx { seen_shape* m_pOut; int m_Max, m_n = 0; } C{ pOut, pOut ? MaxOut : 0 };
        (void)b3World_OverlapAABB(pSystem->m_Backend.World(), b3AABB{ { Min.m_X, Min.m_Y, Min.m_Z }, { Max.m_X, Max.m_Y, Max.m_Z } }, QueryFilter(true), [](b3ShapeId Shape, void* p) -> bool
        {
            auto& C = *static_cast<ctx*>(p); if (b3Shape_IsSensor(Shape)) return true;
            const auto Body = b3Shape_GetBody(Shape); seen_shape S; S.m_Entity = static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(b3Body_GetUserData(Body))); S.m_bLoose = b3Body_GetType(Body) == b3_dynamicBody; S.m_bPart = physics::SolidPartOf(Shape) >= 0;
            const auto V = [](const b3Vec3& v) noexcept { return xmath::fvec3(v.x, v.y, v.z); }; const auto X = b3Body_GetPosition(Body); const auto R = b3Body_GetRotation(Body); const xmath::fvec3 P(float(X.x), float(X.y), float(X.z)); const xmath::fquat Q(R.v.x, R.v.y, R.v.z, R.s); xmath::fvec3 Pt[8];
            switch (b3Shape_GetType(Shape))
            {
            case b3_sphereShape:  { const auto s = b3Shape_GetSphere(Shape); Pt[0] = V(s.center); LieOver(S, Pt, 1, s.radius, P, Q, false); break; }
            case b3_capsuleShape: { const auto c = b3Shape_GetCapsule(Shape); Pt[0] = V(c.center1); Pt[1] = V(c.center2); LieOver(S, Pt, 2, c.radius, P, Q, false); break; }
            case b3_hullShape:    { const auto& B = b3Shape_GetHull(Shape)->aabb; Corners(V(B.lowerBound), V(B.upperBound), Pt); LieOver(S, Pt, 8, 0, P, Q, true); break; }
            default:              LieOver(S, b3Shape_GetAABB(Shape));
            }
            if (C.m_n < C.m_Max) C.m_pOut[C.m_n] = S; ++C.m_n; return true;
        }, &C);
        return C.m_n;
    }

    int ShapesAroundColliders( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Min, const xmath::fvec3& Max, seen_shape* pOut, int MaxOut ) noexcept
    {
        auto* pGame = game::From(GameMgr); auto* pSystem = pGame ? pGame->m_pPhysics : nullptr; if (!pSystem) return 0; int n = 0; if (!pOut) MaxOut = 0;
        xecs::query::instance Query; Query.m_Must.AddFromComponents<transform, physics_body_properties>(); Query.m_NoneOf.AddFromComponents<xecs::component::parent>(); auto Found = pSystem->Search(Query);
        pSystem->Foreach(Found, [&](const xecs::component::entity& Entity, const transform& T, const physics_dynamics* pDyn, const physics_collider_box* pBoxes, const physics_collider_sphere* pSpheres, const physics_collider_capsule* pCapsules, const physics_collider_cylinder* pCylinders, const physics_collider_mesh* pMeshes) noexcept
        {
            if (!pBoxes && !pSpheres && !pCapsules && !pCylinders && !pMeshes) return; xmath::fvec3 Pt[8]; const bool bLoose = system::ResolveBodyType(pDyn, pSystem->hasComponents<xlioncore::static_tag>(Entity)) == b3_dynamicBody; constexpr float Least = 1e-4f;
            const auto Put = [&](seen_shape& S)
            {
                const float r = std::hypot(S.m_HalfX, S.m_HalfZ); if (S.m_High < Min.m_Y || S.m_Low > Max.m_Y || S.m_At.m_X + r < Min.m_X || S.m_At.m_X - r > Max.m_X || S.m_At.m_Z + r < Min.m_Z || S.m_At.m_Z - r > Max.m_Z) return;
                S.m_Entity = Entity.m_Value; S.m_bLoose = bLoose; if (n < MaxOut) pOut[n] = S; ++n;
            };
            // (a shape of half size H at C, turned by Q in its body: the box round it in the body, as the hull's own bounds are)
            const auto Box = [&](const xmath::fvec3& C, const xmath::fquat& Q, const xmath::fvec3& H) { xmath::fvec3 K[8], Lo(1e9f, 1e9f, 1e9f), Hi(-1e9f, -1e9f, -1e9f); Corners(H * -1.0f, H, K); for (const auto& k : K) { const auto P = C + Q * k; Lo = xmath::fvec3(std::min(Lo.m_X, P.m_X), std::min(Lo.m_Y, P.m_Y), std::min(Lo.m_Z, P.m_Z)); Hi = xmath::fvec3(std::max(Hi.m_X, P.m_X), std::max(Hi.m_Y, P.m_Y), std::max(Hi.m_Z, P.m_Z)); } seen_shape S; Corners(Lo, Hi, Pt); LieOver(S, Pt, 8, 0, T.m_Position, T.m_Rotation, true); Put(S); };
            if (pBoxes) for (const auto& B : pBoxes->m_Boxes) if (const auto H = (B.m_Size * T.m_Scale * 0.5f).AbsCopy(); !B.m_IsSensor && std::min({ H.m_X, H.m_Y, H.m_Z }) > Least) Box(B.m_Center * T.m_Scale, B.m_Orientation, H);
            if (pSpheres) for (const auto& B : pSpheres->m_Spheres) if (const float r = collider_scale::Sphere(B, T.m_Scale); !B.m_IsSensor && r > Least) { seen_shape S; Pt[0] = B.m_Center * T.m_Scale; LieOver(S, Pt, 1, r, T.m_Position, T.m_Rotation, false); Put(S); }
            if (pCapsules) for (const auto& B : pCapsules->m_Capsules) if (const auto Z = collider_scale::Capsule(B, T.m_Scale); !B.m_IsSensor && Z.m_Radius > Least) { seen_shape S; const auto C = B.m_Center * T.m_Scale, h = B.m_Orientation * xmath::fvec3(0, Z.m_HalfSpine, 0); Pt[0] = C - h; Pt[1] = C + h; LieOver(S, Pt, 2, Z.m_Radius, T.m_Position, T.m_Rotation, false); Put(S); }
            if (pCylinders) for (const auto& B : pCylinders->m_Cylinders) if (const auto Z = collider_scale::Cylinder(B, T.m_Scale); !B.m_IsSensor && Z.m_Radius > Least && Z.m_HalfHeight > Least) Box(B.m_Center * T.m_Scale, B.m_Orientation, xmath::fvec3(Z.m_Radius, Z.m_HalfHeight, Z.m_Radius));
            if (pMeshes) for (const auto& M : pMeshes->m_Meshes) if (const std::uint64_t Key = M.m_Geom.m_Instance.m_Value; Key && pSystem->m_Backend.HasMesh(Key))      // (made by who asked first what stands there: CastRayColliders)
            { seen_shape S; const auto& p = T.m_Position; const auto& q = T.m_Rotation; LieOver(S, b3ComputeMeshAABB(pSystem->m_Backend.Mesh(Key, {}, {}), b3Transform{ { p.m_X, p.m_Y, p.m_Z }, { { q.m_X, q.m_Y, q.m_Z }, q.m_W } }, { T.m_Scale.m_X, T.m_Scale.m_Y, T.m_Scale.m_Z })); Put(S); }
        });
        return n;
    }

    xmath::fvec3 MoveCapsule( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Base, float Radius, float Height, float Step
                            , const xmath::fvec3& Delta, std::span<const mover_plane> Extra ) noexcept
    {
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem || Radius <= 0) return Delta;
        const auto World = pSystem->m_Backend.World();
        const float Bottom = std::max(Step, 0.0f) + Radius, Top = std::max(Bottom, Height - Radius);
        const b3Capsule Mover{ { 0, Bottom, 0 }, { 0, Top, 0 }, Radius };
        struct ctx { std::vector<b3CollisionPlane> m_Planes; } C;
        b3Pos P{ Base.m_X, Base.m_Y, Base.m_Z };
        const b3Pos Target{ Base.m_X + Delta.m_X, Base.m_Y + Delta.m_Y, Base.m_Z + Delta.m_Z };
        for (int Iteration = 0; Iteration < 5; ++Iteration)       // (Box3D's sample: collide, solve the planes, cast what is left; until it settles)
        {
            C.m_Planes.clear();
            // (QueryFilter(true): a ragdoll's parts are not walls to its capsule - a Supported ragdoll's kinematic hips pushed the capsule that
            // carries its animation, and the two ran away together, 150 m in 6 s in the Walking Gym, 2026-12-30; dynamic parts were skipped already)
            b3World_CollideMover(World, P, &Mover, QueryFilter(true), [](b3ShapeId S, const b3PlaneResult* pR, int n, void* p) -> bool
            {
                if (b3Body_GetType(b3Shape_GetBody(S)) == b3_dynamicBody || b3Shape_IsSensor(S)) return true;
                for (int i = 0; i < n; ++i) static_cast<ctx*>(p)->m_Planes.push_back({ pR[i].plane, FLT_MAX, 0.0f, true });
                return true;
            }, &C);
            const b3Vec3 Moved{ float(P.x - Base.m_X), float(P.y - Base.m_Y), float(P.z - Base.m_Z) };
            for (const auto& E : Extra)         // (given relative to Base: shifted to where the mover is now)
                C.m_Planes.push_back({ { { E.m_Normal.m_X, E.m_Normal.m_Y, E.m_Normal.m_Z }, E.m_Offset - (E.m_Normal.m_X * Moved.x + E.m_Normal.m_Y * Moved.y + E.m_Normal.m_Z * Moved.z) }, FLT_MAX, 0.0f, true });
            const b3Vec3 Want{ float(Target.x - P.x), float(Target.y - P.y), float(Target.z - P.z) };
            auto D = b3SolvePlanes(Want, C.m_Planes.data(), int(C.m_Planes.size())).delta;
            const float F = b3World_CastMover(World, P, &Mover, D, QueryFilter(true), [](b3ShapeId S, void*) -> bool { return b3Body_GetType(b3Shape_GetBody(S)) != b3_dynamicBody && !b3Shape_IsSensor(S); }, nullptr);
            D = b3Vec3{ D.x * F, D.y * F, D.z * F };
            P = b3Pos{ P.x + D.x, P.y + D.y, P.z + D.z };
            if (D.x * D.x + D.y * D.y + D.z * D.z < 1e-8f) break;
        }
        return xmath::fvec3(float(P.x - Base.m_X), float(P.y - Base.m_Y), float(P.z - Base.m_Z));
    }

    int PushBodies( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Center, float Radius, const xmath::fvec3& Velocity, pushed_body* pOut, int MaxOut ) noexcept
    {
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        const float Speed = Velocity.Length();
        if (!pSystem || Speed < 1e-4f) return 0;
        struct ctx { std::vector<b3BodyId> m_Bodies; } C;
        const b3AABB Box{ { Center.m_X - Radius, Center.m_Y - Radius, Center.m_Z - Radius }, { Center.m_X + Radius, Center.m_Y + Radius, Center.m_Z + Radius } };
        b3World_OverlapAABB(pSystem->m_Backend.World(), Box, b3DefaultQueryFilter(), [](b3ShapeId Shape, void* p) -> bool
        {
            auto& C = *static_cast<ctx*>(p); const auto Body = b3Shape_GetBody(Shape);
            if (b3Body_GetType(Body) == b3_dynamicBody && std::none_of(C.m_Bodies.begin(), C.m_Bodies.end(), [&](b3BodyId B) { return B.index1 == Body.index1 && B.generation == Body.generation; })) C.m_Bodies.push_back(Body);
            return true;
        }, &C);
        const auto Dir = Velocity * (1.0f / Speed);
        int nOut = 0;
        for (const auto B : C.m_Bodies)
        {
            if (pOut && nOut < MaxOut)
            {
                const auto P = b3Body_GetPosition(B); const auto Q = b3Body_GetRotation(B);
                pOut[nOut++] = { static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(b3Body_GetUserData(B))), xmath::fvec3(float(P.x), float(P.y), float(P.z)), xmath::fquat(Q.v.x, Q.v.y, Q.v.z, Q.s) };
            }
            const auto V = b3Body_GetLinearVelocity(B);
            const float Along = V.x * Dir.m_X + V.y * Dir.m_Y + V.z * Dir.m_Z;
            if (Along >= Speed) continue;
            const float Add = Speed - Along;
            b3Body_SetLinearVelocity(B, b3Vec3{ V.x + Dir.m_X * Add, V.y + Dir.m_Y * Add, V.z + Dir.m_Z * Add });
            b3Body_SetAwake(B, true);
        }
        return int(C.m_Bodies.size());
    }

    bool TeleportDynamicBody
    ( xecs::game_mgr::instance&  GameMgr
    , xecs::component::entity    Entity
    , const xmath::fvec3&        Position
    , const xmath::fquat&        Rotation
    ) noexcept
    {
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return false;

        auto* pBody = GetComponentPtr<physics_body>(GameMgr, Entity);
        if (!pBody || pBody->m_CachedBodyType != b3_dynamicBody) return false;

        pSystem->TeleportBody(*pBody, Position, Rotation);
        return true;
    }

    bool CarryBody( xecs::game_mgr::instance& GameMgr, xecs::component::entity Entity, bool bCarried, const xmath::fvec3& P, const xmath::fquat& Q, const xmath::fvec3& V, const xmath::fvec3& W, carried_body* pInfo ) noexcept
    {
        auto* pGame = game::From(GameMgr); auto* pSystem = pGame ? pGame->m_pPhysics : nullptr; if (!pSystem || !GameMgr.m_ComponentMgr.isEntityValid(Entity)) return false;
        auto* pBody = GetComponentPtr<physics_body>(GameMgr, Entity); if (!pBody || B3_IS_NULL(pBody->m_BodyId) || !b3Body_IsValid(pBody->m_BodyId) || b3Body_GetType(pBody->m_BodyId) == b3_staticBody) return false;
        const auto Id = pBody->m_BodyId;
        if (bCarried)
        {
            if (pInfo) { const auto B = b3Body_ComputeAABB(Id); const auto O = b3Body_GetPosition(Id); pInfo->m_Below = float(O.y) - float(B.lowerBound.y); pInfo->m_Kg = b3Body_GetMass(Id);
                         pInfo->m_Half = xmath::fvec3(float(B.upperBound.x) - float(B.lowerBound.x), float(B.upperBound.y) - float(B.lowerBound.y), float(B.upperBound.z) - float(B.lowerBound.z)) * 0.5f; }
            if (b3Body_IsEnabled(Id)) b3Body_Disable(Id);
            return true;
        }
        if (!b3Body_IsEnabled(Id)) b3Body_Enable(Id);
        pSystem->TeleportBody(*pBody, P, Q); b3Body_SetLinearVelocity(Id, { V.m_X, V.m_Y, V.m_Z }); b3Body_SetAngularVelocity(Id, { W.m_X, W.m_Y, W.m_Z });
        return true;
    }

    // (the joint's own numbers are those of the other body seen from this one: the other way round for this one)
    static b3JointId HingeJoint( xecs::game_mgr::instance& GameMgr, xecs::component::entity Entity, physics_joint*& pJ, b3BodyId& Id ) noexcept
    {
        if (!GameMgr.m_ComponentMgr.isEntityValid(Entity)) return b3_nullJointId;
        pJ = GetComponentPtr<physics_joint>(GameMgr, Entity); const auto* pBody = GetComponentPtr<physics_body>(GameMgr, Entity);
        if (!pJ || !pBody || pJ->m_bBroken || B3_IS_NULL(pBody->m_BodyId) || !b3Body_IsValid(pBody->m_BodyId) || B3_IS_NULL(pJ->m_JointId) || !b3Joint_IsValid(pJ->m_JointId)) return b3_nullJointId;
        if (pJ->m_Kind != physics_joint::kind::REVOLUTE && pJ->m_Kind != physics_joint::kind::PRISMATIC) return b3_nullJointId;
        Id = pBody->m_BodyId; return pJ->m_JointId;
    }

    hinge_now HingeOf( xecs::game_mgr::instance& GameMgr, xecs::component::entity Entity ) noexcept
    {
        hinge_now H; physics_joint* pJ = nullptr; b3BodyId Id = b3_nullBodyId; const auto J = HingeJoint(GameMgr, Entity, pJ, Id); if (B3_IS_NULL(J)) return H;
        const bool bSlide = pJ->m_Kind == physics_joint::kind::PRISMATIC; const auto F = b3Joint_GetLocalFrameA(J); const auto P = b3Body_GetPosition(Id); const auto Q = b3Body_GetRotation(Id);
        const auto A = b3RotateVector(Q, F.p), X = b3RotateVector(Q, b3RotateVector(F.q, bSlide ? b3Vec3{ 1, 0, 0 } : b3Vec3{ 0, 0, 1 }));
        H.m_bThere = true; H.m_bSlide = bSlide; H.m_Anchor = xmath::fvec3(float(P.x) + A.x, float(P.y) + A.y, float(P.z) + A.z); H.m_Axis = xmath::fvec3(X.x, X.y, X.z);
        H.m_At = -(bSlide ? b3PrismaticJoint_GetTranslation(J) : b3RevoluteJoint_GetAngle(J)); H.m_bLimit = pJ->m_EnableLimit;
        if (const float k = bSlide ? 1.0f : 0.01745329f; H.m_bLimit) { H.m_Low = -pJ->m_UpperLimit * k; H.m_High = -pJ->m_LowerLimit * k; }      // (what it is made with: shut, the joint's own are closed)
        return H;
    }

    // The joint's limits: its own, or shut where it was made
    static void ShutHinge( b3JointId J, const physics_joint& P, bool bShut ) noexcept
    {
        if (P.m_Kind == physics_joint::kind::PRISMATIC) { b3PrismaticJoint_EnableLimit(J, bShut || P.m_EnableLimit); b3PrismaticJoint_SetLimits(J, bShut ? 0 : P.m_LowerLimit, bShut ? 0 : P.m_UpperLimit); }
        else { constexpr float k = 0.01745329f; b3RevoluteJoint_EnableLimit(J, bShut || P.m_EnableLimit); b3RevoluteJoint_SetLimits(J, bShut ? 0 : P.m_LowerLimit * k, bShut ? 0 : P.m_UpperLimit * k); }
    }

    bool RestHinge( xecs::game_mgr::instance& GameMgr, xecs::component::entity Entity, float Near, float Give ) noexcept
    {
        physics_joint* pJ = nullptr; b3BodyId Id = b3_nullBodyId; const auto J = HingeJoint(GameMgr, Entity, pJ, Id); if (B3_IS_NULL(J)) return false;
        if (pJ->m_EnableMotor || pJ->m_EnableSpring) return DriveHinge(GameMgr, Entity, 0, 0);
        const bool bShut = std::fabs(pJ->m_Kind == physics_joint::kind::PRISMATIC ? b3PrismaticJoint_GetTranslation(J) : b3RevoluteJoint_GetAngle(J)) <= Near;
        (void)DriveHinge(GameMgr, Entity, 0, std::max(1e-3f, Give)); if (bShut) ShutHinge(J, *pJ, true); return true;
    }

    bool DriveHinge( xecs::game_mgr::instance& GameMgr, xecs::component::entity Entity, float Speed, float Force ) noexcept
    {
        physics_joint* pJ = nullptr; b3BodyId Id = b3_nullBodyId; const auto J = HingeJoint(GameMgr, Entity, pJ, Id); if (B3_IS_NULL(J)) return false;
        ShutHinge(J, *pJ, false); const bool bOwn = Force <= 0; const bool bOn = bOwn ? pJ->m_EnableMotor : true; const bool bSlide = pJ->m_Kind == physics_joint::kind::PRISMATIC;
        const float v = bOwn ? pJ->m_MotorSpeed * (bSlide ? 1.0f : 0.01745329f) : -Speed, f = bOwn ? pJ->m_MaxMotorTorque : Force;
        if (bSlide) { b3PrismaticJoint_EnableMotor(J, bOn); b3PrismaticJoint_SetMotorSpeed(J, v); b3PrismaticJoint_SetMaxMotorForce(J, f); }
        else        { b3RevoluteJoint_EnableMotor(J, bOn);  b3RevoluteJoint_SetMotorSpeed(J, v);  b3RevoluteJoint_SetMaxMotorTorque(J, f); }
        b3Body_SetAwake(Id, true);
        return true;
    }

    ragdoll* ActivateRagdoll( xecs::game_mgr::instance& GameMgr, const xanimation::body_graph& Graph
                            , std::span<const xanimation::rigid> RestModel, std::span<const xanimation::rigid> BonePrev, std::span<const xanimation::rigid> BoneCur
                            , float Dt, std::span<const std::pair<int, int>> Filter, const ragdoll_params& Params, std::string* pNote ) noexcept
    {
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem || Dt <= 0) return nullptr;
        auto p = std::make_unique<ragdoll>();
        p->m_Graph = Graph;
        p->m_SubSteps = std::max(1, Params.m_SubSteps);
        xanimation::ragdoll_runtime_settings Set;
        Set.m_Box.m_PassiveStiffness = Params.m_PassiveStiffness; Set.m_Box.m_FrictionFactor = Params.m_FrictionFactor; Set.m_Box.m_JointHertz = Params.m_JointHertz;
        Set.m_Size = Params.m_Size;
        p->m_Size = Params.m_Size; p->m_bFollowAnimation = Params.m_bFollowAnimation; if (p->m_bFollowAnimation) xanimation::AnchorsFromPose(p->m_Graph, BoneCur);
        p->m_Runtime = xanimation::ActivateRagdoll(pSystem->m_Backend.World(), p->m_Graph, RestModel, BonePrev, BoneCur, Dt, Filter, Set); p->OpenStepLog();
        if (p->m_bFollowAnimation) xanimation::FollowAnimation(p->m_Runtime, p->m_Graph, BoneCur);
        for (auto Id : p->m_Runtime.m_Box.m_Bodies)
        {
            std::vector<b3ShapeId> Sh(std::size_t(std::max(0, b3Body_GetShapeCount(Id)))); const int n = Sh.empty() ? 0 : b3Body_GetShapes(Id, Sh.data(), int(Sh.size()));
            for (int k = 0; k < n; ++k) { auto F = b3Shape_GetFilter(Sh[std::size_t(k)]); F.categoryBits = kRagdollCategoryBit; b3Shape_SetFilter(Sh[std::size_t(k)], F, true); }
        }
        if (pNote) *pNote = p->m_Runtime.m_Note;
        pSystem->m_Ragdolls.push_back(std::move(p));
        pSystem->UpdateSubSteps();
        return pSystem->m_Ragdolls.back().get();
    }

    void DeactivateRagdoll( xecs::game_mgr::instance& GameMgr, ragdoll* pRagdoll ) noexcept
    {
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem || !pRagdoll) return;
        auto& V = pSystem->m_Ragdolls;
        for (auto It = V.begin(); It != V.end(); ++It) if (It->get() == pRagdoll) { ReleaseRagdollPull(**It); LetRagdollGo(**It); xanimation::DeactivateRagdoll((*It)->m_Runtime); V.erase(It); break; }
        pSystem->UpdateSubSteps();
    }

    void PoseRagdoll( const ragdoll& R, const xanimation::skeleton_view& Skel, float Alpha, std::span<const xanimation::rigid> Animated, std::span<xanimation::rigid> Out ) noexcept
    {
        xanimation::PoseRagdollBones(R.m_Runtime, Skel, std::clamp(Alpha, 0.0f, 1.0f), Animated, Out);
    }

    void RagdollStats( const ragdoll& R, ragdoll_stats& Out ) noexcept
    {
        Out = {};
        Out.m_MaxAnchor = xanimation::MeasureJoints(R.m_Graph, R.m_Runtime.m_Cur, {}).m_MaxAnchor;
        double MY = 0;
        for (auto Id : R.m_Runtime.m_Box.m_Bodies)
        {
            if (!b3Body_IsValid(Id)) continue;
            const auto D = b3Body_GetMassData(Id);
            const auto V = xanimation::FromB3(b3Body_GetLinearVelocity(Id)), Wl = xanimation::FromB3(b3Body_GetRotation(Id)).ConjugateCopy() * xanimation::FromB3(b3Body_GetAngularVelocity(Id));
            const auto& I = D.inertia;
            const xmath::fvec3 IW(I.cx.x * Wl.m_X + I.cy.x * Wl.m_Y + I.cz.x * Wl.m_Z, I.cx.y * Wl.m_X + I.cy.y * Wl.m_Y + I.cz.y * Wl.m_Z, I.cx.z * Wl.m_X + I.cy.z * Wl.m_Y + I.cz.z * Wl.m_Z);
            Out.m_KE += 0.5f * D.mass * V.Dot(V) + 0.5f * Wl.Dot(IW);
            Out.m_Mass += D.mass; MY += double(D.mass) * double(b3Body_GetWorldCenter(Id).y);
            if (V.Length() > Out.m_MaxSpeed) { Out.m_MaxSpeed = V.Length(); Out.m_iFastest = Out.m_nBodies; }
            Out.m_nAwake += b3Body_IsAwake(Id) ? 1 : 0; ++Out.m_nBodies;
        }
        Out.m_ComY = Out.m_Mass > 0 ? float(MY / Out.m_Mass) : 0.0f;
    }

    float TrackRagdoll( ragdoll& R, std::span<const xanimation::rigid> BonePrev, std::span<const xanimation::rigid> BoneCur, float Dt, const ragdoll_tracking& P, float* pWorldRms ) noexcept
    {
        const auto& G = R.m_Graph; auto& Box = R.m_Runtime.m_Box;
        if (Box.m_Bodies.empty() || G.m_Bodies.size() != Box.m_Bodies.size() || Dt <= 0) return -1;
        if (R.m_pPose || R.m_pClip) return -1;     // (pose-goal / clip-track mode owns the drives and the root: RagdollPoseGoalOff gives them back)
        std::vector<xanimation::rigid> Cur(G.m_Bodies.size()), Prev(G.m_Bodies.size());
        for (std::size_t i = 0; i < G.m_Bodies.size(); ++i)
        {
            const auto b = std::size_t(G.m_Bodies[i].m_Bone);
            if (b >= BoneCur.size() || b >= BonePrev.size()) return -1;
            Cur[i]  = xanimation::BodyFromBone(BoneCur[b],  G.m_Bodies[i]);
            Prev[i] = xanimation::BodyFromBone(BonePrev[b], G.m_Bodies[i]);
        }
        if (R.m_bFollowAnimation) xanimation::FollowAnimation(R.m_Runtime, R.m_Graph, BoneCur);
        if (P.m_bSupported)
        {
            const auto Root = Box.m_Bodies[0];
            if (b3Body_GetType(Root) != b3_kinematicBody) b3Body_SetType(Root, b3_kinematicBody);
            b3Body_SetTargetTransform(Root, b3MakeWorldTransform(xanimation::ToB3(Cur[0])), Dt, true);
            // (a body turned more than 100 deg off its animated self is put back on it: a walker's foot caught a step's edge, turned round 160 to
            // 180 deg, and its spring, which pulls the short way round, held it so to the lane's end - the Walking Gym, 2027-01-02)
            static const bool s_bUnflip = [] { char* p = nullptr; std::size_t n = 0; const bool b = !(_dupenv_s(&p, &n, "XLION_RAGDOLL_UNFLIP") == 0 && p && *p == '0'); std::free(p); return b; }();
            if (s_bUnflip)
                for (std::size_t i = 1; i < Box.m_Bodies.size() && i < Cur.size(); ++i)
                {
                    const auto Id = Box.m_Bodies[i]; if (b3Body_GetType(Id) != b3_dynamicBody) continue;
                    const auto Now = xanimation::FromB3(b3Body_GetTransform(Id)); auto D = Now.m_Q.ConjugateCopy() * Cur[i].m_Q;
                    if (std::fabs(D.m_W) < 0.6428f)     // (cos 50 deg: the turn between them is over 100 deg)
                    {
                        b3Body_SetTransform(Id, b3Pos{ Cur[i].m_P.m_X, Cur[i].m_P.m_Y, Cur[i].m_P.m_Z }, xanimation::ToB3(Cur[i].m_Q));
                        const auto V = (Cur[i].m_P - Prev[i].m_P) * (1.0f / Dt); b3Body_SetLinearVelocity(Id, xanimation::ToB3(V.Length() < 20.0f ? V : xmath::fvec3(0, 0, 0))); b3Body_SetAngularVelocity(Id, b3Vec3{ 0, 0, 0 });
                    }
                }
        }
        // XLION_RAGDOLL_NO_SELF=1 (a narrowing experiment): the ragdoll's bodies stop colliding with each other (one negative group)
        static const bool s_bNoSelf = [] { char* p = nullptr; std::size_t n = 0; const bool b = _dupenv_s(&p, &n, "XLION_RAGDOLL_NO_SELF") == 0 && p && *p && *p != '0'; std::free(p); return b; }();
        // (a held-up ragdoll, the one that walks: its own bodies pass each other, each ragdoll its own group. Walking, its feet and shins struck each
        // other and the Walking Gym's feet turned 30 to 50 deg off, 2027-01-02. XLION_RAGDOLL_SELF=1: as before)
        static const bool s_bSelf = [] { char* p = nullptr; std::size_t n = 0; const bool b = _dupenv_s(&p, &n, "XLION_RAGDOLL_SELF") == 0 && p && *p == '1'; std::free(p); return b; }();
        if (!s_bSelf && !s_bNoSelf && P.m_bSupported && R.m_nTrack == 0 && R.m_StepN == 0)
        {
            const int Grp = -int(1000 + ((reinterpret_cast<std::uintptr_t>(&R) >> 4) & 0x3FFFFFF));
            for (auto Id : Box.m_Bodies) { b3ShapeId Sh[8]; const int n = b3Body_GetShapes(Id, Sh, 8); for (int k = 0; k < n; ++k) { auto F = b3Shape_GetFilter(Sh[k]); F.groupIndex = Grp; b3Shape_SetFilter(Sh[k], F, true); } }
        }
        if (s_bNoSelf && R.m_nTrack == 0 && R.m_StepN == 0)
            for (auto Id : Box.m_Bodies)
            {
                b3ShapeId Sh[8]; const int n = b3Body_GetShapes(Id, Sh, 8);
                for (int k = 0; k < n; ++k) { auto F = b3Shape_GetFilter(Sh[k]); F.groupIndex = -7; b3Shape_SetFilter(Sh[k], F, true); }
            }
        if (R.m_bWalk && !P.m_bSupported)                 // gait mode (RagdollWalk): its own steps, every physics step (system::ApplySupport)
        {
            if (!R.m_Gait.Ready())
            {   // the legs: the root body's children with a chain of two below (thigh -> shin -> foot); the facing: from the ankles toward the feet's centres
                std::vector<int> Kid(G.m_Bodies.size(), -1); for (const auto& J : G.m_Joints) if (Kid[std::size_t(J.m_BodyA)] < 0) Kid[std::size_t(J.m_BodyA)] = J.m_BodyB;
                xanimation::gait::leg Legs[2]; int n = 0; xmath::fvec3 Toe(0, 0, 0);
                for (const auto& J : G.m_Joints)
                    if (J.m_BodyA == 0 && n < 2) { const int t = J.m_BodyB, c = Kid[std::size_t(t)], f = c >= 0 ? Kid[std::size_t(c)] : -1; if (f < 0) continue;
                        Legs[n++] = { G.m_Bodies[std::size_t(t)].m_Bone, G.m_Bodies[std::size_t(c)].m_Bone, G.m_Bodies[std::size_t(f)].m_Bone };
                        for (const auto& Jf : G.m_Joints) if (Jf.m_BodyB == f) Toe = Toe + (xanimation::FromB3(b3Body_GetWorldCenter(Box.m_Bodies[std::size_t(f)])) - (R.m_Runtime.m_Cur[std::size_t(f)] * Jf.m_FrameB).m_P); }
                if (n == 2)
                {   // (the facing: perpendicular to the hip line - thigh to thigh - the toes only choose which way; the toes alone were off: Lilly's feet
                    // point out, and an explicit heading then made her walk at an angle to her facing and fall)
                    const auto Th0 = R.m_Runtime.m_Cur[std::size_t(G.m_BoneBody[std::size_t(Legs[0].m_Thigh)])].m_P, Th1 = R.m_Runtime.m_Cur[std::size_t(G.m_BoneBody[std::size_t(Legs[1].m_Thigh)])].m_P;
                    const auto Hl = Th0 - Th1; xmath::fvec3 F(Hl.m_Z, 0, -Hl.m_X); if (F.Dot(Toe) < 0) F = F * -1.0f;
                    const float Y0 = std::atan2(F.m_X, F.m_Z);
                    std::printf("[Gait] facing %.0f deg (hip line; the toes said %.0f)\n", Y0 * 57.29578f, std::atan2(Toe.m_X, Toe.m_Z) * 57.29578f); std::fflush(stdout);
                    R.m_Gait.Begin(G, R.m_Runtime.m_Cur, Cur, BoneCur, Legs, Y0);
                    R.m_SubSteps = std::max(R.m_SubSteps, 16);
                }
                std::printf("[Gait] %s\n", R.m_Gait.Ready() ? "on: walking by its own steps" : "NOT on (no two legs of three bodies under the root)"); std::fflush(stdout);
            }
            R.m_BalAnim.clear();
        }
        else if (P.m_GravityFF > 0 && !P.m_bSupported)    // R2: its balance (xanimation::balancer) changes the targets - a step, level feet
        {
            if (!R.m_bBalBegun)
            {
                R.m_bBalBegun = true; R.m_Balancer.m_P.m_GravityFF = P.m_GravityFF;
                R.m_Balancer.Begin(G, Box, R.m_Runtime.m_Cur, Cur);
                std::printf("[Balance] %s: feet bodies %d and %d\n", R.m_Balancer.Ready() ? "on" : "NOT on (no pelvis above the feet)", R.m_Balancer.Foot(0), R.m_Balancer.Foot(1)); std::fflush(stdout);
            }
            // E66 (Tomas 2026-11-19 "they always fold down"): the balancer runs every PHYSICS step (system::ApplySupport, as the headless env runs
            // it), not once a frame - a Debug editor at 15-30 fps ran the controller at that rate, its steps and stance in lumps
            R.m_BalAnim = Cur;
        }
        else
        {
            xanimation::SetTrackingTargets(Box, G, Cur, P.m_Gain, P.m_Damping, Prev, Dt, P.m_FeedForward, 9.81f, P.m_JointTone);
            R.m_BalAnim.clear();
        }
        // (these were inside the comment above since ba5b7b2 - never set: the replay, MeasureTracking and the per-step support read them)
        R.m_TrackTone.assign(P.m_JointTone.begin(), P.m_JointTone.end()); R.m_TrackPrev = Prev; R.m_TrackGain = P.m_Gain; R.m_TrackDamping = P.m_Damping; R.m_TrackFF = P.m_FeedForward; R.m_TrackDt = Dt; R.m_bTrackSupported = P.m_bSupported;
        R.m_TrackTarget = Cur;              // (the steps until the next call pull toward these: ragdoll::MeasureTracking measures each)
        R.m_TrackGravityFF = P.m_bSupported ? 0.0f : P.m_GravityFF;
        R.m_RootAssist = P.m_bSupported ? 0.0f : P.m_RootAssist;
        // What the steps since the last call measured: per joint (returned) and per body in the world; -1 when no step ran since
        float Out = -1;
        if (R.m_StepN > 0)
        {
            Out = float(std::sqrt(R.m_StepSumJ / R.m_StepN)) * 57.29578f;
            if (pWorldRms) *pWorldRms = float(std::sqrt(R.m_StepSumW / R.m_StepN)) * 57.29578f;
            R.m_StepSumJ = R.m_StepSumW = 0; R.m_StepN = 0;
        }
        // XLION_RAGDOLL_TRACK_TRACE=1: each joint's rms (deg) and its child bone, every 240 steps (a narrowing switch)
        static const bool s_bTrace = [] { char* p = nullptr; std::size_t n = 0; const bool b = _dupenv_s(&p, &n, "XLION_RAGDOLL_TRACK_TRACE") == 0 && p && *p && *p != '0'; std::free(p); return b; }();
        if (s_bTrace && R.m_nTrack / 240 != R.m_TraceAt)
        {
            R.m_TraceAt = R.m_nTrack / 240;
            std::printf("[Ragdoll] track trace (%d steps), joint:bone rms deg:", R.m_nTrack);
            for (std::size_t k = 0; k < R.m_TrackErr.size(); ++k) std::printf(" %zu:%d%c %.1f", k, G.m_Joints[k].m_Bone, "NWRS"[std::min(3, int(G.m_Joints[k].m_Adapter.m_Type))], std::sqrt(R.m_TrackErr[k] / R.m_nTrack) * 57.29578);
            std::printf("%c", 10); std::fflush(stdout);
        }
        return Out;
    }

    void IgnoreThing( xecs::game_mgr::instance& GameMgr, std::uint64_t User, std::uint64_t Thing, std::uint64_t Capsule, ragdoll* pRagdoll ) noexcept
    {
        auto* pGame = game::From(GameMgr); auto* pSystem = pGame ? pGame->m_pPhysics : nullptr; if (!pSystem) return;
        const auto BodyOf = [&](std::uint64_t E) { const xecs::component::entity X{ E }; const auto* p = E && GameMgr.m_ComponentMgr.isEntityValid(X) ? GetComponentPtr<physics_body>(GameMgr, X) : nullptr; return p && B3_IS_NON_NULL(p->m_BodyId) && b3Body_IsValid(p->m_BodyId) ? p->m_BodyId : b3_nullBodyId; };
        const auto It = pSystem->m_Ignored.find(User); const auto Its = BodyOf(Thing); const auto First = pRagdoll && !pRagdoll->m_Runtime.m_Box.m_Bodies.empty() ? pRagdoll->m_Runtime.m_Box.m_Bodies[0] : b3_nullBodyId;
        if (It != pSystem->m_Ignored.end())
        {
            const auto& W = It->second; if (Thing && W.m_Thing == Thing && W.m_pRagdoll == pRagdoll && B3_ID_EQUALS(W.m_First, First) && B3_ID_EQUALS(W.m_Its, Its)) return;
            for (const auto J : W.m_Joints) if (b3Joint_IsValid(J)) b3DestroyJoint(J, false);
            pSystem->m_Ignored.erase(It);
        }
        if (!Thing || B3_IS_NULL(Its)) return;
        auto& N = pSystem->m_Ignored[User]; N.m_Thing = Thing; N.m_pRagdoll = pRagdoll; N.m_First = First; N.m_Its = Its;
        const auto Off = [&](b3BodyId B) { if (B3_IS_NULL(B) || !b3Body_IsValid(B) || B3_ID_EQUALS(B, Its)) return; b3FilterJointDef D = b3DefaultFilterJointDef(); D.base.bodyIdA = Its; D.base.bodyIdB = B; N.m_Joints.push_back(b3CreateFilterJoint(b3Body_GetWorld(B), &D)); };
        Off(BodyOf(Capsule)); if (pRagdoll) for (const auto B : pRagdoll->m_Runtime.m_Box.m_Bodies) Off(B);
    }

    void RagdollIgnoreEntity( xecs::game_mgr::instance& GameMgr, ragdoll& R, std::uint64_t Entity ) noexcept
    {
        const xecs::component::entity E{ Entity };
        if (!GameMgr.m_ComponentMgr.isEntityValid(E)) return;
        const auto* pBody = GetComponentPtr<physics_body>(GameMgr, E);
        if (!pBody || B3_IS_NULL(pBody->m_BodyId) || !b3Body_IsValid(pBody->m_BodyId)) return;
        for (auto B : R.m_Runtime.m_Box.m_Bodies)
        {
            b3FilterJointDef D = b3DefaultFilterJointDef();
            D.base.bodyIdA = pBody->m_BodyId; D.base.bodyIdB = B;
            R.m_Runtime.m_Filters.push_back(b3CreateFilterJoint(b3Body_GetWorld(B), &D));
        }
    }

    float RagdollPoseDistance( const ragdoll& R, std::span<const xanimation::rigid> BW, std::vector<std::pair<int, float>>* pPerBody, float* pDrift ) noexcept
    {
        const auto& G = R.m_Graph; const auto& Cur = R.m_Runtime.m_Cur; if (Cur.size() != G.m_Bodies.size() || G.m_Bodies.empty()) return 1e9f;
        auto Pose = [&](std::size_t b) { const auto& B = G.m_Bodies[b]; return std::size_t(B.m_Bone) < BW.size() ? xanimation::BodyFromBone(BW[std::size_t(B.m_Bone)], B).m_Q : xmath::fquat::fromIdentity(); };
        const auto P0 = Pose(0).ConjugateCopy(), C0 = Cur[0].m_Q.ConjugateCopy(); double S = 0;
        if (pDrift) { const auto& B = G.m_Bodies[0]; const auto H = std::size_t(B.m_Bone) < BW.size() ? xanimation::BodyFromBone(BW[std::size_t(B.m_Bone)], B).m_P : Cur[0].m_P;
                      *pDrift = std::hypot(H.m_X - Cur[0].m_P.m_X, H.m_Z - Cur[0].m_P.m_Z); }
        for (std::size_t b = 1; b < G.m_Bodies.size(); ++b)
        {
            const auto D = ((P0 * Pose(b)).ConjugateCopy() * (C0 * Cur[b].m_Q)).NormalizeCopy(); const float w = std::min(std::fabs(D.m_W), 1.0f);
            const float a = 2 * std::acos(w); S += double(a) * a; if (pPerBody) pPerBody->push_back({ G.m_Bodies[b].m_Bone, a });
        }
        return float(std::sqrt(S / double(G.m_Bodies.size() - 1)));
    }
    bool RagdollMpjpe( const ragdoll& R, std::span<const xanimation::rigid> BW, float& Gl, float& Rr ) noexcept
    {
        const auto& G = R.m_Graph; const auto& Cur = R.m_Runtime.m_Cur; if (Cur.size() != G.m_Bodies.size() || G.m_Bodies.empty()) return false;
        auto P = [&](std::size_t b) { const auto& B = G.m_Bodies[b]; return std::size_t(B.m_Bone) < BW.size() ? xanimation::BodyFromBone(BW[std::size_t(B.m_Bone)], B).m_P : Cur[b].m_P; };
        const auto O = P(0) - Cur[0].m_P; double g = 0, r = 0;
        for (std::size_t b = 0; b < G.m_Bodies.size(); ++b) { const auto d = P(b) - Cur[b].m_P; g += d.Length(); r += (d - O).Length(); }
        Gl = float(g / double(G.m_Bodies.size())); Rr = float(r / double(G.m_Bodies.size())); return true;
    }
    float RagdollRootAssistUsed( ragdoll& R ) noexcept { const float a = R.m_AssistN ? float(R.m_AssistSum / R.m_AssistN) : 0.0f; R.m_AssistSum = 0; R.m_AssistN = 0; return a; }
    bool RagdollBalanceGaveUp( const ragdoll& R ) noexcept { return R.m_bBalBegun && R.m_Balancer.GaveUp(); }
    void RagdollWalk( ragdoll& R, float Heading, const xmath::fvec3& Velocity ) noexcept { R.m_bWalk = true; R.m_WalkHeading = Heading; R.m_WalkVel = xmath::fvec3(Velocity.m_X, 0, Velocity.m_Z); }
    void RagdollRhythm( ragdoll& R, std::span<const int> Bones ) noexcept
    {
        R.m_Rhythm.clear();
        for (int b : Bones) R.m_Rhythm.push_back({ b >= 0 && std::size_t(b) < R.m_Graph.m_BoneBody.size() ? R.m_Graph.m_BoneBody[std::size_t(b)] : -1, {} });
    }
    int RagdollRhythmState( const ragdoll& R, std::span<rhythm_state> Out ) noexcept
    {
        const int n = int(std::min(Out.size(), R.m_Rhythm.size()));
        for (int i = 0; i < n; ++i)
        {
            const auto& [b, L] = R.m_Rhythm[std::size_t(i)];
            Out[std::size_t(i)] = { b >= 0 ? L.Phase() : -1.0f, L.m_Live.m_Period, L.m_Live.m_LastDown >= 0 ? L.m_Live.m_Time - L.m_Live.m_LastDown : -1.0f, L.m_Live.m_nDowns, b >= 0 };
        }
        return n;
    }

    int  RagdollWalkSteps( const ragdoll& R ) noexcept { return R.m_bWalk && R.m_Gait.Ready() ? R.m_WalkSteps : -1; }
    bool RagdollWalkHeading( const ragdoll& R, float& Heading ) noexcept { if (!(R.m_bWalk && R.m_Gait.Ready())) return false; Heading = R.m_Gait.Heading(); return true; }

    // the learned modes' drive take-over (the bench's settings): the bundle's gains on the driven joints, passive springs and friction off
    // (limits on), a dynamic root, 16 sub-steps; false: the bundle has no gains
    template< typename T > static bool TakeDrives( ragdoll& R, const T& P ) noexcept
    {
        auto& Box = R.m_Runtime.m_Box; std::array<float, 7> g{}; if (!P.Gains(0, g)) return false;
        for (std::size_t i = 0; i < P.DrivenJoints().size(); ++i)
        {
            P.Gains(i, g); const auto J = Box.m_Joints[P.DrivenJoints()[i]];
            b3SphericalJoint_SetDriveGains(J, b3Vec3{ g[0], g[1], g[2] }, b3Vec3{ g[3], g[4], g[5] }, g[6]); b3SphericalJoint_EnableDrive(J, true);
        }
        for (std::size_t j = 0; j < Box.m_Joints.size(); ++j)
        {
            const auto J = Box.m_Joints[j];
            if (b3Joint_GetType(J) == b3_sphericalJoint) { b3SphericalJoint_EnableSpring(J, false); b3SphericalJoint_EnableMotor(J, false); }
            else if (b3Joint_GetType(J) == b3_revoluteJoint) { b3RevoluteJoint_EnableSpring(J, false); b3RevoluteJoint_EnableMotor(J, false); }
        }
        if (b3Body_GetType(Box.m_Bodies[0]) != b3_dynamicBody) b3Body_SetType(Box.m_Bodies[0], b3_dynamicBody);
        R.m_SubSteps = std::max(R.m_SubSteps, 16);
        return true;
    }
    // the floor under her soles, as the twin puts it: the lowest colliding sphere's bottom now, 2 mm below (> 1e8: no sole spheres)
    static float FloorUnder( const ragdoll& R ) noexcept
    {
        float FloorY = 1e9f;
        for (std::size_t b = 0; b < R.m_Graph.m_Bodies.size(); ++b)
            for (const auto& S : R.m_Graph.m_Bodies[b].m_Shapes)
                if (S.m_Kind == xanimation::shape_kind::SPHERE && S.m_bCollide) FloorY = std::min(FloorY, R.m_Runtime.m_Cur[b].Apply(S.m_Local.m_P).m_Y - S.m_Radius);
        return FloorY > 1e8f ? FloorY : FloorY - 0.002f;
    }

    bool RagdollPoseGoal( ragdoll& R, const char* pDir, const pose_reader* pRead, const xanimation::pose_intention& I, float FloorY, bool bDirectPD, std::string* pWhy ) noexcept
    {
        auto Refuse = [&](const std::string& Why) { if (pWhy) *pWhy = Why; std::printf("[PoseGoal] refused: %s\n", Why.c_str()); std::fflush(stdout); return false; };
        auto& Box = R.m_Runtime.m_Box;
        if (!pDir || Box.m_Bodies.empty() || Box.m_Joints.size() != R.m_Graph.m_Joints.size()) return Refuse("no active ragdoll or bundle");
        if (!R.m_pPose || R.m_PoseDir != pDir)
        {
            R.m_pClip.reset(); R.m_ClipRef = nullptr;
            auto p = std::make_unique<xanimation::pose_student>(); std::string Err;
            // (the feet and sole spheres are found from the frames now: call it while she stands)
            if (!(pRead ? p->LoadFrom(*pRead, Err) : p->Load(pDir, Err)) || !p->Bind(R.m_Graph, R.m_Runtime.m_Cur, Err)) return Refuse(Err);
            if (!TakeDrives(R, *p)) return Refuse("the bundle has no gains.txt (the drives it was trained with)");
            p->SetPrevious(R.m_Runtime.m_Cur);
            R.m_pPose = std::move(p); R.m_PoseDir = pDir; R.m_PoseFloorSet = false;
            std::printf("[PoseGoal] on: %s, %zu driven joints\n", pDir, R.m_pPose->DrivenJoints().size()); std::fflush(stdout);
        }
        if (I.m_Mask.size() != R.m_pPose->DrivenJoints().size() || I.m_Goal.size() != I.m_Mask.size())
            return Refuse("the intention has " + std::to_string(I.m_Mask.size()) + " joints, the body drives " + std::to_string(R.m_pPose->DrivenJoints().size()));
        if (std::isnan(FloorY))
        {   // (the floor under her soles, as the twin puts it: the lowest colliding sphere's bottom now, 2 mm below; kept for the next intentions)
            if (R.m_PoseFloorSet) FloorY = R.m_pPose->Floor();
            else if ((FloorY = FloorUnder(R)) > 1e8f) return Refuse("no sole spheres to find the floor from: pass FloorY");
        }
        R.m_PoseFloorSet = true;
        R.m_pPose->SetFloor(FloorY); R.m_bPosePD = bDirectPD; R.m_pPose->Begin(I);
        return true;
    }
    bool RagdollPoseFollow( ragdoll& R, const char* pDir, const pose_reader* pRead, std::span<const xanimation::rigid> BoneCur, float Every, std::string* pWhy ) noexcept
    {
        if (R.m_pPose && R.m_PoseDir == (pDir ? pDir : "") && R.m_pPose->Time() < Every - 1e-4f) return true;     // (the current goal is still due)
        const auto& G = R.m_Graph; std::vector<xmath::fquat> Goal;
        auto Body = [&](int b) { const auto& B = G.m_Bodies[std::size_t(b)]; return std::size_t(B.m_Bone) < BoneCur.size() ? xanimation::BodyFromBone(BoneCur[std::size_t(B.m_Bone)], B) : xanimation::rigid{}; };
        for (const auto& J : G.m_Joints)
            if (J.m_Adapter.m_Type == xanimation::solver_joint_type::SPHERICAL)
                Goal.push_back(((Body(J.m_BodyA).m_Q * J.m_FrameA.m_Q).ConjugateCopy() * (Body(J.m_BodyB).m_Q * J.m_FrameB.m_Q)).NormalizeCopy());
        xanimation::pose_intention I; I.m_Goal = std::move(Goal); I.m_Mask.assign(I.m_Goal.size(), 1.0f); I.m_DueS = Every; I.m_HoldS = Every; I.m_Support = -1;
        return RagdollPoseGoal(R, pDir, pRead, I, std::numeric_limits<float>::quiet_NaN(), false, pWhy);
    }
    float RagdollClipTrackStepped( const ragdoll& R ) noexcept { return R.m_pClip ? R.m_ClipAhead : 0.0f; }
    bool RagdollClipTrack( ragdoll& R, const char* pKey, const pose_reader* pRead, clip_reference Ref, float FloorY, std::string* pWhy ) noexcept
    {
        auto Refuse = [&](const std::string& Why) { if (pWhy) *pWhy = Why; std::printf("[ClipTrack] refused: %s\n", Why.c_str()); std::fflush(stdout); return false; };
        auto& Box = R.m_Runtime.m_Box;
        if (!pKey || !Ref || Box.m_Bodies.empty() || Box.m_Joints.size() != R.m_Graph.m_Joints.size()) return Refuse("no active ragdoll, bundle or reference");
        if (!R.m_pClip || R.m_PoseDir != pKey)
        {
            RagdollPoseGoalOff(R);
            auto p = std::make_unique<xanimation::clip_tracker>(); std::string Err;
            if (!(pRead ? p->LoadFrom(*pRead, Err) : p->Load(pKey, Err)) || !p->Bind(R.m_Graph, R.m_Runtime.m_Cur, Err)) return Refuse(Err);
            if (!TakeDrives(R, *p)) return Refuse("the bundle has no gains.txt (the drives it was trained with)");
            if (std::isnan(FloorY) && (FloorY = FloorUnder(R)) > 1e8f) return Refuse("no sole spheres to find the floor from: pass FloorY");
            p->SetFloor(FloorY); p->SetPrevious(R.m_Runtime.m_Cur);
            R.m_pClip = std::move(p); R.m_PoseDir = pKey; R.m_nClipTrace = 0; R.m_ClipFloorY = FloorY;
            std::printf("[ClipTrack] on: %s, %zu driven joints, floor %.4f\n", pKey, R.m_pClip->DrivenJoints().size(), FloorY); std::fflush(stdout);
        }
        const bool bStart = !R.m_ClipRef; R.m_ClipRef = std::move(Ref); R.m_ClipAhead = 0;
        if (bStart)
        {   // the start state's velocities, as the bench and the trainer (reference-state init): each body moves as the reference does over the
            // next step (linear at the body origin carried to its centre of mass, angular from the rotation change); the pose stays hers
            std::vector<xanimation::rigid> B1, B2; const float h = 1.0f / 60.0f; R.m_ClipRef(h, B1); R.m_ClipRef(2 * h, B2);
            float Vb = 0; for (const auto Bb : Box.m_Bodies) { const auto v = b3Body_GetLinearVelocity(Bb); Vb = std::max(Vb, std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z)); }     // (P3: the fastest body before the start velocities are set)
            for (std::size_t b = 0; b < R.m_Graph.m_Bodies.size() && b < Box.m_Bodies.size(); ++b)
            {
                const auto& Bd = R.m_Graph.m_Bodies[b]; if (std::size_t(Bd.m_Bone) >= B1.size() || std::size_t(Bd.m_Bone) >= B2.size()) continue;
                const auto F1 = xanimation::BodyFromBone(B1[std::size_t(Bd.m_Bone)], Bd), F2 = xanimation::BodyFromBone(B2[std::size_t(Bd.m_Bone)], Bd);
                const auto Lw = xanimation::clip_tracker::Log(xanimation::clip_tracker::Mul(xanimation::clip_tracker::FQ(F2.m_Q), xanimation::clip_tracker::Cj(xanimation::clip_tracker::FQ(F1.m_Q))));
                const xmath::fvec3 w(Lw.x / h, Lw.y / h, Lw.z / h), v = (F2.m_P - F1.m_P) * (1.0f / h);
                const auto Bb = Box.m_Bodies[b]; const auto C = b3Body_GetWorldCenter(Bb); const auto P = b3Body_GetPosition(Bb);
                const xmath::fvec3 r(C.x - P.x, C.y - P.y, C.z - P.z);
                b3Body_SetLinearVelocity(Bb, b3Vec3{ v.m_X + w.m_Y * r.m_Z - w.m_Z * r.m_Y, v.m_Y + w.m_Z * r.m_X - w.m_X * r.m_Z, v.m_Z + w.m_X * r.m_Y - w.m_Y * r.m_X });
                b3Body_SetAngularVelocity(Bb, b3Vec3{ w.m_X, w.m_Y, w.m_Z });
            }
            if (xanimation::Env("XLION_CLIP_TRACE"))
            {   // (P3: the hand-off - the fastest body before and after the start velocities, and whether the two reference samples coincided)
                float Va = 0; for (const auto Bb : Box.m_Bodies) { const auto v = b3Body_GetLinearVelocity(Bb); Va = std::max(Va, std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z)); }
                float Dm = 0; for (std::size_t k = 0; k < B1.size() && k < B2.size(); ++k) Dm = std::max(Dm, (B2[k].m_P - B1[k].m_P).Length());
                std::printf("[ClipTrace] start: fastest body %.2f m/s before, %.2f m/s after the start velocities; reference samples 1/60 apart differ by %.4f m at most%s\n", Vb, Va, Dm, Dm < 1e-6f ? " (THE SAME FRAME: zero start velocities)" : ""); std::fflush(stdout);
            }
        }
        return true;
    }
    void  RagdollPoseGoalOff( ragdoll& R ) noexcept { R.m_pPose.reset(); R.m_pClip.reset(); R.m_ClipRef = nullptr; R.m_PoseDir.clear(); R.m_PoseFloorSet = false; }
    float RagdollPoseGoalError( const ragdoll& R ) noexcept { return R.m_pPose ? R.m_pPose->SpecifiedError(R.m_Runtime.m_Cur) : -1.0f; }

    void NameRagdollBodies( ragdoll& R, std::uint64_t Entity ) noexcept
    {
        for (auto B : R.m_Runtime.m_Box.m_Bodies) if (b3Body_IsValid(B)) b3Body_SetUserData(B, reinterpret_cast<void*>(static_cast<std::uintptr_t>(Entity)));
    }
    void MakeRagdollHitShapes( ragdoll& R, std::uint64_t Entity ) noexcept
    {
        for (auto B : R.m_Runtime.m_Box.m_Bodies)
        {
            if (!b3Body_IsValid(B)) continue;
            b3Body_SetType(B, b3_kinematicBody); b3Body_SetLinearVelocity(B, b3Vec3_zero); b3Body_SetAngularVelocity(B, b3Vec3_zero);
            b3Body_SetUserData(B, reinterpret_cast<void*>(static_cast<std::uintptr_t>(Entity)));
            b3Body_EnableHitEvents(B, true);
        }
    }

    void MoveRagdollHitShapes( ragdoll& R, std::span<const xanimation::rigid> BoneCur, float Dt, bool bPushBodies ) noexcept
    {
        const auto& G = R.m_Graph; auto& Box = R.m_Runtime.m_Box;
        if (bPushBodies != R.m_bPushBodies)
        {
            R.m_bPushBodies = bPushBodies;
            for (auto B : Box.m_Bodies)
            {
                if (!b3Body_IsValid(B)) continue;
                std::vector<b3ShapeId> Sh(std::size_t(std::max(0, b3Body_GetShapeCount(B)))); const int n = Sh.empty() ? 0 : b3Body_GetShapes(B, Sh.data(), int(Sh.size()));
                for (int k = 0; k < n; ++k) { auto F = b3Shape_GetFilter(Sh[std::size_t(k)]); if (F.maskBits == 0) continue; F.maskBits = bPushBodies ? F.maskBits | kRagdollCategoryBit : F.maskBits & ~kRagdollCategoryBit; b3Shape_SetFilter(Sh[std::size_t(k)], F, true); }
            }
        }
        if (Dt <= 0 || G.m_Bodies.size() != Box.m_Bodies.size()) return;
        for (std::size_t i = 0; i < G.m_Bodies.size(); ++i)
        {
            const auto b = std::size_t(G.m_Bodies[i].m_Bone);
            if (b >= BoneCur.size() || !b3Body_IsValid(Box.m_Bodies[i])) continue;
            b3Body_SetTargetTransform(Box.m_Bodies[i], b3MakeWorldTransform(xanimation::ToB3(xanimation::BodyFromBone(BoneCur[b], G.m_Bodies[i]))), Dt, true);
        }
    }

    int HitRagdoll( xecs::game_mgr::instance& /*GameMgr*/, ragdoll& R, std::uint64_t EventId, const xmath::fvec3& Point, const xmath::fvec3& Impulse ) noexcept
    {
        const auto& Bodies = R.m_Runtime.m_Box.m_Bodies;
        int Best = -1; float BestD = 1e30f;
        for (std::size_t i = 0; i < Bodies.size(); ++i)
        {
            const auto C = b3Body_GetWorldCenter(Bodies[i]);
            const float d = (xmath::fvec3(float(C.x), float(C.y), float(C.z)) - Point).LengthSq();
            if (d < BestD) { BestD = d; Best = int(i); }
        }
        if (R.m_bFollowAnimation && Best >= 0)
        {   // A blow aimed by an animation: the parts near its point share it, nearest first, each up to 4 m/s (all of it on the nearest one threw a
            // 2 kg clavicle and left the chest alone). Its point is on each part, not beside it. Returned: the part that takes most of it
            std::vector<std::pair<float, int>> Near; const float J = Impulse.Length(); float Left = J, Most = 0;
            for (std::size_t i = 0; i < Bodies.size(); ++i) { const auto C = b3Body_GetWorldCenter(Bodies[i]); Near.push_back({ (xmath::fvec3(float(C.x), float(C.y), float(C.z)) - Point).Length(), int(i) }); }
            std::sort(Near.begin(), Near.end());
            for (std::size_t k = 0; k < Near.size() && Left > 1e-3f; ++k)
            {
                const auto [d, i] = Near[k]; if (k > 0 && d > 0.25f * R.m_Size) break;
                if (b3Body_GetType(Bodies[std::size_t(i)]) != b3_dynamicBody && b3Body_GetMass(Bodies[std::size_t(i)]) <= 0) continue;
                const float Take = std::min(Left, 4.0f * b3Body_GetMass(Bodies[std::size_t(i)])); if (Take <= 0) continue;
                const auto C = b3Body_GetWorldCenter(Bodies[std::size_t(i)]); const xmath::fvec3 At(float(C.x), float(C.y), float(C.z));
                R.m_Hits.push_back({ EventId * 64 + k, i, At + (Point - At) * (std::min(d, 0.08f) / std::max(d, 1e-4f)), Impulse * (Take / J) });      // (the ledger: one id per part)
                Left -= Take; if (Take > Most) { Most = Take; Best = i; }
            }
            return Best;
        }
        R.m_Hits.push_back({ EventId, Best, Point, Impulse });
        return Best;
    }

    bool RagdollGive( const ragdoll& R, float Alpha, std::span<xmath::fquat> PerBody ) noexcept
    {
        if (R.m_GiveCur.empty() || PerBody.size() != R.m_GiveCur.size()) return false;
        const xmath::fquat None(0, 0, 0, 1); const float t = std::clamp(Alpha, 0.0f, 1.0f);
        for (std::size_t i = 0; i < PerBody.size(); ++i) PerBody[i] = xmath::fquat::SlerpAccurate(R.m_GivePrev.size() == PerBody.size() ? R.m_GivePrev[i] : None, R.m_GiveCur[i], t).NormalizeSafeCopy();
        return true;
    }

    xanimation::rigid RagdollRootBody( const ragdoll& R, float Alpha ) noexcept
    {
        if (R.m_Runtime.m_Cur.empty()) return {};
        const auto& A = R.m_Runtime.m_Prev[0]; const auto& B = R.m_Runtime.m_Cur[0];
        const float t = std::clamp(Alpha, 0.0f, 1.0f);
        return { A.m_P + (B.m_P - A.m_P) * t, xmath::fquat::SlerpAccurate(A.m_Q, B.m_Q, t).NormalizeSafeCopy() };
    }

    // The editor's world (R5 Drop): a Box3D world with a floor, its ragdolls made and captured exactly as the game's (ActivateRagdoll above)
    struct ragdoll_world
    {
        b3WorldId                               m_World;
        std::vector<std::unique_ptr<ragdoll>>   m_Ragdolls;
    };

    ragdoll_world* CreateRagdollWorld( float FloorY, float Gravity ) noexcept
    {
        auto p = new ragdoll_world;
        b3WorldDef WD = b3DefaultWorldDef(); WD.gravity = { 0, -Gravity, 0 };
        p->m_World = b3CreateWorld(&WD);
        b3BodyDef FD = b3DefaultBodyDef(); FD.position = { 0, FloorY - 0.5f, 0 };
        const b3BodyId Floor = b3CreateBody(p->m_World, &FD);
        b3ShapeDef SD = b3DefaultShapeDef(); const auto Box = b3MakeBoxHull(500, 0.5f, 500);
        b3CreateHullShape(Floor, &SD, &Box.base);
        return p;
    }

    void DestroyRagdollWorld( ragdoll_world* pWorld ) noexcept
    {
        if (!pWorld) return;
        for (auto& p : pWorld->m_Ragdolls) { ReleaseRagdollPull(*p); LetRagdollGo(*p); xanimation::DeactivateRagdoll(p->m_Runtime); }
        b3DestroyWorld(pWorld->m_World);
        delete pWorld;
    }

    ragdoll* ActivateRagdoll( ragdoll_world& World, const xanimation::body_graph& Graph
                            , std::span<const xanimation::rigid> RestModel, std::span<const xanimation::rigid> BonePrev, std::span<const xanimation::rigid> BoneCur
                            , float Dt, std::span<const std::pair<int, int>> Filter, const ragdoll_params& Params, std::string* pNote ) noexcept
    {
        if (Dt <= 0) return nullptr;
        auto p = std::make_unique<ragdoll>();
        p->m_Graph = Graph;
        p->m_SubSteps = std::max(1, Params.m_SubSteps);
        xanimation::ragdoll_runtime_settings Set;
        Set.m_Box.m_PassiveStiffness = Params.m_PassiveStiffness; Set.m_Box.m_FrictionFactor = Params.m_FrictionFactor; Set.m_Box.m_JointHertz = Params.m_JointHertz;
        Set.m_Size = Params.m_Size;
        p->m_Runtime = xanimation::ActivateRagdoll(World.m_World, p->m_Graph, RestModel, BonePrev, BoneCur, Dt, Filter, Set);
        if (pNote) *pNote = p->m_Runtime.m_Note;
        World.m_Ragdolls.push_back(std::move(p));
        return World.m_Ragdolls.back().get();
    }

    void StepRagdollWorld( ragdoll_world& World, float Dt ) noexcept
    {
        int n = 4;      // the game world's rule (system::UpdateSubSteps): max(4, the active ragdolls' sub-steps)
        for (const auto& p : World.m_Ragdolls) n = std::max(n, p->m_SubSteps);
        for (auto& p : World.m_Ragdolls) p->StepPoseGoal(Dt);     // (pose-goal mode: as the game world's ApplySupport)
        b3World_Step(World.m_World, Dt, n);
        for (auto& p : World.m_Ragdolls) { xanimation::CaptureRagdoll(p->m_Runtime); p->StepRhythm(Dt); }
    }

    bool RagdollBodyFrame( const ragdoll& R, int iBody, xanimation::rigid& Out ) noexcept
    {
        const auto& B = R.m_Runtime.m_Box.m_Bodies;
        if (iBody < 0 || iBody >= int(B.size()) || !b3Body_IsValid(B[std::size_t(iBody)])) return false;
        Out = xanimation::FromB3(b3Body_GetTransform(B[std::size_t(iBody)]));
        return true;
    }

    void ReleaseRagdollPull( ragdoll& R ) noexcept
    {
        if (b3Joint_IsValid(R.m_PullJoint)) b3DestroyJoint(R.m_PullJoint, true);
        if (b3Body_IsValid(R.m_PullAnchor)) b3DestroyBody(R.m_PullAnchor);
        R.m_PullJoint = b3_nullJointId; R.m_PullAnchor = b3_nullBodyId; R.m_PullBody = -1;
    }

    bool HangRagdoll( ragdoll& R, int iBone, const xmath::fvec3& Left, const xanimation::hang_place& Place ) noexcept
    {
        const auto& Rest = R.m_Runtime.m_Rest; const auto& G = R.m_Graph; if (iBone < 0 || iBone >= int(Rest.size()) || G.m_Bodies.empty()) return false;
        // (the body the limb grows from: the hips' own, or the one its first bone goes with)
        const int k = std::max(0, G.m_BoneBody[std::size_t(iBone)]); const auto F = xanimation::BodyFromBone(Rest[std::size_t(G.m_Bodies[std::size_t(k)].m_Bone)], G.m_Bodies[std::size_t(k)]).Inverse();
        auto P = Place; P.m_Root = F.m_P + F.m_Q * Rest[std::size_t(iBone)].m_P; P.m_Across = (F.m_Q * Left).NormalizeSafeCopy();
        const auto& B = R.m_Runtime.m_Box.m_Bodies; if (k >= int(B.size()) || !b3Body_IsValid(B[std::size_t(k)])) return false; xanimation::HangBy(R.m_Hang, b3Body_GetWorld(B[std::size_t(k)]), B, k, P); return true;
    }

    void LetRagdollGo( ragdoll& R ) noexcept { xanimation::LetGo(R.m_Hang, R.m_Runtime.m_Box.m_Bodies); }

    // A mouse joint as Box2D v3 makes it: a static anchor and a motor joint whose spring (solved in the step, soft and stable at any stiffness)
    // pulls the grabbed point to the anchor's frame; no torque. Its force is capped at four times the ragdoll's weight (it lifts it by a hand and holds tight, never throws it).
    void PullRagdollBody( ragdoll& R, int iBody, const xmath::fvec3& Local, const xmath::fvec3& Target, float Hertz ) noexcept
    {
        const auto& B = R.m_Runtime.m_Box.m_Bodies;
        if (iBody < 0 || iBody >= int(B.size()) || !b3Body_IsValid(B[std::size_t(iBody)])) { ReleaseRagdollPull(R); return; }
        const auto Id = B[std::size_t(iBody)];
        if (R.m_PullBody != iBody || !b3Joint_IsValid(R.m_PullJoint))
        {
            ReleaseRagdollPull(R);
            float Total = 0; for (auto I : B) if (b3Body_IsValid(I)) Total += b3Body_GetMass(I);
            b3BodyDef AD = b3DefaultBodyDef();
            R.m_PullAnchor = b3CreateBody(b3Body_GetWorld(Id), &AD);
            b3MotorJointDef JD = b3DefaultMotorJointDef();
            JD.base.bodyIdA = R.m_PullAnchor; JD.base.bodyIdB = Id;
            JD.base.localFrameA = { xanimation::ToB3(Target), { { 0, 0, 0 }, 1 } };
            JD.base.localFrameB = { xanimation::ToB3(Local), { { 0, 0, 0 }, 1 } };
            JD.linearHertz = Hertz; JD.linearDampingRatio = 0.7f; JD.maxSpringForce = 4.0f * Total * 9.81f;
            JD.angularHertz = 0; JD.maxSpringTorque = 0; JD.maxVelocityForce = 0; JD.maxVelocityTorque = 0;
            R.m_PullJoint = b3CreateMotorJoint(b3Body_GetWorld(Id), &JD);
            R.m_PullBody  = iBody;
        }
        b3Joint_SetLocalFrameA(R.m_PullJoint, { xanimation::ToB3(Target), { { 0, 0, 0 }, 1 } });
        b3MotorJoint_SetLinearHertz(R.m_PullJoint, Hertz);
        b3Body_SetAwake(Id, true);
    }
}
