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
    ray_hit CastRayClosest( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const xmath::fvec3& Translation ) noexcept
    {
        ray_hit Out;
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return Out;
        const auto R = b3World_CastRayClosest(pSystem->m_Backend.World(), b3Pos{ Origin.m_X, Origin.m_Y, Origin.m_Z }, b3Vec3{ Translation.m_X, Translation.m_Y, Translation.m_Z }, b3DefaultQueryFilter());
        if (!R.hit) return Out;
        Out.m_bHit = true;
        Out.m_Point = xmath::fvec3(float(R.point.x), float(R.point.y), float(R.point.z));
        Out.m_Normal = xmath::fvec3(R.normal.x, R.normal.y, R.normal.z);
        Out.m_Fraction = R.fraction;
        Out.m_Entity = static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(b3Body_GetUserData(b3Shape_GetBody(R.shapeId))));
        return Out;
    }

    ray_hit CastGroundClosest( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const xmath::fvec3& Translation ) noexcept
    {
        ray_hit Out;
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return Out;
        struct ctx { b3ShapeId m_Shape = b3_nullShapeId; b3Pos m_P{}; b3Vec3 m_N{}; float m_F = 2; } C;
        b3World_CastRay(pSystem->m_Backend.World(), b3Pos{ Origin.m_X, Origin.m_Y, Origin.m_Z }, b3Vec3{ Translation.m_X, Translation.m_Y, Translation.m_Z }, b3DefaultQueryFilter()
            , [](b3ShapeId S, b3Pos P, b3Vec3 N, float F, uint64_t, int, int, void* p) -> float
              {
                  if (b3Shape_IsSensor(S)) return -1.0f;
                  const auto B = b3Shape_GetBody(S);
                  if (b3Body_GetUserData(B) == nullptr) return -1.0f;     // (a ragdoll's body - its held pelvis is kinematic: every body without an entity)
                  if (b3Shape_GetFilter(S).categoryBits == kCarrierCategoryBit) return -1.0f;     // (a carrier capsule: not ground)
                  auto& c = *static_cast<ctx*>(p); if (F < c.m_F) { c.m_Shape = S; c.m_P = P; c.m_N = N; c.m_F = F; }
                  return F;
              }, &C);
        if (C.m_F > 1) return Out;
        Out.m_bHit = true;
        Out.m_Point = xmath::fvec3(float(C.m_P.x), float(C.m_P.y), float(C.m_P.z));
        Out.m_Normal = xmath::fvec3(C.m_N.x, C.m_N.y, C.m_N.z);
        Out.m_Fraction = C.m_F;
        Out.m_Entity = static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(b3Body_GetUserData(b3Shape_GetBody(C.m_Shape))));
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

    ray_hit CastGroundSphere( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, float Radius, const xmath::fvec3& Translation ) noexcept
    {
        ray_hit Out;
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return Out;
        const auto H = physics::CastShapeClosest(pSystem->m_Backend.World(), Origin, query_shape::Sphere(Radius), Translation, b3DefaultQueryFilter()
            , [](b3ShapeId S) { return b3Body_GetUserData(b3Shape_GetBody(S)) == nullptr || b3Shape_GetFilter(S).categoryBits == kCarrierCategoryBit; });     // (a ragdoll's bodies, its held kinematic pelvis too, are not ground)
        if (!H.m_bHit) return Out;
        Out = { true, H.m_Point, H.m_Normal, H.m_Fraction, static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(b3Body_GetUserData(b3Shape_GetBody(H.m_Shape)))) };
        return Out;
    }

    ray_hit CastShapeClosest( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const query_shape& Shape, const xmath::fvec3& Translation, std::uint64_t SkipEntity ) noexcept
    {
        ray_hit Out;
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return Out;
        const auto EntityOf = [](b3ShapeId S) noexcept { return static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(b3Body_GetUserData(b3Shape_GetBody(S)))); };
        const auto H = physics::CastShapeClosest(pSystem->m_Backend.World(), Origin, Shape, Translation, b3DefaultQueryFilter(), [&](b3ShapeId S) { return SkipEntity && EntityOf(S) == SkipEntity; });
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

    int OverlapShape( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const query_shape& Shape, std::uint64_t* pOut, int MaxOut ) noexcept
    {
        auto* pGame   = game::From(GameMgr);
        auto* pSystem = pGame ? pGame->m_pPhysics : nullptr;
        if (!pSystem) return 0;
        std::vector<b3BodyId> Bodies;
        physics::OverlapShape(pSystem->m_Backend.World(), Origin, Shape, Bodies);
        for (int i = 0; i < int(Bodies.size()) && pOut && i < MaxOut; ++i) pOut[i] = static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(b3Body_GetUserData(Bodies[std::size_t(i)])));
        return int(Bodies.size());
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
            b3World_CollideMover(World, P, &Mover, b3DefaultQueryFilter(), [](b3ShapeId S, const b3PlaneResult* pR, int n, void* p) -> bool
            {
                // (a ragdoll's bodies have no entity: a Supported ragdoll's kinematic hips pushed its own capsule 42 cm a step - locomotion gate 3, 2026-12-02)
                if (b3Body_GetType(b3Shape_GetBody(S)) == b3_dynamicBody || b3Shape_IsSensor(S) || b3Body_GetUserData(b3Shape_GetBody(S)) == nullptr) return true;
                for (int i = 0; i < n; ++i) static_cast<ctx*>(p)->m_Planes.push_back({ pR[i].plane, FLT_MAX, 0.0f, true });
                return true;
            }, &C);
            const b3Vec3 Moved{ float(P.x - Base.m_X), float(P.y - Base.m_Y), float(P.z - Base.m_Z) };
            for (const auto& E : Extra)         // (given relative to Base: shifted to where the mover is now)
                C.m_Planes.push_back({ { { E.m_Normal.m_X, E.m_Normal.m_Y, E.m_Normal.m_Z }, E.m_Offset - (E.m_Normal.m_X * Moved.x + E.m_Normal.m_Y * Moved.y + E.m_Normal.m_Z * Moved.z) }, FLT_MAX, 0.0f, true });
            const b3Vec3 Want{ float(Target.x - P.x), float(Target.y - P.y), float(Target.z - P.z) };
            auto D = b3SolvePlanes(Want, C.m_Planes.data(), int(C.m_Planes.size())).delta;
            const float F = b3World_CastMover(World, P, &Mover, D, b3DefaultQueryFilter(), [](b3ShapeId S, void*) -> bool { return b3Body_GetType(b3Shape_GetBody(S)) != b3_dynamicBody && !b3Shape_IsSensor(S) && b3Body_GetUserData(b3Shape_GetBody(S)) != nullptr; }, nullptr);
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
        Set.m_Box.m_Friction = 1.5f; if (const char* e = std::getenv("XLION_RAGDOLL_FRICTION"); e && *e) Set.m_Box.m_Friction = float(std::atof(e));     /* (1.5 by default 2026-12-03: part of the best set; without it flat pops 2.7 -> 5.0) */     // (2026-12-03 night experiment: the bodies' friction, default 0.6 (Box3D mixes sqrt(a b) with the ground's 0.6) - held hips leave the feet little weight to grip with)
        p->m_Runtime = xanimation::ActivateRagdoll(pSystem->m_Backend.World(), p->m_Graph, RestModel, BonePrev, BoneCur, Dt, Filter, Set); p->OpenStepLog();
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
        for (auto It = V.begin(); It != V.end(); ++It) if (It->get() == pRagdoll) { ReleaseRagdollPull(**It); xanimation::DeactivateRagdoll((*It)->m_Runtime); V.erase(It); break; }
        pSystem->UpdateSubSteps();
    }

    void PoseRagdoll( const ragdoll& R, const xanimation::skeleton_view& Skel, float Alpha, std::span<const xanimation::rigid> Animated, std::span<xanimation::rigid> Out ) noexcept
    {
        xanimation::PoseRagdollBones(R.m_Runtime, Skel, std::clamp(Alpha, 0.0f, 1.0f), Animated, Out);
        // DRAWN TOE OUT OF THE GROUND (Tomas 2026-12-02 18:12Z "our feet our under the floor"): the toes have no body - they ride the foot body
        // with the clip's bend, so when the foot body rolls further than the clip (toe-off, a knock) the toe tip went under the floor. Each toe
        // with a ground height (SetRagdollToeGround) is turned about the horizontal across it until its tip (0.35 of foot-to-toe along the
        // toe's long axis) is 4 mm over that ground; at most 0.9 rad; only ever lifts.
        for (const auto& [t, Gy] : R.m_ToeGround)
        {
            if (t < 0 || std::size_t(t) >= Out.size() || std::size_t(t) >= Skel.m_Parent.size()) continue;
            const int f = Skel.m_Parent[std::size_t(t)]; if (f < 0) continue;
            auto& T = Out[std::size_t(t)];
            const float L = 0.35f * (T.m_P - Out[std::size_t(f)].m_P).Length(); if (L < 1e-4f) continue;
            const auto D = T.m_Q * xmath::fvec3(0, 1, 0);
            const float Sink = Gy + 0.004f - (T.m_P + D * L).m_Y; if (Sink <= 0) continue;
            auto Ax = D.Cross(xmath::fvec3(0, 1, 0)); const float al = Ax.Length(); if (al < 1e-4f) continue; Ax = Ax * (1.0f / al);
            const float A = std::min(0.9f, std::asin(std::clamp(Sink / L, 0.0f, 1.0f)));
            auto Turn = [&](float a) { const float s = std::sin(0.5f * a); return xmath::fquat(Ax.m_X * s, Ax.m_Y * s, Ax.m_Z * s, std::cos(0.5f * a)); };
            const float a = (Turn(A) * D).m_Y >= (Turn(-A) * D).m_Y ? A : -A;
            T.m_Q = (Turn(a) * T.m_Q).NormalizeCopy();
        }
    }

    void SetRagdollToeGround( ragdoll& R, std::span<const std::pair<int, float>> ToeGround ) noexcept { R.m_ToeGround.assign(ToeGround.begin(), ToeGround.end()); }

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
        if (!P.m_bSupported && !Box.m_Bodies.empty() && b3Body_GetType(Box.m_Bodies[0]) == b3_kinematicBody && R.m_nTrack > 0)
            b3Body_SetType(Box.m_Bodies[0], b3_dynamicBody);     // (R211: support taken away while tracking - a fall: the root is a body again)
        if (!P.m_bSupported) R.FreePelvisYield();             // (the yielding pelvis's pull goes with the support)
        if (P.m_bSupported) R.HoldRoot(Cur[0], Dt);           // (kinematic, or XLION_RAGDOLL_YIELD_PELVIS: a capped pull of a dynamic root)
        // XLION_RAGDOLL_NO_SELF=1 (a narrowing experiment): the ragdoll's bodies stop colliding with each other (one negative group)
        static const bool s_bNoSelf = [] { char* p = nullptr; std::size_t n = 0; const bool b = _dupenv_s(&p, &n, "XLION_RAGDOLL_NO_SELF") == 0 && p && *p && *p != '0'; std::free(p); return b; }();
        if ((s_bNoSelf || P.m_bNoSelf) && R.m_nTrack == 0 && R.m_StepN == 0)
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
            static const bool s_StreamF = [] { const char* e = xanimation::Env("XLION_RAGDOLL_TARGET_STREAM"); return e && *e == '1'; }();
            if (!(s_StreamF && !R.m_Stream.empty()))     // (item 167: while the stream runs, the frame call writes no drive target - physics consumes the stream)
            xanimation::SetTrackingTargets(Box, G, Cur, P.m_Gain, P.m_Damping, Prev, Dt, P.m_FeedForward, 9.81f, P.m_JointTone, P.m_MuscleCap, P.m_SpringCap);
            R.m_BalAnim.clear();
        }
        // (these were inside the comment above since ba5b7b2 - never set: the replay, MeasureTracking and the per-step support read them)
        R.m_TrackTone.assign(P.m_JointTone.begin(), P.m_JointTone.end()); R.m_TrackPrev = Prev; R.m_TrackGain = P.m_Gain; R.m_TrackDamping = P.m_Damping; R.m_TrackFF = P.m_FeedForward; R.m_TrackDt = Dt; R.m_bTrackSupported = P.m_bSupported;
        R.m_TrackMuscleCap = P.m_MuscleCap; R.m_TrackSpringCap = P.m_SpringCap;
        { static const bool s_StreamT = [] { const char* e = xanimation::Env("XLION_RAGDOLL_TARGET_STREAM"); return e && *e == '1'; }();
          if (!(s_StreamT && !R.m_Stream.empty())) { R.m_StepCur.clear(); R.m_TrackTarget = Cur; } }     // (item 167: no frame-side target or history while the stream runs)              // (the steps until the next call pull toward these: ragdoll::MeasureTracking measures each)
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

    void MoveRagdollHitShapes( ragdoll& R, std::span<const xanimation::rigid> BoneCur, float Dt ) noexcept
    {
        const auto& G = R.m_Graph; auto& Box = R.m_Runtime.m_Box;
        if (Dt <= 0 || G.m_Bodies.size() != Box.m_Bodies.size()) return;
        for (std::size_t i = 0; i < G.m_Bodies.size(); ++i)
        {
            const auto b = std::size_t(G.m_Bodies[i].m_Bone);
            if (b >= BoneCur.size() || !b3Body_IsValid(Box.m_Bodies[i])) continue;
            b3Body_SetTargetTransform(Box.m_Bodies[i], b3MakeWorldTransform(xanimation::ToB3(xanimation::BodyFromBone(BoneCur[b], G.m_Bodies[i]))), Dt, true);
        }
    }

    void HitRagdoll( xecs::game_mgr::instance& /*GameMgr*/, ragdoll& R, std::uint64_t EventId, const xmath::fvec3& Point, const xmath::fvec3& Impulse ) noexcept
    {
        const auto& Bodies = R.m_Runtime.m_Box.m_Bodies;
        int Best = -1; float BestD = 1e30f;
        for (std::size_t i = 0; i < Bodies.size(); ++i)
        {
            const auto C = b3Body_GetWorldCenter(Bodies[i]);
            const float d = (xmath::fvec3(float(C.x), float(C.y), float(C.z)) - Point).LengthSq();
            if (d < BestD) { BestD = d; Best = int(i); }
        }
        R.m_Hits.push_back({ EventId, Best, Point, Impulse });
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
        for (auto& p : pWorld->m_Ragdolls) { ReleaseRagdollPull(*p); xanimation::DeactivateRagdoll(p->m_Runtime); }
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
        for (auto& p : World.m_Ragdolls) xanimation::CaptureRagdoll(p->m_Runtime);
    }

    bool RagdollBodyFrame( const ragdoll& R, int iBody, xanimation::rigid& Out ) noexcept
    {
        const auto& B = R.m_Runtime.m_Box.m_Bodies;
        if (iBody < 0 || iBody >= int(B.size()) || !b3Body_IsValid(B[std::size_t(iBody)])) return false;
        Out = xanimation::FromB3(b3Body_GetTransform(B[std::size_t(iBody)]));
        return true;
    }

    float RagdollMaxJointStretch( const ragdoll& R, int& OutJoint ) noexcept
    {
        float Mx = 0; OutJoint = -1; const auto& J = R.m_Runtime.m_Box.m_Joints;
        for (std::size_t j = 0; j < J.size(); ++j) if (b3Joint_IsValid(J[j])) { const float s = b3Joint_GetLinearSeparation(J[j]); if (s > Mx) { Mx = s; OutJoint = int(j); } }
        return Mx;
    }

    void ReleaseRagdollPull( ragdoll& R ) noexcept
    {
        if (b3Joint_IsValid(R.m_PullJoint)) b3DestroyJoint(R.m_PullJoint, true);
        if (b3Body_IsValid(R.m_PullAnchor)) b3DestroyBody(R.m_PullAnchor);
        R.m_PullJoint = b3_nullJointId; R.m_PullAnchor = b3_nullBodyId; R.m_PullBody = -1;
        SetRagdollEffectors(R, {});
    }

    bool RagdollBodyColliderBox( const ragdoll& R, int iBody, xmath::fvec3& Min, xmath::fvec3& Max ) noexcept
    {
        const auto& B = R.m_Runtime.m_Box.m_Bodies;
        if (iBody < 0 || iBody >= int(B.size()) || !b3Body_IsValid(B[std::size_t(iBody)])) return false;
        b3ShapeId Sh[16]; const int n = b3Body_GetShapes(B[std::size_t(iBody)], Sh, 16); bool bAny = false;
        for (int k = 0; k < n; ++k)
        {
            if (b3Shape_GetFilter(Sh[k]).maskBits == 0) continue;       // (mass only: touches nothing)
            // (EXACT, 2026-12-03: b3Shape_GetAABB is the broadphase's fat box - a standing foot read 15 cm under the floor)
            const b3Transform Tf = b3Body_GetTransform(B[std::size_t(iBody)]); b3AABB A = b3Shape_GetAABB(Sh[k]);
            switch (b3Shape_GetType(Sh[k]))
            {
            case b3_sphereShape:  { const auto S = b3Shape_GetSphere(Sh[k]);  A = b3ComputeSphereAABB(&S, Tf); break; }
            case b3_capsuleShape: { const auto C = b3Shape_GetCapsule(Sh[k]); A = b3ComputeCapsuleAABB(&C, Tf); break; }
            case b3_hullShape:    { if (const auto* H = b3Shape_GetHull(Sh[k])) A = b3ComputeHullAABB(H, Tf); break; }
            default: break;
            }
            const xmath::fvec3 Lo(float(A.lowerBound.x), float(A.lowerBound.y), float(A.lowerBound.z)), Hi(float(A.upperBound.x), float(A.upperBound.y), float(A.upperBound.z));
            if (!bAny) { Min = Lo; Max = Hi; bAny = true; }
            else { Min = xmath::fvec3(std::min(Min.m_X, Lo.m_X), std::min(Min.m_Y, Lo.m_Y), std::min(Min.m_Z, Lo.m_Z)); Max = xmath::fvec3(std::max(Max.m_X, Hi.m_X), std::max(Max.m_Y, Hi.m_Y), std::max(Max.m_Z, Hi.m_Z)); }
        }
        return bAny;
    }

    bool RagdollTakeHitImpulse( ragdoll& R, xmath::fvec3& Out ) noexcept
    {   Out = R.m_HitOut; R.m_HitOut = xmath::fvec3(0, 0, 0); return Out.LengthSq() > 1e-8f; }
    int RagdollBodyContacts( const ragdoll& R, int iBody, float& NormalImpulse, float& MinSeparation ) noexcept
    {
        NormalImpulse = 0; MinSeparation = 1e9f;
        const auto& B = R.m_Runtime.m_Box.m_Bodies;
        if (iBody < 0 || iBody >= int(B.size()) || !b3Body_IsValid(B[std::size_t(iBody)])) return 0;
        b3ContactData C[16]; const int n = b3Body_GetContactData(B[std::size_t(iBody)], C, 16); int nP = 0;
        for (int i = 0; i < n; ++i) for (int m = 0; m < C[i].manifoldCount; ++m) for (int p = 0; p < C[i].manifolds[m].pointCount; ++p)
        { const auto& Pt = C[i].manifolds[m].points[p]; ++nP; NormalImpulse += Pt.normalImpulse; MinSeparation = std::min(MinSeparation, Pt.separation); }
        return nP;
    }

    bool RagdollDivergence( const ragdoll& R, xanimation::divergence_report& Out ) noexcept
    {
        if (R.m_Div.m_LegOf.empty()) return false;     // (never updated: the signal is off)
        Out = R.m_Div.m_Det.m_R; return true;
    }

    void RagdollExpectSupport( ragdoll& R, int Leg, bool bExpected, std::uint64_t FromTick, std::uint64_t ToTick ) noexcept
    {
        if (Leg < 0 || Leg > 1) return;
        R.m_Div.m_Expect[Leg] = { bExpected, FromTick, ToTick };
    }

    void RagdollDriveLoad( const ragdoll& R, std::vector<float>& Load ) noexcept
    {
        const auto& Bx = R.m_Runtime.m_Box; Load.assign(Bx.m_Joints.size(), -1.0f);
        for (std::size_t j = 0; j < Bx.m_Joints.size() && j < Bx.m_LastCap.size(); ++j)
        {
            if (Bx.m_LastCap[j] <= 0 || !b3Joint_IsValid(Bx.m_Joints[j])) continue;
            float T = 0;
            if (b3Joint_GetType(Bx.m_Joints[j]) == b3_sphericalJoint) { const auto v = b3SphericalJoint_GetDriveTorque(Bx.m_Joints[j]); T = std::sqrt(float(v.x * v.x + v.y * v.y + v.z * v.z)); }
            else if (b3Joint_GetType(Bx.m_Joints[j]) == b3_revoluteJoint) T = std::abs(b3RevoluteJoint_GetMotorTorque(Bx.m_Joints[j]));
            Load[j] = T / Bx.m_LastCap[j];
        }
    }

    float RagdollMass( const ragdoll& R ) noexcept
    {
        float M = 0; for (auto I : R.m_Runtime.m_Box.m_Bodies) if (b3Body_IsValid(I)) M += b3Body_GetMass(I);
        return M;
    }

    std::uint64_t RagdollNextTick( const ragdoll& R ) noexcept { return R.m_Tick; }
    void SetRagdollStepTargets( ragdoll& R, std::span<const std::vector<xanimation::rigid>> BoneWorlds ) noexcept
    {
        static const bool s_Stream = [] { const char* e = xanimation::Env("XLION_RAGDOLL_TARGET_STREAM"); return e && *e == '1'; }();
        if (s_Stream)
        {   // (item 167: the list's first entry is the pose one step before; the rest are the coming ticks from R.m_Tick on - tagged, not popped)
            const auto& G = R.m_Graph; std::vector<std::vector<xanimation::rigid>> L; L.reserve(BoneWorlds.size());
            for (const auto& W : BoneWorlds)
            {   std::vector<xanimation::rigid> Cur(G.m_Bodies.size());
                for (std::size_t i = 0; i < G.m_Bodies.size(); ++i) { const auto b = std::size_t(G.m_Bodies[i].m_Bone); if (b >= W.size()) return; Cur[i] = xanimation::BodyFromBone(W[b], G.m_Bodies[i]); }
                L.push_back(std::move(Cur));
            }
            if (L.size() < 2) return;
            { static const bool s_Once = [] { const char* e = xanimation::Env("XLION_RAGDOLL_STREAM_ONCE"); return e && *e == '1'; }();     // (item 170: a tick's samples are set once - the first frame after a tick; the later frames of the same tick no longer re-sample it)
              if (s_Once && !R.m_Stream.empty() && R.m_StreamFirst == R.m_Tick) return; }
            { static const bool s_Dis = [] { const char* e = xanimation::Env("XLION_RAGDOLL_STREAM_DISAGREE"); return e && *e == '1'; }();     // (item 170: the new list against the old one for the SAME tick - a pose that is a pure function of time agrees; the gap is per-frame state)
              if (s_Dis && !R.m_Stream.empty() && R.m_Tick >= R.m_StreamFirst && R.m_Tick - R.m_StreamFirst < R.m_Stream.size() && L.size() >= 2)
              {   const auto& O = R.m_Stream[std::size_t(R.m_Tick - R.m_StreamFirst)]; const auto& N = L[1];
                  if (O.size() == N.size() && !O.empty())
                  {   std::printf("[StreamDisagree] tick %llu root %.2f mm rel", (unsigned long long)R.m_Tick, 1000.0f * (N[0].m_P - O[0].m_P).Length());
                      for (std::size_t b = 1; b < N.size(); ++b) std::printf(" %.2f", 1000.0f * ((N[b].m_P - N[0].m_P) - (O[b].m_P - O[0].m_P)).Length());
                      std::printf("%c", 10); } } }
            {   static const float s_Inert = [] { const char* e = xanimation::Env("XLION_RAGDOLL_STREAM_INERT"); return e && *e ? float(std::atof(e)) : 0.0f; }();     // (item 170: the new list against the old one for this tick - the change becomes an offset that physics fades)
                if (s_Inert > 0)
                {   const std::size_t n = G.m_Bodies.size();
                    if (R.m_InP.size() != n) { R.m_InP.assign(n, xmath::fvec3(0, 0, 0)); R.m_InQ.assign(n, xmath::fquat::fromIdentity()); }
                    if (!R.m_Stream.empty() && R.m_Tick >= R.m_StreamFirst && R.m_Tick - R.m_StreamFirst < R.m_Stream.size())
                    {   const auto& O = R.m_Stream[std::size_t(R.m_Tick - R.m_StreamFirst)]; const auto& N = L[1];
                        static const float s_InMin = [] { const char* e = xanimation::Env("XLION_RAGDOLL_STREAM_INERT_MIN"); return e && *e ? float(std::atof(e)) : 0.0f; }();     // (item 171: only a real change - a clip switch moves a body > s_InMin m relative to the root; the small per-frame IK changes pass straight)
            float Big = 0; if (O.size() == n && N.size() == n) for (std::size_t b = 1; b < n; ++b) Big = std::max(Big, ((O[b].m_P - O[0].m_P) - (N[b].m_P - N[0].m_P)).Length());
            if (Big < s_InMin) {}
            else if (O.size() == n && N.size() == n && (O[0].m_P - N[0].m_P).Length() < 0.5f)
                            for (std::size_t b = 1; b < n; ++b)     // (v2: relative to the root - the root takes the new list at once; v1 held the whole body back from the carried root and it fell 3 runs in 4)
                            {   R.m_InP[b] = (O[b].m_P - O[0].m_P) + R.m_InP[b] - (N[b].m_P - N[0].m_P);
                                auto Q = (R.m_InQ[b] * O[b].m_Q) * N[b].m_Q.ConjugateCopy(); if (Q.m_W < 0) { Q.m_X = -Q.m_X; Q.m_Y = -Q.m_Y; Q.m_Z = -Q.m_Z; Q.m_W = -Q.m_W; }
                                R.m_InQ[b] = Q.NormalizeSafeCopy(); }
                        else { R.m_InP.assign(n, xmath::fvec3(0, 0, 0)); R.m_InQ.assign(n, xmath::fquat::fromIdentity()); }
                    } } }
            L.erase(L.begin()); R.m_Stream = std::move(L); R.m_StreamFirst = R.m_Tick;
            return;
        }
        // (the last STEP's target, before the list is rebuilt: ApplySupport leaves it in m_StepPrev. m_TrackTarget is NOT it here - TrackRagdoll,
        //  called earlier this frame, overwrote it with the frame's own pose; anchoring the blend to that left a ~10 mm jump, PhysX-port thread 2026-12-04)
        const std::vector<xanimation::rigid> LastStep = R.m_StepPrev.size() == R.m_Graph.m_Bodies.size() ? R.m_StepPrev : R.m_TrackTarget;
        const auto& G = R.m_Graph; R.m_StepCur.clear(); R.m_StepPrev.clear();
        for (const auto& W : BoneWorlds)
        {
            std::vector<xanimation::rigid> Cur(G.m_Bodies.size()); bool bOk = true;
            for (std::size_t i = 0; i < G.m_Bodies.size(); ++i) { const auto b = std::size_t(G.m_Bodies[i].m_Bone); if (b >= W.size()) { bOk = false; break; } Cur[i] = xanimation::BodyFromBone(W[b], G.m_Bodies[i]); }
            if (!bOk) { R.m_StepCur.clear(); return; }
            R.m_StepCur.push_back(std::move(Cur));
        }
        if (!R.m_StepCur.empty()) { R.m_StepPrev = std::move(R.m_StepCur.front()); R.m_StepCur.erase(R.m_StepCur.begin()); }
        {   static const bool s_LT = [] { const char* e = xanimation::Env("XLION_STEP_LIST_TRACE"); return e && *e == '1'; }();     // (item 213: each frame's list - the next tick and the feet bodies' target heights for its first 4 ticks; consecutive frames compared offline)
            if (s_LT && R.m_StepCur.size() >= 4 && R.m_StepCur[0].size() > 8) { std::printf("[StepList] tick %llu", (unsigned long long)R.m_Tick); for (int k = 0; k < 4; ++k) std::printf(" | %.4f %.4f %.4f %.4f", R.m_StepCur[std::size_t(k)][7].m_P.m_Y, R.m_StepCur[std::size_t(k)][8].m_P.m_Y, R.m_StepCur[std::size_t(k)][7].m_P.m_Z, R.m_StepCur[std::size_t(k)][8].m_P.m_Z); std::printf("\n"); } }     // (the first is the pose one step before the first coming step)
        // CONTINUOUS ACROSS FRAMES (the Manager 2026-12-04 13:15Z; record item 158): each frame resamples all its step poses, and the new 'pose one
        // step before' differed from the target the last step actually used by ~14 mm (IK, planner and carrier extrapolation re-evaluated) - a
        // jump at every frame boundary. With XLION_RAGDOLL_STEP_BLEND = n steps (0: off) the offset from the new 'before' pose to the last used
        // target is added to the new list and fades out over n steps: the first step continues exactly where the last one ended.
        {   static const int s_Blend = [] { const char* e = xanimation::Env("XLION_RAGDOLL_STEP_BLEND"); return e && *e ? std::atoi(e) : 0; }();
            if (s_Blend > 0 && LastStep.size() == R.m_StepPrev.size() && !R.m_StepPrev.empty())
            {   const std::size_t nB = R.m_StepPrev.size();
                std::vector<xmath::fvec3> DP(nB); std::vector<xmath::fquat> DQ(nB);
                for (std::size_t b = 0; b < nB; ++b) { DP[b] = LastStep[b].m_P - R.m_StepPrev[b].m_P; DQ[b] = (LastStep[b].m_Q * R.m_StepPrev[b].m_Q.ConjugateCopy()).NormalizeSafeCopy(); }
                const std::vector<xanimation::rigid> Prev0 = R.m_StepPrev;     // (the new list's own 'before' pose: the follower's velocity at the junction)
                R.m_StepPrev = LastStep;
                // (v4, item 164: XLION_RAGDOLL_STEP_FOLLOW=1 - a critically damped follower on the position offset: it starts at the anchor with the
                //  offset's own VELOCITY carried (the last used step's velocity minus the new list's at the junction), so position and velocity are both
                //  continuous at a frame boundary, then the offset decays as x'' = -w^2 x - 2 w x' with w = 1 / (n h); rotations keep v3's fade)
                static const bool s_Follow = [] { const char* e = xanimation::Env("XLION_RAGDOLL_STEP_FOLLOW"); return e && *e == '1'; }();
                std::vector<xmath::fvec3> OV(nB, xmath::fvec3(0, 0, 0)); std::vector<xmath::fvec3> O(DP);
                const float h = R.m_StepDt > 0 ? R.m_StepDt : 1.0f / 60.0f, Wn = 1.0f / (float(s_Blend) * h);
                if (s_Follow && R.m_StepUsedBefore.size() == nB && !R.m_StepCur.empty())
                    for (std::size_t b = 0; b < nB; ++b) OV[b] = (LastStep[b].m_P - R.m_StepUsedBefore[b].m_P) * (1.0f / h) - (R.m_StepCur[0][b].m_P - Prev0[b].m_P) * (1.0f / h);
                for (std::size_t k = 0; k < R.m_StepCur.size(); ++k)
                {   const float w = std::exp(-float(k + 1) / float(s_Blend));
                    if (s_Follow) for (std::size_t b = 0; b < nB; ++b) { OV[b] = OV[b] + (O[b] * (-Wn * Wn) - OV[b] * (2.0f * Wn)) * h; O[b] = O[b] + OV[b] * h; }
                    if (!s_Follow && w < 1e-3f) break;
                    for (std::size_t b = 0; b < nB && b < R.m_StepCur[k].size(); ++b) { auto& T = R.m_StepCur[k][b]; T.m_P = T.m_P + (s_Follow ? O[b] : DP[b] * w); T.m_Q = (xmath::fquat::fromIdentity().Slerp(DQ[b], w) * T.m_Q).NormalizeSafeCopy(); }
                }
            }
        }
    }

    void SetRagdollEffectors( ragdoll& R, std::span<const ragdoll_effector> E ) noexcept
    {
        const auto& B = R.m_Runtime.m_Box.m_Bodies;
        auto Free = [](ragdoll::effector_joint& J) { if (b3Joint_IsValid(J.m_Joint)) b3DestroyJoint(J.m_Joint, true); if (b3Body_IsValid(J.m_Anchor)) b3DestroyBody(J.m_Anchor); J = {}; };
        for (std::size_t k = E.size(); k < R.m_Effectors.size(); ++k) Free(R.m_Effectors[k]);
        R.m_Effectors.resize(E.size());
        for (std::size_t k = 0; k < E.size(); ++k)
        {
            auto& J = R.m_Effectors[k]; const auto& e = E[k];
            if (e.m_Body < 0 || e.m_Body >= int(B.size()) || !b3Body_IsValid(B[std::size_t(e.m_Body)])) { Free(J); continue; }
            const auto Id = B[std::size_t(e.m_Body)];
            const b3Transform Tf{ xanimation::ToB3(e.m_Target.m_P), xanimation::ToB3(e.m_Target.m_Q) };
            if (J.m_Body != e.m_Body || !b3Joint_IsValid(J.m_Joint))
            {
                Free(J);
                b3BodyDef AD = b3DefaultBodyDef(); J.m_Anchor = b3CreateBody(b3Body_GetWorld(Id), &AD);
                b3MotorJointDef JD = b3DefaultMotorJointDef();
                JD.base.bodyIdA = J.m_Anchor; JD.base.bodyIdB = Id; JD.base.localFrameA = Tf; JD.base.localFrameB = { { 0, 0, 0 }, { { 0, 0, 0 }, 1 } };
                JD.maxVelocityForce = 0; JD.maxVelocityTorque = 0;
                J.m_Joint = b3CreateMotorJoint(b3Body_GetWorld(Id), &JD); J.m_Body = e.m_Body;
            }
            b3Joint_SetLocalFrameA(J.m_Joint, Tf);
            b3MotorJoint_SetLinearHertz(J.m_Joint, e.m_Hertz); b3MotorJoint_SetLinearDampingRatio(J.m_Joint, e.m_Damping); b3MotorJoint_SetMaxSpringForce(J.m_Joint, e.m_MaxForce);
            b3MotorJoint_SetLinearVelocity(J.m_Joint, xanimation::ToB3(e.m_Velocity)); b3MotorJoint_SetMaxVelocityForce(J.m_Joint, e.m_MaxVelocityForce);
            if (e.m_MaxVelocityForce > 0) b3MotorJoint_SetMaxSpringForce(J.m_Joint, 0.0f);
            b3MotorJoint_SetAngularVelocity(J.m_Joint, xanimation::ToB3(e.m_AngularVelocity)); b3MotorJoint_SetMaxVelocityTorque(J.m_Joint, e.m_MaxVelocityTorque);
            b3MotorJoint_SetAngularHertz(J.m_Joint, e.m_MaxTorque > 0 ? e.m_Hertz : 0.0f); b3MotorJoint_SetAngularDampingRatio(J.m_Joint, e.m_Damping); b3MotorJoint_SetMaxSpringTorque(J.m_Joint, e.m_MaxVelocityTorque > 0 ? 0.0f : e.m_MaxTorque);
            b3Body_SetAwake(Id, true);
        }
    }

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
