#ifndef XLIONCORE_PHYSICS_API_H
#define XLIONCORE_PHYSICS_API_H
#pragma once

// The fixed, always-present cross-DLL surface for physics - ordinary compile-time import-lib
// linking (xLION.exe links xLIONCore directly, same as xLIONRender's Init/Draw), not GetProcAddress -
// that's for the ECS component/system self-registration set instead (xlioncore_plugin_entry.cpp),
// which needs runtime discovery for a hot-reloadable Game.dll. This is the "editor is a privileged
// caller" escape hatch: a live dynamic body is physics-authoritative and Physics::OnUpdate never
// looks at its Dirty flag (see xlioncore_physics_system.h's own comment) - a caller that really
// wants to move one goes through here, not through the ECS. Callers never need xlioncore_physics.h's
// physics_body definition - everything box3d-shaped is resolved inside this DLL, via
// GameMgr.getUserData<physics::system>() (set in system::OnCreate).
#include "dependencies/xECSV2/src/xecs.h"
#include "dependencies/xmath/source/xmath.h"
#include <span>
#include "xlioncore_physics_shape.h"

#if defined(XLIONCORE_BUILD_SHARED)
    #if defined(XLIONCORE_EXPORTS)
        #define XLIONCORE_API __declspec(dllexport)
    #else
        #define XLIONCORE_API __declspec(dllimport)
    #endif
#else
    #define XLIONCORE_API
#endif

namespace xlioncore::physics
{
    // Teleports a DYNAMIC body's pose directly (position + rotation), zeroing linear/angular
    // velocity - a teleport has no implied motion, same semantic as Unity's Rigidbody.position
    // setter or Unreal's SetActorLocation on a simulating body. Returns false (no-op) if Entity has
    // no live body, or its body isn't currently Dynamic (static/kinematic go through the ordinary
    // Dirty-flag path instead - see xscene's DemoteStaticIfPlaying for the static case).
    XLIONCORE_API bool TeleportDynamicBody
    ( xecs::game_mgr::instance&  GameMgr
    , xecs::component::entity    Entity
    , const xmath::fvec3&        Position
    , const xmath::fquat&        Rotation
    ) noexcept;

    // What a ray hit (plan 13.2): the world point and the surface normal there, the fraction of the ray, the entity whose body owns the
    // shape (0: a body without one)
    struct ray_hit
    {
        bool            m_bHit      = false;
        xmath::fvec3    m_Point     {};
        xmath::fvec3    m_Normal    {0, 1, 0};
        float           m_Fraction  = 1;
        std::uint64_t   m_Entity    = 0;
    };

    // The closest shape a ray from Origin along Translation (its length is the reach) hits in the game's physics world (Box3D
    // b3World_CastRayClosest, the default filter; sensors and back faces are skipped). No game physics or nothing hit: m_bHit false.
    // The feet's ground casts (K3) and any game query. bNoParts (here and below): the parts of ragdolls, live or hit shapes, are not there - a character
    // asking where the walls and the ground are must not find its own arm, nor have it hide the wall behind
    XLIONCORE_API ray_hit CastRayClosest( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const xmath::fvec3& Translation, bool bNoParts = false ) noexcept;

    // The same in a world that is not running, an editor's: it has no bodies yet, so the ray asks the collider components they will be made from. Only what stands still (no PhysicsDynamics, no CharacterController), no sensors:
    // it is what one stands on and in front of. In a running world the colliders are gone and nothing is hit: ask CastRayClosest there
    XLIONCORE_API ray_hit CastRayColliders( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const xmath::fvec3& Translation ) noexcept;

    // The hand (the Play tools, Tomas 2026-11-19): HandGrab takes the DYNAMIC body the ray hits (false: none) at the hit point; HandPull pulls
    // that point toward Target with a spring of Hertz (its force capped at four times the weight of 60 kg or of the body, the larger: it
    // lifts a person, it never flings a crate), HandRelease lets go. One hand per world.
    XLIONCORE_API bool HandGrab   ( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const xmath::fvec3& Translation, float& OutFraction ) noexcept;
    XLIONCORE_API void HandPull   ( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Target, float Hertz ) noexcept;
    XLIONCORE_API void HandRelease( xecs::game_mgr::instance& GameMgr ) noexcept;

    // A body in somebody's hand. bCarried: it leaves the physics as it is (it pushes nothing, nothing finds it, it does not fall) and who carries it writes its Transform; else it comes back at P and Q, going at V and turning at W.
    // pInfo (as it is taken): how far its lowest point is under its origin, half the box round it, what it weighs. false: Entity has no body, or one that never moves
    struct carried_body { float m_Below = 0, m_Kg = 0; xmath::fvec3 m_Half{}; };
    XLIONCORE_API bool CarryBody( xecs::game_mgr::instance& GameMgr, xecs::component::entity Entity, bool bCarried, const xmath::fvec3& P = {}, const xmath::fquat& Q = xmath::fquat::fromIdentity()
                                , const xmath::fvec3& V = {}, const xmath::fvec3& W = {}, carried_body* pInfo = nullptr ) noexcept;

    // What a door or a drawer turns or slides on: the PhysicsJoint of this body (REVOLUTE, PRISMATIC), said of the body itself: At is how far it has turned about Axis (rad) or gone along it (m) from where it was made; Low, High its limits
    struct hinge_now { bool m_bThere = false, m_bSlide = false, m_bLimit = false; float m_At = 0, m_Low = 0, m_High = 0; xmath::fvec3 m_Anchor{}, m_Axis{ 0, 1, 0 }; };
    XLIONCORE_API hinge_now HingeOf( xecs::game_mgr::instance& GameMgr, xecs::component::entity Entity ) noexcept;
    // Moves it at Speed (rad/s, m/s) with at most Force (N m, N), as a hand on it does, until this is called again. Force 0: what the PhysicsJoint itself says, again
    XLIONCORE_API bool DriveHinge( xecs::game_mgr::instance& GameMgr, xecs::component::entity Entity, float Speed, float Force ) noexcept;
    // Leaves it as people leave a door: within Near (rad, m) of where it was made it is shut, and nothing opens it but DriveHinge; anywhere else it stays, and gives way to Give (N m, N).
    // One with a motor or a spring of its own is left to that. false: Entity is no door
    XLIONCORE_API bool RestHinge( xecs::game_mgr::instance& GameMgr, xecs::component::entity Entity, float Near, float Give ) noexcept;
    struct ragdoll;
    // While a character uses a thing, its own bodies (Capsule: the entity that has its capsule, or 0; its ragdoll, or null) do not touch it: the hand on a door's handle held the door shut.
    // One thing for each User; asked every frame costs nothing. Thing 0: they touch again.
    XLIONCORE_API void IgnoreThing( xecs::game_mgr::instance& GameMgr, std::uint64_t User, std::uint64_t Thing, std::uint64_t Capsule = 0, ragdoll* pRagdoll = nullptr ) noexcept;

    // Shape casts and overlaps (plan 13.2; xlioncore_physics_queries.h): the first thing Shape (relative to Origin) hits moving along
    // Translation - sensors and SkipEntity's bodies (0: none, e.g. the caster's own) left out; a shape that starts inside something hits at
    // fraction 0 - and the entities whose bodies overlap Shape at Origin (each once; returns how many, writes up to MaxOut). No game physics:
    // no hit, 0.
    XLIONCORE_API ray_hit CastShapeClosest( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const query_shape& Shape, const xmath::fvec3& Translation, std::uint64_t SkipEntity = 0, bool bNoParts = false ) noexcept;
    XLIONCORE_API int     OverlapShape    ( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Origin, const query_shape& Shape, std::uint64_t* pOut = nullptr, int MaxOut = 0, bool bNoParts = false ) noexcept;

    // What stands around, as boxes seen from above, for who walks between them: every solid shape that touches the box from Min to Max, how low it begins and how high it ends. Upright things lie as they are turned; what is tilted
    // is as wide as its corners are. bLoose: it can be pushed over. Tilt: how far its flattest side is from level (rad): a ramp of a static body is ground. bMesh: a mesh, or heights: only the box round all of it (a room's walls are
    // not told apart). No sensors, no ragdoll's parts. Returns how many there are (writes up to MaxOut)
    struct seen_shape { std::uint64_t m_Entity = 0; xmath::fvec3 m_At{ 0, 0, 0 }; float m_HalfX = 0, m_HalfZ = 0, m_Yaw = 0, m_Low = 0, m_High = 0, m_Tilt = 0; bool m_bPart = false /*one of an animal's solid parts, not its capsule*/, m_bLoose = false, m_bMesh = false; };
    XLIONCORE_API int ShapesAround( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Min, const xmath::fvec3& Max, seen_shape* pOut, int MaxOut ) noexcept;
    // The same in a world that is not running, an editor's: from the collider components the bodies will be made from (as CastRayColliders)
    XLIONCORE_API int ShapesAroundColliders( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Min, const xmath::fvec3& Max, seen_shape* pOut, int MaxOut ) noexcept;

    // The solid hits (contact hit events: shapes with ContactEvents on, faster than 1 m/s) of the steps since the last call, in step order: the
    // two entities, where, the normal (from A to B), the approach speed, and an id unique in this game world (an interaction event id, R3b').
    // Returns how many there were (writes up to MaxOut); the rest are dropped with this call.
    // m_MassA, m_MassB: the two bodies' masses (0: not dynamic - a wall, a kinematic mover)
    struct impact { std::uint64_t m_Id = 0, m_A = 0, m_B = 0; xmath::fvec3 m_Point{}, m_Normal{}; float m_Speed = 0, m_MassA = 0, m_MassB = 0; };
    XLIONCORE_API int TakeImpacts( xecs::game_mgr::instance& GameMgr, impact* pOut, int MaxOut ) noexcept;

    // A character's capsule moved through the world (plan 13.4; Box3D's mover: b3World_CollideMover + b3SolvePlanes + b3World_CastMover,
    // as its character sample): Base is the feet (the capsule stands on it, its bottom Step above so the ground and kerbs under that do not
    // block it - the feet's ground fit does the height), Delta the move asked. Slides along walls; dynamic bodies (a ball) do not block it.
    // Extra: more planes (normal, offset: normal . move >= offset), e.g. other characters. Returns the move actually made.
    struct mover_plane { xmath::fvec3 m_Normal{}; float m_Offset = 0; };
    XLIONCORE_API xmath::fvec3 MoveCapsule( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Base, float Radius, float Height, float Step
                                          , const xmath::fvec3& Delta, std::span<const mover_plane> Extra = {} ) noexcept;

    // Pushes the dynamic bodies within Radius of Center (their shapes' boxes overlap the sphere's box) to at least Velocity along it: a
    // kick, a shove (an animation's Contact event). A body already faster that way keeps its speed. Returns how many it pushed.
    // A live rhythm channel's state now (RagdollRhythmState, R237): phase -1 until a step period is known; bBody false: its bone has no body
    struct rhythm_state { float m_Phase = -1, m_Period = 0, m_SinceDown = -1; int m_nDowns = 0; bool m_bBody = false; };
    struct pushed_body { std::uint64_t m_Entity = 0; xmath::fvec3 m_Position{}; xmath::fquat m_Rotation{}; };      // (where it was when pushed)
    XLIONCORE_API int PushBodies( xecs::game_mgr::instance& GameMgr, const xmath::fvec3& Center, float Radius, const xmath::fvec3& Velocity
                                , pushed_body* pOut = nullptr, int MaxOut = 0 ) noexcept;
}

#endif // XLIONCORE_PHYSICS_API_H
