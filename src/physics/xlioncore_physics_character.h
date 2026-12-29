#ifndef XLIONCORE_PHYSICS_CHARACTER_H
#define XLIONCORE_PHYSICS_CHARACTER_H
#pragma once
// CharacterController (2026-12-03, the player-controller gym, Tomas 17:10Z: "a player controller (W/A/S/D) + mouse using forces only to
// move the capsule"): a DYNAMIC capsule moved by forces only - no teleport, no velocity set - so it stands on moving platforms, sinks
// a platform by its weight, and pushes a crate only as hard as its feet can (two-way: xbox3d JointDriveTest TestKickBox).
// Put it on a root body with a capsule collider and PhysicsDynamics (its mass). Every physics step:
//  - ground: a ray down from the capsule's middle; the capsule's bottom floats RideGap above the ground on a spring (Unreal CharacterMovement's
//    step-up and slope walking come from it): support = m g + k x - c v, k and c from SupportHertz / SupportDamping on the body's mass,
//    capped at MaxSupport x m g, never pulling down; the opposite force goes into the ground body at the hit (a platform sinks by weight)
//  - walking: the stick (the game's input, when Player) or Locomotion.Move is the wanted velocity RELATIVE TO THE GROUND (a moving
//    platform carries it); the horizontal force reaches it at MaxAcceleration (BrakingDeceleration with no input), capped at
//    MaxPushForce x m g (the feet's friction), its opposite into the ground body too
//  - slopes steeper than SlopeLimit are not ground: no support, no walking - it slides as a body does
//  - Jump: an upward impulse JumpSpeed x m when grounded
// It writes Locomotion.Move (the animation walks where it goes) and reads back nothing from the animation.
// The body's rotation is locked (a capsule that stays upright); facing is the animation's.
#include "dependencies/xECSV2/src/xecs.h"
#include "dependencies/xmath/source/xmath.h"
#include "plugins/xscript_module.plugin/source/Runtime/xscript_registration.h"
#include "dependencies/xLIONCore/src/transform/xlioncore_locomotion.h"
#include <box3d/box3d.h>
#include <cstdlib>
#include <cstdio>

namespace xlioncore::physics
{
    struct character_controller
    {
        constexpr static auto typedef_v = xecs::component::type::data
        { .m_Guid  = xecs::component::type::guid{ "xlioncore::physics::character_controller" }
        , .m_pName = "CharacterController"
        };

        bool    m_bPlayer           = true;     // the game's input drives it (WASD / stick, camera-relative; Shift runs; Space jumps); off: Locomotion.Move
        bool    m_bClipSpeeds       = true;     // it walks and runs at the speeds of its own walk and run clips (Locomotion.ClipWalk/ClipRun); without them, at these:
        float   m_WalkSpeed         = 1.4f;     // m/s at full stick
        float   m_RunSpeed          = 3.5f;     // m/s with Run
        float   m_MaxAcceleration   = 8.0f;     // m/s^2 toward the wanted velocity
        float   m_DriveGain         = 6.0f;     // 1/s: acceleration per m/s short of the wanted speed (a soft drive: slopes and loads slow it, as they slow a person)
        float   m_BrakingDeceleration = 10.0f;  // m/s^2 to a stop with no input
        float   m_AirControl        = 0.2f;     // the share of MaxAcceleration in the air
        float   m_MaxPushForce      = 1.0f;     // x m g: the most the feet push sideways (friction): heavy crates and loads win
        float   m_RideGap           = 0.10f;    // m: the capsule's bottom floats this high over the ground (the step it walks up)
        float   m_WalkNow = 0;                  // (runtime: the walk's speed it uses; 0: WalkSpeed)
        bool    m_bGuided = false; std::uint32_t m_GuideSerial = 0; std::uint64_t m_GuideMask = ~0ull; float m_GuideGravity = 1; xmath::fvec3 m_GuideFrom{ 0, 0, 0 }, m_GuideOut{ 0, 0, 0 };     // (StepGuided's; not saved)
        float   m_MaxStepHeight     = 0.40f;    // m: the tallest ground it steps onto (Unreal's MaxStepHeight 45 cm); taller is a wall
        float   m_MinStepMass       = 0.25f;    // x its own mass: a loose thing lighter than this is not stepped up onto, it is pushed aside (0: every one is a step)
        float   m_ProbeLength       = 0.35f;    // m below the ride height the ray still finds ground (down a step, a slope)
        float   m_SupportHertz      = 5.0f;     // the ground spring
        float   m_SupportDamping    = 1.0f;
        float   m_MaxSupport        = 3.0f;     // x m g
        float   m_SlopeLimit        = 45.0f;    // deg
        float   m_JumpSpeed         = 4.0f;     // m/s
        bool    m_bLegsLand         = false;    // (this step's: its drawn legs take a landing, Locomotion.LegsLand)
        float   m_JumpNow           = 0;        // (this step's: the clips' own when it has take-offs, SpeedsFromClips; 0: JumpSpeed)
        float   m_CrouchHeight      = 1.0f;     // m: the capsule's full height crouched (its bottom stays; Unreal's default 2 x 40 cm half height = 0.8 + radius)
        float   m_CrouchSpeed       = 0.5f;
        float   m_CrouchNow         = 0;        // (this step's, m/s: its crouched clips' own when it has them, SpeedsFromClips; 0: CrouchSpeed)
        float   crouch_speed(void) const noexcept { return m_CrouchNow > 0 ? m_CrouchNow : m_CrouchSpeed * (m_WalkNow > 0 ? m_WalkNow : m_WalkSpeed); }
        float   m_HitStagger        = 0.3f;     // s the feet do not drive after an Impulse (they re-plant: it staggers instead of stopping dead)     // x the walk speed while crouched (Unreal MaxWalkSpeedCrouched 50 %)
        float   m_AirDrag           = 0.7f;     // m2: drag coefficient x frontal area (a standing person ~0.7; 0 = none)
        float   m_ShoeGrip          = 1.7f;     // the feet's grip = the ground's friction x this (capped by MaxPushForce): 0.6 (a default floor) ~ 1 g, ice 0.05 ~ 0.09 g
        xmath::fvec3 m_Wind         {0, 0, 0};  // m/s: the air's velocity (AirDrag acts on the speed through the air)

        // runtime (read only)
        bool                    m_bGrounded       = false;
        xmath::fvec3            m_Velocity        {0, 0, 0};    // world
        xmath::fvec3            m_GroundVelocity  {0, 0, 0};    // the ground body's velocity under the capsule (a moving platform)
        xmath::fvec3            m_GroundNormal    {0, 1, 0};
        xmath::fvec3            m_GroundAngularVelocity {0, 0, 0};  // rad/s, world: the ground body's spin (a turntable)
        xmath::fvec3            m_GroundCenter    {0, 0, 0};    // the ground body's centre of mass, world
        xmath::fvec3            m_GroundCenterVelocity {0, 0, 0};   // the ground body's velocity at its centre of mass, world
        xmath::fvec3            m_WantedVelocity  {0, 0, 0};    // relative to the ground
        float                   m_GroundDistance  = 0;          // m: the body's origin over the ground (a capsule whose bottom is RideGap over the origin: 0 standing)
        float                   m_SupportForce    = 0;          // N
        float                   m_JumpTimer       = 0;
        bool                    m_bJumpHeld       = false;
        bool                    m_bFlying         = false;      // (left the ground: from the jump itself, or nothing within the probe's reach, until its feet are down)
        bool                    m_bJumpRequest    = false;
        bool                    m_bSliding        = false;
        xmath::fvec3            m_Impulse         {0, 0, 0};    // N s, world: a hit to take this step (a script's or the ragdoll's; cleared once applied) - not saved
        float                   m_StaggerLeft     = 0;          // (runtime) s of HitStagger left
        bool                    m_bCrouch         = false;      // the request this step (the player's C / Ctrl, or a script's Crouch) - not saved
        bool                    m_bCrouched       = false;      // (runtime) the capsule is short now
        float                   m_StandTop        = 0;          // (runtime) the upper sphere centre's height when standing
        float                   m_PushForce       = 0;
        // look-ahead (Tomas 2026-12-04 08:33Z: "look ahead and procedural animations like when turning in place"), read only: where the
        // capsule will be at +0.2 / +0.4 / +0.6 / +1.0 s if the input stays as it is - the drive's own model (accelerations, the soft drive
        // along, firm across, braking, the ground's velocity) - with Y the ground's height there (a probe), and that ground's slope (deg)
        xmath::fvec3            m_Predict02 {0, 0, 0}, m_Predict04 {0, 0, 0}, m_Predict06 {0, 0, 0}, m_Predict10 {0, 0, 0};
        float                   m_PredictSlope02 = 0, m_PredictSlope04 = 0, m_PredictSlope06 = 0, m_PredictSlope10 = 0;
        float                   m_TurnAngle       = 0;          // deg: from the way it last moved to the way it is asked to go (atan2 of cross.y, dot)
        xmath::fvec3            m_LastHeading     {0, 0, 1};
        float                   m_PredictError10  = 0;          // m: how far (horizontally) it is now from where Predict10 said, 1.0 s ago (read only: the plan's own check)
        float                   m_PredX[10] = {}, m_PredZ[10] = {}, m_PredDue[10] = {};    // (runtime) Predict10 every 0.1 s, and the seconds until each is due
        int                     m_PredRingNext    = 0;
        float                   m_PredRingClock   = 0;    // (runtime) the way it last moved (over 0.3 m/s)
        float                   m_BodyMass        = 0;          // kg: the body's mass as the solver has it (read only)          // N: the feet's horizontal push this step (read only)      // on ground steeper than SlopeLimit: no support, no control (the reference controller's SLIDING)
        xmath::fvec3            m_TakeoffVelocity {0, 0, 0};    // the ground's velocity when it left it: air control is relative to it (a jump off a moving platform keeps its speed)      // a scripted jump (Player off): jumps once when grounded, then clears
        bool                    m_bLocked         = false;
        bool                    m_bLong = false, m_bHeightHeld = false;    // (runtime) it has long parts (locomotion::m_Solid); its legs hold its height, so that nothing can push it up or down
        // static friction with the base (Tomas 2026-12-06, gym record 193: at the moving platform's reversal it slid 1.16 m/s on it):
        // the ground point's velocity last step, to follow the ground's acceleration (only while on the same ground body both steps)
        xmath::fvec3            m_PrevGroundVelocity {0, 0, 0};
        b3BodyId                m_PrevGround      = b3_nullBodyId;
        xmath::fvec3            m_GroundAccel     {0, 0, 0};    // m/s^2, horizontal: the ground's acceleration the feet followed this step (read only)
        xmath::fvec3            m_GroundReaction  {0, 0, 0};    // N, world: what the feet pressed into a DYNAMIC ground body this step (support, push, jump / dt) - 0 on static ground
        float                   m_Clock           = 0;          // (runtime) s since Play, for XLION_CHAR_TRACE

        XPROPERTY_DEF
        ( "CharacterController", character_controller
        , obj_member<"Player", &character_controller::m_bPlayer, member_help<"The game's input drives it (WASD or the left stick, turned by the Play camera; Shift runs; Space jumps). Off: the entity's Locomotion.Move does">>
        , obj_member<"SpeedsFromClips", &character_controller::m_bClipSpeeds, member_help<"It walks and runs as fast as its own walk and run clips do. Off, or with no such clips: at WalkSpeed and RunSpeed">>
        , obj_member<"WalkSpeed", &character_controller::m_WalkSpeed, member_help<"m/s at full stick (when its clips do not say)">>
        , obj_member<"RunSpeed", &character_controller::m_RunSpeed, member_help<"m/s with Run held (when its clips do not say)">>
        , obj_member<"MaxAcceleration", &character_controller::m_MaxAcceleration, member_help<"m/s^2 toward the wanted velocity (relative to the ground under it)">>
        , obj_member<"BrakingDeceleration", &character_controller::m_BrakingDeceleration, member_help<"m/s^2 to a stop when there is no input">>
        , obj_member<"AirControl", &character_controller::m_AirControl, member_help<"The share of MaxAcceleration it has in the air">>
        , obj_member<"MaxPushForce", &character_controller::m_MaxPushForce, member_help<"x its weight: the most its feet push sideways (friction). A heavier crate, or a load, wins">>
        , obj_member<"RideGap", &character_controller::m_RideGap, member_help<"m: the capsule's bottom floats this high over the ground on a spring - the step it walks up">>
        , obj_member<"ProbeLength", &character_controller::m_ProbeLength, member_help<"m below the ride height the ground is still found (down a step, over a crest)">>
        , obj_member<"SupportHertz", &character_controller::m_SupportHertz, member_help<"The ground spring's frequency on the body's mass">>
        , obj_member<"SupportDamping", &character_controller::m_SupportDamping, member_help<"The ground spring's damping ratio (1: critical)">>
        , obj_member<"MaxSupport", &character_controller::m_MaxSupport, member_help<"x its weight: the most the ground spring pushes (a hard landing compresses it)">>
        , obj_member<"SlopeLimit", &character_controller::m_SlopeLimit, member_help<"Degrees: steeper ground is not ground (no support, no walking: it slides)">>
        , obj_member<"DriveGain", &character_controller::m_DriveGain, member_help<"1/s: the push per m/s short of the wanted speed (a soft drive). Up a slope the drive balances the slope's pull short of the wanted speed: it slows (10 deg ~ -0.3 m/s, 40 deg ~ -0.8 m/s at 6), and speeds up going down. Higher = stiffer">>
        , obj_member<"MaxStepHeight", &character_controller::m_MaxStepHeight, member_help<"m: the tallest step it walks up onto (Unreal 45 cm). Anything taller - a crate, a ledge - is a wall it pushes or stops at">>
        , obj_member<"MinStepMass", &character_controller::m_MinStepMass, member_help<"x its own mass: a loose thing lighter than this (a bucket, a ball, a box of paper) is pushed aside, not stepped up onto. 0: it steps onto everything">>
        , obj_member<"CrouchHeight", &character_controller::m_CrouchHeight, member_help<"m: the capsule's full height while crouched (its bottom stays where it is). It stands back up only when there is room overhead">>
        , obj_member<"CrouchSpeed", &character_controller::m_CrouchSpeed, member_help<"x WalkSpeed while crouched (Unreal: 50 %)">>
        , obj_member<"Impulse", &character_controller::m_Impulse, member_flags<flags::DONT_SAVE>, member_help<"N s, world: a hit for the capsule to take (e.g. a share of what the ragdoll took from a projectile). Applied once at the next physics step, then cleared; the feet then stop driving for HitStagger seconds">>
        , obj_member<"HitStagger", &character_controller::m_HitStagger, member_help<"s the feet stop driving after an Impulse (they re-plant): it staggers instead of braking the hit away at once">>
        , obj_member<"Crouch", &character_controller::m_bCrouch, member_flags<flags::DONT_SAVE>, member_help<"Crouch (a script's request; the player's is C or Ctrl). Off: it stands when there is room">>
        , obj_member<"Crouched", &character_controller::m_bCrouched, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"The capsule is crouched now (it may stay crouched under a low ceiling after Crouch is let go)">>
        , obj_member<"JumpSpeed", &character_controller::m_JumpSpeed, member_help<"m/s up when it jumps from the ground. With SpeedsFromClips and take-off clips in its package it jumps as high as they do">>
        , obj_member<"ShoeGrip", &character_controller::m_ShoeGrip, member_help<"The feet's grip: the most they push sideways is the ground's friction x ShoeGrip x the weight on them (and never more than MaxPushForce). A default floor (friction 0.6) gives about 1 g; ice (0.05) about 0.09 g - it skates and stops late">>
        , obj_member<"Wind", &character_controller::m_Wind, member_help<"m/s: the air's velocity where it stands - AirDrag pushes it with the wind (a gust on a beam)">>
        , obj_member<"AirDrag", &character_controller::m_AirDrag, member_help<"Air resistance: drag coefficient x frontal area in m2 (a standing person ~0.7, a skydiver spread ~1.0, 0 = none); force = 0.5 x 1.225 x AirDrag x speed squared, so a 70 kg body falls no faster than ~40 m/s">>
        , obj_member<"Jump", &character_controller::m_bJumpRequest, member_flags<flags::DONT_SAVE>, member_help<"Set it to jump once (Player off: a script's Space): it jumps when grounded, then clears">>
        , obj_member<"Airborne", +[](character_controller& O, bool bRead, bool& V) { if (bRead) V = !O.m_bGrounded && !O.m_bSliding; }, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Touching no ground (jumping, falling): for the animation's jump and fall. On a too-steep slope it is Sliding instead">>
        , obj_member<"TakeoffVelocity", &character_controller::m_TakeoffVelocity, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"The ground's velocity when it last stood on it: in the air the controls are relative to it (a jump off a moving platform keeps its speed)">>
        , obj_member<"Grounded", &character_controller::m_bGrounded, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>>
        , obj_member<"PushForce", &character_controller::m_PushForce, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"N: the feet's horizontal push this step (at most the grip: MaxPushForce, the ground's friction x ShoeGrip x the weight)">>
        , obj_member<"GroundAccel", &character_controller::m_GroundAccel, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"m/s^2: the ground's horizontal acceleration the feet followed this step (static friction with a moving base, up to the grip)">>
        , obj_member<"GroundReaction", &character_controller::m_GroundReaction, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"N: the force the feet pressed into a dynamic ground body this step - its weight, the walk's push backwards, a jump's kick down (every action has an equal and opposite reaction). 0 on static ground">>
        , obj_member<"BodyMass", &character_controller::m_BodyMass, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"kg: the capsule's mass as the solver has it (PhysicsDynamics.Mass should be it)">>
        , obj_member<"Predict02", &character_controller::m_Predict02, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Look-ahead: where it will be in 0.2 s if the input stays (Y: the ground's height there)">>
        , obj_member<"Predict04", &character_controller::m_Predict04, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Look-ahead: in 0.4 s (Y: the ground there)">>
        , obj_member<"Predict06", &character_controller::m_Predict06, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Look-ahead: in 0.6 s (Y: the ground there)">>
        , obj_member<"Predict10", &character_controller::m_Predict10, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Look-ahead: in 1.0 s (Y: the ground there)">>
        , obj_member<"PredictSlope02", &character_controller::m_PredictSlope02, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>>
        , obj_member<"PredictSlope04", &character_controller::m_PredictSlope04, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>>
        , obj_member<"PredictSlope06", &character_controller::m_PredictSlope06, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>>
        , obj_member<"PredictSlope10", &character_controller::m_PredictSlope10, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"deg: the ground's slope under each look-ahead point (90: no ground found - an edge)">>
        , obj_member<"PredictError10", &character_controller::m_PredictError10, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"m: the look-ahead's own check - how far it is now from where Predict10 put it 1.0 s ago (horizontal)">>
        , obj_member<"TurnAngle", &character_controller::m_TurnAngle, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"deg: from the way it last moved to the way it is asked to go (the yaw that turns the heading onto the stick, about +Y): a big one at low speed is a turn in place">>
        , obj_member<"Sliding", &character_controller::m_bSliding, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"On ground steeper than SlopeLimit: no support and no control - it slides (the animation should not walk into it)">>
        , obj_member<"Velocity", &character_controller::m_Velocity, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>>
        , obj_member<"GroundVelocity", &character_controller::m_GroundVelocity, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"The ground body's velocity under it (a moving platform)">>
        , obj_member<"GroundNormal", &character_controller::m_GroundNormal, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>>
        , obj_member<"GroundAngularVelocity", &character_controller::m_GroundAngularVelocity, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"rad/s, world: the ground body's spin (a turntable). Its Y is the yaw the facing follows (Unreal's base rotation)">>
        , obj_member<"GroundCenter", &character_controller::m_GroundCenter, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"The ground body's centre of mass, world (with GroundCenterVelocity and GroundAngularVelocity: GroundPointVelocity)">>
        , obj_member<"GroundCenterVelocity", &character_controller::m_GroundCenterVelocity, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>>
        , obj_member<"WantedVelocity", &character_controller::m_WantedVelocity, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Where it wants to go, relative to the ground">>
        , obj_member<"GroundDistance", &character_controller::m_GroundDistance, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"m: the body's origin over the ground. Make the origin the feet: put the capsule's bottom RideGap over it, and this reads 0 while it stands">>
        , obj_member<"SupportForce", &character_controller::m_SupportForce, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"N: what the ground spring pushes now (its weight on a platform)">>
        )
    };
    XSCRIPT_REGISTER_COMPONENT(character_controller, "Physics", 51)

    namespace details
    {
        struct ground_hit
        {
            b3ShapeId m_Shape = b3_nullShapeId; b3Pos m_Point{}; b3Vec3 m_Normal{}; float m_Fraction = 1; b3BodyId m_Self = b3_nullBodyId;
            float m_MinMass = 0; double m_FeetY = 0;                // (a loose body lighter than this is ground only up to the feet's height)
            b3BodyId m_Skip[32]; int m_nSkip = 0; bool m_bSphere = false;          // (the bodies a filter joint keeps off it: its own ragdoll - RagdollIgnoreEntity)
        };
        // (nothing holds it: a raft on a spring, a seesaw, a lift on its rail are made to carry somebody, whatever they weigh)
        inline bool Loose(b3BodyId B) noexcept
        {
            b3JointId Js[16]; const int n = b3Body_GetJoints(B, Js, 16);
            for (int i = 0; i < n; ++i) if (b3Joint_GetType(Js[i]) != b3_filterJoint) return false;
            return true;
        }
        inline float CharacterRay(b3ShapeId Shape, b3Pos Point, b3Vec3 Normal, float Fraction, uint64_t, int, int, void* pContext)
        {
            auto& H = *static_cast<ground_hit*>(pContext);
            const b3BodyId B = b3Shape_GetBody(Shape);
            if (B3_ID_EQUALS(B, H.m_Self) || b3Shape_IsSensor(Shape)) return -1;     // (itself; a sensor: go on)
            if (H.m_bSphere && Fraction <= 0) return -1;            // (a wall the probe sphere already touches is not ground)
            for (int i = 0; i < H.m_nSkip; ++i) if (B3_ID_EQUALS(B, H.m_Skip[i])) return -1;      // (its own ragdoll's legs are not ground)
            if (H.m_MinMass > 0 && double(Point.y) > H.m_FeetY + 0.05 && b3Body_GetType(B) == b3_dynamicBody && b3Body_GetMass(B) < H.m_MinMass && Loose(B)) return -1;      // (too light to step onto: it goes aside)
            H.m_Shape = Shape; H.m_Point = Point; H.m_Normal = Normal; H.m_Fraction = Fraction;
            return Fraction;
        }
    }

    // The ground's velocity at a world point (a planted foot) from the controller's readouts: v = v_centre + w x (p - centre). Zero off the
    // ground or on static ground. (For the animation: carry each planted foot with a moving or turning platform.)
    inline xmath::fvec3 GroundPointVelocity(const character_controller& C, const xmath::fvec3& P) noexcept
    {
        const auto R = P - C.m_GroundCenter; const auto& W = C.m_GroundAngularVelocity;
        return C.m_GroundCenterVelocity + xmath::fvec3(W.m_Y * R.m_Z - W.m_Z * R.m_Y, W.m_Z * R.m_X - W.m_X * R.m_Z, W.m_X * R.m_Y - W.m_Y * R.m_X);
    }

    // RESERVED collision category bits (keep this list current; a clash silently changes what collides): 59 = a ragdoll's parts, live or as hit
    // shapes (ActivateRagdoll); 61 = projectile; 62 = the CharacterController's carrier capsule. Box3D's default category is all ones.
    // a thrown prop or projectile (the Manager, 2026-12-04): PhysicsBodyProperties.CategoryBits = kProjectileCategoryBit, MaskBits =
    // kProjectileMaskBits - it hits the world, crates and the ragdoll's hit shapes, NOT a CharacterController's capsule (the body takes the hit,
    // not the invisible carrier). Open: a big hit should feed back into the capsule (later)
    inline constexpr std::uint64_t kProjectileCategoryBit = 1ull << 61;
    inline constexpr std::uint64_t kRagdollCategoryBit    = 1ull << 59;     // its ONLY category bit: what a character asks about its surroundings leaves bodies' parts out, its own first
    inline constexpr std::uint64_t kProjectileMaskBits    = ~(1ull << 62);
    inline constexpr std::uint64_t kCarrierCategoryBit = 1ull << 62;     // a CharacterController's capsule: its ONLY category bit (Box3D's default is all ones), so feet casts skip categoryBits == this

    // AS LONG AS IT LOOKS (Locomotion.Solid): the parts of an animal that its upright capsule leaves out, as shapes of the same body. The body never turns, so they are laid anew as the animal turns: only a part that went more than
    // a centimetre, because a shape that is moved loses its contacts and finds them again. They weigh nothing, and what looks for "the capsule" does not look at them
    inline constexpr char s_SolidPart[4]{};
    inline int SolidPartOf(b3ShapeId Shape) noexcept { const auto* p = static_cast<const char*>(b3Shape_GetUserData(Shape)); return p >= s_SolidPart && p < s_SolidPart + 4 ? int(p - s_SolidPart) : -1; }
    inline int CapsulesOf(b3BodyId Body, b3ShapeId (&Out)[8]) noexcept { int n = b3Body_GetShapes(Body, Out, 8), k = 0; for (int i = 0; i < n; ++i) if (SolidPartOf(Out[i]) < 0) Out[k++] = Out[i]; return k; }
    inline void LaySolid(b3BodyId Body, std::span<const locomotion::solid_part> Parts) noexcept
    {
        b3ShapeId Sh[8], Has[4]; bool bHas[4]{}; const int n = b3Body_GetShapes(Body, Sh, 8); b3Filter F{}; bool bOwn = false;
        for (int i = 0; i < n; ++i) if (const int k = SolidPartOf(Sh[i]); k >= 0) { Has[k] = Sh[i]; bHas[k] = true; } else if (!bOwn) { F = b3Shape_GetFilter(Sh[i]); bOwn = true; }
        if (!bOwn) return;
        for (int k = 0; k < 4; ++k)
        {
            const bool bWant = k < int(Parts.size()) && Parts[std::size_t(k)].m_Radius > 0.01f;
            if (!bWant) { if (bHas[k]) b3DestroyShape(Has[k], false); continue; }
            const auto& P = Parts[std::size_t(k)]; const b3Capsule To{ { P.m_A.m_X, P.m_A.m_Y, P.m_A.m_Z }, { P.m_B.m_X, P.m_B.m_Y, P.m_B.m_Z }, P.m_Radius };
            if (!bHas[k])
            {
                const b3MassData Md = b3Body_GetMassData(Body); b3ShapeDef D = b3DefaultShapeDef(); D.userData = const_cast<char*>(&s_SolidPart[k]); D.density = 0; D.updateBodyMass = false; D.baseMaterial.friction = 0; D.baseMaterial.restitution = 0; D.filter = F;
                b3CreateCapsuleShape(Body, &D, &To); b3Body_SetMassData(Body, Md); continue;
            }
            // (they are seen and met by whatever sees and meets its capsule)
            if (const auto Hf = b3Shape_GetFilter(Has[k]); Hf.categoryBits != F.categoryBits || Hf.maskBits != F.maskBits || Hf.groupIndex != F.groupIndex) b3Shape_SetFilter(Has[k], F, true);
            const auto Is = b3Shape_GetCapsule(Has[k]); const auto Far = [](const b3Vec3& a, const b3Vec3& b) { return std::max({ std::fabs(a.x - b.x), std::fabs(a.y - b.y), std::fabs(a.z - b.z) }); };
            if (std::max({ Far(Is.center1, To.center1), Far(Is.center2, To.center2), std::fabs(Is.radius - To.radius) }) > 0.01f) b3Shape_SetCapsule(Has[k], &To);
        }
    }

    // One of its long parts rests against an edge, which then pushes up or down as well as away: a fox turning beside a post was lifted 18 cm, its head on the post's rim
    inline bool SolidLifts(b3BodyId Body) noexcept
    {
        b3ContactData Cd[16]; const int n = b3Body_GetContactData(Body, Cd, 16);
        for (int i = 0; i < n; ++i) if (SolidPartOf(Cd[i].shapeIdA) >= 0 || SolidPartOf(Cd[i].shapeIdB) >= 0)
            for (int k = 0; k < Cd[i].manifoldCount; ++k) if (Cd[i].manifolds[k].pointCount > 0 && std::fabs(Cd[i].manifolds[k].normal.y) > 0.1f) return true;
        return false;
    }

    // Its height is its legs' alone: the solver moves it aside only. (An edge under the snout threw a fox 41 cm up in a tenth of a second: set back every step, the push came again in the next)
    inline void HoldHeight(character_controller& C, b3BodyId Body, bool bHold) noexcept
    {
        if (bHold == C.m_bHeightHeld) return;
        auto L = b3Body_GetMotionLocks(Body); L.linearY = bHold; b3Body_SetMotionLocks(Body, L); C.m_bHeightHeld = bHold;
    }

    // GUIDED (Locomotion.Guide): the body follows the animation's path, colliding with nothing and weightless; at its end both come back.
    // The path's own velocity carries it and its place only corrects: the place is sampled on frames, not steps, and would shake it
    inline void StepGuided(character_controller& C, b3BodyId Body, bool bGuide, std::uint32_t Serial, const xmath::fvec3& At, const xmath::fvec3& Vel) noexcept
    {
        if (B3_IS_NULL(Body) || bGuide == C.m_bGuided && !bGuide) return;
        const b3Pos O = b3Body_GetPosition(Body);
        if (bGuide != C.m_bGuided)
        {
            HoldHeight(C, Body, false);
            b3ShapeId Sh[8]; const int n = b3Body_GetShapes(Body, Sh, 8);
            for (int i = 0; i < n; ++i)
            {
                b3Filter F = b3Shape_GetFilter(Sh[i]); if (bGuide && i == 0) C.m_GuideMask = F.maskBits;
                F.maskBits = bGuide ? 0 : C.m_GuideMask; b3Shape_SetFilter(Sh[i], F, true);
            }
            if (bGuide) C.m_GuideGravity = b3Body_GetGravityScale(Body);
            b3Body_SetGravityScale(Body, bGuide ? 0.0f : C.m_GuideGravity);
            if (!bGuide) b3Body_SetLinearVelocity(Body, b3Vec3{ C.m_GuideOut.m_X, C.m_GuideOut.m_Y < -1 ? C.m_GuideOut.m_Y : 0.0f, C.m_GuideOut.m_Z });      // (it leaves at the path's speed, without the correction; one that comes down faster than a step falls on)
            C.m_bGuided = bGuide; C.m_GuideSerial = Serial - 1;
        }
        if (!bGuide) return;
        if (Serial != C.m_GuideSerial) { C.m_GuideSerial = Serial; C.m_GuideFrom = xmath::fvec3(float(O.x), float(O.y), float(O.z)); }
        const auto E = C.m_GuideFrom + At - xmath::fvec3(float(O.x), float(O.y), float(O.z)); const auto V = Vel + E * 10.0f;
        C.m_GuideOut = Vel; b3Body_SetAwake(Body, true); b3Body_SetLinearVelocity(Body, b3Vec3{ V.m_X, V.m_Y, V.m_Z });
    }

    // One physics step of a character controller on its body (the physics system, before each step). Move: the wanted velocity on the
    // ground (world, horizontal) - the stick's or Locomotion's; Jump: the button this step.
    inline void StepCharacter(character_controller& C, b3BodyId Body, const xmath::fvec3& Move, bool bJump, float Dt) noexcept
    {
        if (B3_IS_NULL(Body) || Dt <= 0) return;
        if (!C.m_bLocked)
        {
            // (Box3D recomputes the mass from the shapes' density here: keep the authored one - the 80 kg capsule was 424 kg, job 668)
            const b3MassData Md = b3Body_GetMassData(Body);
            b3MotionLocks L{}; L.angularX = L.angularY = L.angularZ = true; b3Body_SetMotionLocks(Body, L); C.m_bLocked = true;
            b3Body_SetMassData(Body, Md);
            b3ShapeId Sh[8]; const int n = CapsulesOf(Body, Sh);
            for (int i = 0; i < n; ++i) { b3Filter F = b3Shape_GetFilter(Sh[i]); F.categoryBits = kCarrierCategoryBit; F.maskBits &= ~kRagdollCategoryBit; b3Shape_SetFilter(Sh[i], F, false); b3Shape_SetFriction(Sh[i], 0); }
            // (no friction: it floats over the ground and the drive below is its grip; with it a man stepping out of a runner's way took the runner along)
            // (nor do its ground probe and its headroom ray, which take this mask, meet anyone's body parts: a man being kicked stepped up onto the kicker's leg, 4 cm a step)
        }
        const float m = b3Body_GetMass(Body), g = 9.81f; C.m_BodyMass = m;
        if (m <= 0) return;
        if (C.m_Impulse.m_X != 0 || C.m_Impulse.m_Y != 0 || C.m_Impulse.m_Z != 0)
        {   // a hit (Impulse): taken at once, then the feet re-plant for HitStagger seconds before they drive again
            b3Body_ApplyLinearImpulseToCenter(Body, b3Vec3{ C.m_Impulse.m_X, C.m_Impulse.m_Y, C.m_Impulse.m_Z }, true);
            C.m_Impulse = xmath::fvec3(0, 0, 0); C.m_StaggerLeft = C.m_HitStagger;
        }
        C.m_StaggerLeft = std::max(0.0f, C.m_StaggerLeft - Dt);

        // crouch (the one gap against Unreal's CharacterMovementComponent): the capsule's upper sphere comes down so its full height is
        // CrouchHeight, its bottom stays; standing back up waits for room overhead (a ray up the length it would grow, from its top)
        {
            b3ShapeId Sh[8]; const int n = CapsulesOf(Body, Sh);
            for (int i = 0; i < n; ++i)
            {
                if (b3Shape_GetType(Sh[i]) != b3_capsuleShape) continue;
                b3Capsule Cp = b3Shape_GetCapsule(Sh[i]);
                if (Cp.center2.y < Cp.center1.y) std::swap(Cp.center1, Cp.center2);
                if (!C.m_bCrouched) C.m_StandTop = Cp.center2.y;
                const float Low = std::max(Cp.center1.y, Cp.center1.y + C.m_CrouchHeight - 2 * Cp.radius);
                if (C.m_bCrouch && !C.m_bCrouched && Low < C.m_StandTop - 0.01f)
                {   Cp.center2.y = Low; b3Shape_SetCapsule(Sh[i], &Cp); C.m_bCrouched = true; }
                else if (!C.m_bCrouch && C.m_bCrouched)
                {
                    const b3Pos O = b3Body_GetPosition(Body); details::ground_hit Up; Up.m_Self = Body;
                    b3QueryFilter Fq = b3DefaultQueryFilter(); const b3Filter Sf = b3Shape_GetFilter(Sh[i]); Fq.categoryBits = Sf.categoryBits; Fq.maskBits = Sf.maskBits;
                    b3World_CastRay(b3Body_GetWorld(Body), b3Pos{ O.x, O.y + Cp.center2.y + Cp.radius, O.z }, b3Vec3{ 0, C.m_StandTop - Cp.center2.y + 0.02f, 0 }, Fq, details::CharacterRay, &Up);
                    if (B3_IS_NULL(Up.m_Shape)) { Cp.center2.y = C.m_StandTop; b3Shape_SetCapsule(Sh[i], &Cp); C.m_bCrouched = false; }
                }
                break;
            }
        }

        // the capsule's bottom below the body's origin (the body stays upright): the lowest point of its shapes
        // and the ray starts at the capsule's middle (the origin may be at the feet, on the ground: a ray from there sees nothing)
        float Bottom = 1e9f, Top = -1e9f, Radius = 0;
        {
            b3ShapeId Sh[8]; const int n = CapsulesOf(Body, Sh);
            for (int i = 0; i < n; ++i)
                if (b3Shape_GetType(Sh[i]) == b3_capsuleShape)
                {
                    const auto Cp = b3Shape_GetCapsule(Sh[i]);
                    Bottom = std::min(Bottom, std::min(Cp.center1.y, Cp.center2.y) - Cp.radius); Top = std::max(Top, std::max(Cp.center1.y, Cp.center2.y) + Cp.radius);
                    Radius = std::max(Radius, Cp.radius);
                }
            if (Bottom > Top) { Bottom = 0; Top = 0; }               // (no capsule: the origin is the bottom)
        }
        const float Mid = 0.5f * (Bottom + Top);
        const b3Pos O = b3Body_GetPosition(Body);
        // the probe starts MaxStepHeight + its radius over the feet (never above the capsule's middle): anything taller than a step - a 50 cm
        // crate, a wall's top edge - is never ground (the sphere already overlaps it at the start, and that is skipped). From the middle, the
        // probe stepped the player onto a 200 kg crate's top edge while pushing it, and that ground's reaction pushed the crate along, job 661
        const float Rp = 0.98f * Radius, Start = Rp > 0 ? std::min(Mid, Bottom - C.m_RideGap + C.m_MaxStepHeight + Rp) : Mid;
        const b3Pos P{ O.x, O.y + Start, O.z };
        b3Vec3 V = b3Body_GetLinearVelocity(Body);
        const float Ride = Start - Bottom + C.m_RideGap;              // from the ray's start down to where the ground should be
        details::ground_hit H; H.m_Self = Body;
        // A LIGHT LOOSE THING IS NO STEP: stepping up onto a bucket of 3 kg pressed it down with 3 x the character's weight, it spun away under the feet at 7 m/s and
        // the ground spring followed it, 0.7 m up. What is lighter than MinStepMass is found as ground only where the feet already are (landed on it); from the side the capsule pushes it
        H.m_MinMass = C.m_MinStepMass * m; H.m_FeetY = double(O.y) + Bottom - C.m_RideGap;
        {
            b3JointId Js[64]; const int nJ = b3Body_GetJoints(Body, Js, 64);
            for (int j = 0; j < nJ && H.m_nSkip < 32; ++j)
                if (b3Joint_GetType(Js[j]) == b3_filterJoint)
                {
                    const b3BodyId A = b3Joint_GetBodyA(Js[j]), Bb = b3Joint_GetBodyB(Js[j]);
                    H.m_Skip[H.m_nSkip++] = B3_ID_EQUALS(A, Body) ? Bb : A;
                }
        }
        b3ShapeId Own[8]; b3QueryFilter F = b3DefaultQueryFilter();
        if (CapsulesOf(Body, Own) >= 1) { const b3Filter Sf = b3Shape_GetFilter(Own[0]); F.categoryBits = Sf.categoryBits; F.maskBits = Sf.maskBits; }
        // the ground probe: a sphere of 0.98 x the capsule's radius swept down from its middle (the reference controller's SphereCast): a ray
        // fell off a ledge while the capsule's rim was still over it, and missed a step's edge; the hit's normal is the ground's
        const float Reach = Ride + C.m_ProbeLength, Sweep = std::max(0.0f, Reach - Rp);
        if (Rp > 0)
        {
            const b3Vec3 Zero{ 0, 0, 0 }; const b3ShapeProxy Probe{ &Zero, 1, Rp }; H.m_bSphere = true;
            b3World_CastShape(b3Body_GetWorld(Body), P, &Probe, b3Vec3{ 0, -Sweep, 0 }, F, details::CharacterRay, &H);
        }
        else b3World_CastRay(b3Body_GetWorld(Body), P, b3Vec3{ 0, -Reach, 0 }, F, details::CharacterRay, &H);

        C.m_JumpTimer = std::max(0.0f, C.m_JumpTimer - Dt);
        const bool bHit = B3_IS_NON_NULL(H.m_Shape);
        const float CosLimit = std::cos(C.m_SlopeLimit * 0.017453293f);
        if (bHit && H.m_bSphere && H.m_Normal.y < CosLimit)
        {   // the sphere met an edge (a step's, a platform's): its normal points at the sphere, not up - job 631 read a 20 cm step as a wall
            // and stopped at it. The surface past the edge says what it is: a short ray down just beyond the hit point, away from the middle
            float Dx = float(H.m_Point.x - P.x), Dz = float(H.m_Point.z - P.z); const float Dl = std::sqrt(Dx * Dx + Dz * Dz);
            if (Dl > 1e-4f) { Dx /= Dl; Dz /= Dl; }
            details::ground_hit E = H; E.m_Shape = b3_nullShapeId; E.m_bSphere = false; E.m_Fraction = 1;
            const b3Pos Q{ H.m_Point.x + 0.02f * Dx, H.m_Point.y + 0.05f, H.m_Point.z + 0.02f * Dz };
            b3World_CastRay(b3Body_GetWorld(Body), Q, b3Vec3{ 0, -0.1f, 0 }, F, details::CharacterRay, &E);
            if (B3_IS_NON_NULL(E.m_Shape) && E.m_Normal.y >= CosLimit) H.m_Normal = E.m_Normal;
        }
        // (from the probe's start down to the ground: the sphere's touch point's height - its centre stops short of an edge it touches off to
        // the side, by up to its radius)
        const float Dist = bHit ? (Rp > 0 ? float(P.y - H.m_Point.y) : H.m_Fraction * Reach) : Reach;
        // LANDING ON LEGS (JumpNow > 0: the set has take-offs and landings of its own; LegsLand: whatever its clips, the legs that are drawn give): they take the fall, so the body flies until its feet are down and
        // stops there. Without them the ground spring takes it, from the probe's reach on: with both, it was down 19 cm early and sank 10 cm into the floor; an animal without a jump's clips sank as deep, and came up again 4 cm too high
        const float Gap = Dist - Ride; bool bTouch = false; const bool bLegs = C.m_JumpNow > 0 || C.m_bLegsLand;
        if (!bHit || (C.m_JumpTimer > 0 && V.y > 0)) C.m_bFlying = true;
        else if (C.m_bFlying && (!bLegs || Gap <= std::max(0.0f, -V.y) * Dt + 0.005f)) { C.m_bFlying = false; bTouch = bLegs && H.m_Normal.y >= CosLimit && V.y < 0; }
        C.m_bGrounded = bHit && H.m_Normal.y >= CosLimit && C.m_JumpTimer <= 0 && !C.m_bFlying;
        C.m_bSliding = bHit && H.m_Normal.y < CosLimit && Dist < Ride + 0.05f;      // (touching ground too steep to stand on)
        C.m_GroundDistance = Dist - Start;                               // (the ORIGIN's height over the ground: 0 when the origin is the feet and it stands)
        C.m_GroundNormal = bHit ? xmath::fvec3(H.m_Normal.x, H.m_Normal.y, H.m_Normal.z) : xmath::fvec3(0, 1, 0);
        const b3BodyId Ground = bHit ? b3Shape_GetBody(H.m_Shape) : b3_nullBodyId;
        const bool bGroundDynamic = bHit && b3Body_GetType(Ground) == b3_dynamicBody;
        b3Vec3 Vg{ 0, 0, 0 };
        if (bHit && b3Body_GetType(Ground) != b3_staticBody) Vg = b3Body_GetWorldPointVelocity(Ground, H.m_Point);
        if (bHit)
        {   // a conveyor: the ground's surface moves though the body does not (PhysicsMaterial.SurfaceVelocity, in the shape's frame), in its plane
            const b3Vec3 Ts = b3Shape_GetSurfaceMaterial(H.m_Shape).tangentVelocity;
            if (Ts.x != 0 || Ts.y != 0 || Ts.z != 0)
            {
                b3Vec3 Tw = b3RotateVector(b3Body_GetRotation(Ground), Ts); const float Tn = Tw.x * H.m_Normal.x + Tw.y * H.m_Normal.y + Tw.z * H.m_Normal.z;
                Vg.x += Tw.x - Tn * H.m_Normal.x; Vg.y += Tw.y - Tn * H.m_Normal.y; Vg.z += Tw.z - Tn * H.m_Normal.z;
            }
        }
        if (bTouch)
        {
            if (bGroundDynamic) { const float Mg = b3Body_GetMass(Ground); b3Body_ApplyLinearImpulse(Ground, b3Vec3{ 0, m * Mg / std::max(1e-3f, m + Mg) * std::min(0.0f, V.y - Vg.y), 0 }, H.m_Point, true); }      // (it lands on it: what it came down with)
            b3Body_SetTransform(Body, b3Pos{ O.x, O.y - std::max(Gap, -0.05f), O.z }, b3Body_GetRotation(Body)); V.y = Vg.y; b3Body_SetLinearVelocity(Body, V);
        }
        // (a long body: held at its height by its legs, an edge can only push it away. On level ground at all times, before anything touches it; on a slope or a step while an edge does)
        const bool bHold = C.m_bLong && bHit && !C.m_bFlying && C.m_JumpTimer <= 0 && !bJump && !bTouch && ((std::fabs(Gap) < 0.01f && H.m_Normal.y > 0.999f && std::fabs(Vg.y) < 0.01f) || SolidLifts(Body));
        HoldHeight(C, Body, bHold);
        if (bHold)
        {
            V.y = 0; b3Body_SetLinearVelocity(Body, V);
            if (std::fabs(Gap) > 0.001f) b3Body_SetTransform(Body, b3Pos{ O.x, O.y - std::clamp(Gap / 3, -2 * Dt, 2 * Dt), O.z }, b3Body_GetRotation(Body));
        }
        C.m_GroundVelocity = C.m_bGrounded ? xmath::fvec3(Vg.x, Vg.y, Vg.z) : xmath::fvec3(0, 0, 0);
        // static friction with the base: on the same ground as last step, its change of velocity is an acceleration the planted feet follow
        // (up to the grip) - it is not the character's own motion, so BrakingDeceleration does not limit it. XLION_CHAR_STICK=0: off (as before)
        static const bool s_Stick = [] { const char* e = std::getenv("XLION_CHAR_STICK"); return !(e && *e == '0'); }();
        const bool bSameGround = s_Stick && C.m_bGrounded && B3_IS_NON_NULL(C.m_PrevGround) && B3_ID_EQUALS(C.m_PrevGround, Ground);
        const xmath::fvec3 GroundDv = bSameGround ? xmath::fvec3(C.m_GroundVelocity.m_X - C.m_PrevGroundVelocity.m_X, 0, C.m_GroundVelocity.m_Z - C.m_PrevGroundVelocity.m_Z) : xmath::fvec3(0, 0, 0);
        C.m_GroundAccel = GroundDv * (1.0f / Dt);
        C.m_PrevGround = C.m_bGrounded ? Ground : b3_nullBodyId; C.m_PrevGroundVelocity = C.m_GroundVelocity;
        C.m_Clock += Dt;
        C.m_GroundAngularVelocity = C.m_GroundCenter = C.m_GroundCenterVelocity = xmath::fvec3(0, 0, 0);
        if (C.m_bGrounded && b3Body_GetType(Ground) != b3_staticBody)     // (what carries a planted foot: GroundPointVelocity)
        {
            const b3Vec3 W = b3Body_GetAngularVelocity(Ground), Vc = b3Body_GetLinearVelocity(Ground); const b3Pos Cm = b3Body_GetWorldCenter(Ground);
            C.m_GroundAngularVelocity = xmath::fvec3(W.x, W.y, W.z); C.m_GroundCenterVelocity = xmath::fvec3(Vc.x, Vc.y, Vc.z);
            C.m_GroundCenter = xmath::fvec3(float(Cm.x), float(Cm.y), float(Cm.z));
        }
        C.m_Velocity = xmath::fvec3(V.x, V.y, V.z);

        b3Vec3 Force{ 0, 0, 0 };
        C.m_SupportForce = 0;
        // A LIGHT THING UNDER THE FEET IS PRESSED NO HARDER THAN IT CAN STAND: a stick of 48 g trodden on at its edge took the whole weight of a fox, 60 N, tipped over and shot away at 9 m/s, out of the level. What lies under it carries the character, whose weight the stick
        // only hands on: more than four times its own weight says nothing more about how it moves. What hangs on a joint (a plank of a bridge) feels it all
        const bool bLight = bGroundDynamic && H.m_MinMass > 0 && b3Body_GetMass(Ground) < H.m_MinMass && details::Loose(Ground); const auto PressShare = [&](float Has, float Most) { return bLight && Has > Most ? Most / Has : 1.0f; };
        float JumpReaction = 0;     // (N: the jump's kick into a dynamic ground, as a force over this step - for GroundReaction)
        if (C.m_bGrounded)
        {   // the ground spring: m g + k x - c v (relative to the ground), never pulling down, capped
            const float w = 2.0f * 3.14159265f * C.m_SupportHertz, k = m * w * w, c = 2.0f * C.m_SupportDamping * m * w;
            // the reference controller's capsule touches the ground, so a platform coming at it pushes it: ours floats, and its probe sphere
            // found a platform under its rim and lifted it on top. Ground higher than the ride height off to the side (a step's edge, a
            // platform's) lifts it only when it walks toward it; otherwise the legs hold the weight and the capsule takes the push
            const float Hx = float(H.m_Point.x - P.x), Hz = float(H.m_Point.z - P.z);
            const bool bEdge = Ride - Dist > 0.05f && Hx * Hx + Hz * Hz > 0.25f * Rp * Rp;
            const bool bToward = Move.m_X * Hx + Move.m_Z * Hz > 0;
            const float Smax = (bEdge && !bToward) ? m * g : C.m_MaxSupport * m * g;
            // (no overshoot: rising, it may move up no faster than it could coast up to the ride height against gravity - a 30 cm step
            // overshot by 17 cm, job 632; standing or sinking this never binds)
            const float Vup = std::sqrt(2.0f * g * std::max(0.0f, Ride - Dist)), Sv = m * g + m * (Vup - (V.y - Vg.y)) / Dt;
            const float S = bTouch ? m * g : std::clamp(std::min(m * g + k * (Ride - Dist) - c * (V.y - Vg.y), Sv), 0.0f, Smax);
            Force.y += S; C.m_SupportForce = S;
            if (bJump && !C.m_bJumpHeld)
            {
                const float Jump = C.m_JumpNow > 0 ? C.m_JumpNow : C.m_JumpSpeed;
                b3Body_ApplyLinearImpulseToCenter(Body, b3Vec3{ 0, m * Jump, 0 }, true);
                if (bGroundDynamic)     // (the legs kick the ground down as hard as they throw the body up: a jump off a raft pushes the raft down)
                { const float Kick = m * Jump * PressShare(m * Jump, b3Body_GetMass(Ground) * Jump); b3Body_ApplyLinearImpulse(Ground, b3Vec3{ 0, -Kick, 0 }, H.m_Point, true); JumpReaction = -Kick / Dt; }
                C.m_JumpTimer = 0.2f; C.m_bFlying = true;            // (off the spring while it leaves the ground)
            }
        }
        C.m_bJumpHeld = bJump;

        // walking: the wanted velocity relative to the ground, reached at a capped acceleration, the feet's push capped
        C.m_WantedVelocity = xmath::fvec3(Move.m_X, 0, Move.m_Z);
        if (const float Cs = C.crouch_speed(), Wl = C.m_WantedVelocity.Length(); C.m_bCrouched && Wl > Cs) C.m_WantedVelocity = C.m_WantedVelocity * (Cs / Wl);     // (crouched: slower)
        if (C.m_bGrounded) C.m_TakeoffVelocity = xmath::fvec3(C.m_GroundVelocity.m_X, 0, C.m_GroundVelocity.m_Z);
        const xmath::fvec3 Base = C.m_bGrounded ? C.m_GroundVelocity : C.m_TakeoffVelocity;     // (in the air: relative to what it left)
        const xmath::fvec3 Rel(V.x - Base.m_X, 0, V.z - Base.m_Z);
        const xmath::fvec3 Dv = C.m_WantedVelocity - (Rel + GroundDv);     // (its own motion: relative to the ground as it was - the ground's change is followed below)
        const bool bInput = Move.m_X * Move.m_X + Move.m_Z * Move.m_Z > 1e-6f;
        float Amax = bInput ? C.m_MaxAcceleration : C.m_BrakingDeceleration;
        if (!C.m_bGrounded) Amax *= C.m_AirControl;
        // (the soft drive only while it is asked to move - slopes and loads slow it; braking is a hard stop at BrakingDeceleration: the soft
        // drive's tail stretched a run's stop to 0.53 m, job 638)
        // (soft only ALONG the wanted direction: sideways the feet hold the line hard - with the soft drive across too, a side gust on the beam
        // drifted it 0.5 m off, job 655)
        // air resistance, quadratic in the speed through the air (Wind), worked out first: standing, the feet lean into it (the drive below
        // counters it up to the grip) - countered a step late, a 30 m/s gust pushed it 0.14 m sideways on the beam, job 691
        b3Vec3 Fd{ 0, 0, 0 };
        {
            const b3Vec3 Va{ V.x - C.m_Wind.m_X, V.y - C.m_Wind.m_Y, V.z - C.m_Wind.m_Z };
            if (const float Sp = std::sqrt(Va.x * Va.x + Va.y * Va.y + Va.z * Va.z); C.m_AirDrag > 0 && Sp > 0.01f)
            { const float D = 0.5f * 1.225f * C.m_AirDrag * Sp; Fd = b3Vec3{ -D * Va.x, -D * Va.y, -D * Va.z }; }
        }
        xmath::fvec3 A = Dv * (1.0f / Dt);
        if (bInput)
        {
            const xmath::fvec3 Wd = C.m_WantedVelocity * (1.0f / std::max(1e-6f, C.m_WantedVelocity.Length()));
            const float Along = Dv.Dot(Wd);
            A = A - Wd * (Along / Dt) + Wd * (Along * std::min(C.m_DriveGain, 1.0f / Dt));
        }
        if (C.m_bGrounded) A = A - xmath::fvec3(Fd.x, 0, Fd.z) * (1.0f / m);
        if (const float An = A.Length(); An > Amax) A = A * (Amax / An);
        // static friction with the base: catch up with the ground's change last step AND keep up with it this step (it is assumed to go on
        // accelerating the same: following only last step's change left the capsule one step behind, 0.18 m/s at the gym platform's 11 m/s^2)
        // On a DYNAMIC ground the feet's force also pushes the ground back (equal and opposite): the relative acceleration is F (1/m + 1/M),
        // so only M / (m + M) of it is the capsule's to take - the full share overshot and the slip rang +-0.2 m/s step to step (job 918)
        const float GroundShare = bGroundDynamic ? [&] { const float M = b3Body_GetMass(Ground); return M > 0 ? M / (m + M) : 1.0f; }() : 1.0f;
        A = A + C.m_GroundAccel * (2.0f * GroundShare);
        // standing on a ramp (Tomas 2026-12-05 16:45Z: "in any ramp it should be enough friction that he should not be sliding down"): the
        // feet hold the slope's pull at once (static friction, up to the grip) - countered only after it moved, it crept down ~g sin cos dt
        // every step. Walking, the pull stays (up a ramp it slows). XLION_CHAR_STICK=0: off
        if (s_Stick && C.m_bGrounded && !bInput) A = A - xmath::fvec3(g * H.m_Normal.y * H.m_Normal.x, 0, g * H.m_Normal.y * H.m_Normal.z);
        xmath::fvec3 Fh = A * m;
        float Cap = C.m_MaxPushForce * m * g;
        if (C.m_bGrounded) Cap = std::min(Cap, b3Shape_GetFriction(H.m_Shape) * C.m_ShoeGrip * C.m_SupportForce);     // (the feet grip what the ground's friction gives: ice skates)
        // standing on a base that changes speed harder than the grip (the gym platform reverses at 1.1-1.5 g, the grip ~1 g): the feet stay
        // planted - the base's acceleration is followed whatever it takes (Tomas 2026-12-06: when the platform stops the capsule must not move;
        // Unreal's based movement does the same). The force still goes into the base (equal and opposite). Walking, the grip still caps it
        if (!bInput && C.m_bGrounded && !C.m_bSliding) Cap = std::max(Cap, m * 2.0f * GroundShare * C.m_GroundAccel.Length() + std::min(Cap, m * C.m_BrakingDeceleration));
        if (const float Fn = Fh.Length(); Fn > Cap) Fh = Fh * (Cap / std::max(Fn, 1e-6f));
        if (!C.m_bGrounded && !bInput) Fh = xmath::fvec3(0, 0, 0);     // (in the air with no input: it flies)
        if (!C.m_bGrounded && bInput)        // (the reference's m_bBodyIsColliding: in the air against a wall or a ledge, no push - it does not climb it)
        {
            b3ContactData Cd[8]; const int nC = b3Body_GetContactData(Body, Cd, 8);
            for (int i = 0; i < nC; ++i)
                if (Cd[i].manifoldCount > 0 && Cd[i].manifolds[0].pointCount > 0) { Fh = xmath::fvec3(0, 0, 0); break; }
        }
        if (!bInput && C.m_bGrounded)       // (standing, shoved by a moving body - a platform, a crate, a pendulum: the feet give, it does not brace
        {                                   // against it - braced, the platform's edge rode the capsule's round bottom up on top of it, job 640)
            // By how much lighter the other one is it does brace: a horse of 500 kg slid 1.3 m aside, as on ice, before a person who walked into it. As heavy, heavier, or a platform (no mass): it gives, as before.
            // XLION_CHAR_BRACE=0 (diag): it always gives
            static const bool s_Brace = [] { const char* p = std::getenv("XLION_CHAR_BRACE"); return !p || *p != '0'; }(); float Holds = 1;
            b3ContactData Cd[8]; const int nC = b3Body_GetContactData(Body, Cd, 8);
            for (int i = 0; i < nC; ++i)
            {
                const b3ShapeId Other = B3_ID_EQUALS(b3Shape_GetBody(Cd[i].shapeIdA), Body) ? Cd[i].shapeIdB : Cd[i].shapeIdA;
                if (B3_ID_EQUALS(Other, H.m_Shape) || Cd[i].manifoldCount == 0 || Cd[i].manifolds[0].pointCount == 0) continue;
                if (const auto By = b3Shape_GetBody(Other); b3Body_GetType(By) != b3_staticBody) { const float M = b3Body_GetMass(By); Holds = std::min(Holds, s_Brace && M > 0 ? std::max(0.0f, 1 - M / m) : 0.0f); }
            }
            Fh = Fh * Holds;
        }
        if (C.m_bSliding || C.m_StaggerLeft > 0) Fh = xmath::fvec3(0, 0, 0);     // (sliding; or staggering after a hit)                  // (on a too-steep slope: no control - it slides; legs do not push into it)
        Force.x += Fh.m_X; Force.z += Fh.m_Z; C.m_PushForce = Fh.Length();
        if (C.m_bGrounded)
        {   // the slope's pull: the legs hold it up (a vertical spring), the ground's tilt still pulls it downhill, m g sin cos, as the reference
            // capsule resting on the ramp: up a ramp it slows, down it speeds up (the soft drive balances it)
            const b3Vec3 N = H.m_Normal;
            Force.x += m * g * N.y * N.x; Force.z += m * g * N.y * N.z;
        }

        if (Force.x != 0 || Force.y != 0 || Force.z != 0) b3Body_ApplyForceToCenter(Body, Force, true);
        const float Press = PressShare(std::sqrt(Force.x * Force.x + Force.y * Force.y + Force.z * Force.z), bGroundDynamic ? 4 * g * b3Body_GetMass(Ground) : 0);
        if (C.m_bGrounded && bGroundDynamic)                         // (two-way: what holds it up and pushes it presses on the ground body)
            b3Body_ApplyForce(Ground, b3Vec3{ -Force.x * Press, -Force.y * Press, -Force.z * Press }, H.m_Point, true);
        C.m_GroundReaction = (C.m_bGrounded && bGroundDynamic) ? xmath::fvec3(-Force.x * Press, -Force.y * Press + JumpReaction, -Force.z * Press) : xmath::fvec3(0, JumpReaction, 0);
        {   // XLION_CHAR_TRACE=1: every step on a moving ground (or a jump): the slip against it, its acceleration, the push, the grip, the reaction
            static const bool s_Trace = [] { const char* e = std::getenv("XLION_CHAR_TRACE"); return e && *e == '1'; }();
            if (s_Trace && ((bHit && b3Body_GetType(Ground) != b3_staticBody) || JumpReaction != 0))
                std::printf("[Char] t %.3f g %d slip %.3f %.3f gv %.3f %.3f ga %.2f %.2f push %.1f %.1f cap %.1f react %.1f %.1f %.1f jump %.1f%c", C.m_Clock, int(C.m_bGrounded),
                    float(V.x) - C.m_GroundVelocity.m_X, float(V.z) - C.m_GroundVelocity.m_Z, C.m_GroundVelocity.m_X, C.m_GroundVelocity.m_Z, C.m_GroundAccel.m_X, C.m_GroundAccel.m_Z,
                    Fh.m_X, Fh.m_Z, Cap, C.m_GroundReaction.m_X, C.m_GroundReaction.m_Y, C.m_GroundReaction.m_Z, JumpReaction, 10), std::fflush(stdout);
        }
        if (Fd.x != 0 || Fd.y != 0 || Fd.z != 0) b3Body_ApplyForceToCenter(Body, Fd, true);     // (air resistance: it pushes on the air, not on the ground)

        // look-ahead: the drive's model run forward 1 s in 50 ms steps with the input held (no slopes, no contacts: a plan, not a simulation)
        {
            const xmath::fvec3 Bv = C.m_bGrounded ? C.m_GroundVelocity : C.m_TakeoffVelocity;
            xmath::fvec3 Vr(V.x - Bv.m_X, 0, V.z - Bv.m_Z), Pp(float(O.x), 0, float(O.z));
            const xmath::fvec3 Wv = C.m_WantedVelocity; const float Wl = Wv.Length(); const bool bIn = Wl > 1e-3f;
            const float h = 0.05f, Ain = (bInput ? C.m_MaxAcceleration : C.m_BrakingDeceleration) * (C.m_bGrounded ? 1.0f : C.m_AirControl);
            xmath::fvec3* Out[4] = { &C.m_Predict02, &C.m_Predict04, &C.m_Predict06, &C.m_Predict10 }; float* Sl[4] = { &C.m_PredictSlope02, &C.m_PredictSlope04, &C.m_PredictSlope06, &C.m_PredictSlope10 };
            const int Mark[4] = { 4, 8, 12, 20 }; int k = 0;
            for (int i = 1; i <= 20; ++i)
            {
                xmath::fvec3 Dv2 = Wv - Vr, A2 = Dv2 * (1.0f / h);
                if (bIn) { const xmath::fvec3 Wd = Wv * (1.0f / Wl); const float Al = Dv2.Dot(Wd); A2 = A2 - Wd * (Al / h) + Wd * (Al * std::min(C.m_DriveGain, 1.0f / h)); }
                if (const float An = A2.Length(); An > Ain) A2 = A2 * (Ain / An);
                if (C.m_bSliding || C.m_StaggerLeft > (i - 1) * h) A2 = xmath::fvec3(0, 0, 0);
                Vr = Vr + A2 * h; Pp = Pp + (Vr + xmath::fvec3(Bv.m_X, 0, Bv.m_Z)) * h;
                if (i == Mark[k])
                {   // the ground there: a ray down from a step over the capsule's bottom
                    details::ground_hit G; G.m_Self = Body; for (int j = 0; j < H.m_nSkip; ++j) G.m_Skip[j] = H.m_Skip[j]; G.m_nSkip = H.m_nSkip;
                    const float Y0 = float(O.y) + Bottom - C.m_RideGap + C.m_MaxStepHeight + 0.05f;
                    b3World_CastRay(b3Body_GetWorld(Body), b3Pos{ Pp.m_X, Y0, Pp.m_Z }, b3Vec3{ 0, -(C.m_MaxStepHeight + 2.0f), 0 }, F, details::CharacterRay, &G);
                    const bool bG = B3_IS_NON_NULL(G.m_Shape);
                    *Out[k] = xmath::fvec3(Pp.m_X, bG ? float(G.m_Point.y) : Y0 - C.m_MaxStepHeight - 2.0f, Pp.m_Z);
                    *Sl[k] = bG ? std::acos(std::clamp(G.m_Normal.y, -1.0f, 1.0f)) * 57.29578f : 90.0f;
                    ++k;
                }
            }
            // the plan's own check: Predict10 kept every 0.1 s; when one comes due, how far it is from it now
            for (int r = 0; r < 10; ++r)
                if (C.m_PredDue[r] > 0 && (C.m_PredDue[r] -= Dt) <= 0.5f * Dt)     // (half a step early: 1.0 - 60 x (1/60) rounds to +2e-5 and the slot was rewritten before it ever came due)
                    C.m_PredictError10 = std::sqrt((C.m_PredX[r] - float(O.x)) * (C.m_PredX[r] - float(O.x)) + (C.m_PredZ[r] - float(O.z)) * (C.m_PredZ[r] - float(O.z)));
            if ((C.m_PredRingClock += Dt) >= 0.1f)
            {
                C.m_PredRingClock = 0; const int r = C.m_PredRingNext; C.m_PredRingNext = (r + 1) % 10;
                C.m_PredX[r] = C.m_Predict10.m_X; C.m_PredZ[r] = C.m_Predict10.m_Z; C.m_PredDue[r] = 1.0f;
            }
            // the turn asked for: from the way it last moved (kept while it stands, so a turn in place shows) to the stick's way
            const float Hv = std::sqrt(Vr.m_X * Vr.m_X + Vr.m_Z * Vr.m_Z), Hn = std::sqrt((V.x - Bv.m_X) * (V.x - Bv.m_X) + (V.z - Bv.m_Z) * (V.z - Bv.m_Z));
            (void)Hv;
            if (Hn > 0.3f) C.m_LastHeading = xmath::fvec3((V.x - Bv.m_X) / Hn, 0, (V.z - Bv.m_Z) / Hn);
            if (bIn)
            {   const xmath::fvec3 Hd = C.m_LastHeading; const float Cr = Hd.m_Z * Wv.m_X - Hd.m_X * Wv.m_Z, Dt2 = Hd.m_X * Wv.m_X + Hd.m_Z * Wv.m_Z; C.m_TurnAngle = std::atan2(Cr, Dt2) * 57.29578f; }
            else C.m_TurnAngle = 0;
        }
    }
}

#endif
