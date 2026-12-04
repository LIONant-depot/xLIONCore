#ifndef XLIONCORE_RAGDOLL_API_H
#define XLIONCORE_RAGDOLL_API_H
#pragma once

// Ragdolls in a game's physics world (ragdoll design v2 section 8, R4): the bodies and joints are Box3D's, and Box3D lives inside this DLL
// (a static library: its worlds are this DLL's globals), so every call that touches them is made here. A ragdoll belongs to the physics
// system of its game: it is captured after every fixed step (two body frames kept: the render blends between them) and freed with the
// world. The caller (LIONRender's Ragdoll system: the animated pose, the component) only holds the handle.
// The world takes max(4, SubSteps of the active ragdolls) sub-steps while any ragdoll is active (16 hold the joints at a fall's impact).
#include "xlioncore_physics_api.h"
#include "dependencies/xAnimation/source/physical/xanimation_body_model.h"
#include "dependencies/xAnimation/source/adapters/xanimation_clip_tracker.h"
#include "dependencies/xAnimation/source/physical/xanimation_divergence.h"     // (divergence_report: RagdollDivergence)
#include <functional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace xlioncore::physics
{
    struct ragdoll;     // opaque

    struct ragdoll_params
    {
        float   m_PassiveStiffness  = 3.0f;     // the scale-free passive spring (k M g l per radian) and joint friction (f M g l): xanimation_box3d.h
        float   m_FrictionFactor    = 0.05f;
        float   m_JointHertz        = 240.0f;   // capped by Box3D at a quarter of the sub-step rate
        float   m_Size              = 1.7f;     // m: the character's height (the sleep threshold, the teleport distance)
        int     m_SubSteps          = 16;
    };

    struct ragdoll_stats
    {
        float   m_MaxAnchor = 0;                // m: the worst joint anchor separation now
        float   m_KE = 0, m_Mass = 0, m_ComY = 0;
        float   m_MaxSpeed = 0;                 // m/s, the fastest body's centre
        int     m_nAwake = 0, m_nBodies = 0;
        int     m_iFastest = -1;                // the body of m_MaxSpeed
    };

    // Bodies at BoneCur with the motion between BonePrev and BoneCur (Dt apart): world rigid bone frames (xanimation::RigidBoneWorlds);
    // RestModel: the rest's rigid model frames. Null: no game physics. pNote: clamps, teleports, overlaps at the switch
    XLIONCORE_API ragdoll* ActivateRagdoll( xecs::game_mgr::instance& GameMgr, const xanimation::body_graph& Graph
                                          , std::span<const xanimation::rigid> RestModel, std::span<const xanimation::rigid> BonePrev, std::span<const xanimation::rigid> BoneCur
                                          , float Dt, std::span<const std::pair<int, int>> Filter, const ragdoll_params& Params, std::string* pNote ) noexcept;
    XLIONCORE_API void DeactivateRagdoll( xecs::game_mgr::instance& GameMgr, ragdoll* pRagdoll ) noexcept;
    // Every bone's world rigid frame, Alpha between the last two captures (the game's m_FixedInterpolate); Animated: the animated pose's world
    // rigid frames (the bones the ragdoll does not own keep theirs relative to their parent)
    // Supported tracking (plan R1, ladder step 2): every joint pulls toward the animated pose (xanimation::SetTrackingTargets: scale-free gain,
    // damping ratio, the feed-forward motor of the animation's own joint velocity); Supported: the root body turns kinematic and follows the
    // animated root (the character is held up, not balanced: balance is R2). BonePrev, BoneCur: the animated world rigid bone frames one fixed
    // step back and now (as ActivateRagdoll's). Call every frame while it tracks; once called, the joints track until the ragdoll is deactivated.
    struct ragdoll_tracking
    {
        float   m_Gain        = 30.0f;  // spring stiffness in units of the joint's gravity load (k = Gain M g l per radian)
        float   m_Damping     = 1.0f;   // damping ratio on the chain's own inertia
        float   m_FeedForward = 0.3f;   // the velocity motor's torque cap, in spring torques per radian (0: spring only)
        bool    m_bSupported  = true;
        std::span<const float> m_JointTone;     // KD4b: a stiffness factor per joint of the graph (empty: all 1)
        bool    m_bNoSelf     = false;  // R211: its bodies do not collide with each other (set at the first tracking call; XLION_RAGDOLL_NO_SELF=1 for every ragdoll)
        float   m_MuscleCap   = 0.0f;
        float   m_SpringCap   = 0.0f;   // R211: > 0, the springs' torque capped at this x their gravity load (Box3D's implicit spring, clamped): contacts win   // R211: > 0, the joints pull as capped muscles (at most this x their gravity load): contacts win (SetTrackingTargets)
        float   m_RootAssist  = 0.0f;   // a capped push of the root body toward the animated root (residual force control, Yuan & Kitani 2020): the cap in
                                        // units of the body's weight (0: off; 0.1: at most 10 % of M g, and its torque at most that force x 0.3 m). Not physical
                                        // (R114: no magic) - a measured dial: RagdollRootAssistUsed says how much it pushed
        float   m_GravityFF   = 0.0f;   // R2 stage 2a: each joint also holds the side away from the feet against gravity (equal and opposite
                                        // torque pairs before every step; the feet: the two lowest bodies; shares by how near the COM is over each), times this
    };
    // Returns how far the joints were from their targets after each physics step since the last call (-1: no step ran): the rms over the joints of each joint's
    // rotation from its target, degrees (pWorldRms: the same over each body's world rotation, which adds up down a limb).
    XLIONCORE_API float RagdollPoseDistance( const ragdoll& Ragdoll, std::span<const xanimation::rigid> BoneWorld, std::vector<std::pair<int, float>>* pPerBody = nullptr, float* pDrift = nullptr ) noexcept;     // (pPerBody: each body's bone and angle, rad)     // R135: rms rad, each body vs the pose's, both relative to the root body
    // PHC (Luo 2023) / MaskedMimic (Tessler 2024) tracking measures of the ragdoll against a pose: the mean distance of every body's origin from the
    // pose's (metres), globally (G-MPJPE: drift counts) and with both roots at the same place (MPJPE: the articulation)
    XLIONCORE_API bool RagdollMpjpe( const ragdoll& Ragdoll, std::span<const xanimation::rigid> BoneWorld, float& Global, float& RootRelative ) noexcept;
    XLIONCORE_API float RagdollRootAssistUsed( ragdoll& Ragdoll ) noexcept;     // the mean root-assist force since the last call, in units of M g (then reset)
    XLIONCORE_API float TrackRagdoll( ragdoll& Ragdoll, std::span<const xanimation::rigid> BonePrev, std::span<const xanimation::rigid> BoneCur, float Dt, const ragdoll_tracking& Params, float* pWorldRms = nullptr ) noexcept;

    // Gait mode (2026-11-21, xanimation::gait): an UNSUPPORTED tracked ragdoll walks by its own steps instead of balancing in place - call
    // before TrackRagdoll every frame with the request: Heading (radians, +z = (sin, 0, cos); NaN: keep its own) and Velocity (world, m/s,
    // horizontal). It begins on the next TrackRagdoll (the standing pose = that frame's animation) and runs every physics step; the request is
    // held to what the body can do (top speed, backward speed, acceleration, turn rate). Steps(): its steps so far (-1: not walking).
    XLIONCORE_API void RagdollWalk( ragdoll& Ragdoll, float Heading, const xmath::fvec3& Velocity ) noexcept;
    XLIONCORE_API int  RagdollWalkSteps( const ragdoll& Ragdoll ) noexcept;
    XLIONCORE_API bool RagdollWalkHeading( const ragdoll& Ragdoll, float& Heading ) noexcept;     // the heading it walks on (radians); false: not walking

    // Pose-goal mode (Locomotion Editor slice 1b): a learned POSE STUDENT (xanimation::pose_student, the bundle folder BundleDir) steers the
    // ragdoll toward Intention every physics step - the same code and targets as the bench it was proven on. The bundle's contract is checked
    // first and a mismatch REFUSED with the reason (pWhy, and the log): the body must be the one it was trained on (bind sizes), the bundle must
    // carry its drive gains, the fixed step must be 1/60. On: the driven joints get the bundle's gains, passive springs and friction go off
    // (the bench's joint settings; limits stay), 16 sub-steps, the root is dynamic; TrackRagdoll then leaves the drives alone. A new call with
    // the same bundle starts a new intention from the body's actual state. FloorY: the ground under her. bDirectPD: the reference follower
    // (the goal where specified, the stance where delegated) instead of the student. Off: RagdollPoseGoalOff (tracking takes the drives back).
    // The bundle: pKey names it (a new key loads it again); pRead gives its files by name (a compiled Locomotion Controller resource), null: the
    // files of the folder pKey.
    using pose_reader = std::function<bool(const char* pName, std::string& Bytes)>;
    XLIONCORE_API bool  RagdollPoseGoal( ragdoll& Ragdoll, const char* pKey, const pose_reader* pRead, const xanimation::pose_intention& Intention, float FloorY, bool bDirectPD, std::string* pWhy ) noexcept;
    // FloorY NaN: the floor under her soles, found once (the lowest colliding sphere now, as the twin's). RagdollPoseFollow (slice 1's C++ pose
    // producer): every Every seconds a new intention = the animated pose (BoneCur: world rigid bone frames) on every driven joint, due in Every s;
    // call it every frame before TrackRagdoll.
    XLIONCORE_API bool  RagdollPoseFollow( ragdoll& Ragdoll, const char* pKey, const pose_reader* pRead, std::span<const xanimation::rigid> BoneCur, float Every, std::string* pWhy ) noexcept;
    // Clip-track mode: a learned CLIP TRACKER (xanimation::clip_tracker, a Locomotion Controller of that kind) follows the Animation - before
    // every physics step it sees the body and the Animation ahead of it (Ref: seconds after this call -> world bone frames, every bone) and
    // drives the joints (the bundle's gains, the same settings as pose-goal mode; the floor under her soles when it starts). Call it every
    // frame before TrackRagdoll with a reference sampled from the Animation's clock now; another key (or RagdollPoseGoal) switches.
    // Off: RagdollPoseGoalOff.
    using clip_reference = std::function<bool(float SecondsAhead, std::vector<xanimation::rigid>& BoneWorld)>;
    XLIONCORE_API float RagdollClipTrackStepped( const ragdoll& Ragdoll ) noexcept;     // seconds of physics the tracker stepped since the last RagdollClipTrack (its clock: R135)
    XLIONCORE_API bool  RagdollClipTrack( ragdoll& Ragdoll, const char* pKey, const pose_reader* pRead, clip_reference Ref, float FloorY, std::string* pWhy ) noexcept;     // FloorY: the ground (NaN: under her soles now)
    XLIONCORE_API void  RagdollPoseGoalOff( ragdoll& Ragdoll ) noexcept;
    XLIONCORE_API float RagdollPoseGoalError( const ragdoll& Ragdoll ) noexcept;      // the specified joints' RMS error now (rad); -1: not in pose-goal mode

    // R3b' (contract 2.2): an interaction event on a ragdoll - Impulse (N s) at the world Point, on the body nearest it, applied right
    // before the next physics step and only once per EventId in this game world (the ledger: the same event sent again is dropped and logged)
    XLIONCORE_API void HitRagdoll( xecs::game_mgr::instance& GameMgr, ragdoll& Ragdoll, std::uint64_t EventId, const xmath::fvec3& Point, const xmath::fvec3& Impulse ) noexcept;

    // The ragdoll's bodies never touch Entity's body (contract 2.6: no double collision coverage - a player's capsule and the Lilly's ragdoll
    // inside it are the same character). Box3D filter joints, gone with the ragdoll. Entity without a body: nothing.
    XLIONCORE_API void RagdollIgnoreEntity( xecs::game_mgr::instance& GameMgr, ragdoll& Ragdoll, std::uint64_t Entity ) noexcept;

    // Hit shapes (ragdoll design v2; R68, Tomas 2026-11-19: boxes shot at an animated character went through it): the ragdoll's bodies made
    // kinematic and moved to the animated pose every frame (MoveRagdollHitShapes), each body naming Entity, its shapes reporting hits - a box
    // bounces off an animated character and TakeImpacts names it. A ragdoll made into hit shapes is only that (no tracking, no balance).
    // The ragdoll's balance gave the fall up (xanimation::balancer::GaveUp: her centre dropped too far) - the caller's fall reflexes take over
    XLIONCORE_API bool RagdollBalanceGaveUp( const ragdoll& Ragdoll ) noexcept;
    XLIONCORE_API void MakeRagdollHitShapes( ragdoll& Ragdoll, std::uint64_t Entity ) noexcept;
    XLIONCORE_API void MoveRagdollHitShapes( ragdoll& Ragdoll, std::span<const xanimation::rigid> BoneCur, float Dt ) noexcept;

    XLIONCORE_API void PoseRagdoll( const ragdoll& Ragdoll, const xanimation::skeleton_view& Skel, float Alpha, std::span<const xanimation::rigid> Animated, std::span<xanimation::rigid> Out ) noexcept;
    XLIONCORE_API void RagdollStats( const ragdoll& Ragdoll, ragdoll_stats& Out ) noexcept;
    XLIONCORE_API xanimation::rigid RagdollRootBody( const ragdoll& Ragdoll, float Alpha ) noexcept;      // the root body's (the hips') world frame

    // A world of its own, outside any game (the Ragdoll editor's Drop, R5): gravity, a floor (its top at FloorY) and the ragdolls activated
    // in it. The SAME activation, sub-steps and capture as the game's world: one path for the editor and Play. Destroy frees its ragdolls.
    struct ragdoll_world;     // opaque
    XLIONCORE_API ragdoll_world* CreateRagdollWorld( float FloorY, float Gravity = 9.81f ) noexcept;
    XLIONCORE_API void           DestroyRagdollWorld( ragdoll_world* pWorld ) noexcept;
    XLIONCORE_API ragdoll*       ActivateRagdoll( ragdoll_world& World, const xanimation::body_graph& Graph
                                                , std::span<const xanimation::rigid> RestModel, std::span<const xanimation::rigid> BonePrev, std::span<const xanimation::rigid> BoneCur
                                                , float Dt, std::span<const std::pair<int, int>> Filter, const ragdoll_params& Params, std::string* pNote ) noexcept;
    XLIONCORE_API void           StepRagdollWorld( ragdoll_world& World, float Dt ) noexcept;     // one fixed step (the ragdolls' sub-steps), then every ragdoll captured

    // The Ragdoll editor's hand (test the ragdoll by pulling it): a body's world frame now (false: no such body); a pull of the point Local (in
    // the body's frame) toward Target, a mouse joint as Box2D v3 makes one (a motor joint's spring to a static anchor, Hertz, force capped at
    // four times the ragdoll's weight); call it before each step while the hand holds, and ReleaseRagdollPull when it lets go.
    XLIONCORE_API bool           RagdollBodyFrame( const ragdoll& Ragdoll, int iBody, xanimation::rigid& Out ) noexcept;
    // the largest point-constraint stretch over the ragdoll's joints (b3Joint_GetLinearSeparation, m) and which joint (-1: none) - the joint projection gate, 2026-12-04
    XLIONCORE_API float          RagdollMaxJointStretch( const ragdoll& Ragdoll, int& OutJoint ) noexcept;
    XLIONCORE_API void           PullRagdollBody( ragdoll& Ragdoll, int iBody, const xmath::fvec3& Local, const xmath::fvec3& Target, float Hertz = 12.0f ) noexcept;
    XLIONCORE_API void           ReleaseRagdollPull( ragdoll& Ragdoll ) noexcept;

    // R211 (the IK drives the ragdoll): bodies pulled toward world frames, each a motor joint to a static anchor as PullRagdollBody, with its
    // force and torque CAPPED - a capped pull loses to a contact (the floor, a wall), so physics keeps the last word. Call before each step;
    // slots beyond Effectors.size() are let go. MaxForce in N, MaxTorque in N m (0: position only).
    struct ragdoll_effector { int m_Body = -1; xanimation::rigid m_Target; float m_Hertz = 8.0f, m_Damping = 1.0f, m_MaxForce = 0, m_MaxTorque = 0; xmath::fvec3 m_Velocity{ 0, 0, 0 }; float m_MaxVelocityForce = 0; xmath::fvec3 m_AngularVelocity{ 0, 0, 0 }; float m_MaxVelocityTorque = 0; };     // (m_MaxVelocityForce > 0: PuppetMaster's pin - a velocity drive to m_Velocity, capped, solved in the step; no spring, nothing rings)
    XLIONCORE_API void           SetRagdollEffectors( ragdoll& Ragdoll, std::span<const ragdoll_effector> Effectors ) noexcept;
    // 2026-12-03 (R218/R219): the animated bone worlds one step before the first coming physics step, then one for each coming step (call after
    // TrackRagdoll, which clears them): [0] is the feed-forward's previous pose, step i pulls toward [i + 1]
    XLIONCORE_API void           SetRagdollToeGround( ragdoll& Ragdoll, std::span<const std::pair<int, float>> ToeGround ) noexcept;     // (per toe bone: the ground height under it; PoseRagdoll lifts the drawn toe out of it)
    XLIONCORE_API std::uint64_t  RagdollNextTick( const ragdoll& Ragdoll ) noexcept;     // (item 170: the tick the next physics step consumes - the stream's clock)
    XLIONCORE_API void           SetRagdollStepTargets( ragdoll& Ragdoll, std::span<const std::vector<xanimation::rigid>> BoneWorlds ) noexcept;
    XLIONCORE_API float          RagdollMass( const ragdoll& Ragdoll ) noexcept;
    // R211 meters: a body's touching shapes' world box (exact for spheres, capsules and boxes along the world axes: a wall or floor face's
    // depth is Max - face), false when it has none; each joint's drive load (|torque| / its muscle cap; -1: the joint is an uncapped spring)
    XLIONCORE_API bool           RagdollBodyColliderBox( const ragdoll& Ragdoll, int iBody, xmath::fvec3& Min, xmath::fvec3& Max ) noexcept;
    XLIONCORE_API bool           RagdollTakeHitImpulse( ragdoll& Ragdoll, xmath::fvec3& Out ) noexcept;     // (the thrown props' impulse on its bodies since the last call (N s, world), then cleared; false: none - record item 137)
    XLIONCORE_API int            RagdollBodyContacts( const ragdoll& Ragdoll, int iBody, float& NormalImpulse, float& MinSeparation ) noexcept;     // (the body's contact points now, their normal impulse sum (N s), the deepest separation (m, < 0 penetrating))
    XLIONCORE_API void           RagdollDriveLoad( const ragdoll& Ragdoll, std::vector<float>& Load ) noexcept;
    // Item 2 (XLION_RAGDOLL_DIVERGENCE=1): the divergence signal of the last physics tick (per leg + whole body; false when it is off), and the
    // planner's expectation that a leg carries weight over ticks [From, To] (the stream's tick numbers) - a foot touching outside it is unexpected
    XLIONCORE_API bool           RagdollDivergence( const ragdoll& Ragdoll, xanimation::divergence_report& Out ) noexcept;
    XLIONCORE_API void           RagdollExpectSupport( ragdoll& Ragdoll, int Leg, bool bExpected, std::uint64_t FromTick, std::uint64_t ToTick ) noexcept;
}

#endif
