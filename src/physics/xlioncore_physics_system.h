#ifndef XLIONCORE_PHYSICS_SYSTEM_H
#define XLIONCORE_PHYSICS_SYSTEM_H
#pragma once
#include <array>

// Physics lifecycle:
//   Creation: body_builder (a builder system, doc/xecs_builder_components.md) hands the entity's builder
//   components (PhysicsBodyProperties and the collider components) to Box3D once, while the entity is being
//   created. Box3D owns that data from then on; the entity keeps only physics_body's handle.
//   Body type: has physics_dynamics => Dynamic; else static_tag => Static; else Kinematic.
//   Per frame (system::OnUpdate): statics are skipped entirely (none_of<static_tag>). Force/torque are
//   applied, kinematic Dirty poses pushed, the world stepped, poses/velocities read back. A dynamic body
//   ignores Dirty pushes - it's physics-authoritative; callers move it through TeleportBody instead.
//   A type change (static demotion while Playing, dynamics added/removed) is applied in place with
//   SetBodyType - the builder components needed to recreate a body no longer exist.
//   Destruction: destroy_notify queues the BodyId; it's destroyed before the next Step or after the
//   structural-changes flush, never mid-Foreach.
#include "xlioncore_physics.h"
#include "xlioncore_physics_backend.h"
#include "../transform/xlioncore_transform.h"
#include "../tags/xlioncore_tags.h"
#include "../game/xlioncore_game.h"
#include "../transform/xlioncore_locomotion.h"
#include "../resources/xlioncore_resources_api.h"
#include "plugins/xgeom_static.plugin/source/xgeom_static.h"
#include "dependencies/xAnimation/source/adapters/xanimation_ragdoll_runtime.h"
#include "dependencies/xAnimation/source/adapters/xanimation_divergence_box3d.h"
#include "dependencies/xAnimation/source/adapters/xanimation_balancer.h"
#include "dependencies/xAnimation/source/adapters/xanimation_gait.h"
#include "dependencies/xAnimation/source/adapters/xanimation_clip_tracker.h"
#include <functional>
#include <memory>
#include <algorithm>
#include <memory>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <unordered_set>

namespace xlioncore::physics
{
    // Resolves a component's live pointer for an arbitrary entity, DATA or SHARE, outside of any
    // Foreach - for a caller that needs raw pool access (a system passes its getGameMgr())
    // for a handle NOT currently being iterated (OnSceneReady walks Scene.m_LocalToRuntime directly,
    // not a Search() result; destroy_notify::OnNotify gets a handle from an archetype event, not a
    // query), so there is no Foreach to hand it the component. Mirrors xscene::ResolveComponentPointer's exact
    // DATA/SHARE resolution (xscene_shared_component_template.h) - not reused directly since xLIONCore
    // (an engine DLL) shouldn't depend on xscene.plugin (an editor plugin).
    template< typename T >
    inline T* GetComponentPtr(xecs::game_mgr::instance& GameMgr, xecs::component::entity Entity) noexcept
    {
        auto& Details = GameMgr.m_ComponentMgr.getEntityDetails(Entity);
        if (!Details.m_pPool) return nullptr;
        auto& Info = xecs::component::type::info_v<T>;
        if (const auto iType = Details.m_pPool->findIndexComponentFromInfo(Info); iType >= 0)
            return reinterpret_cast<T*>(&Details.m_pPool->m_pComponent[iType][Details.m_PoolIndex.m_Value * Info.m_Size]);

        if (Info.m_TypeID != xecs::component::type::id::SHARE) return nullptr;
        auto* pFamily = Details.m_pPool->m_pMyFamily;
        if (!pFamily) return nullptr;
        for (int i = 0, end = static_cast<int>(pFamily->m_ShareInfos.size()); i < end; ++i)
        {
            if (pFamily->m_ShareInfos[i]->m_Guid.m_Value != Info.m_Guid.m_Value) continue;
            auto& ShareDetails = GameMgr.m_ComponentMgr.getEntityDetails(pFamily->m_ShareDetails[i].m_Entity);
            if (!ShareDetails.m_pPool) return nullptr;
            const auto iShare = ShareDetails.m_pPool->findIndexComponentFromInfo(Info);
            if (iShare < 0) return nullptr;
            return reinterpret_cast<T*>(&ShareDetails.m_pPool->m_pComponent[iShare][ShareDetails.m_PoolIndex.m_Value * Info.m_Size]);
        }
        return nullptr;
    }

    // A ragdoll of this world (xlioncore_ragdoll_api.h): its own copy of the body graph (the runtime points at it), captured after every step
    struct ragdoll
    {
        xanimation::body_graph      m_Graph;
        xanimation::ragdoll_divergence m_Div; std::uint64_t m_DivTick = 0;     // (item 2: the divergence signal, XLION_RAGDOLL_DIVERGENCE=1; RagdollDivergence / RagdollExpectSupport)
        xanimation::ragdoll_runtime m_Runtime;
        int                         m_SubSteps = 4;
        b3BodyId                    m_PullAnchor = b3_nullBodyId;   // the editor's hand (PullRagdollBody): a static anchor and a motor joint to the grabbed body
        b3JointId                   m_PullJoint  = b3_nullJointId;
        int                         m_PullBody   = -1;
        struct effector_joint { b3BodyId m_Anchor = b3_nullBodyId; b3JointId m_Joint = b3_nullJointId; int m_Body = -1; };
        std::vector<effector_joint> m_Effectors;                    // R211: SetRagdollEffectors' pulls (a foot to where the IK put it), one per slot
        std::vector<double>         m_TrackErr;                     // per-joint squared error sum (rad^2) and the steps measured (the trace)
        int                         m_nTrack     = 0;
        std::vector<xanimation::rigid> m_TrackTarget;               // the body frames TrackRagdoll last aimed at (the steps that follow pull toward them)
        double                      m_StepSumJ = 0, m_StepSumW = 0; // since the last TrackRagdoll: squared errors of the steps (rad^2), averaged over joints / bodies
        int                         m_StepN    = 0;
        int                         m_TraceAt  = 0;
        struct pending_hit { std::uint64_t m_EventId; int m_Body; xmath::fvec3 m_Point, m_Impulse; };
        std::vector<pending_hit>    m_Hits;                         // HitRagdoll's queue: applied right before the next step (R3b')

        // XLION_RAGDOLL_DUMP: every step written next to the activation's file (<prefix><n>_steps.txt, xanimation_ragdoll_dump.h): the replay of
        // the transaction (tests/test_ragdoll_track_replay.cpp)
        std::FILE*                  m_pStepLog = nullptr;
        xanimation::ragdoll_step    m_StepRec;                      // the step being recorded (targets and hits gathered before it, frames after)
        std::vector<xanimation::rigid> m_TrackPrev;
        std::vector<std::vector<xanimation::rigid>> m_StepCur; std::vector<xanimation::rigid> m_StepPrev;     // (m_StepPrev: the pose one step before the next - the drives' feed-forward velocity)      // (2026-12-03, R218/R219: the animation's body frames for each COMING physics step, sampled at its own time; ApplySupport takes one per step)
        float m_TrackMuscleCap = 0, m_TrackSpringCap = 0;
        std::vector<float> m_Recover;
        std::vector<xmath::fvec3> m_CapPrev; bool m_bCapInit = false; std::uint64_t m_nCapped = 0;     // (TARGET CAP, item 144)
        std::vector<float> m_FootLow, m_FootLowZ; std::vector<char> m_FootSlip; float m_FootFriction = 1.5f; std::uint64_t m_FootMask = ~std::uint64_t(0);     // (SWING SLIP, item 143: each foot target's recent lowest, slipping now, the friction it had)
        std::vector<xanimation::rigid> m_StepUsedBefore; float m_StepDt = 0;     // (item 164: the step target used before the last one, the step's Dt - the follower's velocity)
        // TARGET STREAM (record item 167; Tomas's outside review 14:36Z 'ONE authoritative target stream per ragdoll'): XLION_RAGDOLL_TARGET_STREAM=1.
        // The render side's step list is tagged with the tick of its first coming step (m_StreamFirst); each physics step consumes exactly its tick's
        // sample; the drives' history is a ring of what physics consumed (tick, pose); an epoch starts on a reset (activation, a teleport) and clears it.
        std::vector<std::vector<xanimation::rigid>> m_Stream; std::uint64_t m_StreamFirst = 0, m_Tick = 0; std::uint32_t m_Epoch = 0;
        std::array<std::vector<xanimation::rigid>, 4> m_Ring; std::array<std::uint64_t, 4> m_RingTick{}; int m_RingN = 0;     // (newest at (m_RingN - 1) & 3)
        std::vector<xmath::fvec3> m_InP; std::vector<xmath::fquat> m_InQ;     // (STREAM_INERT, item 170: the offset old - new carried from a changed list, faded per tick)
        std::uint64_t m_StreamMiss = 0, m_StreamHeld = 0, m_StreamTicks = 0;     // (ticks with no sample of their own / holding the last; reported)
        xmath::fvec3 m_HitOut{0, 0, 0};     // (record item 137: the thrown props' impulse on her bodies since it was last taken - RagdollTakeHitImpulse)
        float m_PinMlp = 1, m_TraceT = 0;     // (2026-12-03 night; PuppetMaster BehaviourPuppet: a hit drops the pin - the body yields to the world - and it regains at XLION_RAGDOLL_PIN_REGAIN /s)
        std::vector<std::pair<int, float>> m_ToeGround;     // (2026-12-03: per toe bone, the ground under it - PoseRagdoll bends a drawn toe out of the ground)     // (per joint: its eased drive boost - recovery, Tomas 2026-12-02 "since puppet master has more experience than us")                 // TrackRagdoll's last call: the target one step back and its settings
        float                       m_TrackGain = 0, m_TrackDamping = 1, m_TrackFF = 0, m_TrackDt = 0;
        std::vector<float>          m_TrackTone;                    // KD4b: TrackRagdoll's last per-joint tone (recorded with each step)
        bool                        m_bTrackSupported = false;
        float                       m_RootAssist = 0;               // ragdoll_tracking::m_RootAssist (the cap, x M g)
        double                      m_AssistSum = 0; int m_AssistN = 0;     // the force it used (x M g), for RagdollRootAssistUsed
        float                       m_TrackGravityFF = 0;           // R2 (ragdoll_tracking::m_GravityFF): its balance (xanimation::balancer), begun on the first call
        xanimation::balancer        m_Balancer;
        bool                        m_bBalBegun = false;
        int                         m_BalSteps = 0;
        std::vector<xanimation::rigid> m_BalPrev;
        std::vector<xanimation::rigid> m_BalAnim;                   // (E66: the animation's targets the balancer works from each physics step)                   // (its last targets as the balancer changed them: the feed-forward motor's previous)
        int                         m_nSteps = 0;

        // Yielding pelvis (2026-12-03, research physx_vs_xbox3d revision item 2; xbox3d JointDriveTest TestBlockedStance): XLION_RAGDOLL_YIELD_PELVIS=<c>
        // keeps a Supported root DYNAMIC on a vertical slide: a kinematic anchor follows the animated root (as the root did), a prismatic joint
        // along world up holds the root to it in turning and sideways exactly, and its motor servos the height back (speed = -height / _TAU,
        // 0.1 s) with its force capped at c M g, within [-_DOWN, +_UP] m (0.01, 0.15). When the legs are blocked (hips too low over a planted
        // foot) the floor lifts the pelvis instead of the joints stretching and the foot sinking (fixture: kinematic 2.9 cm stretch, 1.9 cm in;
        // slide 0.06, 0.04). (v3: the motor-joint versions 2dcc503..5d62057 let the hip springs (~35-40k N m/rad) turn and shove the root -
        // pops x3-6 on obstacles; an uncapped slide spring does not yield at all.) Unset or 0: the kinematic root, as before.
        effector_joint              m_PelvisYield;
        std::vector<effector_joint> m_PinDrive;                     // XLION_RAGDOLL_PIN_DRIVE (Unreal's physical animation, world space): one capped motor joint per body
        static float EnvFloat( const char* pName, float Default ) noexcept
        {
            char* p = nullptr; std::size_t n = 0; float v = Default;
            if (_dupenv_s(&p, &n, pName) == 0 && p && *p) v = float(std::atof(p));
            std::free(p); return v;
        }
        static float YieldPelvis() noexcept { static const float s = std::max(EnvFloat("XLION_RAGDOLL_YIELD_PELVIS", 1.5f), 0.0f); return s; }     // (default 1.5 with the 5 deg slope gate, record item 115, ws2 2026-12-04; 0 = the kinematic root)
        void FreePelvisYield() noexcept
        {
            if (b3Joint_IsValid(m_PelvisYield.m_Joint)) b3DestroyJoint(m_PelvisYield.m_Joint, true);
            if (b3Body_IsValid(m_PelvisYield.m_Anchor)) b3DestroyBody(m_PelvisYield.m_Anchor);
            m_PelvisYield = {};
        }
        // Hold the root at T: kinematic (today), or with the switch on a vertical slide under a kinematic anchor (called every physics step)
        void HoldRoot( const xanimation::rigid& T, float Dt ) noexcept
        {
            if (m_Runtime.m_Box.m_Bodies.empty()) return;
            const auto Root = m_Runtime.m_Box.m_Bodies[0];
            const float Yield = YieldPelvis();
            if (Yield <= 0)
            {
                if (b3Body_GetType(Root) != b3_kinematicBody) b3Body_SetType(Root, b3_kinematicBody);
                b3Body_SetTargetTransform(Root, b3MakeWorldTransform(xanimation::ToB3(T)), Dt, true);
                return;
            }
            // the slide's frames: world up as their x axis (Box3D's prismatic axis is frame A's x), from the anchor and from the root, at T's rotation
            const xmath::fquat Up(0, 0, 0.70710678f, 0.70710678f);     // (x -> +y: 90 deg about z)
            const auto Q = T.m_Q.ConjugateCopy() * Up;
            const b3Transform Frame{ { 0, 0, 0 }, xanimation::ToB3(Q) };
            static const float s_Tau = std::max(EnvFloat("XLION_RAGDOLL_YIELD_PELVIS_TAU", 0.1f), 1e-3f);
            if (!b3Joint_IsValid(m_PelvisYield.m_Joint))
            {
                FreePelvisYield();
                if (b3Body_GetType(Root) != b3_dynamicBody) b3Body_SetType(Root, b3_dynamicBody);
                b3BodyDef AD = b3DefaultBodyDef(); AD.type = b3_kinematicBody; AD.position = b3Body_GetPosition(Root); AD.rotation = b3Body_GetRotation(Root);
                m_PelvisYield.m_Anchor = b3CreateBody(b3Body_GetWorld(Root), &AD);
                float M = 0; for (const auto& B : m_Graph.m_Bodies) M += B.m_Mass;
                const float Cap = Yield * M * 9.81f;
                const float Up = EnvFloat("XLION_RAGDOLL_YIELD_PELVIS_UP", 0.15f), Down = EnvFloat("XLION_RAGDOLL_YIELD_PELVIS_DOWN", 0.01f);
                b3PrismaticJointDef JD = b3DefaultPrismaticJointDef();
                JD.base.bodyIdA = m_PelvisYield.m_Anchor; JD.base.bodyIdB = Root; JD.base.localFrameA = Frame; JD.base.localFrameB = Frame;
                JD.enableMotor = true; JD.maxMotorForce = Cap; JD.motorSpeed = 0;
                JD.enableLimit = true; JD.lowerTranslation = -Down; JD.upperTranslation = Up;
                m_PelvisYield.m_Joint = b3CreatePrismaticJoint(b3Body_GetWorld(Root), &JD); m_PelvisYield.m_Body = 0;
                std::printf("[Ragdoll] yielding pelvis (vertical slide): height servo tau %.3f s, force cap %.0f N (%.2f x M g), range -%.3f..+%.3f m\n", s_Tau, Cap, Yield, Down, Up); std::fflush(stdout);
            }
            b3Joint_SetLocalFrameA(m_PelvisYield.m_Joint, Frame);
            b3Joint_SetLocalFrameB(m_PelvisYield.m_Joint, Frame);
            // (slope gate, Manager 2026-12-04 04:13Z, record item 115: XLION_RAGDOLL_YIELD_SLOPE_DEG = d gives way only where the ground under the root
            //  slopes more than d degrees - on level ground the slide's motor is ~50 M g, the kinematic hold; the held hips pressed the run's stance leg into
            //  ramps (item 112) while the give cost flat ground (item 113). Prototype: a ray under the root (ragdoll and carrier shapes skipped); the
            //  controller's GroundNormal is the clean source once this pays)
            static const float s_SlopeCos = [] { const float d = EnvFloat("XLION_RAGDOLL_YIELD_SLOPE_DEG", 5.0f); return d > 0 ? std::cos(d * 3.14159265f / 180.0f) : 0.0f; }();
            if (s_SlopeCos > 0)
            {
                b3QueryFilter F{ ~std::uint64_t(0), ~((std::uint64_t(1) << 58) | (std::uint64_t(1) << 59) | (std::uint64_t(1) << 61) | (std::uint64_t(1) << 62)) };
                const b3Vec3 O = xanimation::ToB3(T.m_P);
                const b3RayResult H = b3World_CastRayClosest(b3Body_GetWorld(Root), O, { 0, -2.0f, 0 }, F);
                const bool bLevel = !b3Shape_IsValid(H.shapeId) || H.normal.y >= s_SlopeCos;
                float M = 0; for (const auto& B : m_Graph.m_Bodies) M += B.m_Mass;
                b3PrismaticJoint_SetMaxMotorForce(m_PelvisYield.m_Joint, Yield * M * 9.81f);     // (v2: level ground = the root kinematic again, exactly the old hold - a 50 M g motor read +1.3 cm flat hip, 4 runs)
            if (bLevel) { if (b3Body_GetType(Root) != b3_kinematicBody) b3Body_SetType(Root, b3_kinematicBody); b3Body_SetTargetTransform(Root, b3MakeWorldTransform(xanimation::ToB3(T)), Dt, true); }
            else if (b3Body_GetType(Root) != b3_dynamicBody) b3Body_SetType(Root, b3_dynamicBody);
            }
            b3PrismaticJoint_SetMotorSpeed(m_PelvisYield.m_Joint, -b3PrismaticJoint_GetTranslation(m_PelvisYield.m_Joint) / s_Tau);
            b3Body_SetTargetTransform(m_PelvisYield.m_Anchor, b3MakeWorldTransform(xanimation::ToB3(T)), Dt, true);
            b3Body_SetAwake(Root, true);
        }

        // Gait mode (RagdollWalk, 2026-11-21): an unsupported tracked ragdoll WALKS (xanimation::gait) instead of the push-recovery balancer -
        // its own steps toward the request (a heading and a world velocity), every physics step (Before in ApplySupport, After between the step and
        // the capture). NaN heading: keep the one it walks on.
        bool                        m_bWalk = false;
        xanimation::gait            m_Gait;
        float                       m_WalkHeading = 0;
        xmath::fvec3                m_WalkVel{ 0, 0, 0 };
        int                         m_WalkSteps = 0;
        // Pose-goal mode (RagdollPoseGoal, Locomotion Editor slice 1b): a learned pose student (xanimation::pose_student) owns the drives -
        // its accepted targets before every physics step (ApplySupport); TrackRagdoll leaves the drives alone while it is on
        std::unique_ptr<xanimation::pose_student> m_pPose;
        std::string                 m_PoseDir;
        bool                        m_bPosePD = false;              // the direct pose PD reference follower instead of the student
        bool                        m_PoseFloorSet = false;         // the floor was found (RagdollPoseGoal with FloorY NaN finds it once)
        std::vector<xmath::fquat>   m_PoseTargets;                  // the last accepted targets (one per driven joint)

        // pose-goal mode, right before a physics step (the game world's ApplySupport and the editor's StepRagdollWorld: one path); its clock
        // and velocities assume the 60 Hz fixed step the bundle was trained on - another step turns it off, said in the log
        void StepPoseGoal(float Dt) noexcept
        {
            if (!m_pPose || Dt <= 0) return;
            if (std::fabs(Dt * 60.0f - 1.0f) > 1e-3f) { std::printf("[PoseGoal] off: fixed step %.4f s, the bundle needs 1/60\n", Dt); std::fflush(stdout); m_pPose.reset(); m_PoseDir.clear(); return; }
            m_pPose->Step(m_Runtime.m_Cur, Dt, m_PoseTargets, m_bPosePD);
            const auto& Act = m_pPose->DrivenJoints();
            for (std::size_t i = 0; i < Act.size(); ++i)
            { const auto& T = m_PoseTargets[i]; b3SphericalJoint_SetDriveTarget(m_Runtime.m_Box.m_Joints[Act[i]], b3Quat{ { T.m_X, T.m_Y, T.m_Z }, T.m_W }, b3Vec3{ 0, 0, 0 }); }
        }

        // Clip-track mode (RagdollClipTrack): a learned clip tracker (xanimation::clip_tracker) owns the drives - before every physics step it
        // sees the body and the Animation sampled ahead (m_TrackRef: seconds after the last RagdollClipTrack call -> world bone frames)
        std::unique_ptr<xanimation::clip_tracker> m_pClip;
        std::function<bool(float, std::vector<xanimation::rigid>&)> m_ClipRef;
        float                       m_ClipAhead = 0;                // seconds of physics stepped since the last RagdollClipTrack call
        float                       m_ClipFloorY = 0;               // (the ground the tracker was given)
        int                         m_nClipTrace = 0;               // (XLION_CLIP_TRACE: steps traced since the tracker started)
        std::vector<xmath::fvec3>   m_ClipW;
        std::vector<xanimation::rigid> m_ClipBones;
        void StepClipTrack(float Dt) noexcept
        {
            if (!m_pClip || Dt <= 0 || !m_ClipRef) return;
            if (std::fabs(Dt * 60.0f - 1.0f) > 1e-3f) { std::printf("[ClipTrack] off: fixed step %.4f s, the bundle needs 1/60\n", Dt); std::fflush(stdout); m_pClip.reset(); m_PoseDir.clear(); return; }
            m_pClip->Step(m_Runtime.m_Cur, Dt, [&](int k, std::vector<xanimation::rigid>& F)
            {
                m_ClipRef(m_ClipAhead + float(k) * Dt, m_ClipBones);
                for (std::size_t b = 0; b < F.size(); ++b) { const auto& B = m_Graph.m_Bodies[b]; if (std::size_t(B.m_Bone) < m_ClipBones.size()) F[b] = xanimation::BodyFromBone(m_ClipBones[std::size_t(B.m_Bone)], B); }
            }, m_PoseTargets, m_ClipW);
            const auto& Act = m_pClip->DrivenJoints();
            for (std::size_t i = 0; i < Act.size(); ++i)
            { const auto& T = m_PoseTargets[i]; const auto& W = m_ClipW[i]; b3SphericalJoint_SetDriveTarget(m_Runtime.m_Box.m_Joints[Act[i]], b3Quat{ { T.m_X, T.m_Y, T.m_Z }, T.m_W }, b3Vec3{ W.m_X, W.m_Y, W.m_Z }); }
            static const bool bTrace = xanimation::Env("XLION_CLIP_TRACE") != nullptr; int& nTr = m_nClipTrace;     // (per tracker start: a re-activation after a get-up is traced too)
            static const int Stride = bTrace ? std::max(1, std::atoi(xanimation::Env("XLION_CLIP_TRACE"))) : 4;
            static const int nTicks = [] { const char* e = xanimation::Env("XLION_CLIP_TRACE_N"); return e && *e ? std::atoi(e) : 0; }();     // (Fable P3: the first N ticks of every activation, e.g. 120 with XLION_CLIP_TRACE=1)
            if (bTrace && nTr < (nTicks > 0 ? nTicks : 10 * Stride) && (nTr++ % Stride) == 0)     // (diagnosis: the root now, the reference 1 and 30 steps ahead; the hips' speed, the reference's, the fastest body, the lowest body over the floor)
            {   std::vector<xanimation::rigid> R0, R1, R30; m_ClipRef(m_ClipAhead, R0); m_ClipRef(m_ClipAhead + Dt, R1); m_ClipRef(m_ClipAhead + 30 * Dt, R30); const auto& B0 = m_Graph.m_Bodies[0];
                const auto a = m_Runtime.m_Cur[0].m_P, b = xanimation::BodyFromBone(R1[std::size_t(B0.m_Bone)], B0).m_P, c = xanimation::BodyFromBone(R30[std::size_t(B0.m_Bone)], B0).m_P, b0 = xanimation::BodyFromBone(R0[std::size_t(B0.m_Bone)], B0).m_P;
                float Vmax = 0, Low = 1e9f; for (std::size_t i = 0; i < m_Runtime.m_Box.m_Bodies.size(); ++i) { const auto v = b3Body_GetLinearVelocity(m_Runtime.m_Box.m_Bodies[i]); Vmax = std::max(Vmax, std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z)); Low = std::min(Low, m_Runtime.m_Cur[i].m_P.m_Y); }
                const auto vh = b3Body_GetLinearVelocity(m_Runtime.m_Box.m_Bodies[0]);
                std::printf("[ClipTrace] step %d ahead %.3f root %.3f %.3f %.3f ref1 %.3f %.3f %.3f ref30 %.3f %.3f %.3f; hips %.2f m/s (horizontal), reference %.2f m/s, fastest body %.2f m/s, lowest body %.3f m over the floor\n", nTr, m_ClipAhead, a.m_X, a.m_Y, a.m_Z, b.m_X, b.m_Y, b.m_Z, c.m_X, c.m_Y, c.m_Z
                    , std::hypot(vh.x, vh.z), std::hypot(b.m_X - b0.m_X, b.m_Z - b0.m_Z) / Dt, Vmax, Low - m_ClipFloorY); std::fflush(stdout); }
            m_ClipAhead += Dt;
        }

        ragdoll() = default;
        ragdoll(const ragdoll&) = delete;
        ~ragdoll() { if (m_pStepLog) std::fclose(m_pStepLog); }

        void OpenStepLog(void) noexcept
        {
#if defined(_MSC_VER)
#pragma warning(suppress: 4996)
#endif
            const char* p = xanimation::Env("XLION_RAGDOLL_DUMP");
            if (p && *p && m_Runtime.m_DumpIndex >= 0 && !m_pStepLog)
            {
#if defined(_MSC_VER)
#pragma warning(suppress: 4996)
#endif
                m_pStepLog = xanimation::Open((std::string(p) + std::to_string(m_Runtime.m_DumpIndex) + "_steps.txt").c_str(), "w");
            }
        }

        // Right before a step: what the step is given (after ApplyHits filled the hits)
        void RecordBeforeStep(void) noexcept
        {
            if (!m_pStepLog) return;
            auto& S = m_StepRec;
            S.m_Step = m_nSteps;
            S.m_bTracking = m_TrackTarget.empty() ? 0 : 1; S.m_bSupported = m_bTrackSupported ? 1 : 0;
            S.m_Gain = m_TrackGain; S.m_Damping = m_TrackDamping; S.m_FeedForward = m_TrackFF; S.m_TrackDt = m_TrackDt; S.m_Tone = m_TrackTone;
            S.m_Target = m_TrackTarget; S.m_TargetPrev = m_TrackPrev;
            if (S.m_TargetPrev.size() != S.m_Target.size()) S.m_TargetPrev = S.m_Target;
            const auto& B = m_Runtime.m_Box.m_Bodies;
            if (!B.empty()) { S.m_RootV = xanimation::FromB3(b3Body_GetLinearVelocity(B[0])); S.m_RootW = xanimation::FromB3(b3Body_GetAngularVelocity(B[0])); }
        }
        // After the step and the capture: the frames, the record written
        void RecordAfterStep(void) noexcept
        {
            ++m_nSteps;
            if (!m_pStepLog) return;
            m_StepRec.m_After = m_Runtime.m_Cur;
            xanimation::AppendStep(m_pStepLog, m_StepRec);
            m_StepRec = {};
        }

        // After a step (the bodies captured): how far they are from the target that step pulled toward, per joint (the relative rotation of its
        // two solver frames, as test_ragdoll_tracking) and per body in the world (errors add down a limb)
        void MeasureTracking(void) noexcept
        {
            const auto& Now = m_Runtime.m_Cur;
            if (m_TrackTarget.size() != Now.size() || Now.empty() || m_Graph.m_Joints.empty()) return;
            const auto Angle = [](const xmath::fquat& A, const xmath::fquat& B) noexcept { return 2 * std::acos(std::min(1.0f, std::abs(A.Dot(B)))); };
            double W = 0, J = 0;
            for (std::size_t i = 0; i < Now.size(); ++i) { const float e = Angle(Now[i].m_Q, m_TrackTarget[i].m_Q); W += double(e) * e; }
            if (m_TrackErr.size() != m_Graph.m_Joints.size()) m_TrackErr.assign(m_Graph.m_Joints.size(), 0.0);
            for (std::size_t j = 0; j < m_Graph.m_Joints.size(); ++j)
            {
                const auto& Jt = m_Graph.m_Joints[j];
                const auto a = std::size_t(Jt.m_BodyA), b = std::size_t(Jt.m_BodyB);
                const float e = Angle((Now[a] * Jt.m_FrameA).m_Q.ConjugateCopy() * (Now[b] * Jt.m_FrameB).m_Q
                                    , (m_TrackTarget[a] * Jt.m_FrameA).m_Q.ConjugateCopy() * (m_TrackTarget[b] * Jt.m_FrameB).m_Q);
                J += double(e) * e; m_TrackErr[j] += double(e) * e;
            }
            m_StepSumW += W / double(Now.size()); m_StepSumJ += J / double(m_Graph.m_Joints.size()); ++m_StepN; ++m_nTrack;
        }
    };

    struct system : xecs::system::instance
    {
        constexpr static auto typedef_v = xecs::system::type::update{ .m_pName = "Physics" };
        // What OnUpdate actually touches. none_of<static_tag>: statics never need revisiting once built. none_of<parent>: a child's Transform is relative to its parent, so it cannot be
        // a body (only a root is: see xlioncore_hierarchy.h).
        using query = std::tuple
            < xecs::query::must     < xlioncore::transform, physics_body >
            , xecs::query::none_of  < xlioncore::static_tag, xecs::component::parent >
            , xecs::query::optional < physics_dynamics >
            >;

        backend                    m_Backend;
        // The Play tools' hand (Tomas 2026-11-19, xlevel): a left drag pulls the dynamic body under the mouse - a static anchor and a motor
        // joint as the ragdoll editor's hand (PullRagdollBody); any body of this world, a ragdoll's too
        b3BodyId                   m_HandAnchor = b3_nullBodyId, m_HandBody = b3_nullBodyId;
        b3JointId                  m_HandJoint  = b3_nullJointId;

        // The places where other systems connect to the physics: they run once for each fixed step.
        // What the connectors give to the systems connected to them (see xecs::system::constraint): both run once for every fixed step, so both give a fixed delta time. That one is before the
        // step and the other after it is where the person places a system, not something a system needs.
        static constexpr auto m_FixedStepGives = xecs::system::constraint::provides_v< xlioncore::constraint::fixed_delta_time >;
        static constexpr std::array<xecs::system::connector, 2> connectors_v
        { { { "Before Step", "Runs once for every fixed step, right before the world takes it: where the systems that push on bodies (forces, kicks, a person running) belong", m_FixedStepGives }
          , { "After Step",  "Runs once for every fixed step, right after the world took it: where the systems that read what the step did belong",                         m_FixedStepGives }
        } };

        std::vector<b3BodyId>      m_PendingDestroy;   // queued by destroy_notify::OnNotify, drained in OnPostStructuralChanges
        std::vector<sensor_touch>  m_SensorBegin, m_SensorEnd;      // what the last step reported (kept to reuse the memory)
        std::vector<contact_touch> m_ContactBegin, m_ContactEnd;
        std::vector<contact_hit>   m_ContactHit;
        std::vector<contact_hit>   m_HitsUnread;    // every step's hits until TakeImpacts reads them (a per-frame reader sees the steps of its frame)
        std::uint64_t              m_nHits = 0;     // the hits so far: each one's id (an interaction event id: R3b')
        std::vector<std::unique_ptr<ragdoll>> m_Ragdolls;  // the active ragdolls (freed with the world: their bodies are its)
        std::unordered_set<std::uint64_t>     m_HitLedger; // R3b' (contract 2.2): the interaction events applied in this world - an event is applied once

        // The queued hits, right before a step: each event once (the ledger); one already applied is dropped and said so
        void ApplyHits(void) noexcept
        {
            for (auto& p : m_Ragdolls)
            {
                for (const auto& H : p->m_Hits)
                {
                    const bool bNew = m_HitLedger.insert(H.m_EventId).second;
                    if (p->m_pStepLog) p->m_StepRec.m_Hits.push_back({ H.m_EventId, H.m_Body, H.m_Point, H.m_Impulse, bNew ? 0 : 1 });
                    const auto& Bodies = p->m_Runtime.m_Box.m_Bodies;
                    if (bNew && H.m_Body >= 0 && H.m_Body < int(Bodies.size()))
                    {   b3Body_ApplyLinearImpulse(Bodies[std::size_t(H.m_Body)], { H.m_Impulse.m_X, H.m_Impulse.m_Y, H.m_Impulse.m_Z }, b3Pos{ H.m_Point.m_X, H.m_Point.m_Y, H.m_Point.m_Z }, true);
                        p->m_PinMlp = 0;     // (the pin breaks: Tomas 2026-12-03 02:02Z "their pins are meant to break... the transmission between animation to ragdoll") 
                    }
                    std::printf("[Ragdoll] hit %llu %s: body %d, impulse %.1f N s\n", static_cast<unsigned long long>(H.m_EventId), bNew ? "applied" : "duplicate (already applied: dropped)", H.m_Body, H.m_Impulse.Length());
                    std::fflush(stdout);
                }
                // HIT BY CONTACT (Manager 2026-12-04 06:53Z, record item 132; the same pin break as an event hit above, R57): a body struck by a loose
                // dynamic body (a thrown box) with a normal impulse over XLION_RAGDOLL_HIT_BREAK_DV x its own mass (a velocity change, m/s) breaks the
                // pin - the drives give, regained at XLION_RAGDOLL_PIN_REGAIN /s - so a graze does nothing and a square hit yields. 0: off
                { static const float s_HitDv = [] { const char* e = xanimation::Env("XLION_RAGDOLL_HIT_BREAK_DV"); return e && *e ? float(std::atof(e)) : 0.0f; }();
                  if (s_HitDv > 0)
                      for (const auto& Bd : p->m_Runtime.m_Box.m_Bodies)
                      {   b3ContactData Cd[8]; const int nC = b3Body_GetContactData(Bd, Cd, 8);
                          for (int c = 0; c < nC; ++c)
                          {   const auto Oa = b3Shape_GetBody(Cd[c].shapeIdA), Ob = b3Shape_GetBody(Cd[c].shapeIdB); const auto Other = (Oa.index1 == Bd.index1) ? Ob : Oa;
                              if (b3Body_GetType(Other) != b3_dynamicBody) continue;
              { const auto Os = (Oa.index1 == Bd.index1) ? Cd[c].shapeIdB : Cd[c].shapeIdA; if (b3Shape_GetFilter(Os).categoryBits != (std::uint64_t(1) << 61)) continue; }     // (thrown props only - xlioncore::physics::kProjectileCategoryBit: the player's own capsule read 878 N s on a toe)
                              bool bOwn = false; for (const auto& Q : p->m_Runtime.m_Box.m_Bodies) if (Q.index1 == Other.index1) { bOwn = true; break; }
                              if (bOwn) continue;
                              float Imp = 0; xmath::fvec3 Iv(0, 0, 0); const bool bA = (Oa.index1 == Bd.index1); for (int m = 0; m < Cd[c].manifoldCount; ++m) { const auto& Mf = Cd[c].manifolds[m]; float Im = 0; for (int k = 0; k < Mf.pointCount; ++k) Im += Mf.points[k].totalNormalImpulse; Imp += Im; const float sg = bA ? -1.0f : 1.0f; Iv = Iv + xmath::fvec3(Mf.normal.x, Mf.normal.y, Mf.normal.z) * (sg * Im); } p->m_HitOut = p->m_HitOut + Iv;     /* (the impulse ON our body: the normal points from A to B) */
                              const float M = b3Body_GetMass(Bd);
                              if (M > 0 && Imp > s_HitDv * M) { if (p->m_PinMlp > 0.5f) { std::printf("[Ragdoll] hit by contact: %.2f N s on a %.1f kg body (dv %.2f m/s): the pin breaks%c", Imp, M, Imp / M, 10); std::fflush(stdout); } p->m_PinMlp = 0; }
                          }
                      } }
                p->m_Hits.clear();
            }
        }

        // R2 stage 2a: before each step, an unsupported tracked ragdoll's joints hold the side away from its feet against gravity
        // Before every fixed step. Supported tracking (C86): the kinematic root is aimed at the animation's root again each step - TrackRagdoll
        // runs once a frame and gave it the velocity to reach the target in ONE fixed step, which it kept for every step of the frame: at 2-3
        // steps a frame (a Debug editor under 30 fps, or a busy PC) it overshot, and the error doubled each frame until the ragdoll exploded
        // The character controllers (xlioncore_physics_character.h), right before each physics step: the player's stick or the entity's
        // Locomotion.Move is the wanted velocity; the controller writes Locomotion.Move back so the animation walks where the body goes.
        void StepCharacters(const game* pGame) noexcept
        {
            if (!pGame) return;
            xecs::query::instance Q;
            Q.m_Must.AddFromComponents<physics_body, character_controller>();
            auto Set = Search(Q);
            const auto& In = pGame->m_Input;
            const float Dt = pGame->m_Time.m_FixedDeltaTime;
            Foreach(Set, [&](const xecs::component::entity& Entity, physics_body& Body, character_controller& C, xlioncore::locomotion* pLoco) noexcept
            {
                if (Entity.isZombie() || B3_IS_NULL(Body.m_BodyId) || b3Body_GetType(Body.m_BodyId) != b3_dynamicBody) return;
                xmath::fvec3 Move(0, 0, 0); bool bJump = false;
                if (C.m_bPlayer)
                {
                    const float Sp = (In.m_Buttons & game::input::RUN) ? C.m_RunSpeed : C.m_WalkSpeed;
                    Move = xmath::fvec3(In.m_MoveWorld[0], 0, In.m_MoveWorld[1]) * Sp;
                    bJump = (In.m_Buttons & game::input::JUMP) != 0;
                    C.m_bCrouch = (In.m_Buttons & game::input::CROUCH) != 0;
                    if (pLoco) pLoco->m_Move = Move;
                }
                else if (pLoco) Move = xmath::fvec3(pLoco->m_Move.m_X, 0, pLoco->m_Move.m_Z);
                if (C.m_bJumpRequest) bJump = !C.m_bJumpHeld;           // (a script's jump: a press this step, released the next)
                StepCharacter(C, Body.m_BodyId, Move, bJump, Dt);
                if (C.m_bJumpRequest && C.m_JumpTimer > 0) C.m_bJumpRequest = false;     // (it jumped)
            });
        }

        // PhysicsJoint.PingPong: a motor with limits turns back at each limit (moving platforms by force), before each physics step
        void StepPingPong(float Dt) noexcept
        {
            xecs::query::instance Q;
            Q.m_Must.AddFromComponents<physics_joint>();
            auto Set = Search(Q);
            Foreach(Set, [&](const xecs::component::entity& Entity, physics_joint& J) noexcept
            {
                J.m_Age += Dt;
                if (!Entity.isZombie() && B3_IS_NON_NULL(J.m_JointId) && b3Joint_IsValid(J.m_JointId))
                { const b3Vec3 F = b3Joint_GetConstraintForce(J.m_JointId); J.m_Force = std::sqrt(F.x * F.x + F.y * F.y + F.z * F.z); }
                if (!Entity.isZombie() && J.m_BreakForce > 0 && J.m_Age > 0.5f && B3_IS_NON_NULL(J.m_JointId) && b3Joint_IsValid(J.m_JointId))
                {   // BreakForce: the force it carried last step past the limit - it is gone (SyncJoints leaves a broken joint unmade)
                    const b3Vec3 F = b3Joint_GetConstraintForce(J.m_JointId);
                    if (std::sqrt(F.x * F.x + F.y * F.y + F.z * F.z) > J.m_BreakForce)
                    {
                        b3Joint_WakeBodies(J.m_JointId); b3DestroyJoint(J.m_JointId, true); J.m_JointId = b3_nullJointId; J.m_bBroken = true;
                        std::printf("[Physics] joint of entity 0x%llX broke (%.0f N past its BreakForce %.0f N)%c", static_cast<unsigned long long>(Entity.m_Value), std::sqrt(F.x * F.x + F.y * F.y + F.z * F.z), J.m_BreakForce, 10); std::fflush(stdout);
                        return;
                    }
                }
                if (Entity.isZombie() || !J.m_bPingPong || !J.m_EnableMotor || !J.m_EnableLimit || !b3Joint_IsValid(J.m_JointId)) return;
                const float Margin = 0.02f * std::max(1e-3f, J.m_UpperLimit - J.m_LowerLimit);
                const bool bPrismatic = J.m_Kind == physics_joint::kind::PRISMATIC;
                if (J.m_PauseLeft > 0)                              // (waiting at a limit: then on, the other way)
                {
                    J.m_PauseLeft -= Dt;
                    if (J.m_PauseLeft <= 0) { if (bPrismatic) b3PrismaticJoint_SetMotorSpeed(J.m_JointId, J.m_ResumeSpeed); else b3RevoluteJoint_SetMotorSpeed(J.m_JointId, J.m_ResumeSpeed); b3Joint_WakeBodies(J.m_JointId); }
                    return;
                }
                const auto Turn = [&](float S) noexcept      // (back the other way, after the pause if there is one; a stopped motor still holds its load)
                {
                    if (J.m_PingPongPause > 0) { J.m_PauseLeft = J.m_PingPongPause; J.m_ResumeSpeed = -S; S = 0; } else S = -S;
                    if (bPrismatic) b3PrismaticJoint_SetMotorSpeed(J.m_JointId, S); else b3RevoluteJoint_SetMotorSpeed(J.m_JointId, S);
                };
                if (J.m_Kind == physics_joint::kind::PRISMATIC)
                {
                    const float X = b3PrismaticJoint_GetTranslation(J.m_JointId), S = b3PrismaticJoint_GetMotorSpeed(J.m_JointId);
                    if (X >= J.m_UpperLimit - Margin && S > 0) Turn(S);
                    else if (X <= J.m_LowerLimit + Margin && S < 0) Turn(S);
                }
                else if (J.m_Kind == physics_joint::kind::REVOLUTE)
                {
                    const float X = b3RevoluteJoint_GetAngle(J.m_JointId) * 57.29578f, S = b3RevoluteJoint_GetMotorSpeed(J.m_JointId);
                    if (X >= J.m_UpperLimit - Margin && S > 0) Turn(S);
                    else if (X <= J.m_LowerLimit + Margin && S < 0) Turn(S);
                }
                else return;
                b3Joint_WakeBodies(J.m_JointId);
            });
        }

        void ApplySupport(float Dt) noexcept
        {
            for (auto& p : m_Ragdolls)
            {
                auto& R = *p;
                static const bool s_Stream = [] { const char* e = xanimation::Env("XLION_RAGDOLL_TARGET_STREAM"); return e && *e == '1'; }();
                if (s_Stream && !R.m_Stream.empty() && !R.m_bWalk && R.m_TrackGravityFF <= 0 && !R.m_pPose && !R.m_pClip && Dt > 0 && R.m_Stream.front().size() == R.m_Graph.m_Bodies.size())
                {   // (the stream: this tick's own sample; a tick past the list holds its last sample and is counted)
                    const std::uint64_t Tk = R.m_Tick++; ++R.m_StreamTicks;
                    std::size_t idx = Tk >= R.m_StreamFirst ? std::size_t(Tk - R.m_StreamFirst) : 0;
                    if (Tk < R.m_StreamFirst) ++R.m_StreamMiss;
                    if (idx >= R.m_Stream.size()) { idx = R.m_Stream.size() - 1; ++R.m_StreamHeld; }
                    R.m_StepCur.assign(1, R.m_Stream[idx]);
                    {   static const float s_Inert = [] { const char* e = xanimation::Env("XLION_RAGDOLL_STREAM_INERT"); return e && *e ? float(std::atof(e)) : 0.0f; }();     // (item 170: a planner change is faded in over ~s_Inert s, not taken in one tick)
                        if (s_Inert > 0 && R.m_InP.size() == R.m_StepCur[0].size())
                        {   const float k = std::exp(-Dt / s_Inert);
                            for (std::size_t b = 0; b < R.m_InP.size(); ++b)
                            {   R.m_InP[b] = R.m_InP[b] * k; R.m_InQ[b] = xmath::fquat::Slerp(xmath::fquat::fromIdentity(), R.m_InQ[b], k);
                                auto& C = R.m_StepCur[0][b]; C.m_P = C.m_P + R.m_InP[b]; C.m_Q = (R.m_InQ[b] * C.m_Q).NormalizeSafeCopy(); } } }
                    const int iL = (R.m_RingN - 1) & 3;
                    if (R.m_RingN > 0 && R.m_Ring[std::size_t(iL)].size() == R.m_StepCur[0].size() && (R.m_Ring[std::size_t(iL)][0].m_P - R.m_StepCur[0][0].m_P).Length() > 1.0f)
                    {   R.m_RingN = 0; ++R.m_Epoch; R.m_InP.clear(); R.m_InQ.clear(); std::printf("[TargetStream] epoch %u: the root target jumped over 1 m at tick %llu (a teleport): history cleared%c", R.m_Epoch, (unsigned long long)Tk, 10); }
                    R.m_StepPrev = R.m_RingN > 0 ? R.m_Ring[std::size_t(iL)] : R.m_StepCur[0];     // (history = what physics consumed last tick)
                    R.m_Ring[std::size_t(R.m_RingN & 3)] = R.m_StepCur[0]; R.m_RingTick[std::size_t(R.m_RingN & 3)] = Tk; ++R.m_RingN;
                    if ((R.m_StreamTicks % 600) == 0) { std::printf("[TargetStream] %llu ticks: %llu before their list, %llu past its end (held)%c", (unsigned long long)R.m_StreamTicks, (unsigned long long)R.m_StreamMiss, (unsigned long long)R.m_StreamHeld, 10); std::fflush(stdout); }
                }
                if (!R.m_StepCur.empty() && !R.m_bWalk && R.m_TrackGravityFF <= 0 && !R.m_pPose && !R.m_pClip && Dt > 0 && R.m_StepCur.front().size() == R.m_Graph.m_Bodies.size())
                {   // (per-step targets: this step's own pose - a slow frame's several steps no longer pull toward one stale pose)
                    auto Cur = std::move(R.m_StepCur.front()); R.m_StepCur.erase(R.m_StepCur.begin());
                    if (!s_Stream) ++R.m_Tick;     // (item 213: the non-stream path counts its ticks too - the step-list trace keys each list by the tick it starts at)
                    const auto& Prev = R.m_StepPrev.size() == Cur.size() ? R.m_StepPrev : (R.m_TrackTarget.size() == Cur.size() ? R.m_TrackTarget : Cur);     // (NOT the last target: Prev = Cur made the feed-forward motor brake every joint to zero speed - 31 deg behind)
                    // RECOVERY (2026-12-02/03): a joint whose body is knocked far from the clip (relative to the root) gets a stronger drive, up to
                    // s_Rec[0] x, rising at once and easing back over ~0.3 s once it is home - a tripped foot was left trailing on its toes for good at
                    // strength 800; a body on its target keeps the soft drive, so the floor still wins. XLION_RAGDOLL_RECOVER=max,from m,full m (0: off)
                    static const std::array<float, 3> s_Rec = [] { std::array<float, 3> v{ 8, 0.05f, 0.20f }; if (const char* e = xanimation::Env("XLION_RAGDOLL_RECOVER"); e && *e) std::sscanf(e, "%f,%f,%f", &v[0], &v[1], &v[2]); return v; }();
                    {   // TARGET CAP (record item 144; iStep's rule 'a correction never lands in one frame'): a body's target, relative to the root's, moves at most
                        // XLION_RAGDOLL_TARGET_VMAX m/s per physics step (0: off) - a target that jumps (a planner flip, an IK switch) is followed over a few steps
                        // instead of yanking the body; normal swings (under the cap) are untouched
                        static const float s_VMax = [] { const char* e = xanimation::Env("XLION_RAGDOLL_TARGET_VMAX"); return e && *e ? float(std::atof(e)) : 0.0f; }();
                        if (s_VMax > 0 && Dt > 0 && !Cur.empty())
                        {   if (R.m_CapPrev.size() != Cur.size()) R.m_CapPrev.assign(Cur.size(), xmath::fvec3(0, 0, 0)), R.m_bCapInit = false;
                            const float Mx = s_VMax * Dt;
                            for (std::size_t b = 1; b < Cur.size(); ++b)
                            {   const xmath::fvec3 Rel = Cur[b].m_P - Cur[0].m_P;
                                if (R.m_bCapInit) { const xmath::fvec3 D = Rel - R.m_CapPrev[b]; const float L = D.Length(); if (L > Mx) { const xmath::fvec3 C = R.m_CapPrev[b] + D * (Mx / L); Cur[b].m_P = Cur[0].m_P + C; R.m_CapPrev[b] = C; ++R.m_nCapped; std::printf("[TargetCap] body %zu: its target jumped %.1f cm in one step (%.1f m/s), held to %.1f cm%c", b, 100.0f * L, L / Dt, 100.0f * Mx, 10); continue; } }
                                R.m_CapPrev[b] = Rel;
                            }
                            R.m_bCapInit = true;
                        }
                    }
                    {   // SWING SLIP (Tomas 2026-12-04 08:31Z 'fast twitching when they are unable to resolve their positions', record item 143): a swinging foot
                        // whose box dipped its toe into the ground stalled there 2-3 steps (friction + contact) while its target ran on, then was yanked 15-20 cm
                        // in one step. While a foot's TARGET is up in its swing (over its recent lowest by > 3 cm), its shapes have no friction: a scuff slides
                        // on instead of catching. Feet: leaf bodies more than 0.5 m under the root's target. XLION_RAGDOLL_SWING_SLIP=1
                        static const bool s_Slip = [] { const char* e = xanimation::Env("XLION_RAGDOLL_SWING_SLIP"); return e && *e == '1'; }();
                        static const bool s_Ghost = [] { const char* e = xanimation::Env("XLION_RAGDOLL_SWING_GHOST"); return e && *e == '1'; }();     // (=1: the swinging foot touches nothing at all - maskBits 0 - instead of sliding; item 143 v2)
                        if ((s_Slip || s_Ghost) && Cur.size() == R.m_Runtime.m_Box.m_Bodies.size())
                        {   if (R.m_FootLow.size() != Cur.size()) R.m_FootLow.assign(Cur.size(), 1e9f), R.m_FootSlip.assign(Cur.size(), 0);
                            for (std::size_t b = 1; b < Cur.size(); ++b)
                            {   bool bLeaf = true; for (const auto& J : R.m_Graph.m_Joints) if (std::size_t(J.m_BodyA) == b) { bLeaf = false; break; }
                                if (!bLeaf || Cur[b].m_P.m_Y > Cur[0].m_P.m_Y - 0.5f) continue;
                                // (v3, item 143: the swing is the target MOVING over 0.6 m/s on the ground plane - the lowest-height test lagged 10 cm a cycle and never fired; m_FootLow / m_FootLowZ keep its last x / z)
                                if (R.m_FootLowZ.size() != Cur.size()) { R.m_FootLowZ.assign(Cur.size(), Cur[b].m_P.m_Z); for (std::size_t q2 = 0; q2 < Cur.size(); ++q2) { R.m_FootLow[q2] = Cur[q2].m_P.m_X; R.m_FootLowZ[q2] = Cur[q2].m_P.m_Z; } }
                                const float Sp = Dt > 0 ? std::hypot(Cur[b].m_P.m_X - R.m_FootLow[b], Cur[b].m_P.m_Z - R.m_FootLowZ[b]) / Dt : 0.0f;
                                R.m_FootLow[b] = Cur[b].m_P.m_X; R.m_FootLowZ[b] = Cur[b].m_P.m_Z;
                                const char bSwing = Sp > 0.6f ? 1 : 0;
                                if (bSwing != R.m_FootSlip[b])
                                {   R.m_FootSlip[b] = bSwing; b3ShapeId Sh[16]; const int n = b3Body_GetShapes(R.m_Runtime.m_Box.m_Bodies[b], Sh, 16);
                                    for (int k = 0; k < n; ++k) { if (s_Ghost) { auto F = b3Shape_GetFilter(Sh[k]); if (bSwing) { R.m_FootMask = F.maskBits ? F.maskBits : R.m_FootMask; F.maskBits = 0; } else F.maskBits = R.m_FootMask; b3Shape_SetFilter(Sh[k], F, true); continue; } if (bSwing) R.m_FootFriction = b3Shape_GetFriction(Sh[k]) > 0 ? b3Shape_GetFriction(Sh[k]) : R.m_FootFriction; b3Shape_SetFriction(Sh[k], bSwing ? 0.0f : R.m_FootFriction); } }
                            }
                        }
                    }
                    std::vector<float> Tone(R.m_TrackTone);
                    if (s_Rec[0] > 1 && R.m_Runtime.m_Cur.size() == Cur.size() && !Cur.empty())
                    {
                        const auto& G = R.m_Graph; if (R.m_Recover.size() != G.m_Joints.size()) R.m_Recover.assign(G.m_Joints.size(), 1.0f);
                        if (Tone.size() != G.m_Joints.size()) Tone.assign(G.m_Joints.size(), 1.0f);
                        const auto Rb = R.m_Runtime.m_Cur[0].m_P, Rt = Cur[0].m_P;
                        for (std::size_t j = 0; j < G.m_Joints.size(); ++j)
                        {
                            const auto b = std::size_t(G.m_Joints[j].m_BodyB); if (b >= Cur.size()) continue;
                            const float d = ((R.m_Runtime.m_Cur[b].m_P - Rb) - (Cur[b].m_P - Rt)).Length();
                            // (and its TURN: a foot hanging 90 deg at the ankle barely moves its centre - Tomas 18:32Z "unable to reset its feet"; 20 deg -> 60 deg)
                            const auto Dq = (R.m_Runtime.m_Cur[b].m_Q * R.m_Runtime.m_Cur[0].m_Q.ConjugateCopy()) * (Cur[b].m_Q * Cur[0].m_Q.ConjugateCopy()).ConjugateCopy();
                            const float Ang = 2.0f * std::acos(std::min(1.0f, std::fabs(Dq.m_W)));
                            const float Far = std::max(std::clamp((d - s_Rec[1]) / std::max(1e-3f, s_Rec[2] - s_Rec[1]), 0.0f, 1.0f), std::clamp((Ang - 0.35f) / 0.70f, 0.0f, 1.0f));
                            const float Want = 1.0f + (s_Rec[0] - 1.0f) * Far;
                            auto& Bo = R.m_Recover[j]; Bo = Want > Bo ? Want : Bo + (Want - Bo) * (1.0f - std::exp(-Dt / 0.3f));
                            Tone[j] *= Bo;
                        }
                    }
                    {   // (the drives give with the pin, record item 133: PuppetMaster's unpinned muscle weight - while m_PinMlp is down after a hit, every joint's
                        //  stiffness is scaled to floor + (1 - floor) x m_PinMlp, regained with the pin. XLION_RAGDOLL_HIT_TONE = floor (PuppetMaster's unpinnedMuscleWeightMlp 0.3; 1: off))
                        static const float s_HitTone = [] { const char* e = xanimation::Env("XLION_RAGDOLL_HIT_TONE"); return e && *e ? float(std::atof(e)) : 0.3f; }();
                        if (s_HitTone < 1.0f && R.m_PinMlp < 1.0f)
                        {   if (Tone.size() != R.m_Graph.m_Joints.size()) Tone.assign(R.m_Graph.m_Joints.size(), 1.0f);
                            const float k = s_HitTone + (1.0f - s_HitTone) * R.m_PinMlp; for (auto& t : Tone) t *= k; }
                    }
                    {   // XLION_RAGDOLL_STEP_METER=N (2026-12-04, PhysX-port thread): the target meter on the per-step calls only - the SetTrackingTargets
                        // meter (XLION_RAGDOLL_TARGET_METER) also sees the once-a-frame call (TrackRagdoll), whose targets the steps then override
                        static const int s_StepMeter = [] { const char* e = xanimation::Env("XLION_RAGDOLL_STEP_METER"); return e && *e ? std::atoi(e) : 0; }();
                        static xanimation::target_meter s_Tm;     // ponytail: one meter, fine for one ragdoll
                        if (s_StepMeter > 0) { s_Tm.Add(Cur, Prev, Dt); if (s_Tm.m_Calls % unsigned(s_StepMeter) == 0) s_Tm.Report("step"); }
                    }
                    { static const bool s_StreamId = [] { const char* e = xanimation::Env("XLION_RAGDOLL_TARGET_STREAM"); return e && *e == '1'; }();     // (item 168: the ID's history is the ring - AnimPrev = ring k-1 (Prev), AnimPrev2 = ring k-2; empty off the stream)
                      const int i2 = (R.m_RingN - 3) & 3; const bool b2 = s_StreamId && R.m_RingN >= 3 && R.m_Ring[std::size_t(i2)].size() == Cur.size();
                      xanimation::SetTrackingTargets(R.m_Runtime.m_Box, R.m_Graph, Cur, R.m_TrackGain, R.m_TrackDamping, Prev, Dt, R.m_TrackFF, 9.81f, Tone, R.m_TrackMuscleCap, R.m_TrackSpringCap, b2 ? std::span<const xanimation::rigid>(R.m_Ring[std::size_t(i2)]) : std::span<const xanimation::rigid>{}); }
                      {   // (item 2, PhysX-port thread: the divergence signal on this tick - effort vs the spring caps just set, off target, unexpected contacts,
                          //  expected support (RagdollExpectSupport), pelvis vs support; [Divergence] lines on transitions. Off (unset): no work)
                          static const bool s_Div = [] { const char* e = xanimation::Env("XLION_RAGDOLL_DIVERGENCE"); return e && *e == '1'; }();
                          static const bool s_DivStream = [] { const char* e = xanimation::Env("XLION_RAGDOLL_TARGET_STREAM"); return e && *e == '1'; }();     // (the stream's tick numbers when it runs)
                          if (s_Div) R.m_Div.Update(R.m_Runtime.m_Box, R.m_Graph, Cur, Prev, Dt, s_DivStream ? R.m_Tick : ++R.m_DivTick, R.m_Runtime.m_Box.m_LastSpringCap);
                      }
                    {   // (2026-12-03, Fable's step 1: the pose the DRIVES get this step, for the legs - XLION_RAGDOLL_TRACE_DRIVE=1 prints each body's target frame)
                        static const bool s_TD = [] { const char* e = xanimation::Env("XLION_RAGDOLL_TRACE_DRIVE"); return e && *e == '1'; }();
                        if (s_TD)
                        {
                            R.m_TraceT += Dt; std::printf("[DriveTarget] %.4f", R.m_TraceT);
                            for (std::size_t b = 0; b < Cur.size() && b < R.m_Graph.m_Bodies.size(); ++b) { const int bo = R.m_Graph.m_Bodies[b].m_Bone; if (bo >= 1 && bo <= 9) std::printf(" | bone %d: %.3f %.3f %.3f q %.4f %.4f %.4f %.4f", bo, Cur[b].m_P.m_X, Cur[b].m_P.m_Y, Cur[b].m_P.m_Z, Cur[b].m_Q.m_X, Cur[b].m_Q.m_Y, Cur[b].m_Q.m_Z, Cur[b].m_Q.m_W); }
                                                        // (the torque budget, Fable: per leg joint - the joint's own relative angle off its target (solver frames), what it delivered
                            //  last sub-step (all parts; the motor alone; the anchor force); per leg body every contact with anything - the other body named)
                            for (std::size_t j = 0; j < R.m_Graph.m_Joints.size() && j < R.m_Runtime.m_Box.m_Joints.size(); ++j)
                            {
                                const auto& J = R.m_Graph.m_Joints[j]; const int bo = J.m_Bone; if (bo < 2 || bo > 9 || bo == 4 || bo == 7) continue;
                                const auto Ba = R.m_Runtime.m_Box.m_Bodies[std::size_t(J.m_BodyA)], Bb = R.m_Runtime.m_Box.m_Bodies[std::size_t(J.m_BodyB)];
                                const auto qa = b3Body_GetRotation(Ba), qb = b3Body_GetRotation(Bb);
                                const xmath::fquat Qa(qa.v.x, qa.v.y, qa.v.z, qa.s), Qb(qb.v.x, qb.v.y, qb.v.z, qb.s);
                                const auto Act = ((Qa * J.m_FrameA.m_Q).ConjugateCopy() * (Qb * J.m_FrameB.m_Q)).NormalizeCopy();
                                const auto Tgt = ((Cur[std::size_t(J.m_BodyA)].m_Q * J.m_FrameA.m_Q).ConjugateCopy() * (Cur[std::size_t(J.m_BodyB)].m_Q * J.m_FrameB.m_Q)).NormalizeCopy();
                                const float Ang = 2.0f * std::acos(std::min(1.0f, std::fabs(xmath::fquat::Dot(Act, Tgt)))) * 57.29578f;
                                const auto Jid = R.m_Runtime.m_Box.m_Joints[j]; const auto Tc = b3Joint_GetConstraintTorque(Jid); const auto Fc = b3Joint_GetConstraintForce(Jid);
                                const float Tm = b3Joint_GetType(Jid) == b3_sphericalJoint ? b3Length(b3SphericalJoint_GetMotorTorque(Jid)) : (b3Joint_GetType(Jid) == b3_revoluteJoint ? std::fabs(b3RevoluteJoint_GetMotorTorque(Jid)) : 0.0f);
                                float Sp = 0, Mo = 0, Li = 0, Cm = 0; if (b3Joint_GetType(Jid) == b3_sphericalJoint) { const auto T = b3SphericalJoint_GetTorques(Jid); Sp = b3Length(T.spring); Mo = b3Length(T.motor); Li = b3Length(T.limit); Cm = (Sp > 1 && Mo > 1) ? b3Dot(T.spring, T.motor) / (Sp * Mo) : 0.0f; } else if (b3Joint_GetType(Jid) == b3_revoluteJoint) { const auto T = b3RevoluteJoint_GetTorques(Jid); Sp = std::fabs(T.spring); Mo = std::fabs(T.motor); Li = std::fabs(T.limit); Cm = (Sp > 1 && Mo > 1) ? (T.spring * T.motor > 0 ? 1.0f : -1.0f) : 0.0f; } std::printf(" | J%d off %.1f deg, torque %.0f (spring %.0f, motor %.0f, limit %.0f, cos sm %.2f; motor api %.0f) N m, anchor %.0f N", bo, Ang, b3Length(Tc), Sp, Mo, Li, Cm, Tm, b3Length(Fc));
                            }
                            for (std::size_t b = 0; b < R.m_Graph.m_Bodies.size() && b < R.m_Runtime.m_Box.m_Bodies.size(); ++b)
                            {
                                const int bo = R.m_Graph.m_Bodies[b].m_Bone; if (bo < 2 || bo > 12 || bo == 4 || bo == 7) continue;
                                b3ContactData Cd[8]; const int n = b3Body_GetContactData(R.m_Runtime.m_Box.m_Bodies[b], Cd, 8);
                                for (int c = 0; c < n; ++c)
                                {
                                    float Imp = 0; for (int m = 0; m < Cd[c].manifoldCount; ++m) for (int k = 0; k < Cd[c].manifolds[m].pointCount; ++k) Imp += Cd[c].manifolds[m].points[k].totalNormalImpulse;
                                    if (Imp <= 0) continue;
                                    const auto Oa = b3Shape_GetBody(Cd[c].shapeIdA), Ob = b3Shape_GetBody(Cd[c].shapeIdB);
                                    const auto Other = (Oa.index1 == R.m_Runtime.m_Box.m_Bodies[b].index1) ? Ob : Oa;
                                    int ob = -1; for (std::size_t q = 0; q < R.m_Runtime.m_Box.m_Bodies.size(); ++q) if (R.m_Runtime.m_Box.m_Bodies[q].index1 == Other.index1) ob = R.m_Graph.m_Bodies[q].m_Bone;
                                    const char* Kind = ob >= 0 ? "self" : b3Body_GetType(Other) == b3_staticBody ? "static" : b3Body_GetType(Other) == b3_kinematicBody ? "KINEMATIC" : "dynamic";
                                    std::printf(" | C%d-%s%d %.2f N s", bo, Kind, ob, Imp);
                                }
                            }
                            std::printf("\n");
                        }
                    }
                    {   // PIN (2026-12-03 night; PuppetMaster Muscle.Pin, copied): every body (the held root aside) gets a velocity change toward its
                        // target each step - w (anim velocity - body velocity + offset / dt - g dt), w = weight^pow, divided by 1 + offset^2 x falloff - and,
                        // with angular on, the same toward its target turn. A body that lost its place is pulled back in the WORLD, not only through its
                        // parent's joint. XLION_RAGDOLL_PIN=weight,pow,falloff,angular (PuppetMaster's defaults 1,4,5,0; 0: off)
                        static const std::array<float, 4> s_Pin = [] { std::array<float, 4> v{ 1, 4, 5, 0 }; if (const char* e = xanimation::Env("XLION_RAGDOLL_PIN"); e && *e) std::sscanf(e, "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]); return v; }();
                        static const float s_Regain = [] { const char* e = xanimation::Env("XLION_RAGDOLL_PIN_REGAIN"); return e && *e ? float(std::atof(e)) : 1.0f; }();     // (/s: PuppetMaster regainPinSpeed 1)
                        R.m_PinMlp = std::min(1.0f, R.m_PinMlp + s_Regain * Dt);
                        const float w = s_Pin[0] > 0 ? std::pow(std::min(1.0f, s_Pin[0] * R.m_PinMlp), s_Pin[1]) : 0.0f;
                        if (w > 0 && Prev.size() == Cur.size() && R.m_Runtime.m_Box.m_Bodies.size() == Cur.size())
                            for (std::size_t b = R.m_bTrackSupported ? 1 : 0; b < Cur.size(); ++b)
                            {
                                const auto Bd = R.m_Runtime.m_Box.m_Bodies[b]; const auto P = b3Body_GetPosition(Bd); const auto V = b3Body_GetLinearVelocity(Bd);
                                const xmath::fvec3 Off(Cur[b].m_P.m_X - float(P.x), Cur[b].m_P.m_Y - float(P.y), Cur[b].m_P.m_Z - float(P.z));
                                const auto Vt = (Cur[b].m_P - Prev[b].m_P) * (1.0f / Dt);
                                const float k = w / (1.0f + Off.Dot(Off) * s_Pin[2]);
                                const xmath::fvec3 Dv = (Vt - xmath::fvec3(V.x, V.y, V.z) + Off * (1.0f / Dt) + xmath::fvec3(0, 9.81f * Dt, 0)) * k;
                                b3Body_SetLinearVelocity(Bd, b3Vec3{ V.x + Dv.m_X, V.y + Dv.m_Y, V.z + Dv.m_Z });
                                if (s_Pin[3] > 0)
                                {
                                    const auto Q = b3Body_GetRotation(Bd); const xmath::fquat Qb(Q.v.x, Q.v.y, Q.v.z, Q.s); auto E = (Cur[b].m_Q * Qb.ConjugateCopy()).NormalizeCopy(); if (E.m_W < 0) E = xmath::fquat(-E.m_X, -E.m_Y, -E.m_Z, -E.m_W);
                                    const float An = 2.0f * std::acos(std::min(1.0f, E.m_W)), Sn = std::sqrt(std::max(1e-12f, 1.0f - E.m_W * E.m_W));
                                    const xmath::fvec3 Wt = xmath::fvec3(E.m_X, E.m_Y, E.m_Z) * (An / Sn / Dt); const auto W = b3Body_GetAngularVelocity(Bd);
                                    const xmath::fvec3 Dw = (Wt - xmath::fvec3(W.x, W.y, W.z)) * (w * s_Pin[3]);     // (PuppetMaster: no distance falloff on the turn)
                                    b3Body_SetAngularVelocity(Bd, b3Vec3{ W.x + Dw.m_X, W.y + Dw.m_Y, W.z + Dw.m_Z });
                                }
                            }
                    }
                    {   // PIN DRIVE (2026-12-03, Unreal's UPhysicalAnimationComponent in world space, PhysicalAnimationComponent.cpp:377-503): every
                        // body (the held root aside) gets its own motor joint to a static anchor whose frame is the body's target, a spring in
                        // position and in turn, both capped - solved implicitly in the step with the contacts, not a velocity change before it.
                        // It breaks like the PIN: the caps scale with m_PinMlp (0 on a hit, regained at XLION_RAGDOLL_PIN_REGAIN /s).
                        // XLION_RAGDOLL_PIN_DRIVE=hz,zeta,force,torque: hertz and damping ratio against the body's own mass, force cap x the body's
                        // m g, torque cap x m g x 1 m. Unset or hz 0: off. (No gravity term: like Unreal, the spring sags g / w^2.)
                        static const std::array<float, 4> s_PD = [] { std::array<float, 4> v{ 0, 1, 0, 0 }; if (const char* e = xanimation::Env("XLION_RAGDOLL_PIN_DRIVE"); e && *e) std::sscanf(e, "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]); return v; }();
                        auto& Bodies = R.m_Runtime.m_Box.m_Bodies;
                        if (s_PD[0] > 0 && Bodies.size() == Cur.size())
                        {
                            if (R.m_PinDrive.size() != Bodies.size()) R.m_PinDrive.resize(Bodies.size());
                            static bool s_bSaid = false;
                            if (!s_bSaid) { s_bSaid = true; std::printf("[Ragdoll] pin drive (world space, per body): %.1f Hz zeta %.2f, force cap %.2f x m g, torque cap %.2f x m g x 1 m, breaks with the pin\n", s_PD[0], s_PD[1], s_PD[2], s_PD[3]); std::fflush(stdout); }
                            for (std::size_t b = R.m_bTrackSupported ? 1 : 0; b < Cur.size(); ++b)
                            {
                                auto& J = R.m_PinDrive[b]; const auto Id = Bodies[b];
                                const b3Transform Tf{ xanimation::ToB3(Cur[b].m_P), xanimation::ToB3(Cur[b].m_Q) };
                                if (!b3Joint_IsValid(J.m_Joint))
                                {
                                    b3BodyDef AD = b3DefaultBodyDef(); J.m_Anchor = b3CreateBody(b3Body_GetWorld(Id), &AD);
                                    b3MotorJointDef JD = b3DefaultMotorJointDef();
                                    JD.base.bodyIdA = J.m_Anchor; JD.base.bodyIdB = Id; JD.base.localFrameA = Tf; JD.base.localFrameB = { { 0, 0, 0 }, { { 0, 0, 0 }, 1 } };
                                    JD.maxVelocityForce = 0; JD.maxVelocityTorque = 0;
                                    JD.linearHertz = s_PD[0]; JD.linearDampingRatio = s_PD[1]; JD.angularHertz = s_PD[0]; JD.angularDampingRatio = s_PD[1];
                                    J.m_Joint = b3CreateMotorJoint(b3Body_GetWorld(Id), &JD); J.m_Body = int(b);
                                }
                                const float mg = b3Body_GetMass(Id) * 9.81f;
                                b3Joint_SetLocalFrameA(J.m_Joint, Tf);
                                b3MotorJoint_SetMaxSpringForce(J.m_Joint, s_PD[2] * mg * R.m_PinMlp);
                                b3MotorJoint_SetMaxSpringTorque(J.m_Joint, s_PD[3] * mg * R.m_PinMlp);
                            }
                        }
                    }
                    R.m_StepUsedBefore = Prev; R.m_StepDt = Dt; R.m_TrackPrev = Prev; R.m_StepPrev = Cur; R.m_TrackTarget = std::move(Cur);
                }
                if (R.m_bTrackSupported && !R.m_TrackTarget.empty() && !R.m_Runtime.m_Box.m_Bodies.empty() && Dt > 0)
                    R.HoldRoot(R.m_TrackTarget[0], Dt);
                if (R.m_RootAssist > 0 && !R.m_bTrackSupported && !R.m_TrackTarget.empty() && !R.m_Runtime.m_Box.m_Bodies.empty() && Dt > 0)
                {   // the root assist: a critically damped spring (1.5 Hz) of the root body toward the animated root, force and torque capped
                    const auto Bd = R.m_Runtime.m_Box.m_Bodies[0]; float M = 0; for (const auto& B : R.m_Graph.m_Bodies) M += B.m_Mass;
                    const auto T = R.m_TrackTarget[0]; const auto C = b3Body_GetPosition(Bd); const auto V = b3Body_GetLinearVelocity(Bd); const auto W = b3Body_GetAngularVelocity(Bd);
                    const float w = 2 * 3.14159265f * 1.5f, k = M * w * w, d = 2 * M * w, Cap = R.m_RootAssist * M * 9.81f;
                    xmath::fvec3 F((T.m_P.m_X - C.x) * k - V.x * d, (T.m_P.m_Y - C.y) * k - V.y * d, (T.m_P.m_Z - C.z) * k - V.z * d);
                    const float Fn = F.Length(); if (Fn > Cap) F = F * (Cap / Fn);
                    const auto Q = b3Body_GetRotation(Bd); const xmath::fquat Qb(Q.v.x, Q.v.y, Q.v.z, Q.s); auto E = (T.m_Q * Qb.ConjugateCopy()).NormalizeCopy(); if (E.m_W < 0) E = xmath::fquat(-E.m_X, -E.m_Y, -E.m_Z, -E.m_W);
                    const float I = M * 0.05f, kr = I * w * w, dr = 2 * I * w, TCap = Cap * 0.3f;
                    xmath::fvec3 Tq(2 * E.m_X * kr - W.x * dr, 2 * E.m_Y * kr - W.y * dr, 2 * E.m_Z * kr - W.z * dr); const float Tn = Tq.Length(); if (Tn > TCap) Tq = Tq * (TCap / Tn);
                    b3Body_ApplyForceToCenter(Bd, b3Vec3{ F.m_X, F.m_Y, F.m_Z }, true); b3Body_ApplyTorque(Bd, b3Vec3{ Tq.m_X, Tq.m_Y, Tq.m_Z }, true);
                    R.m_AssistSum += F.Length() / (M * 9.81f); ++R.m_AssistN;
                }
                if ((R.m_pPose || R.m_pClip) && Dt > 0) { R.StepPoseGoal(Dt); R.StepClipTrack(Dt); continue; }     // (pose-goal mode: the student's targets before each step)
                if (R.m_bWalk && R.m_Gait.Ready() && !R.m_bTrackSupported && Dt > 0)
                {   // (gait mode: its targets, strengths and torques before each step)
                    R.m_Gait.Before(R.m_Runtime.m_Box, R.m_Graph, R.m_Runtime.m_Cur, std::isnan(R.m_WalkHeading) ? R.m_Gait.Heading() : R.m_WalkHeading, R.m_WalkVel, Dt, R.m_TrackGain);
                    continue;
                }
                if (R.m_TrackGravityFF <= 0 || R.m_bTrackSupported || R.m_TrackTarget.empty() || !R.m_Balancer.Ready()) continue;
                if (!R.m_BalAnim.empty() && Dt > 0)     // (E66: the balancer each physics step - its targets from the animation's, its clock the physics')
                {
                    auto Cur = R.m_BalAnim;
                    R.m_Balancer.Targets(R.m_Runtime.m_Box, R.m_Runtime.m_Cur, Cur, Dt);
                    if (R.m_Balancer.Steps() != R.m_BalSteps) { R.m_BalSteps = R.m_Balancer.Steps(); std::printf("[Balance] step %d\n", R.m_BalSteps); std::fflush(stdout); }
                    if (R.m_BalPrev.size() != Cur.size()) R.m_BalPrev = Cur;
                    R.m_TrackPrev = R.m_BalPrev; R.m_BalPrev = Cur;
                    R.m_Balancer.BeforeStep(R.m_Runtime.m_Box, R.m_Runtime.m_Cur);
                    xanimation::SetTrackingTargets(R.m_Runtime.m_Box, R.m_Graph, Cur, R.m_TrackGain, R.m_TrackDamping, R.m_TrackPrev, Dt, R.m_TrackFF, 9.81f, R.m_TrackTone);
                    R.m_Balancer.AfterTracking(R.m_Runtime.m_Box, R.m_Runtime.m_Cur, Cur);
                    R.m_TrackTarget = std::move(Cur);
                    continue;
                }
                R.m_Balancer.BeforeStep(R.m_Runtime.m_Box, R.m_Runtime.m_Cur);      // (the feet's pressure centres and the gravity feed-forward)
            }
        }

        void UpdateSubSteps(void) noexcept
        {
            int n = 4;
            for (const auto& p : m_Ragdolls) n = std::max(n, p->m_SubSteps);
            m_Backend.m_SubSteps = n;
        }

        system(xecs::game_mgr::instance& GameMgr) noexcept : xecs::system::instance(GameMgr) {}

        void OnCreate(void) noexcept
        {
            // The game this world belongs to (the user data of the game manager) keeps the live physics: cross-module callers
            // (xlioncore_physics_api.h's exported functions, compiled into THIS DLL, so same-module access to m_Backend's
            // non-exported methods) reach it through Game.m_pPhysics.
            if (auto* pGame = game::From(getGameMgr())) pGame->m_pPhysics = this;
        }

        void OnDestroy(void) noexcept
        {
            if (auto* pGame = game::From(getGameMgr()); pGame && pGame->m_pPhysics == this)
                pGame->m_pPhysics = nullptr;
        }

        static b3BodyType ResolveBodyType(const physics_dynamics* pDyn, bool bIsStatic) noexcept
        {
            if (pDyn) return b3_dynamicBody;
            return bIsStatic ? b3_staticBody : b3_kinematicBody;
        }

        // PhysicsMaterial assets, read from the project once per world (descriptor-only resources).
        const material::descriptor& getMaterial( const material::ref& Ref ) noexcept
        {
            const std::uint64_t Key = Ref.m_Instance.m_Value;
            if( auto It = m_Materials.find(Key); It != m_Materials.end() ) return It->second;
            return m_Materials.emplace( Key, material::Load( getGameMgr().m_SceneMgr.m_ProjectPath, Key ) ).first->second;
        }

        // Called once per entity by body_builder, while the entity is being created: the body, then
        // every shape, then - for a dynamic body - the PhysicsDynamics values as the body's starting state:
        //   Mass             the mass authority (shape densities only shape the inertia),
        //   Linear/Angular   the initial velocities (the body leaves the spawn point already moving/spinning),
        //   Force/Torque     stay in the component: OnUpdate applies them before the first Step and then
        //                    clears them, so they push on the very first simulated tick without the
        //                    builder having to (and without applying them twice).
        void CreateBody
        ( xecs::component::entity Entity, xlioncore::transform& T, const physics_body_properties& BodyProps
        , std::span<const shape_params> Shapes, physics_body& Body, b3BodyType ResolvedType, const physics_dynamics* pDyn
        ) noexcept
        {
            body_create_params Params;
            Params.m_Type           = ResolvedType;
            Params.m_LinearDamping  = BodyProps.m_LinearDamping;
            Params.m_AngularDamping = BodyProps.m_AngularDamping;
            Params.m_EnableSleep    = BodyProps.m_EnableSleep;
            Params.m_IsBullet       = BodyProps.m_EnableContinuousCollision;
            if (pDyn)                                                           // only a dynamic body has anything to constrain
                Params.m_Locks = { pDyn->m_ConstraintsTranslationX, pDyn->m_ConstraintsTranslationY, pDyn->m_ConstraintsTranslationZ
                                 , pDyn->m_ConstraintsRotationX, pDyn->m_ConstraintsRotationY, pDyn->m_ConstraintsRotationZ };
            Params.m_Position       = T.m_Position;
            Params.m_Rotation       = T.m_Rotation;
            Params.m_UserData       = Entity.m_Value;

            Body.m_BodyId = m_Backend.CreateBody(Params);
            for( auto& Shape : Shapes )
                m_Backend.AddShape( Body.m_BodyId, Shape );

            const float Mass = pDyn ? pDyn->m_Mass : 0.0f;
            if( ResolvedType == b3_dynamicBody )
            {
                if( Mass > 0.0f ) m_Backend.SetMass( Body.m_BodyId, Mass );

                if( pDyn )
                {
                    m_Backend.SetLinearVelocity ( Body.m_BodyId, pDyn->m_LinearVelocity );
                    m_Backend.SetAngularVelocity( Body.m_BodyId, pDyn->m_AngularVelocity );
                }
            }

            Body.m_CachedBodyType    = ResolvedType;
            Body.m_CachedMass        = Mass;
            Body.m_CachedConstraints = pDyn ? pDyn->constraintBits() : 0;

            T.m_DirtyToPhysics = 0;
        }

        std::unordered_map<std::uint64_t, material::descriptor> m_Materials;

        // Called by destroy_notify::OnNotify. The actual DestroyBody can't happen synchronously here -
        // something else may still be mid-Foreach over this same archetype at that exact moment (direct
        // user caution: "someone may have a pointer or something to the Box3D object") - so it's queued
        // and drained at two safe points instead: right before this system's own Step() (OnUpdate,
        // below - guarantees a same-frame-or-earlier kill never gets one more simulated tick, without
        // needing an immediate Disable() first - see this file's own history for why that was dropped),
        // and again in OnPostStructuralChanges as a same-frame catch for anything queued after Step()
        // already ran (the readback loop below, or a later system). MakeBodyUnqueryable happens
        // synchronously right here regardless - best-effort, so a raycast/overlap query issued in the
        // gap before the real destroy doesn't match a logically-dead entity (see its own comment).
        void QueueDestroy(b3BodyId Id) noexcept
        {
            m_Backend.MakeBodyUnqueryable(Id);
            m_PendingDestroy.push_back(Id);
        }

        void DrainPendingDestroy(void) noexcept
        {
            for (auto Id : m_PendingDestroy)
                m_Backend.DestroyBody(Id);
            m_PendingDestroy.clear();
        }

        // The direct-call escape hatch for a dynamic body: OnUpdate's per-frame loop deliberately never
        // looks at a dynamic body's Dirty flag (see its own comment) - a live dynamic body is physics-
        // authoritative, and this project's own contract is "call the physics system directly if you
        // really want to move one," not "poke the ECS field and hope something notices." This is that
        // direct call - used today by xscene's TeleportDynamicIfPlaying (an editor-only feature: a
        // gizmo/Inspector edit on a dynamic entity while Playing is a deliberate human action, not
        // gameplay code, so the editor is the caller here, not OnUpdate). Zeros velocity because a
        // teleport has no implied motion - the same semantic every other engine's equivalent API uses
        // (Unity's Rigidbody.position setter, Unreal's SetActorLocation on a simulating body).
        void TeleportBody(physics_body& Body, const xmath::fvec3& Position, const xmath::fquat& Rotation) noexcept
        {
            if (B3_IS_NULL(Body.m_BodyId)) return;
            m_Backend.SetTransform(Body.m_BodyId, Position, Rotation);
            m_Backend.SetLinearVelocity(Body.m_BodyId, xmath::fvec3::fromZero());
            m_Backend.SetAngularVelocity(Body.m_BodyId, xmath::fvec3::fromZero());
            // Confirmed live: a settled, sleeping crate teleported to mid-air just sat there forever -
            // SetTransform repositions a sleeping body without waking it, so nothing then integrates
            // it, teleported or not.
            m_Backend.SetAwake(Body.m_BodyId, true);
        }

        void OnPostStructuralChanges(void) noexcept
        {
            DrainPendingDestroy();
        }

        // What the step just taken says about sensors, to the game as events (see sensor_begin_event). Sent here, outside any Foreach: a handler may create or destroy entities.
        void SendSensorEvents(void) noexcept
        {
            m_Backend.DrainSensorEvents(m_SensorBegin, m_SensorEnd);
            for (const auto& Touch : m_SensorBegin)
                getGameMgr().SendGlobalEvent<sensor_begin_event>(Touch);
            for (const auto& Touch : m_SensorEnd)
                getGameMgr().SendGlobalEvent<sensor_end_event>(Touch);

            // The same for the solid contacts of the shapes that asked (see contact_begin_event).
            m_Backend.DrainContactEvents(m_ContactBegin, m_ContactEnd, m_ContactHit);
            if (m_HitsUnread.size() < 4096) m_HitsUnread.insert(m_HitsUnread.end(), m_ContactHit.begin(), m_ContactHit.end());     // (ponytail: a frame past 4096 hits drops the rest)
            for (const auto& Touch : m_ContactBegin)
                getGameMgr().SendGlobalEvent<contact_begin_event>(Touch);
            for (const auto& Hit : m_ContactHit)
                getGameMgr().SendGlobalEvent<contact_hit_event>(Hit);
            for (const auto& Touch : m_ContactEnd)
                getGameMgr().SendGlobalEvent<contact_end_event>(Touch);
        }

        static bool TraceEnabled(void) noexcept
        {
            static const bool s_bTrace = []
            {
#if defined(_MSC_VER)
                char* p = nullptr; std::size_t n = 0;
                const bool b = _dupenv_s(&p, &n, "XLION_PHYSICS_TRACE") == 0 && p && *p && *p != '0';
                std::free(p);
                return b;
#else
                const char* p = std::getenv("XLION_PHYSICS_TRACE");
                return p && *p && *p != '0';
#endif
            }();
            return s_bTrace;
        }
        // Makes the joints whose two bodies exist and that have none yet (or lost theirs with a body), and remakes the ones whose authored values
        // changed (see physics_joint). A connected body that is not there (yet) leaves the joint unmade: never silently a joint to the world.
        // ponytail: a joint component removed while its body lives keeps its Box3D joint until the body goes; add a notify if that is ever needed.
        void SyncJoints(void) noexcept
        {
            xecs::query::instance Query;
            Query.m_Must.AddFromComponents< xlioncore::transform, physics_body, physics_joint >();
            auto& GameMgr = getGameMgr();
            auto  Set     = Search(Query);
            Foreach(Set, [&](const xecs::component::entity& Entity, const xlioncore::transform& T, const physics_body& Body, physics_joint& J) noexcept
            {
                if (Entity.isZombie() || B3_IS_NULL(Body.m_BodyId) || J.m_bBroken) return;
                const bool bAlive = B3_IS_NON_NULL(J.m_JointId) && b3Joint_IsValid(J.m_JointId);
                const auto Hash   = J.Hash();
                if (bAlive && Hash == J.m_BuiltHash) return;
                if (bAlive) { b3DestroyJoint(J.m_JointId, true); J.m_JointId = b3_nullJointId; }

                b3BodyId Other = b3_nullBodyId;
                if (J.m_ConnectedBody.isValid())
                {
                    if (!GameMgr.m_ComponentMgr.isEntityValid(J.m_ConnectedBody))
                    {
                        if (J.m_BuiltHash != Hash) std::printf("[Physics] joint of entity 0x%llX waits: its ConnectedBody 0x%llX is not an entity of this world\n", static_cast<unsigned long long>(Entity.m_Value), static_cast<unsigned long long>(J.m_ConnectedBody.m_Value)), std::fflush(stdout);
                        J.m_BuiltHash = Hash;       // (said once)
                        return;
                    }
                    const auto* pOther = GetComponentPtr<physics_body>(GameMgr, J.m_ConnectedBody);
                    if (!pOther || B3_IS_NULL(pOther->m_BodyId) || !b3Body_IsValid(pOther->m_BodyId)) return;
                    Other = pOther->m_BodyId;
                }
                else Other = m_Backend.Ground();

                J.m_JointId   = CreateJoint(m_Backend.World(), J, Body.m_BodyId, Other, T.m_Scale);
                J.m_BuiltHash = Hash; J.m_Age = 0;
                std::printf("[Physics] joint made: entity 0x%llX kind %d to %s0x%llX\n", static_cast<unsigned long long>(Entity.m_Value), int(J.m_Kind)
                    , J.m_ConnectedBody.isValid() ? "entity " : "the world ", static_cast<unsigned long long>(J.m_ConnectedBody.m_Value));
                std::fflush(stdout);
                m_Backend.SetAwake(Body.m_BodyId, true);
            });
        }

        void OnUpdate(void) noexcept
        {
            static int s_Tick = 0;
            ++s_Tick;
            const bool bLog = (s_Tick <= 3) || ((s_Tick % 60) == 0);

            xecs::query::instance Query;
            Query.m_Must.AddFromComponents< xlioncore::transform, physics_body >();
            Query.m_NoneOf.AddFromComponents< xlioncore::static_tag, xecs::component::parent >();
            auto S = Search(Query);

            // The bodies that ask to be drawn between the fixed steps (see render_transform): the pose before each step is kept for the render.
            xecs::query::instance RenderQuery;
            RenderQuery.m_Must.AddFromComponents< xlioncore::transform, physics_body, xlioncore::render_transform >();
            RenderQuery.m_NoneOf.AddFromComponents< xlioncore::static_tag, xecs::component::parent >();
            auto RS = Search(RenderQuery);

            int nEnt = 0, nNull = 0, nDyn = 0, nKin = 0, nHasDynComp = 0;
            float yMin = 1e9f, yMax = -1e9f;
            float yFirstDyn = -999.f;

            // The fixed steps the game's time says are due this frame (see game_time): the world takes exactly that many, and the systems
            // connected to this one run around each of them (Before Step: they push on the bodies, After Step: they read what happened).
            const auto* pGame = game::From(getGameMgr());
            const int   nSteps = pGame ? pGame->m_Time.m_FixedSteps : 0;
            if (nSteps > 0) SyncJoints();
            for (int Step = 0; Step < nSteps; ++Step)
            {
                RunConnector(0);
                nEnt = nNull = nDyn = nKin = nHasDynComp = 0;
                Foreach(S, [&]( const xecs::component::entity& Entity
                              , physics_body& Body
                              , physics_dynamics* pDyn ) noexcept
                {
                    // A sibling killed earlier in THIS SAME pass (a future physics-driven-kill feature,
                    // e.g. culling) is still zombie, not yet reclaimed - S was snapshotted before this
                    // Foreach started. Nothing to do for something already dead: don't recreate, don't
                    // apply forces.
                    if (Entity.isZombie()) return;

                    ++nEnt;
                    if (pDyn) ++nHasDynComp;

                    const b3BodyType ResolvedType = ResolveBodyType(pDyn, false);   // never static here - excluded from this query

                    if (ResolvedType == b3_dynamicBody) ++nDyn;
                    else ++nKin;

                    // No body = its builder never ran (or failed) - nothing here can create one, the
                    // builder components it would need are gone. See body_builder.
                    if (B3_IS_NULL(Body.m_BodyId))
                    {
                        ++nNull;
                        return;
                    }

                    // Static demotion while Playing, or physics_dynamics added/removed.
                    if (Body.m_CachedBodyType != ResolvedType)
                    {
                        m_Backend.SetBodyType(Body.m_BodyId, ResolvedType);
                        if (ResolvedType == b3_dynamicBody) m_Backend.SetMass(Body.m_BodyId, pDyn->m_Mass);
                        m_Backend.SetAwake(Body.m_BodyId, true);
                        Body.m_CachedBodyType = ResolvedType;
                        Body.m_CachedMass     = pDyn ? pDyn->m_Mass : 0.0f;
                    }

                    if (pDyn && B3_IS_NON_NULL(Body.m_BodyId) && ResolvedType == b3_dynamicBody)
                    {
                        // Constraints are live: a change made while playing reaches the body at once.
                        if (const std::uint8_t Bits = pDyn->constraintBits(); Bits != Body.m_CachedConstraints)
                        {
                            m_Backend.SetMotionLocks(Body.m_BodyId, Bits);
                            m_Backend.SetAwake(Body.m_BodyId, true);
                            Body.m_CachedConstraints = Bits;
                        }
                        if (pDyn->m_Force.m_X != 0.0f || pDyn->m_Force.m_Y != 0.0f || pDyn->m_Force.m_Z != 0.0f)
                            m_Backend.ApplyForceToCenter(Body.m_BodyId, pDyn->m_Force);
                        if (pDyn->m_Torque.m_X != 0.0f || pDyn->m_Torque.m_Y != 0.0f || pDyn->m_Torque.m_Z != 0.0f)
                            m_Backend.ApplyTorque(Body.m_BodyId, pDyn->m_Torque);
                        pDyn->m_Force  = {};
                        pDyn->m_Torque = {};
                    }
                });

                // Editor/gameplay Dirty pose pushes: a dynamic body ignores these entirely (direct user
                // decision - a live body is physics-authoritative; a caller that really wants to move one
                // calls the physics system directly, see TeleportBody/xscene's TeleportDynamicIfPlaying) -
                // scoped out at the QUERY level (none_of<physics_dynamics>), not a runtime check, so a scene with
                // many dynamic crates never pays even one branch for this per entity, per frame. Only
                // entities visited here are guaranteed kinematic (not static - excluded already; not
                // dynamic - excluded here) by construction.
                {
                    xecs::query::instance DirtyQuery;
                    DirtyQuery.m_Must.AddFromComponents<xlioncore::transform, physics_body>();
                    DirtyQuery.m_NoneOf.AddFromComponents<xlioncore::static_tag, physics_dynamics, xecs::component::parent>();
                    auto DirtySet = Search(DirtyQuery);

                    Foreach(DirtySet, [&](const xecs::component::entity& Entity, xlioncore::transform& T, physics_body& Body) noexcept
                    {
                        if (Entity.isZombie()) return;
                        if (B3_IS_NULL(Body.m_BodyId)) return;   // not created yet this frame - the main pass above will
                        if (!T.m_DirtyToPhysics) return;

                        m_Backend.SetTransform(Body.m_BodyId, T.m_Position, T.m_Rotation);
                        T.m_DirtyToPhysics = 0;
                    });
                }

                // Drain anything queued for destroy since the last drain - including by this very Foreach,
                // if a future feature has physics kill an entity reactively - strictly before Step(), so a
                // same-frame-or-earlier kill never gets one more simulated tick. See QueueDestroy's comment.
                DrainPendingDestroy();

                // The pose the world is in before this step, for the bodies that are drawn between steps (see render_transform).
                Foreach(RS, [&](const xecs::component::entity& Entity, const physics_body& Body, xlioncore::render_transform& R) noexcept
                {
                    if (Entity.isZombie() || B3_IS_NULL(Body.m_BodyId)) return;
                    R.m_PrevPosition = m_Backend.GetPosition(Body.m_BodyId);
                    R.m_PrevRotation = m_Backend.GetRotation(Body.m_BodyId);
                });

                ApplyHits();
                StepCharacters(pGame);
                StepPingPong(pGame->m_Time.m_FixedDeltaTime);
                ApplySupport(pGame->m_Time.m_FixedDeltaTime);
                for (auto& p : m_Ragdolls) p->RecordBeforeStep();
                m_Backend.Step(pGame->m_Time.m_FixedDeltaTime);
                for (auto& p : m_Ragdolls)      // (gait mode: its step clock and touchdown read the bodies before the capture, the contacts after the step)
                    if (p->m_bWalk && p->m_Gait.Ready() && !p->m_bTrackSupported && p->m_Gait.After(p->m_Runtime.m_Box, p->m_Graph, p->m_Runtime.m_Cur, pGame->m_Time.m_FixedDeltaTime))
                        { ++p->m_WalkSteps; if (p->m_WalkSteps <= 3 || p->m_WalkSteps % 10 == 0) { const auto& H = p->m_Runtime.m_Cur[0].m_P; std::printf("[Gait] step %d: hips %.2f %.2f %.2f, heading asked %.0f walked %.0f deg, speed asked %.2f (%.2f %.2f)\n", p->m_WalkSteps, H.m_X, H.m_Y, H.m_Z, p->m_WalkHeading * 57.29578f, p->m_Gait.Heading() * 57.29578f, std::hypot(p->m_WalkVel.m_X, p->m_WalkVel.m_Z), p->m_WalkVel.m_X, p->m_WalkVel.m_Z); std::fflush(stdout); } }
                for (auto& p : m_Ragdolls) { xanimation::CaptureRagdoll(p->m_Runtime); p->MeasureTracking(); p->RecordAfterStep(); }
                {   // XLION_STEP_BODIES=1 (2026-12-05, Tomas: "vibrations out of control"; the sensor must not lie): every ragdoll body's position and its
                    // target, RIGHT AFTER each physics step (the per-frame [BoneTrace] reads them at render time: a frame sometimes saw a step twice or
                    // not at all, which read as 40 m/s^2 of fake shaking). vib_metric.py reads these lines first
                    static const bool s_StepBodies = [] { const char* e = std::getenv("XLION_STEP_BODIES"); return e && *e == '1'; }();
                    static unsigned s_Step = 0; ++s_Step;
                    if (s_StepBodies)
                        for (auto& p : m_Ragdolls)
                        {
                            const auto& Cu = p->m_Runtime.m_Cur; const auto& Tg = p->m_TrackTarget;
                            std::string L; L.reserve(64 * Cu.size()); char Buf[96];
                            std::snprintf(Buf, sizeof(Buf), "[StepBodies] %u %.4f", s_Step, pGame->m_Time.m_FixedDeltaTime); L += Buf;
                            for (std::size_t b = 0; b < Cu.size(); ++b)
                            {
                                const bool bT = b < Tg.size();
                                std::snprintf(Buf, sizeof(Buf), " | %d %.4f %.4f %.4f %.4f %.4f %.4f", int(b), Cu[b].m_P.m_X, Cu[b].m_P.m_Y, Cu[b].m_P.m_Z,
                                    bT ? Tg[b].m_P.m_X : 0.0f, bT ? Tg[b].m_P.m_Y : 0.0f, bT ? Tg[b].m_P.m_Z : 0.0f);
                                L += Buf;
                            }
                            std::printf("%s%c", L.c_str(), 10);
                        }
                }
                SendSensorEvents();
                RunConnector(1);
            }

            // A frame without a fixed step changed nothing in the world: reading the poses back then would overwrite what was edited since
            // the last step (an edit reaches the body in the next step's Dirty push, above).
            if (nSteps > 0)
            Foreach(S, [&]( xlioncore::transform& T
                          , physics_body& Body
                          , physics_dynamics* pDyn ) noexcept
            {
                if (B3_IS_NULL(Body.m_BodyId)) return;

                T.m_Position = m_Backend.GetPosition(Body.m_BodyId);
                T.m_Rotation = m_Backend.GetRotation(Body.m_BodyId);

                if (T.m_Position.m_Y < yMin) yMin = T.m_Position.m_Y;
                if (T.m_Position.m_Y > yMax) yMax = T.m_Position.m_Y;
                if (yFirstDyn < -900.f && Body.m_CachedBodyType == b3_dynamicBody)
                    yFirstDyn = T.m_Position.m_Y;

                if (pDyn && Body.m_CachedBodyType == b3_dynamicBody)
                {
                    pDyn->m_LinearVelocity  = m_Backend.GetLinearVelocity(Body.m_BodyId);
                    pDyn->m_AngularVelocity = m_Backend.GetAngularVelocity(Body.m_BodyId);
                }
            });

            if (bLog && nSteps > 0)
            {
                std::printf("[Physics] tick=%d ents=%d hasDyn=%d types(d/k)=%d/%d null=%d yRange=[%.3f,%.3f] yDyn0=%.3f pendingDestroy=%zu\n"
                    , s_Tick, nEnt, nHasDynComp, nDyn, nKin, nNull
                    , (yMin > 1e8f ? 0.f : yMin), (yMax < -1e8f ? 0.f : yMax), yFirstDyn, m_PendingDestroy.size()
                    );
                std::fflush(stdout);
                // XLION_PHYSICS_TRACE=1 (any value but 0): one more line per simulated body on the logged ticks - which body is where.
                if (TraceEnabled())
                {
                    Foreach(S, [&]( const xecs::component::entity& Entity, const xlioncore::transform& T, const physics_body& Body ) noexcept
                    {
                        if (B3_IS_NULL(Body.m_BodyId)) return;
                        const auto V = m_Backend.GetLinearVelocity(Body.m_BodyId);
                        std::printf("[Physics]   body entity=0x%llX type=%d pos=(%.3f,%.3f,%.3f) velY=%.3f\n"
                            , static_cast<unsigned long long>(Entity.m_Value), static_cast<int>(Body.m_CachedBodyType)
                            , T.m_Position.m_X, T.m_Position.m_Y, T.m_Position.m_Z, V.m_Y );
                    });
                    std::fflush(stdout);
                }
            }
        }
    };

    // Hands an entity's physics builder components to Box3D while the entity is being created (see
    // doc/xecs_builder_components.md). Runs once per entity; the builder components are dropped
    // right after, so Box3D (through physics_body's handle) is the only owner of this data.
    struct body_builder : xecs::system::instance
    {
        constexpr static auto typedef_v = xecs::system::type::builder{ .m_pName = "Physics Body Builder" };

        using xecs::system::instance::instance;

        void operator()( const xecs::component::entity&   Entity
                       , xlioncore::transform&             T
                       , const physics_body_properties&    BodyProps
                       , physics_body&                     Body
                       , const physics_collider_box*       pBoxes
                       , const physics_collider_sphere*    pSpheres
                       , const physics_collider_capsule*   pCapsules
                       , const physics_collider_cylinder*  pCylinders
                       , const physics_collider_mesh*      pMeshes
                       , const physics_dynamics*           pDyn ) noexcept
        {
            auto&            Physics  = getSystem<system>();
            const b3BodyType Type     = system::ResolveBodyType( pDyn, hasComponents<xlioncore::static_tag>(Entity) );
            const bool       bDynamic = (Type == b3_dynamicBody);

            std::vector<shape_params> Shapes;

            // What every collider shape shares: the material, the body's collision filter, the sensor and contact-event flags.
            const auto Add = [&]( shape_params::kind Kind, const material::ref& MaterialRef, bool bIsSensor, bool bContactEvents
                                , const xmath::fvec3& Center, const xmath::fquat& Orientation ) -> shape_params&
            {
                const auto& Material = Physics.getMaterial( MaterialRef );

                shape_params& S = Shapes.emplace_back();
                S.m_Kind          = Kind;
                S.m_LocalPosition = Center * T.m_Scale;
                S.m_LocalRotation = Orientation;
                S.m_Density       = bDynamic ? Material.m_Density : 0.0f;
                S.m_Friction      = Material.m_Friction;
                S.m_Restitution   = Material.m_Restitution;
                S.m_SurfaceVelocity = Material.m_SurfaceVelocity;
                S.m_CategoryBits  = BodyProps.m_CategoryBits;
                S.m_MaskBits      = BodyProps.m_MaskBits;
                S.m_GroupIndex    = BodyProps.m_GroupIndex;
                S.m_IsSensor      = bIsSensor;
                S.m_ContactEvents = bContactEvents;
                return S;
            };

            // Scaling rules live in collider_scale (xlioncore_physics_collider.h) - shared with the editor tools.
            if( pBoxes )
                for( auto& Box : pBoxes->m_Boxes )
                    Add( shape_params::kind::BOX, Box.m_Material, Box.m_IsSensor, Box.m_ContactEvents, Box.m_Center, Box.m_Orientation ).m_HalfExtents = Box.m_Size * T.m_Scale * 0.5f;

            if( pSpheres )
                for( auto& Sphere : pSpheres->m_Spheres )
                    Add( shape_params::kind::SPHERE, Sphere.m_Material, Sphere.m_IsSensor, Sphere.m_ContactEvents, Sphere.m_Center, xmath::fquat::fromIdentity() ).m_Radius = collider_scale::Sphere( Sphere, T.m_Scale );

            if( pCapsules )
                for( auto& Capsule : pCapsules->m_Capsules )
                {
                    const auto Size = collider_scale::Capsule( Capsule, T.m_Scale );
                    auto& S = Add( shape_params::kind::CAPSULE, Capsule.m_Material, Capsule.m_IsSensor, Capsule.m_ContactEvents, Capsule.m_Center, Capsule.m_Orientation );
                    S.m_Radius     = Size.m_Radius;
                    S.m_HalfHeight = Size.m_HalfSpine;
                }

            if( pCylinders )
                for( auto& Cylinder : pCylinders->m_Cylinders )
                {
                    const auto Size = collider_scale::Cylinder( Cylinder, T.m_Scale );
                    auto& S = Add( shape_params::kind::CYLINDER, Cylinder.m_Material, Cylinder.m_IsSensor, Cylinder.m_ContactEvents, Cylinder.m_Center, Cylinder.m_Orientation );
                    S.m_Radius     = Size.m_Radius;
                    S.m_HalfHeight = Size.m_HalfHeight;
                }

            // Meshes (plan 13.3): the geometry's LOD 0 triangles, one collision mesh per geometry shared by every body; Box3D collides with a mesh
            // only on a static body
            if( pMeshes )
                for( auto& Mesh : pMeshes->m_Meshes )
                {
                    if( Type != b3_staticBody )
                    {
                        std::printf("[Physics] WARNING: entity 0x%llX: a mesh collider only collides on a static body (add the Static tag) - left out\n", static_cast<unsigned long long>(Entity.m_Value));
                        std::fflush(stdout);
                        continue;
                    }
                    const std::uint64_t Key = Mesh.m_Geom.m_Instance.m_Value;
                    const b3MeshData* pMesh = nullptr;
                    if( Key && !Physics.m_Backend.HasMesh(Key) )
                    {
                        auto* pGeom = static_cast<const xgeom_static::geom*>(xlioncore::resources::GetResource(geom_static_type_guid_v.m_Value, Key));
                        if( pGeom )
                        {
                            std::vector<std::array<float, 3>> Pos; std::vector<std::uint32_t> Tri;
                            xgeom_static::LOD0Triangles(*pGeom, Pos, Tri);
                            pMesh = Physics.m_Backend.Mesh(Key, Pos, Tri);
                            std::printf("[Physics] mesh collider: geometry 0x%llX, %zu vertices, %zu triangles%s\n", static_cast<unsigned long long>(Key), Pos.size(), Tri.size() / 3, pMesh ? "" : " - REFUSED (no triangles)");
                            std::fflush(stdout);
                        }
                    }
                    else if( Key ) pMesh = Physics.m_Backend.Mesh(Key, {}, {});
                    if( pMesh == nullptr )
                    {
                        std::printf("[Physics] WARNING: entity 0x%llX: its mesh collider's geometry is %s - left out\n", static_cast<unsigned long long>(Entity.m_Value), Key ? "not loaded or has no triangles" : "not set");
                        std::fflush(stdout);
                        continue;
                    }
                    auto& S = Add( shape_params::kind::MESH, Mesh.m_Material, false, Mesh.m_ContactEvents, xmath::fvec3{}, xmath::fquat::fromIdentity() );
                    S.m_pMesh = pMesh; S.m_MeshScale = T.m_Scale;
                }

            // A shape with no extent along some axis (a 0 in the Transform's Scale or in the collider's own size) touches nothing: a dynamic body made only
            // of such shapes falls through the ground forever (seen with a prefab whose root was saved with Scale 0,0,0). Such shapes are left out, and said
            // so; a body left without shapes is not created at all (the same as no collider, below).
            {
                constexpr float kMinExtent = 1e-4f;
                const auto IsDegenerate = [&]( const shape_params& S ) noexcept
                {
                    switch( S.m_Kind )
                    {
                    case shape_params::kind::BOX:      return !( (std::min)({ std::abs(S.m_HalfExtents.m_X), std::abs(S.m_HalfExtents.m_Y), std::abs(S.m_HalfExtents.m_Z) }) > kMinExtent );
                    case shape_params::kind::SPHERE:   return !( S.m_Radius > kMinExtent );
                    case shape_params::kind::CAPSULE:  return !( S.m_Radius > kMinExtent );
                    case shape_params::kind::CYLINDER: return !( S.m_Radius > kMinExtent && S.m_HalfHeight > kMinExtent );
                    case shape_params::kind::MESH:     return !( std::min({ std::abs(S.m_MeshScale.m_X), std::abs(S.m_MeshScale.m_Y), std::abs(S.m_MeshScale.m_Z) }) > kMinExtent );
                    default:                           return false;
                    }
                };
                const auto nBefore = Shapes.size();
                std::erase_if( Shapes, IsDegenerate );
                if( const auto nDropped = nBefore - Shapes.size(); nDropped )
                {
                    std::printf("[Physics] WARNING: entity 0x%llX: %zu collider shape(s) have zero size (Transform Scale %.3f,%.3f,%.3f) - left out\n"
                        , static_cast<unsigned long long>(Entity.m_Value), nDropped, T.m_Scale.m_X, T.m_Scale.m_Y, T.m_Scale.m_Z );
                    std::fflush(stdout);
                }
            }

            if( Shapes.empty() )
            {
                std::printf("[Physics] WARNING: entity 0x%llX has PhysicsBodyProperties but no usable collider - no body created\n", static_cast<unsigned long long>(Entity.m_Value));
                std::fflush(stdout);
                return;
            }

            Physics.CreateBody( Entity, T, BodyProps, Shapes, Body, Type, pDyn );
        }
    };

    // Tiny companion notify-system - physics::system itself can't ALSO be NOTIFY_DESTROY (a system's
    // typedef_v.id_v is one kind only). Fires synchronously, immediately, inside DestroyEntity itself
    // (xecs_archetype_inline.h) - BEFORE the entity is zombied or its pool slot freed, so the
    // component data read here is always still live and correct.
    struct destroy_notify : xecs::system::instance
    {
        constexpr static auto typedef_v = xecs::system::type::notify_destroy{ .m_pName = "Physics Destroy Notify" };
        using query = std::tuple< xecs::query::must< physics_body > >;

        destroy_notify(xecs::game_mgr::instance& GameMgr) noexcept : xecs::system::instance(GameMgr) {}

        void OnNotify(xecs::component::entity& Entity) noexcept
        {
            auto* pBody = GetComponentPtr<physics_body>(getGameMgr(), Entity);
            if (!pBody || B3_IS_NULL(pBody->m_BodyId)) return;
            if (auto* pOwner = findSystem<system>())
                pOwner->QueueDestroy(pBody->m_BodyId);
        }
    };
}

#endif // XLIONCORE_PHYSICS_SYSTEM_H
