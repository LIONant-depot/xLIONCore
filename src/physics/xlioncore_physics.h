#ifndef XLIONCORE_PHYSICS_H
#define XLIONCORE_PHYSICS_H
#pragma once

// Physics component organization (Box3D):
//   transform (existing, DirtyToPhysics/CoolDown) + physics_body_properties (SHARE: damping, sleep,
//   collision filter) + one or more collider components (xlioncore_physics_collider.h: Box, Sphere,
//   Capsule, Cylinder - shape, size, PhysicsMaterial, sensor) + physics_body (DATA UNIQUE runtime handle)
//   + physics_dynamics (DATA UNIQUE; Dynamic bodies only - mass/force/torque/vel readback).
// Body typing: has physics_dynamics => Dynamic; else xlioncore::static_tag => Static; else Kinematic
// (the default - see xlioncore_tags.h and ResolveBodyType in xlioncore_physics_system.h). Not a
// bool flag here anymore: static is a cross-cutting concept (rendering/navmesh/occlusion culling
// care about it too, not just physics), so it lives as its own tag component, not a
// physics_body_properties field.
// Mass lives only on physics_dynamics (authoritative); friction, restitution and density come from the
// PhysicsMaterial each collider shape references.
//
// SHARE keys: zero-init explicit pads (DemoShare lesson) so default HashBytes(sizeof(T)) is stable.
#include "dependencies/xECSV2/src/xecs.h"
#include "dependencies/xmath/source/xmath.h"
#include "../xlioncore_small_vector_xproperty.h"
#include "xlioncore_physics_material.h"
#include "xlioncore_physics_collider.h"
#include "xlioncore_physics_events.h"
#include "xlioncore_physics_joint.h"
#include "xlioncore_physics_character.h"
#include "plugins/xscript_module.plugin/source/Runtime/xscript_registration.h"
#include <box3d/box3d.h>
#include <cstdint>

namespace xlioncore::physics
{
    // Authored body flags + the collision filter every shape of the body uses. Explicit pads keep
    // the SHARE key (a hash of the raw bytes) stable.
    struct physics_body_properties
    {
        constexpr static auto typedef_v = xecs::component::type::share
        { .m_Guid     = xecs::component::type::guid{ "xlioncore::physics::physics_body_properties" }
        , .m_pName    = "PhysicsBodyProperties"
        , .m_bBuilder = true
        };

        bool            m_EnableSleep                = true;
        bool            m_EnableContinuousCollision  = false;
        std::uint8_t    m_Pad0[2]                    = {};
        float           m_LinearDamping              = 0.0f;
        float           m_AngularDamping             = 0.0f;
        std::int32_t    m_GroupIndex                 = 0;
        std::uint64_t   m_CategoryBits               = B3_DEFAULT_CATEGORY_BITS;
        std::uint64_t   m_MaskBits                   = B3_DEFAULT_MASK_BITS;

        XPROPERTY_DEF
        ( "PhysicsBodyProperties", physics_body_properties
        , obj_member<"LinearDamping",             &physics_body_properties::m_LinearDamping>
        , obj_member<"AngularDamping",            &physics_body_properties::m_AngularDamping>
        , obj_member<"EnableSleep",               &physics_body_properties::m_EnableSleep>
        , obj_member<"EnableContinuousCollision", &physics_body_properties::m_EnableContinuousCollision>
        , obj_member<"CategoryBits",              &physics_body_properties::m_CategoryBits>
        , obj_member<"MaskBits",                  &physics_body_properties::m_MaskBits>
        , obj_member<"GroupIndex",                &physics_body_properties::m_GroupIndex>
        )
    };
    XSCRIPT_REGISTER_COMPONENT(physics_body_properties, "Physics", 10)
    static_assert(sizeof(physics_body_properties) == 32);

    // DATA UNIQUE - Dynamic bodies only. Box3D->ECS velocity readback; Force/Torque consumed each step;
    // Mass is the single authoritative mass (ECS->Box3D on create/recreate / when changed).
    struct physics_dynamics
    {
        constexpr static auto typedef_v = xecs::component::type::data
        { .m_Guid  = xecs::component::type::guid{ "xlioncore::physics::dynamics" }  // GUID string keeps the legacy name on purpose so saved scenes still load
        , .m_pName = "PhysicsDynamics"
        };

        xmath::fvec3    m_LinearVelocity  = {};
        xmath::fvec3    m_AngularVelocity = {};
        float           m_Mass            = 1.0f;
        xmath::fvec3    m_Force           = {};
        xmath::fvec3    m_Torque          = {};

        // Constraints/Translation, Constraints/Rotation: the axes (of the world) this body may not move along / turn around. A character that
        // must stay upright locks the three rotations; a puck that only slides on a table locks the position along up.
        bool            m_ConstraintsTranslationX = false;
        bool            m_ConstraintsTranslationY = false;
        bool            m_ConstraintsTranslationZ = false;
        bool            m_ConstraintsRotationX = false;
        bool            m_ConstraintsRotationY = false;
        bool            m_ConstraintsRotationZ = false;

        // The six constraints as bits (translation X Y Z, rotation X Y Z): what the system compares with what it last gave the body.
        std::uint8_t constraintBits() const noexcept
        {
            return static_cast<std::uint8_t>( (m_ConstraintsTranslationX << 0) | (m_ConstraintsTranslationY << 1) | (m_ConstraintsTranslationZ << 2)
                                            | (m_ConstraintsRotationX    << 3) | (m_ConstraintsRotationY    << 4) | (m_ConstraintsRotationZ    << 5) );
        }

        XPROPERTY_DEF
        ( "PhysicsDynamics", physics_dynamics
        , obj_member<"LinearVelocity",  &physics_dynamics::m_LinearVelocity>
        , obj_member<"AngularVelocity", &physics_dynamics::m_AngularVelocity>
        , obj_member<"Mass",            &physics_dynamics::m_Mass>
        , obj_member<"Force",           &physics_dynamics::m_Force>
        , obj_member<"Torque",          &physics_dynamics::m_Torque>
        , obj_scope<"Constraints"
            , obj_scope<"Translation", xproperty::settings::vector3_group
                , obj_member<"X", &physics_dynamics::m_ConstraintsTranslationX, member_flags<flags::NO_BOOL_TEXT>>
                , obj_member<"Y", &physics_dynamics::m_ConstraintsTranslationY, member_flags<flags::NO_BOOL_TEXT>>
                , obj_member<"Z", &physics_dynamics::m_ConstraintsTranslationZ, member_flags<flags::NO_BOOL_TEXT>>
                >
            , obj_scope<"Rotation", xproperty::settings::vector3_group
                , obj_member<"X", &physics_dynamics::m_ConstraintsRotationX, member_flags<flags::NO_BOOL_TEXT>>
                , obj_member<"Y", &physics_dynamics::m_ConstraintsRotationY, member_flags<flags::NO_BOOL_TEXT>>
                , obj_member<"Z", &physics_dynamics::m_ConstraintsRotationZ, member_flags<flags::NO_BOOL_TEXT>>
                >
            >
        )
    };
    XSCRIPT_REGISTER_COMPONENT(physics_dynamics, "Physics", 30)

    // UNIQUE runtime handle (DATA). Empty property table so archetype presence round-trips;
    // BodyId / caches are runtime-only (not listed as members).
    struct physics_body
    {
        constexpr static auto typedef_v = xecs::component::type::data
        { .m_Guid  = xecs::component::type::guid{ "xlioncore::physics::box3d_body" }  // GUID string keeps the legacy name on purpose so saved scenes still load
        , .m_pName = "Physics"
        };

        b3BodyId        m_BodyId            = b3_nullBodyId;
        b3BodyType      m_CachedBodyType    = b3_dynamicBody;
        float           m_CachedMass        = 0.0f;
        std::uint8_t    m_CachedConstraints = 0;        // physics_dynamics::constraintBits() as the body last got them (a change is applied live)

        // Read-only, not hidden: not being editable doesn't mean not worth seeing - this component
        // exists partly for debugging, so the live handle/cache is exposed via SHOW_READONLY instead
        // of an empty property table (direct user note: "just because something is not meant to be
        // edited does not mean that we should hide it from the user"). m_BodyId's fields are surfaced
        // individually (BodyIndex/BodyGeneration) since b3BodyId itself isn't a registered xproperty
        // type; B3_IS_NULL/B3_IS_NON_NULL both key off index1 == 0, so that alone already tells you
        // whether a real Box3D body exists for this entity.
        XPROPERTY_DEF
        ( "Physics", physics_body
        , obj_member<"BodyIndex",         +[](physics_body& O, bool bRead, float& V) { if (bRead) V = static_cast<float>(O.m_BodyId.index1); },      member_flags<flags::SHOW_READONLY>>
        , obj_member<"BodyGeneration",    +[](physics_body& O, bool bRead, float& V) { if (bRead) V = static_cast<float>(O.m_BodyId.generation); },   member_flags<flags::SHOW_READONLY>>
        , obj_member<"CachedBodyType",    +[](physics_body& O, bool bRead, float& V) { if (bRead) V = static_cast<float>(O.m_CachedBodyType); }, member_flags<flags::SHOW_READONLY>> // 0=static 1=kinematic 2=dynamic (b3BodyType)
        , obj_member<"CachedMass",        &physics_body::m_CachedMass,        member_flags<flags::SHOW_READONLY>>
        )
    };
    XSCRIPT_REGISTER_COMPONENT(physics_body, "Physics", 40)

    // World Bounds (2026-12-20, Tomas: "the character was falling... out of the world"): how far below the level a moving body may fall. One
    // per level, on any entity (the first found counts); a level without one falls to the engine's -50 m. Past it, a character (a Character
    // Controller) is put back where it started the Play, still; any other body stops where it is - out of sight below the level, nothing
    // teleported back into view.
    struct world_bounds
    {
        constexpr static auto typedef_v = xecs::component::type::data
        { .m_Guid  = xecs::component::type::guid{ "xlioncore::physics::world_bounds" }
        , .m_pName = "WorldBounds"
        };
        constexpr static float default_fall_limit_v = -50.0f;

        float m_FallLimit = -20.0f;

        XPROPERTY_DEF
        ( "WorldBounds", world_bounds
        , obj_member<"FallLimit", &world_bounds::m_FallLimit, member_help<"The height (world Y) a moving body may fall to. Below it a character (a Character Controller) is put back where it started the Play, still, and any other body stops there, out of sight. A level without World Bounds uses -50">>
        )
    };
    XSCRIPT_REGISTER_COMPONENT(world_bounds, "Physics", 45)

    //----------------------------------------------------------------------------------------------
    // Events: what the physics tells the game it saw. They are xECS global events of the world: a system subscribes by being a global event system,
    //
    //      struct goal_system : xecs::system::instance
    //      {
    //          constexpr static auto typedef_v = xecs::system::type::global_event<xlioncore::physics::sensor_begin_event>{ .m_pName = "Goal" };
    //          goal_system(xecs::game_mgr::instance& GameMgr) noexcept : xecs::system::instance(GameMgr) {}
    //          void OnEvent(const xlioncore::physics::sensor_touch& Touch) noexcept { ... Touch.m_Sensor, Touch.m_Visitor ... }
    //      };
    //
    // What a handler is given is Box3D's own event (xlioncore_physics_events.h) with the bodies named by their entities (the user data of a Box3D body is its entity handle), so nothing Box3D says
    // is lost: the shape ids, the point, the normal, the approach speed. They only observe: nothing here changes the simulation, and they are sent right after the fixed step that produced them
    // (and before the systems connected to "After Step" run), once per step, sorted by entity. A handler may create or destroy entities.
    //----------------------------------------------------------------------------------------------
    // A shape (the visitor) started overlapping a sensor shape. Every shape can be a visitor (the collision filter of the two decides); a sensor is a collider with m_IsSensor.
    struct sensor_begin_event : xecs::event::instance<sensor_touch>
    {
        constexpr static auto typedef_v = xecs::event::type::global{ .m_pName = "Physics Sensor Begin", .m_Guid = xecs::event::type::guid{ "xlioncore::physics::sensor_begin_event" }
            , .m_pHelp = "A shape (the visitor) started overlapping a sensor shape (a collider with IsSensor). The handler is given a sensor_touch: the Sensor entity, the Visitor entity and their two shapes. Sent by the Physics system right after the fixed step that produced it (before the systems connected to After Step run), once per step, sorted by entity." };
    };

    // It stopped overlapping it. Not sent when the visitor (or the sensor) was destroyed in between: there is no entity to name any more.
    struct sensor_end_event : xecs::event::instance<sensor_touch>
    {
        constexpr static auto typedef_v = xecs::event::type::global{ .m_pName = "Physics Sensor End", .m_Guid = xecs::event::type::guid{ "xlioncore::physics::sensor_end_event" }
            , .m_pHelp = "The visitor stopped overlapping the sensor. The handler is given a sensor_touch (Sensor, Visitor, shapes). Not sent when one of them was destroyed in between. Sent by the Physics system right after the fixed step that produced it (before the systems connected to After Step run), once per step, sorted by entity." };
    };

    // Solid bodies touching. Sent for the shapes that have ContactEvents on (when either of the two shapes of the pair has it), with the pair in Box3D's order (a handler looks at both: the ball is A or B).
    // Same timing as the sensor events. Contacts of a sensor are not these: they are sensor events.
    // The two shapes began touching.
    struct contact_begin_event : xecs::event::instance<contact_touch>
    {
        constexpr static auto typedef_v = xecs::event::type::global{ .m_pName = "Physics Contact Begin", .m_Guid = xecs::event::type::guid{ "xlioncore::physics::contact_begin_event" }
            , .m_pHelp = "Two solid shapes began touching (only shapes with ContactEvents on). The handler is given a contact_touch: the entities and shapes of both, in Box3D order. Sent by the Physics system right after the fixed step that produced it (before the systems connected to After Step run), once per step, sorted by entity." };
    };

    // They stopped touching (not sent when one of them was destroyed in between).
    struct contact_end_event : xecs::event::instance<contact_touch>
    {
        constexpr static auto typedef_v = xecs::event::type::global{ .m_pName = "Physics Contact End", .m_Guid = xecs::event::type::guid{ "xlioncore::physics::contact_end_event" }
            , .m_pHelp = "Two solid shapes stopped touching. The handler is given a contact_touch (entities and shapes of both). Not sent when one of them was destroyed in between. Sent by the Physics system right after the fixed step that produced it (before the systems connected to After Step run), once per step, sorted by entity." };
    };

    // They hit each other faster than the world's hit threshold (1 meter per second): where, which way and how fast (see contact_hit). A rolling or resting contact is not a hit.
    struct contact_hit_event : xecs::event::instance<contact_hit>
    {
        constexpr static auto typedef_v = xecs::event::type::global{ .m_pName = "Physics Contact Hit", .m_Guid = xecs::event::type::guid{ "xlioncore::physics::contact_hit_event" }
            , .m_pHelp = "Two solid shapes hit each other faster than the hit threshold (1 m/s). The handler is given a contact_hit: both entities and shapes, the point, the normal and the approach speed. A rolling or resting contact is not a hit. Sent by the Physics system right after the fixed step that produced it (before the systems connected to After Step run), once per step, sorted by entity." };
    };
}

#endif // XLIONCORE_PHYSICS_H
