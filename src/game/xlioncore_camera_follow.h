#ifndef XLIONCORE_CAMERA_FOLLOW_H
#define XLIONCORE_CAMERA_FOLLOW_H
#pragma once
// CameraFollow (2026-12-19, the example's player gym): the Play camera follows this entity. Put it on the entity the player drives (a
// CharacterController's capsule) or on anything the camera should keep in view. While the game plays, the host's camera (the editor's
// Play viewport) orbits around the entity's world position raised by Height, at Distance, starting at Pitch / Yaw; the right mouse still
// turns it around the entity and the wheel still zooms, so the player looks around as in a third-person game. WASD are turned by that
// camera (CharacterController: camera-relative), so forward is always away from the camera. On Stop the editor's own camera comes back.
// The position followed is the one drawn (with a RenderTransform, the pose between the last two physics steps), so the entity does not
// shake on the screen when the frame rate is not the physics' rate. With several, the first one found follows; Enabled off: not this one.
// Data only: the host reads it, no system runs for it.
#include "dependencies/xECSV2/src/xecs.h"
#include "dependencies/xmath/source/xmath.h"
#include "plugins/xscript_module.plugin/source/Runtime/xscript_registration.h"

namespace xlioncore
{
    struct camera_follow
    {
        constexpr static auto typedef_v = xecs::component::type::data
        { .m_Guid  = xecs::component::type::guid{ "xlioncore::camera_follow" }
        , .m_pName = "CameraFollow"
        };

        bool    m_bEnabled  = true;
        float   m_Distance  = 6.0f;     // m from the point it looks at
        float   m_Height    = 1.5f;     // m above the entity's origin: the point it looks at (a person's shoulders)
        float   m_Pitch     = -20.0f;   // deg at the start: negative looks down from above
        float   m_Yaw       = 180.0f;   // deg at the start, around Y: 0 puts the camera on the +Z side looking toward -Z; 180 looks toward +Z
        float   m_Lag       = 0.12f;    // s: how long the camera takes to catch up (0: rigid)

        XPROPERTY_DEF
        ( "CameraFollow", camera_follow
        , obj_member<"Enabled",  &camera_follow::m_bEnabled, member_help<"The Play camera follows this entity (the first enabled one found)">>
        , obj_member<"Distance", &camera_follow::m_Distance, member_help<"m: how far the camera stays from the point it looks at (the wheel changes it while playing)">>
        , obj_member<"Height",   &camera_follow::m_Height,   member_help<"m above the entity's origin: the point the camera looks at">>
        , obj_member<"Pitch",    &camera_follow::m_Pitch,    member_help<"Degrees, at the start of Play: negative looks down from above (the right mouse turns it while playing)">>
        , obj_member<"Yaw",      &camera_follow::m_Yaw,      member_help<"Degrees around Y, at the start of Play: 0 puts the camera on the +Z side looking toward -Z, 180 looks toward +Z">>
        , obj_member<"Lag",      &camera_follow::m_Lag,      member_help<"Seconds the camera takes to catch up with the entity (0: it moves with it rigidly)">>
        )
    };
    XSCRIPT_REGISTER_COMPONENT(camera_follow, "Gameplay", 60)
}

#endif // XLIONCORE_CAMERA_FOLLOW_H
