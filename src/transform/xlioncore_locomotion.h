#ifndef XLIONCORE_LOCOMOTION_H
#define XLIONCORE_LOCOMOTION_H
#pragma once
// Locomotion (2026-11-17, animation G0): where a character wants to go, said by the game, and how fast its feet actually carry it, said back by
// its animation - the meeting point of a game's movement code and the animation without either knowing the other (a game module does not see
// the renderer's Animation component). The game writes Move (and Face); an Animation on this entity or on a child of it reads them (its Move
// in the world, FaceMove, or Face) and writes FeetVelocity: the clip's root motion this update as a world velocity (warped and matched). A game
// that moves a physics body holds the body to FeetVelocity: the body goes where the feet go, and the feet do not slide.
#include "dependencies/xECSV2/src/xecs.h"
#include "dependencies/xmath/source/xmath.h"
#include "plugins/xscript_module.plugin/source/Runtime/xscript_registration.h"
#include <string>
#include <vector>
#include <charconv>
#include <format>

namespace xlioncore
{
    struct locomotion
    {
        constexpr static auto typedef_v = xecs::component::type::data{ .m_pName = "Locomotion" };

        xmath::fvec3    m_Move          {0, 0, 0};      // world units per second, horizontal: where the game wants it to go (zero: stand)
        xmath::fvec3    m_Face          {0, 0, 0};      // a world direction to face (zero: face where it goes)
        xmath::fvec3    m_FeetVelocity  {0, 0, 0};      // (written by the animation: how fast its feet carry it this update, world)
        std::string     m_Action;                       // an action to play once by its clip's name (a kick, a dive); the game clears it to ask again
        std::vector<std::pair<std::string, float>> m_Inputs;    // the Locomotion States' inputs by name (the game or a visual script writes them)
        std::string     m_State;                        // (written by the animation: its Locomotion States' active state)

        // an input by name (added at 0 the first time: a script's System writes C.In(XLOCO_INPUT(Speed)) = value - the macro quotes the
        // name, because a descriptor's string can not hold quotes; ponytail: a name with unbalanced parentheses can not be written so)
        #define XLOCO_INPUT(...) #__VA_ARGS__
        float& In(std::string_view Name) { for (auto& [N, V] : m_Inputs) if (N == Name) return V; return m_Inputs.emplace_back(std::string(Name), 0.0f).second; }
        const float* Find(std::string_view Name) const noexcept { for (auto& [N, V] : m_Inputs) if (N == Name) return &V; return nullptr; }

        XPROPERTY_DEF
        ( "Locomotion", locomotion
        , obj_member<"Move", &locomotion::m_Move, member_help<"Where the game wants the character to go: a world velocity (units per second). An Animation on this entity or a child of it walks there">>
        , obj_member<"Face", &locomotion::m_Face, member_help<"A world direction to face while it goes (zero: it faces where it goes)">>
        , obj_member<"Action", &locomotion::m_Action, member_help<"An action to play once, by its clip's name (Kick, DiveLeft...): the animation plays it through, then walks again. Clear it before asking the same action again">>
        , obj_member<"FeetVelocity", &locomotion::m_FeetVelocity, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Written by the animation: how fast its feet carry it this update (world). A game moving a physics body holds the body to it">>
        , obj_member<"Inputs", +[](locomotion& O, bool bRead, std::string& V)
            {
                if (bRead) { V.clear(); for (auto& [N, x] : O.m_Inputs) V += std::format("{}{}={}", V.empty() ? "" : "; ", N, x); return; }
                O.m_Inputs.clear();
                for (std::size_t a = 0; a < V.size();)
                {
                    auto b = V.find(';', a); if (b == std::string::npos) b = V.size();
                    const auto Item = std::string_view(V).substr(a, b - a); a = b + 1;
                    const auto e = Item.find('='); if (e == std::string_view::npos) continue;
                    auto Trim = [](std::string_view s) { while (!s.empty() && s.front() == ' ') s.remove_prefix(1); while (!s.empty() && s.back() == ' ') s.remove_suffix(1); return s; };
                    const auto N = Trim(Item.substr(0, e)), X = Trim(Item.substr(e + 1)); float x = 0;
                    if (!N.empty() && std::from_chars(X.data(), X.data() + X.size(), x).ec == std::errc{}) O.In(N) = x;
                }
            }
            , member_help<"The Locomotion States' inputs by name (the names its editor shows): Speed=1.2; Move Intent=1. The game or a visual script writes them every frame (a script's System: Out to the member In(\"Speed\")); the Animation's States read them">>
        , obj_member<"State", &locomotion::m_State, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Written by the animation: the state its Locomotion States are in now (the game may read it)">>
        )
    };
    XSCRIPT_REGISTER_COMPONENT(locomotion, "Animation", 58)
}

#endif
