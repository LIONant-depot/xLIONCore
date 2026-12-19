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
        std::string     m_Events;                       // (written by the animation: its last update's state events, a line each: "Exit Ground/Move/Walk")
        std::string     m_Course;                       // a scripted Move: "x,z,seconds; @x,z,speed; ..." played on the fixed step (a test, a demo)
        float           m_CourseT = -1;                 // (how long in the Course's current item, s; -1: not started, -2: ended; not saved)
        int             m_CourseI = 0;                  // (the Course's current item)
        std::size_t     m_CourseHash = 0;               // (the Course it is playing: a new one starts over)
        float           m_LookLead = 0;                 // look first, then move (R253): a start from standing toward a side waits this long (s) - the head turns first
        float           m_LeadT = -1;                   // (the wait left, s; -1: not waiting; not saved)
        xmath::fvec3    m_LastDir {0, 0, 0};            // (the last direction it moved, world: where it faces when it stands; not saved)

        // One fixed step of the Course: its Move given where the character is now (Pos, world). An item "x,z,seconds" asks that Move for that
        // long; "@x,z,speed" walks to the point x,z at that speed (slowing over its last 0.3 m) and ends there - a course that comes back to a
        // place whatever the body's speeding up and slowing down did. false: no Course or it has ended (Move zero)
        bool CourseStep(const xmath::fvec3& Pos, float Dt, xmath::fvec3& Move) noexcept
        {
            Move = xmath::fvec3(0, 0, 0);
            if (m_CourseT < 0) return false;
            int i = 0;
            for (std::size_t a = 0; a < m_Course.size();)
            {
                auto b = m_Course.find(';', a); if (b == std::string::npos) b = m_Course.size();
                auto Item = std::string_view(m_Course).substr(a, b - a); a = b + 1;
                while (!Item.empty() && Item.front() == ' ') Item.remove_prefix(1);
                const bool bGo = !Item.empty() && Item.front() == '@'; if (bGo) Item.remove_prefix(1);
                float v[3] = {}; int n = 0;
                for (std::size_t c = 0; c < Item.size() && n < 3;)
                {
                    while (c < Item.size() && (Item[c] == ' ' || Item[c] == ',')) ++c;
                    if (c >= Item.size()) break;
                    const auto r = std::from_chars(Item.data() + c, Item.data() + Item.size(), v[n]);
                    if (r.ec != std::errc{}) break;
                    c = std::size_t(r.ptr - Item.data()); ++n;
                }
                if (n < 3) continue;
                if (i++ < m_CourseI) continue;
                if (bGo)
                {
                    xmath::fvec3 D(v[0] - Pos.m_X, 0, v[1] - Pos.m_Z); const float L = D.Length();
                    if (L < 0.05f) { ++m_CourseI; m_CourseT = 0; continue; }
                    Move = D * (std::min(v[2], v[2] * L / 0.3f) / L);
                }
                else
                {
                    if (m_CourseT >= v[2]) { ++m_CourseI; m_CourseT -= v[2]; continue; }
                    Move = xmath::fvec3(v[0], 0, v[1]);
                }
                m_CourseT += Dt;
                return true;
            }
            m_CourseT = -2; return false;
        }

        // State events (R233, R239): the Locomotion States publish them here as data; a System reacts (a state script: a visual script's
        // System gated by When { C.Entered(XLOCO_INPUT(Run)) }). State: a state's name or its path (Ground/Move). Each event stays one
        // animation update, so a System running once per frame sees it once whatever the system order
        static bool PathIs(std::string_view Path, std::string_view State) noexcept      // the path names that state (its last part, or all of it)
        {
            return !State.empty() && (Path == State || (Path.size() > State.size() && Path.ends_with(State) && Path[Path.size() - State.size() - 1] == '/'));
        }
        bool Fired(std::string_view Kind, std::string_view State) const noexcept
        {
            for (std::size_t a = 0; a < m_Events.size();)
            {
                auto b = m_Events.find('\n', a); if (b == std::string::npos) b = m_Events.size();
                const auto L = std::string_view(m_Events).substr(a, b - a); a = b + 1;
                if (L.size() > Kind.size() && L.starts_with(Kind) && L[Kind.size()] == ' ' && PathIs(L.substr(Kind.size() + 1), State)) return true;
            }
            return false;
        }
        bool Entered(std::string_view State) const noexcept { return Fired("Enter", State); }
        bool Exited(std::string_view State) const noexcept { return Fired("Exit", State); }
        // the path now goes through that state (a parent is in while any of its children is)
        bool IsIn(std::string_view State) const noexcept
        {
            for (std::size_t e = 0; e <= m_State.size(); ++e)
                if (e == m_State.size() || m_State[e] == '/') { if (PathIs(std::string_view(m_State).substr(0, e), State)) return true; }
            return false;
        }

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
        , obj_member<"LookLead", &locomotion::m_LookLead, member_help<"Look first, then move: a start from standing toward a side (more than 30 deg off the way it last went) waits this long, in seconds, while the head turns there (the animation's LookAhead reads the asked Move at once). 0: off; 0.1-0.15 reads natural (people lead with the head by ~0.1-0.25 s)"> >
        , obj_member<"Course", &locomotion::m_Course, member_help<"A scripted Move for tests and demos: x,z,seconds; ... (world units per second), and @x,z,speed: walk to the point x,z at that speed. Played on the physics' fixed step from when it is set, so the same Course gives the same inputs every run; a character controller then walks it as if a game had asked. Empty: none">>
        , obj_member<"State", &locomotion::m_State, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Written by the animation: the state its Locomotion States are in now (the game may read it)">>
        , obj_member<"Events", &locomotion::m_Events, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Written by the animation: the state events of its last update, a line each (Exit Ground/Move/Walk, Enter Ground/Stop). A state's scripts are Systems that run when theirs fired">>
        )
    };
    XSCRIPT_REGISTER_COMPONENT(locomotion, "Animation", 58)
}

#endif
