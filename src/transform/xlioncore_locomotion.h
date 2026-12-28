#ifndef XLIONCORE_LOCOMOTION_H
#define XLIONCORE_LOCOMOTION_H
#pragma once
// Locomotion (2026-11-17, animation G0): where a character wants to go, said by the game, and how fast its feet actually carry it, said back by
// its animation - the meeting point of a game's movement code and the animation without either knowing the other (a game module does not see
// the renderer's Animation component). The game writes Move (and Face); an Animation on this entity or on a child of it reads them (its Move
// in the world, FaceMove, or Face) and writes FeetVelocity: the clip's root motion this update as a world velocity (warped and matched). A game
// that moves a physics body holds the body to FeetVelocity: the body goes where the feet go, and the feet do not slide.
#include <array>
#include "dependencies/xECSV2/src/xecs.h"
#include "dependencies/xmath/source/xmath.h"
#include "../game/xlioncore_game.h"
#include "plugins/xscript_module.plugin/source/Runtime/xscript_registration.h"
#include <algorithm>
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
        float           m_ClipWalk = 0, m_ClipRun = 0;  // (written by the animation: the speeds its own walk and run clips go at, world units/s; 0: it has none. The character
                                                        // controller walks and runs at them, SpeedsFromClips; not saved)
        float           m_ClipJump = 0;                 // (and how fast up its take-off clips are thrown: it jumps as high as they do; not saved)
        float           m_ClipLow = 0;                  // (and how fast its crouched clips go; 0: it has none; not saved)
        bool            m_bLegsLand = false;            // (written by the animation: the legs it draws take a landing's blow. The body then flies until its feet are down and stops there, no ground spring under it; not saved)
        bool            m_bLow = false;                 // (written by the character controller: it is crouched, or going down; not saved)
        float           m_ActionSpeed = 1;              // (written by the animation: an action's MOMENTUM on the travel - the character controller's Move x this;
                                                        // a strike from a run slows it, a shove carries it; not saved)
        xmath::fvec3    m_Drive         {0, 0, 0};      // (written by the animation while its CLIP LEADS the travel, Animation.ClipLead: the velocity the character
        float           m_DriveT = 0;                   // controller holds the body to in place of Move, world; and how long it stays valid, s - counted down by the
                                                        // controller, so an animation that stops updating gives the control back; not saved)
        // GUIDED (traversal): the animation carries the body along a path, over a fence or up a platform - through what it climbs, without gravity
        bool            m_bGuide = false;               // (written by the animation; not saved)
        std::uint32_t   m_GuideSerial = 0;              // (a new path)
        xmath::fvec3    m_GuideAt       {0, 0, 0};      // where on the path, from where the body was as it began, world
        xmath::fvec3    m_GuideVel      {0, 0, 0};      // and how fast
        bool            m_bAir = false;                 // (written by the character controller: nothing under the feet; not saved)
        // AS LONG AS IT LOOKS: what of an animal is solid besides its capsule (trunk, chest, neck, head), from the body's place, world axes; laid along the drawn body at every update. None for a person. Not saved
        struct solid_part { xmath::fvec3 m_A{ 0, 0, 0 }, m_B{ 0, 0, 0 }; float m_Radius = 0; };
        std::array<solid_part, 4> m_Solid{}; int m_nSolid = 0;
        std::string     m_Layer;                        // an UPPER-BODY action, by its clip's name, over whatever the legs do ("Name" or "Name,Bone"; the bone
                                                        // it starts at, a name or a role as "<spine>" - the default); the game clears it to ask again
        std::vector<std::pair<std::string, float>> m_Inputs;    // the Locomotion States' inputs by name (the game or a visual script writes them)
        std::string     m_State;                        // (written by the animation: its Locomotion States' active state)
        std::string     m_Events;                       // (written by the animation: its last update's state events, a line each: "Exit Ground/Move/Walk")
        std::string     m_Course;                       // a scripted Move: "x,z,seconds; @x,z,speed; ..." played on the fixed step (a test, a demo)
        float           m_CourseT = -1;                 // (how long in the Course's current item, s; -1: not started, -2: ended; not saved)
        int             m_CourseI = 0;                  // (the Course's current item)
        std::size_t     m_CourseHash = 0;               // (the Course it is playing: a new one starts over)
        bool            m_bCourseJump = false;          // (the Course asked a jump this step: "^"; the character controller takes it; not saved)
        // THE PLAYER'S BUTTONS as actions: "Action=Traverse; Strike=Strike; Jump=RunJump|JumpInPlace" - the Action each one asks while it is held
        // (the second name: when it stands still). Lock is always the lock-on. Read by the character controller while the player drives it
        std::string     m_PlayerActions;
        std::uint32_t   m_CourseButtons = 0;            // (the buttons a Course holds: "&Strike"; not saved)
        std::string     m_CourseFeel;                   // (the mood a Course asks: "~Happy 0.8", for the character's Expression; taken by the animation, not saved)
        std::uint32_t   m_HeldButtons = 0;              // (last step's; not saved)
        std::uint64_t   m_LockOn = 0;                   // (the entity it is locked on; not saved)
        int             m_FeelNext = 0;                 // (which mood of its list a button asks next; not saved)
        bool            m_bLocked = false, m_bButtonAct = false;    // (the Face, the Action are the buttons'; not saved)
        // THE LAST STEPS: an action the player holds that needs an exact place (a partner's ledge) walks it there, a step away or two; the stick is not asked to
        xmath::fvec3    m_Steer{ 0, 0, 0 }, m_SteerFace{ 0, 0, 0 };     // (m/s, world; the way to face there; not saved)
        float           m_SteerT = 0;                   // (s it is still asked: the animation asks it again each frame; not saved)
        xmath::fvec3    m_Stick{ 0, 0, 0 };             // (what the player, or the Course, asks meanwhile, m/s, world: a push on it can end the walk; not saved)
        bool            m_bSteered = false;             // (the Face is the last steps'; not saved)
        float           m_DrivePush = 1;                // (x the character's own acceleration, push and grip while the Drive holds: a kick's lunge is not the stick's 8 m/s^2; not saved)
        static std::uint32_t ButtonOf(std::string_view N) noexcept
        {
            using I = game::input; constexpr std::pair<std::string_view, std::uint32_t> T[] = { { "Jump", I::JUMP }, { "Action", I::ACTION }, { "Strike", I::STRIKE }, { "Roll", I::ROLL }, { "Lock", I::LOCK }, { "Team", I::TEAM }, { "Crouch", I::CROUCH } };
            for (auto& [n, b] : T) if (n == N) return b;
            return 0;
        }
        // The Action of that button ("" when it has none)
        std::string_view ActionOf(std::uint32_t Button, bool bStands) const noexcept
        {
            const auto Trim = [](std::string_view s) { while (!s.empty() && s.front() == ' ') s.remove_prefix(1); while (!s.empty() && s.back() == ' ') s.remove_suffix(1); return s; };
            for (std::string_view R = m_PlayerActions; !R.empty();)
            {
                const auto e = R.find(';'); const auto I = R.substr(0, e); R = e == R.npos ? std::string_view{} : R.substr(e + 1);
                const auto q = I.find('='); if (q == I.npos || ButtonOf(Trim(I.substr(0, q))) != Button) continue;
                const auto V = I.substr(q + 1); const auto b = V.find('|'); return Trim(b == V.npos ? V : bStands ? V.substr(b + 1) : V.substr(0, b));
            }
            return {};
        }
        // "~Happy, Alert 0.5, Relaxed" on a button: each press asks the next mood of the list for its Expression, and after the last the first again
        void NextFeel(std::string_view List)
        {
            const int n = 1 + int(std::count(List.begin(), List.end(), ',')); int i = m_FeelNext++ % n;
            while (i-- > 0) List.remove_prefix(List.find(',') + 1);
            List = List.substr(0, List.find(',')); while (!List.empty() && List.front() == ' ') List.remove_prefix(1); while (!List.empty() && List.back() == ' ') List.remove_suffix(1);
            m_CourseFeel.assign(List);
        }
        // One step of the buttons: a press asks its Action, letting go clears it (what is already playing plays on; what waits for its place - a ledge, a partner - is let go)
        void ButtonStep(std::uint32_t Buttons, bool bStands)
        {
            const auto Down = Buttons & ~m_HeldButtons; m_HeldButtons = Buttons;
            for (std::uint32_t b = game::input::JUMP; b <= game::input::TEAM; b <<= 1)
                if (Down & b) if (const auto N = ActionOf(b, bStands); !N.empty())
                {
                    if (N.front() == '~') { NextFeel(N.substr(1)); continue; }
                    m_Action.assign(N); m_bButtonAct = true; return;
                }
            if (m_bButtonAct && !(Buttons & (game::input::JUMP | game::input::ACTION | game::input::STRIKE | game::input::ROLL | game::input::TEAM))) { m_Action.clear(); m_bButtonAct = false; }
        }
        float           m_LookLead = 0;                 // look first, then move (R253): on a start from standing toward a side the DRAWN body waits this long (s) while
                                                        // the head turns (Animation, FollowParent); the capsule - the player's control - moves at once

        // One fixed step of the Course: its Move given where the character is now (Pos, world). An item "x,z,seconds" asks that Move for that
        // long; "@x,z,speed" walks to the point x,z at that speed (slowing over its last 0.3 m) and ends there - a course that comes back to a
        // place whatever the body's speeding up and slowing down did. "=x,z" asks the Face ("=" clears it), "!Name" asks the Action Name ("!" alone clears it, so the same
        // action can be asked again), "%Name" the upper-body Layer Name ("%" clears it), "~Name strength" the mood of its Expression and "^" a jump, all on the step they are reached, taking no time: skills shown on the same steps every run.
        // false: no Course or it has ended (Move zero)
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
                if (!Item.empty() && (Item.front() == '!' || Item.front() == '^' || Item.front() == '=' || Item.front() == '%' || Item.front() == '&' || Item.front() == '~'))
                {
                    if (i++ < m_CourseI) continue;
                    if (Item.front() == '^') m_bCourseJump = true;
                    else if (Item.front() == '~') { Item.remove_prefix(1); while (!Item.empty() && Item.back() == ' ') Item.remove_suffix(1); m_CourseFeel.assign(Item); }
                    else if (Item.front() == '&') m_CourseButtons = ButtonOf(Item.substr(1, Item.find_first_of("+ ", 1) - 1)) | (Item.find('+') != Item.npos ? game::input::LOCK : 0u);      // ("&Strike", "&Strike+": Lock held too, "&": let go)
                    else if (Item.front() == '=')
                    {   // "=x,z": the Face asked (world); "=" alone clears it
                        float f[2] = {}; int k = 0; std::size_t c = 1;
                        while (k < 2 && c < Item.size()) { while (c < Item.size() && (Item[c] == ' ' || Item[c] == ',')) ++c; if (c >= Item.size()) break; const auto r = std::from_chars(Item.data() + c, Item.data() + Item.size(), f[k]); if (r.ec != std::errc{}) break; c = std::size_t(r.ptr - Item.data()); ++k; }
                        m_Face = k == 2 ? xmath::fvec3(f[0], 0, f[1]) : xmath::fvec3(0, 0, 0);
                    }
                    else { const bool bLayer = Item.front() == '%'; Item.remove_prefix(1); while (!Item.empty() && Item.back() == ' ') Item.remove_suffix(1); (bLayer ? m_Layer : m_Action).assign(Item); }
                    ++m_CourseI; continue;
                }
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
        , obj_member<"Action", &locomotion::m_Action, member_help<"An action to play once, by its clip's name (Kick, DiveLeft...): the animation plays it through, then walks again. Clear it before asking the same action again. Pair:Name plays a scene for two, the clips Name_A and Name_B, with the nearest free character">>
        , obj_member<"Layer", &locomotion::m_Layer, member_help<"An upper-body action, by its clip's name, played over whatever the legs do (a shove while running, a strike while strafing): \"Name\" or \"Name,Bone\" - the bone it starts at, a bone's name or a role as <spine> (the default; <upperarm:1>: the second arm). Several at a time, the lowest first: \"Name,Bone,loop | Name2,Bone2\" (loop: until it is taken out, add: added to the pose below). Clear it before asking the same one again">>
        , obj_member<"ClipWalk", &locomotion::m_ClipWalk, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Written by the animation: the speed its walk clip goes at">>
        , obj_member<"ClipRun", &locomotion::m_ClipRun, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Written by the animation: the speed its run clip goes at">>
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
        , obj_member<"LookLead", &locomotion::m_LookLead, member_help<"Look first, then move: on a start from standing toward a side (more than 30 deg off its facing) the drawn body waits this long, in seconds, while the head turns there; the capsule (the player's control) moves at once and the body catches up within Animation.RootLagCap. 0: off; 0.1-0.15 reads natural (people lead with the head by ~0.1-0.25 s)"> >
        , obj_member<"Course", &locomotion::m_Course, member_help<"A scripted Move for tests and demos: x,z,seconds; ... (world units per second), and @x,z,speed: walk to the point x,z at that speed; =x,z asks the Face (= alone clears it), !Name asks the Action Name (! alone clears it), ^ jumps, ~Name 0.8 sets the mood of its Expression (Happy, Alert, Scared, Angry, Sad, Relaxed) and how much of it. Played on the physics' fixed step from when it is set, so the same Course gives the same inputs every run; a character controller then walks it as if a game had asked. Empty: none">>
        , obj_member<"PlayerActions", &locomotion::m_PlayerActions, member_help<"What the player's buttons do, by name: Action=Traverse; Strike=Strike; Roll=Landing_Roll_toRun; Team=Pair:PullUp; Jump=Jump_fromRun_toRun|Jump_InPlace_WholeSequence. Each asks that Action when it is pressed; Traverse and Pair wait for their place while it is held (near a Handle, Traverse uses that; Use alone is for handles only); the name after | is used standing still. Team=~Happy, Alert, Scared 0.5, Relaxed: each press asks the next mood of that list (Expression). Keys: Action E, Strike F, Roll Q, Team G, Jump Space, Lock R; pad: X, Y, right shoulder, left shoulder, A, left trigger. Lock keeps the character facing the nearest other one. Empty: the buttons only jump and crouch">>
        , obj_member<"State", &locomotion::m_State, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Written by the animation: the state its Locomotion States are in now (the game may read it)">>
        , obj_member<"Events", &locomotion::m_Events, member_flags<flags::SHOW_READONLY, flags::DONT_SAVE>, member_help<"Written by the animation: the state events of its last update, a line each (Exit Ground/Move/Walk, Enter Ground/Stop). A state's scripts are Systems that run when theirs fired">>
        )
    };
    XSCRIPT_REGISTER_COMPONENT(locomotion, "Animation", 58)
}

#endif
