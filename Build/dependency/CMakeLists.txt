include(${CMAKE_BINARY_DIR}/_deps/xcmake_tools/Common.cmake)

# Defensive - FetchAndPopulate is idempotent, a no-op if the host project already fetched this (xLION's
# own top-level CMakeLists.txt already does).
FetchAndPopulate("https://github.com/LIONant-depot/xECSV2.git" "main")
FetchAndPopulate("https://github.com/LIONant-depot/xprofile.git" "main")      # the profiler (xprofile.dll: one client for every module and Level copy)

# box3d (Erin Catto's 3D physics engine) - a real, non-LIONant CMake project (ships its own
# add_subdirectory(src) with a box3d::box3d target), so this uses plain FetchContent directly rather
# than FetchAndPopulate's LIONant-depot "build/dependency/CMakeLists.txt" convention. Samples/unit
# tests default ON upstream and pull in extra dependencies xLIONCore has no use for - forced OFF.
include(FetchContent)
set(BOX3D_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX3D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
# Pinned: our fork xbox3d (decisions R55/R56/R118): f36d061 + our elliptical swing limit (R54) + the spherical joint drive (af44a26,
# f19f48a: b3SphericalJoint_SetDriveTarget, used by the clip tracker). (The pin started 2026-10-28: upstream main moved under a configured
# tree and a fresh configure fetched new joints the tree's project did not list: LNK2019. 2026-11-23: the pin sat at 226ff7d after the drive
# landed, so a fresh clone did not build.)
set(XLION_BOX3D_TAG f19f48aeb6fa233b5cf662e5fe8bb808a26cc8ab)
set(XLION_BOX3D_DIR "${CMAKE_SOURCE_DIR}/dependencies/box3d")

# An existing clone is used as it is: FetchContent never runs git on it. A changed GIT_REPOSITORY or GIT_TAG makes FetchContent re-clone,
# and its clone step deletes SOURCE_DIR first - the clone every tree shares, with any local commit in it (2026-11-16: the fork URL change
# wiped dependencies/box3d and an unpushed commit). So a clone is never replaced: a clone OLDER than its pin (HEAD does not contain it) stops
# the configure with the fix; a clone newer than the pin is fine; any other difference is a warning. Use it for every pinned clone.
function(xlion_check_pinned_clone NAME DIR PIN)
  find_package(Git QUIET)
  if(NOT GIT_FOUND)
    return()
  endif()
  execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${DIR}" rev-parse HEAD OUTPUT_VARIABLE HEAD OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  if(HEAD STREQUAL PIN)
    return()
  endif()
  execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${DIR}" merge-base --is-ancestor ${PIN} HEAD RESULT_VARIABLE NOT_CONTAINED OUTPUT_QUIET ERROR_QUIET)
  if(NOT_CONTAINED)
    message(FATAL_ERROR "dependencies/${NAME} is at ${HEAD}, which does not contain its pin ${PIN} (older, or the pin is not fetched): "
                        "update it - git -C dependencies/${NAME} fetch origin && git -C dependencies/${NAME} merge --ff-only ${PIN}")
  endif()
  message(WARNING "dependencies/${NAME} is at ${HEAD}, newer than its pin ${PIN}: fine; the pin moves when that commit is needed")
endfunction()
if(EXISTS "${XLION_BOX3D_DIR}/.git" AND NOT FETCHCONTENT_SOURCE_DIR_BOX3D)
  set(FETCHCONTENT_SOURCE_DIR_BOX3D "${XLION_BOX3D_DIR}")
  xlion_check_pinned_clone(box3d "${XLION_BOX3D_DIR}" ${XLION_BOX3D_TAG})
endif()
FetchContent_Declare(box3d
  GIT_REPOSITORY https://github.com/nickreal03/xbox3d.git
  GIT_TAG ${XLION_BOX3D_TAG}
  SOURCE_DIR "${XLION_BOX3D_DIR}"
)
FetchContent_MakeAvailable(box3d)

# xLIONCore's own shared library. xtextfile.cpp/my_properties.cpp are compiled in here (not just
# xecs.cpp) because their types cross the DLL boundary through xecs.h/xecs_api.h - Game.dll and this
# DLL must share the one compiled instance of each, not two disconnected copies (relocated verbatim
# from xLION's own CMakeLists.txt, where this block used to live directly).
#
# src/physics/*.cpp: the first non-ECS engine system, proving xLIONCore is a real home for more than
# just the ECS. Self-registers via XecsPlugin_RegisterComponents/RegisterSystems (see
# xlioncore_plugin_entry.cpp's own comment) - the same ABI Game.dll already uses - so both
# registration and every query/entity-creation call for physics_body_properties/system are compiled into THIS DLL;
# xLION.exe never includes these headers.
add_library(xLIONCore SHARED
  "${CMAKE_SOURCE_DIR}/dependencies/xECSV2/src/xecs.cpp"
  "${CMAKE_SOURCE_DIR}/dependencies/xtextfile/source/xtextfile.cpp"
  "${CMAKE_SOURCE_DIR}/dependencies/xproperty/source/xcore/my_properties.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../src/physics/xlioncore_physics_backend.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../src/physics/xlioncore_plugin_entry.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../src/game/xlioncore_editor.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../src/resources/xlioncore_resources.cpp"
)
set_target_properties(xLIONCore PROPERTIES OUTPUT_NAME "LIONCore")
target_include_directories(xLIONCore PRIVATE
  "${CMAKE_SOURCE_DIR}"
  "${CMAKE_SOURCE_DIR}/dependencies/xECSV2/src"
  "${CMAKE_SOURCE_DIR}/dependencies/xerr"
  "${CMAKE_SOURCE_DIR}/dependencies/xresource_guid"
  "${CMAKE_SOURCE_DIR}/dependencies/xtextfile"
  "${CMAKE_SOURCE_DIR}/dependencies/xproperty"
  "${CMAKE_SOURCE_DIR}/dependencies/xresource_pipeline_v2"
  "${CMAKE_SOURCE_DIR}/dependencies/xstrtool"
  "${CMAKE_SOURCE_DIR}/dependencies/xcontainer"
  "${CMAKE_SOURCE_DIR}/dependencies/xdelegate"
  "${CMAKE_SOURCE_DIR}/dependencies/xscheduler"
  "${CMAKE_SOURCE_DIR}/dependencies/xmath"
  "${CMAKE_SOURCE_DIR}/dependencies/xbits"
  "${CMAKE_SOURCE_DIR}/dependencies/xGPU"
  "${CMAKE_SOURCE_DIR}/dependencies/xbitmap"
  "${CMAKE_SOURCE_DIR}/dependencies/xserializer"
  "${CMAKE_SOURCE_DIR}/dependencies/xcompression"
  "${CMAKE_SOURCE_DIR}/dependencies/xfile"
  "${CMAKE_SOURCE_DIR}/dependencies/xresource_mgr"
  "${CMAKE_SOURCE_DIR}/plugins/xfont.plugin/source"
  "${CMAKE_SOURCE_DIR}/plugins/xtexture.plugin/source"
)
target_compile_definitions(xLIONCore PRIVATE XECS_BUILD_SHARED XECS_EXPORTS XLIONCORE_BUILD_SHARED XLIONCORE_EXPORTS)
# xlioncore_editor.cpp instantiates most of the engine's prefab/scene code (the prefab spawn of prefabs_plan.md phase 4 took it past the default section limit, C1128).
if(MSVC)
  target_compile_options(xLIONCore PRIVATE /bigobj)
endif()
# The resource system of the core (src/resources) makes textures on the device of the host: it needs xGPU, the same static library the renderer links.
target_link_libraries(xLIONCore PRIVATE box3d::box3d xGPU xprofile)

# ... and what its loaders read the compiled resources with: the sources of these components (registered by their own depots, see xcmake_tools' DefineInterfaceComponent) are compiled
# into this DLL, the way every binary that needs them compiles its own copy (nothing of them is exported).
foreach(COMP xbitmap xfile xserializer xcompression zstd)
  get_property(COMP_FILES GLOBAL PROPERTY ${COMP}_FILES)
  get_property(COMP_INCLUDES GLOBAL PROPERTY ${COMP}_INCLUDES)
  # (their paths are relative to the root of the project, and only what is compiled matters here)
  list(FILTER COMP_FILES INCLUDE REGEX "\\.(c|cpp)$")
  foreach(COMP_FILE ${COMP_FILES})
    if(IS_ABSOLUTE "${COMP_FILE}")
      target_sources(xLIONCore PRIVATE "${COMP_FILE}")
    else()
      target_sources(xLIONCore PRIVATE "${CMAKE_SOURCE_DIR}/${COMP_FILE}")
    endif()
  endforeach()
  foreach(COMP_INCLUDE ${COMP_INCLUDES})
    if(IS_ABSOLUTE "${COMP_INCLUDE}")
      target_include_directories(xLIONCore PRIVATE "${COMP_INCLUDE}")
    else()
      target_include_directories(xLIONCore PRIVATE "${CMAKE_SOURCE_DIR}/${COMP_INCLUDE}")
    endif()
  endforeach()
endforeach()
if(WIN32)
  target_link_libraries(xLIONCore PRIVATE Advapi32.lib)
endif()

# Every OTHER header under src/ (xlioncore_transform.h, xlioncore_physics.h,
# xlioncore_physics_backend.h, xlioncore_physics_system.h, xlioncore_demo_share.h, ...) was never
# listed above - only the .cpp files that actually compile into this DLL were - so none of it was
# visible in xLIONCore's own Visual Studio project (direct user report: "if I go to xlion_core I
# still can not see its relevant headers like the transform component"). GLOB_RECURSE here (not a
# hand-maintained list, unlike add_library's own source list above) is deliberate: this is IDE
# browsability only, never build correctness, so a new header just needs one reconfigure to appear.
file(GLOB_RECURSE XLIONCORE_HEADERS CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/../../src/*.h"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../src/*.hpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../src/*.inl"
)
target_sources(xLIONCore PRIVATE ${XLIONCORE_HEADERS})
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}/../../src" PREFIX "src"
  FILES ${XLIONCORE_HEADERS}
        "${CMAKE_CURRENT_SOURCE_DIR}/../../src/physics/xlioncore_physics_backend.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../src/physics/xlioncore_plugin_entry.cpp"
)
