cmake_minimum_required(VERSION 3.24)

project(GunForge VERSION 0.13.2 LANGUAGES CXX)

option(GUNFORGE_BUILD_TESTS "Build GunForge tests" ON)
option(GUNFORGE_ENABLE_IMGUI "Enable the Dear ImGui workbench" ON)
option(GUNFORGE_CROSS_PLATFORM_DETERMINISTIC "Enable Jolt's cross-platform deterministic mode" OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)
set(FETCHCONTENT_QUIET FALSE)

# Prefer manually prepared local dependencies. This avoids repeated GitHub clones
# when the network is slow or unavailable.
set(GUNFORGE_THIRD_PARTY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party")

if(EXISTS "${GUNFORGE_THIRD_PARTY_DIR}/raylib/CMakeLists.txt")
    set(FETCHCONTENT_SOURCE_DIR_RAYLIB "${GUNFORGE_THIRD_PARTY_DIR}/raylib" CACHE PATH "" FORCE)
    message(STATUS "Using local raylib: ${GUNFORGE_THIRD_PARTY_DIR}/raylib")
endif()

if(EXISTS "${GUNFORGE_THIRD_PARTY_DIR}/JoltPhysics/Build/CMakeLists.txt")
    set(FETCHCONTENT_SOURCE_DIR_JOLTPHYSICS "${GUNFORGE_THIRD_PARTY_DIR}/JoltPhysics" CACHE PATH "" FORCE)
    message(STATUS "Using local Jolt Physics: ${GUNFORGE_THIRD_PARTY_DIR}/JoltPhysics")
endif()

if(EXISTS "${GUNFORGE_THIRD_PARTY_DIR}/imgui/imgui.h")
    set(FETCHCONTENT_SOURCE_DIR_IMGUI "${GUNFORGE_THIRD_PARTY_DIR}/imgui" CACHE PATH "" FORCE)
    message(STATUS "Using local Dear ImGui: ${GUNFORGE_THIRD_PARTY_DIR}/imgui")
endif()

if(EXISTS "${GUNFORGE_THIRD_PARTY_DIR}/rlimgui/rlImGui.cpp")
    set(FETCHCONTENT_SOURCE_DIR_RLIMGUI "${GUNFORGE_THIRD_PARTY_DIR}/rlimgui" CACHE PATH "" FORCE)
    message(STATUS "Using local rlImGui: ${GUNFORGE_THIRD_PARTY_DIR}/rlimgui")
endif()

FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG master
    GIT_SHALLOW TRUE
)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(raylib)

FetchContent_Declare(
    JoltPhysics
    GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
    GIT_TAG master
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR Build
)
set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF CACHE BOOL "" FORCE)
set(CROSS_PLATFORM_DETERMINISTIC ${GUNFORGE_CROSS_PLATFORM_DETERMINISTIC} CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(JoltPhysics)

set(GUNFORGE_SOURCES
    src/app/Application.cpp
    src/assembly/AssemblyGraph.cpp
    src/mechanism/FiringCycle.cpp
    src/workbench/Blueprint3DWorkbench.cpp
    src/workbench/PackageStudio.cpp
    src/workbench/Workbench.cpp
)

add_executable(GunForge
    src/main.cpp
    ${GUNFORGE_SOURCES}
)

target_include_directories(GunForge PRIVATE src)
target_link_libraries(GunForge PRIVATE raylib Jolt)

# The playable prototype is a GUI application: do not leave a second console
# window behind when it is launched from Explorer. On MSVC main() stays the
# entry point via the C runtime's GUI-subsystem startup stub.
if(WIN32)
    set_target_properties(GunForge PROPERTIES WIN32_EXECUTABLE TRUE)
    if(MSVC)
        target_link_options(GunForge PRIVATE "/ENTRY:mainCRTStartup")
    endif()
endif()

target_compile_definitions(GunForge PRIVATE
    GUNFORGE_ENABLE_IMGUI=$<BOOL:${GUNFORGE_ENABLE_IMGUI}>
)

if(MSVC)
    target_compile_options(GunForge PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(GunForge PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(GUNFORGE_ENABLE_IMGUI)
    FetchContent_Declare(
        imgui
        GIT_REPOSITORY https://github.com/ocornut/imgui.git
        GIT_TAG docking
        GIT_SHALLOW TRUE
    )
    FetchContent_Populate(imgui)

    add_library(imgui STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/imgui_demo.cpp
    )
    target_include_directories(imgui PUBLIC ${imgui_SOURCE_DIR})

    FetchContent_Declare(
        rlimgui
        GIT_REPOSITORY https://github.com/raylib-extras/rlImGui.git
        GIT_TAG master
        GIT_SHALLOW TRUE
    )
    FetchContent_Populate(rlimgui)

    add_library(rlimgui STATIC ${rlimgui_SOURCE_DIR}/rlImGui.cpp)
    target_include_directories(rlimgui PUBLIC ${rlimgui_SOURCE_DIR})
    target_link_libraries(rlimgui PUBLIC raylib imgui)

    target_link_libraries(GunForge PRIVATE rlimgui)
endif()

add_custom_command(TARGET GunForge POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            ${CMAKE_CURRENT_SOURCE_DIR}/assets
            $<TARGET_FILE_DIR:GunForge>/assets
)

# First modular behavior-package experiment: an isolated hammer baker and a
# physics-free playback layer. The main GunForge prototype does not depend on
# this library yet; it is kept separate so the module contract can be tested in
# isolation before it is wired into the full-gun simulation.
add_library(GunForgeHammerCore STATIC
    src/modules/BoltGroupAssembly.cpp
    src/modules/BoltModule.cpp
    src/modules/Blueprint3DPhysics.cpp
    src/modules/BlueprintSolid3D.cpp
    src/modules/BulletAssembly.cpp
    src/modules/BulletModule.cpp
    src/modules/HammerAssembly.cpp
    src/modules/HammerModule.cpp
    src/modules/HammerPlayback.cpp
    src/modules/LinkageSystem.cpp
    src/modules/PaintedPartAssembly.cpp
    src/modules/RealtimeFireMechanism.cpp
    src/modules/TriggerAssembly.cpp
    src/modules/TriggerModule.cpp
    src/physics/PhysicsWorld.cpp
)
target_include_directories(GunForgeHammerCore PUBLIC src)
target_link_libraries(GunForgeHammerCore PUBLIC Jolt)
target_compile_features(GunForgeHammerCore PUBLIC cxx_std_20)
if(MSVC)
    target_compile_options(GunForgeHammerCore PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(GunForgeHammerCore PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(GunForgeHammerBake src/modules/HammerBakeMain.cpp)
target_link_libraries(GunForge PRIVATE GunForgeHammerCore)
target_link_libraries(GunForgeHammerBake PRIVATE GunForgeHammerCore)
if(MSVC)
    target_compile_options(GunForgeHammerBake PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(GunForgeHammerBake PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(GunForgeBoltBake src/modules/BoltBakeMain.cpp)
target_link_libraries(GunForgeBoltBake PRIVATE GunForgeHammerCore)
if(MSVC)
    target_compile_options(GunForgeBoltBake PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(GunForgeBoltBake PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(GunForgeRealtimeLab src/modules/RealtimeLabMain.cpp)
target_link_libraries(GunForgeRealtimeLab PRIVATE GunForgeHammerCore)
if(MSVC)
    target_compile_options(GunForgeRealtimeLab PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(GunForgeRealtimeLab PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(GUNFORGE_BUILD_TESTS)
    enable_testing()

    add_executable(GunForgeTests
        tests/FiringCycleTests.cpp
        src/mechanism/FiringCycle.cpp
    )
    target_include_directories(GunForgeTests PRIVATE src)
    target_compile_features(GunForgeTests PRIVATE cxx_std_20)
    if(MSVC)
        target_compile_options(GunForgeTests PRIVATE /utf-8)
    endif()

    add_test(NAME FiringCycle COMMAND GunForgeTests)

    add_executable(GunForgePhysicsTests
        tests/PhysicsWorldTests.cpp
        src/physics/PhysicsWorld.cpp
    )
    target_include_directories(GunForgePhysicsTests PRIVATE src)
    target_link_libraries(GunForgePhysicsTests PRIVATE Jolt)
    target_compile_features(GunForgePhysicsTests PRIVATE cxx_std_20)
    if(MSVC)
        target_compile_options(GunForgePhysicsTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgePhysicsTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME PhysicsConstraints COMMAND GunForgePhysicsTests)

    add_executable(GunForgeHammerTests tests/HammerModuleTests.cpp)
    target_link_libraries(GunForgeHammerTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgeHammerTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgeHammerTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME HammerBehaviorPackage COMMAND GunForgeHammerTests)

    add_executable(GunForgeHammerAssemblyTests tests/HammerAssemblyTests.cpp)
    target_link_libraries(GunForgeHammerAssemblyTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgeHammerAssemblyTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgeHammerAssemblyTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME HammerAssemblyRuntime COMMAND GunForgeHammerAssemblyTests)

    add_executable(GunForgeBoltGroupTests tests/BoltGroupTests.cpp)
    target_link_libraries(GunForgeBoltGroupTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgeBoltGroupTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgeBoltGroupTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME BoltGroupBehavior COMMAND GunForgeBoltGroupTests)

    add_executable(GunForgeTriggerBulletTests tests/TriggerBulletTests.cpp)
    target_link_libraries(GunForgeTriggerBulletTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgeTriggerBulletTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgeTriggerBulletTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME TriggerBulletBehavior COMMAND GunForgeTriggerBulletTests)

    add_executable(GunForgeIntegratedEventChainTests tests/IntegratedEventChainTests.cpp)
    target_link_libraries(GunForgeIntegratedEventChainTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgeIntegratedEventChainTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgeIntegratedEventChainTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME IntegratedEventChain COMMAND GunForgeIntegratedEventChainTests)

    add_executable(GunForgeRealtimeMechanismTests tests/RealtimeFireMechanismTests.cpp)
    target_link_libraries(GunForgeRealtimeMechanismTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgeRealtimeMechanismTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgeRealtimeMechanismTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME RealtimeFireMechanism COMMAND GunForgeRealtimeMechanismTests)

    add_executable(GunForgeLinkageTests tests/LinkageSystemTests.cpp)
    target_link_libraries(GunForgeLinkageTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgeLinkageTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgeLinkageTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME LinkagePhysics COMMAND GunForgeLinkageTests)

    add_executable(GunForgePaintedPartTests tests/PaintedPartAssemblyTests.cpp)
    target_link_libraries(GunForgePaintedPartTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgePaintedPartTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgePaintedPartTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME PaintedPartPhysics COMMAND GunForgePaintedPartTests)

    add_executable(GunForgeBlueprintTriggerTests tests/BlueprintTriggerTests.cpp)
    target_link_libraries(GunForgeBlueprintTriggerTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgeBlueprintTriggerTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgeBlueprintTriggerTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME BlueprintTriggerBake COMMAND GunForgeBlueprintTriggerTests)

    add_executable(GunForgeBlueprintSolid3DTests tests/BlueprintSolid3DTests.cpp)
    target_link_libraries(GunForgeBlueprintSolid3DTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgeBlueprintSolid3DTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgeBlueprintSolid3DTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME BlueprintSolid3D COMMAND GunForgeBlueprintSolid3DTests)

    add_executable(GunForgeBlueprint3DPhysicsTests tests/Blueprint3DPhysicsTests.cpp)
    target_link_libraries(GunForgeBlueprint3DPhysicsTests PRIVATE GunForgeHammerCore)
    if(MSVC)
        target_compile_options(GunForgeBlueprint3DPhysicsTests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(GunForgeBlueprint3DPhysicsTests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    add_test(NAME Blueprint3DPhysics COMMAND GunForgeBlueprint3DPhysicsTests)
endif()
