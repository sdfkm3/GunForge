cmake_minimum_required(VERSION 3.24)

project(GunForge VERSION 0.1.0 LANGUAGES CXX)

option(GUNFORGE_BUILD_TESTS "Build GunForge tests" ON)
option(GUNFORGE_ENABLE_IMGUI "Enable the Dear ImGui workbench" ON)
option(GUNFORGE_CROSS_PLATFORM_DETERMINISTIC "Enable Jolt's cross-platform deterministic mode" OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)
set(FETCHCONTENT_QUIET FALSE)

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
)
set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
set(CROSS_PLATFORM_DETERMINISTIC ${GUNFORGE_CROSS_PLATFORM_DETERMINISTIC} CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(JoltPhysics)

set(GUNFORGE_SOURCES
    src/app/Application.cpp
    src/assembly/AssemblyGraph.cpp
    src/mechanism/FiringCycle.cpp
    src/physics/PhysicsWorld.cpp
    src/workbench/Workbench.cpp
)

add_executable(GunForge
    src/main.cpp
    ${GUNFORGE_SOURCES}
)

target_include_directories(GunForge PRIVATE src)
target_link_libraries(GunForge PRIVATE raylib Jolt)

target_compile_definitions(GunForge PRIVATE
    GUNFORGE_ENABLE_IMGUI=$<BOOL:${GUNFORGE_ENABLE_IMGUI}>
)

if(MSVC)
    target_compile_options(GunForge PRIVATE /W4 /permissive-)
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

if(GUNFORGE_BUILD_TESTS)
    enable_testing()

    add_executable(GunForgeTests
        tests/FiringCycleTests.cpp
        src/mechanism/FiringCycle.cpp
    )
    target_include_directories(GunForgeTests PRIVATE src)
    target_compile_features(GunForgeTests PRIVATE cxx_std_20)

    add_test(NAME FiringCycle COMMAND GunForgeTests)
endif()
