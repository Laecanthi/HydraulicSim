cmake_minimum_required(VERSION 3.16)

project(HydraulicSim)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# -----------------------------
# FetchContent
# -----------------------------
include(FetchContent)

# -----------------------------
# GLFW
# -----------------------------
FetchContent_Declare(
    glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG 3.4
)

FetchContent_MakeAvailable(glfw)

# -----------------------------
# LGDL
# -----------------------------
add_subdirectory(external/LGDL)

# -----------------------------
# Executable
# -----------------------------
add_executable(HydraulicSim
    include/types.h
    include/system.h
    include/integrators.h
    include/data.h
    include/events.h
    include/zero.h
    include/simulation.h
    include/math.h
    include/physics.h
    include/rendering.h
    include/input.h
    include/simulation_setup.h
    include/simulation_rendering.h
    include/ui.h
    src/data.cpp
    src/events.cpp
    src/physics.cpp
    src/rendering.cpp
    src/input.cpp
    src/simulation_setup.cpp
    src/simulation_rendering.cpp
    src/ui.cpp
    src/main.cpp
)

# -----------------------------
# Link libraries
# -----------------------------
target_link_libraries(HydraulicSim PRIVATE
    LGDL
    glfw
    opengl32
)

# -----------------------------
# Copy assets
# -----------------------------
add_custom_command(TARGET HydraulicSim POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
    ${CMAKE_SOURCE_DIR}/external/LGDL/assets
    $<TARGET_FILE_DIR:HydraulicSim>/assets
)