cmake_minimum_required(VERSION 3.26)

project(HydraulicSim)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)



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
    include/globals.h
    external/LTE/LTE.hpp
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
)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")

target_link_libraries(HydraulicSim PRIVATE
    stdc++exp
)

endif()

# -----------------------------
# Copy assets
# -----------------------------
LGDL_copy_assets(HydraulicSim)
LGDL_copy_user_assets(HydraulicSim)