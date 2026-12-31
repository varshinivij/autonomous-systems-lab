cmake_minimum_required(VERSION 3.16)
project(autonomous_sim VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Source files
set(SIM_SOURCES
    src/vehicle.cpp
    src/track.cpp
    src/simulation.cpp
    src/controllers/pid_controller.cpp
    src/controllers/pure_pursuit.cpp
    src/controllers/stanley_controller.cpp
    src/controllers/mpc_controller.cpp
)

# Library target
add_library(sim_core STATIC ${SIM_SOURCES})
target_include_directories(sim_core PUBLIC include)

# Native test runner
add_executable(sim_runner src/main.cpp)
target_link_libraries(sim_runner PRIVATE sim_core)

# Emscripten / WASM build
if(EMSCRIPTEN)
    add_executable(sim_wasm src/wasm_bindings.cpp)
    target_link_libraries(sim_wasm PRIVATE sim_core)
    set_target_properties(sim_wasm PROPERTIES
        SUFFIX ".js"
        LINK_FLAGS "-s EXPORTED_RUNTIME_METHODS=['ccall','cwrap'] -s MODULARIZE=1 -s EXPORT_NAME='SimModule' -s ALLOW_MEMORY_GROWTH=1"
    )
endif()
