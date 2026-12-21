cmake_minimum_required(VERSION 3.24)
project(DermaSim VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Threads REQUIRED)

# Core C++17 XPBD Skin / Soft-Tissue Solver shared library
add_library(dermasim SHARED
    cpp/src/Solver.cpp
    cpp/src/CAPI.cpp
)
target_include_directories(dermasim PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/cpp/include"
)
target_link_libraries(dermasim PUBLIC Threads::Threads)
target_compile_options(dermasim PRIVATE
    -Wall -Wextra -Wpedantic
    $<$<CONFIG:Release>:-O3 -ffast-math>
    $<$<CONFIG:RelWithDebInfo>:-O3>
)

# Copy built shared library directly into blender_addon/dermasim/ for zero-setup plugin loading
add_custom_command(TARGET dermasim POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:dermasim>
        "${CMAKE_CURRENT_SOURCE_DIR}/blender_addon/dermasim/$<TARGET_FILE_NAME:dermasim>"
    COMMENT "Copying $<TARGET_FILE_NAME:dermasim> into blender_addon/dermasim/"
)

# Unit tests
enable_testing()
add_executable(test_dermasim tests/test_solver.cpp)
target_link_libraries(test_dermasim PRIVATE dermasim)
target_compile_options(test_dermasim PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME DermaSimSolverTests COMMAND test_dermasim)

# C++ Performance Benchmark
add_executable(bench_dermasim bench/bench_solver.cpp)
target_link_libraries(bench_dermasim PRIVATE dermasim)
target_compile_options(bench_dermasim PRIVATE -Wall -Wextra -Wpedantic -O3)
