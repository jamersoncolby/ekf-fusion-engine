cmake_minimum_required(VERSION 3.20)
project(ekf_fusion_engine VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Options
option(ENABLE_SANITIZERS "Enable ASan and UBSan in Debug builds" ON)
option(BUILD_TESTING "Build GoogleTest unit tests" ON)

# Dependencies
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# Core Pure-Math Library (Framework-Agnostic)
add_library(ekf_core STATIC
    src/state_estimator.cpp
)
target_include_directories(ekf_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(ekf_core PUBLIC Eigen3::Eigen)

# Strict corporate compiler flags
target_compile_options(ekf_core PRIVATE
    -Wall -Wextra -Wpedantic -Werror
    $<$<CONFIG:Release>:-O3 -march=native>
    $<$<CONFIG:Debug>:-O0 -g>
)

if(ENABLE_SANITIZERS AND CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(ekf_core PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(ekf_core PUBLIC -fsanitize=address,undefined)
endif()

# CLI Replay Executable
add_executable(ekf_cli apps/main.cpp)
target_link_libraries(ekf_cli PRIVATE ekf_core)

# Unit Testing
if(BUILD_TESTING)
    enable_testing()
    find_package(GTest REQUIRED)
    add_executable(test_ekf tests/test_state_estimator.cpp)
    target_link_libraries(test_ekf PRIVATE ekf_core GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(test_ekf)
endif()

