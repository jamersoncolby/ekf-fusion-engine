cmake_minimum_required(VERSION 3.20)
project(ekf_fusion_engine VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Are we the main project, or pulled into another repo via FetchContent/add_subdirectory?
# (PROJECT_IS_TOP_LEVEL needs CMake 3.21; this works on 3.20.)
if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    set(EKF_IS_TOP_LEVEL ON)
else()
    set(EKF_IS_TOP_LEVEL OFF)
endif()

# Options
option(ENABLE_SANITIZERS "Enable ASan and UBSan in Debug builds (top-level only)" ON)
option(BUILD_TESTING "Build GoogleTest unit tests (top-level only)" ON)
option(EKF_ENABLE_MCAP "Build ekf_cli with --mcap export (downloads foxglove/mcap headers)" OFF)
option(EKF_NATIVE_ARCH "Compile with -march=native (local benchmarking only; binaries are not portable)" OFF)

include(GNUInstallDirs)

# Dependencies
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# ---------------------------------------------------------------------------
# Core Pure-Math Library (Framework-Agnostic)
# ---------------------------------------------------------------------------
add_library(ekf_core STATIC
    src/state_estimator.cpp
    src/pose_history.cpp
)
# Consumers always link against the namespaced name, whether ekf_core was
# installed (find_package) or fetched (FetchContent).
add_library(ekf_core::ekf_core ALIAS ekf_core)

target_include_directories(ekf_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(ekf_core PUBLIC Eigen3::Eigen)
target_compile_features(ekf_core PUBLIC cxx_std_17)

# Strict corporate compiler flags
target_compile_options(ekf_core PRIVATE
    -Wall -Wextra -Wpedantic -Werror
    $<$<CONFIG:Release>:-O3>
    $<$<CONFIG:Debug>:-O0 -g>
)

# -march=native must be PUBLIC: every target that uses Eigen types from ekf_core must be compiled
# with the same SIMD flags, or the objects disagree on memory alignment and crash (exit 139).
if(EKF_NATIVE_ARCH)
    target_compile_options(ekf_core PUBLIC $<BUILD_INTERFACE:-march=native>)
endif()

# Sanitizers: only when ekf_core is the main project, and wrapped in BUILD_INTERFACE
# so they never leak into an installed package or a consuming repo.
if(EKF_IS_TOP_LEVEL AND ENABLE_SANITIZERS AND CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(ekf_core PUBLIC
        $<BUILD_INTERFACE:-fsanitize=address,undefined -fno-omit-frame-pointer>)
    target_link_options(ekf_core PUBLIC
        $<BUILD_INTERFACE:-fsanitize=address,undefined>)
endif()

# Debug, main project only: lets a test make Eigen abort on any heap allocation in the hot paths.
# PUBLIC because every target must agree on it (it changes inline Eigen functions).
if(EKF_IS_TOP_LEVEL AND CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_definitions(ekf_core PUBLIC $<BUILD_INTERFACE:EIGEN_RUNTIME_NO_MALLOC>)
endif()

# ---------------------------------------------------------------------------
# Top-level only: CLI app, tests, install rules
# ---------------------------------------------------------------------------
if(EKF_IS_TOP_LEVEL)
    # CLI Replay Executable (all file I/O lives here, never in ekf_core)
    add_executable(ekf_cli
        apps/main.cpp
        apps/euroc.cpp
    )
    target_link_libraries(ekf_cli PRIVATE ekf_core)

    if(EKF_ENABLE_MCAP)
        # Header-only MCAP writer from Foxglove, built without zstd/lz4 so no extra
        # system libraries are needed (files are written uncompressed).
        include(FetchContent)
        FetchContent_Declare(mcap
            GIT_REPOSITORY https://github.com/foxglove/mcap.git
            GIT_TAG        releases/cpp/v2.2.0
            GIT_SHALLOW    TRUE
        )
        FetchContent_GetProperties(mcap)
        if(NOT mcap_POPULATED)
            FetchContent_Populate(mcap)
        endif()
        add_library(mcap_headers INTERFACE)
        target_include_directories(mcap_headers SYSTEM INTERFACE ${mcap_SOURCE_DIR}/cpp/mcap/include)
        target_compile_definitions(mcap_headers INTERFACE
            MCAP_COMPRESSION_NO_ZSTD
            MCAP_COMPRESSION_NO_LZ4
        )
        target_sources(ekf_cli PRIVATE apps/mcap_export.cpp)
        target_link_libraries(ekf_cli PRIVATE mcap_headers)
        target_compile_definitions(ekf_cli PRIVATE EKF_WITH_MCAP)
    endif()

    # Unit Testing
    if(BUILD_TESTING)
        enable_testing()
        find_package(GTest REQUIRED)
        add_executable(test_ekf tests/test_state_estimator.cpp)
        target_link_libraries(test_ekf PRIVATE ekf_core GTest::gtest_main)
        include(GoogleTest)
        gtest_discover_tests(test_ekf)
    endif()

    # Install / export so other repos can: find_package(ekf_core) -> ekf_core::ekf_core
    include(CMakePackageConfigHelpers)
    set(EKF_CMAKE_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/cmake/ekf_core)

    install(TARGETS ekf_core
        EXPORT ekf_coreTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    )
    install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
    install(EXPORT ekf_coreTargets
        NAMESPACE ekf_core::
        DESTINATION ${EKF_CMAKE_INSTALL_DIR}
    )
    configure_package_config_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/ekf_coreConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/ekf_coreConfig.cmake
        INSTALL_DESTINATION ${EKF_CMAKE_INSTALL_DIR}
    )
    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/ekf_coreConfigVersion.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMinorVersion
    )
    install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/ekf_coreConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/ekf_coreConfigVersion.cmake
        DESTINATION ${EKF_CMAKE_INSTALL_DIR}
    )
endif()
