cmake_minimum_required(VERSION 3.20)
project(lidar_camera_calib VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Options
option(ENABLE_SANITIZERS "Enable ASan and UBSan in Debug builds" ON)
option(BUILD_TESTING "Build GoogleTest unit tests" ON)

# ---------------------------------------------------------------------------
# Dependencies
# ---------------------------------------------------------------------------
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# ekf_core (PoseHistory, Status) from the public v0.2.0 release tarball.
# URL instead of GIT_REPOSITORY: ekf-fusion-engine uses SHA-256 object IDs,
# which older git clients cannot clone. URL_HASH pins the exact bytes, so a
# changed tarball fails loudly instead of silently building different code.
# Because ekf_core is not the top-level project here, its CLI, tests, install
# rules and sanitizers are all skipped automatically (EKF_IS_TOP_LEVEL = OFF).
include(FetchContent)
FetchContent_Declare(ekf_core
    URL      https://github.com/jamersoncolby/ekf-fusion-engine/archive/refs/tags/v0.2.0.tar.gz
    URL_HASH SHA256=30b7cdbd9f1bacefa179290ca2cfe2ec90633fcca36d10e965bc1a2dc5ffd4bd
)
FetchContent_MakeAvailable(ekf_core)

# ---------------------------------------------------------------------------
# Project library (W3-D2 onward)
# ---------------------------------------------------------------------------
# calib_core will hold the deskew and plane-fit maths. It is added once the
# first source file exists (W3-D2), e.g.:
#   add_library(calib_core STATIC src/deskew.cpp)
#   target_include_directories(calib_core PUBLIC include)
#   target_link_libraries(calib_core PUBLIC ekf_core::ekf_core)

# Strict warnings for every target this repo owns (not for fetched code).
set(CALIB_WARNINGS -Wall -Wextra -Wpedantic -Werror)

# ---------------------------------------------------------------------------
# Unit tests
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
    enable_testing()
    find_package(GTest REQUIRED)

    add_executable(test_calib tests/test_smoke.cpp)
    target_link_libraries(test_calib PRIVATE ekf_core::ekf_core GTest::gtest_main)
    target_compile_options(test_calib PRIVATE ${CALIB_WARNINGS})

    if(ENABLE_SANITIZERS AND CMAKE_BUILD_TYPE STREQUAL "Debug")
        target_compile_options(test_calib PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(test_calib PRIVATE -fsanitize=address,undefined)
    endif()

    include(GoogleTest)
    gtest_discover_tests(test_calib)
endif()
