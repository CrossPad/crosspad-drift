# Host tests for Drift's sound and its REC writer: the engine and the
# thread that writes a take, no LVGL, no board. Build and run:
#   cmake -S tests -B tests/build && cmake --build tests/build && ctest --test-dir tests/build
# crosspad-core is used for its headers and its WavWriter; by default it is the sibling
# component of a platform checkout, else pass -DCROSSPAD_CORE_DIR=<path>.

cmake_minimum_required(VERSION 3.14)
project(crosspad-drift-tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CROSSPAD_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../crosspad-core"
    CACHE PATH "crosspad-core checkout (headers, src/audio/WavWriter.cpp)")

include(FetchContent)
FetchContent_Declare(
    Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG        v3.5.0
)
FetchContent_MakeAvailable(Catch2)

include(CTest)
include(Catch)

add_executable(crosspad_drift_tests
    test_drift_engine.cpp
    test_drift_rec.cpp
    test_drift_feed.cpp
    test_drift_paint.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/DriftFeed.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/DriftEngine.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/DriftPaint.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/DriftRec.cpp
    ${CROSSPAD_CORE_DIR}/src/audio/WavWriter.cpp
)
target_include_directories(crosspad_drift_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CROSSPAD_CORE_DIR}/include
)
target_compile_options(crosspad_drift_tests PRIVATE -Wall -Wextra -O2)
find_package(Threads REQUIRED)
target_link_libraries(crosspad_drift_tests PRIVATE Catch2::Catch2WithMain Threads::Threads)
catch_discover_tests(crosspad_drift_tests)
