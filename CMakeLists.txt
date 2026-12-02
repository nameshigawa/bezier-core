cmake_minimum_required(VERSION 3.16)
project(bezier_core VERSION 0.1.0 LANGUAGES CXX)

add_library(bezier_core INTERFACE)
target_include_directories(bezier_core INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(bezier_core INTERFACE cxx_std_17)

option(BEZIER_CORE_BUILD_TESTS "Build the test executable" ON)
if(BEZIER_CORE_BUILD_TESTS)
    enable_testing()
    add_executable(bezier_core_tests tests/test_main.cpp)
    target_link_libraries(bezier_core_tests PRIVATE bezier_core)
    add_test(NAME bezier_core_tests COMMAND bezier_core_tests)
endif()
