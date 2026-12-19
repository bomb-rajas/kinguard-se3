cmake_minimum_required(VERSION 3.22)
project(kinguard_se3 VERSION 0.1.0 LANGUAGES CXX)
enable_testing()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")

find_package(Eigen3 REQUIRED NO_MODULE)

add_library(kinguard INTERFACE)
target_include_directories(kinguard INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(kinguard INTERFACE Eigen3::Eigen)
target_compile_options(kinguard INTERFACE -Wall -Wextra -Wpedantic -Werror)

set(KG_BUILD_FLAGS "${CMAKE_CXX_FLAGS_RELEASE} -std=c++20 -Wall -Wextra -Wpedantic -Werror (CMake adds -arch arm64 on Apple)")

function(kg_add_test name src)
  add_executable(${name} ${src})
  target_link_libraries(${name} PRIVATE kinguard)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

kg_add_test(test_quat tests/test_quat.cpp)
kg_add_test(test_poe tests/test_poe.cpp)
kg_add_test(test_safety tests/test_safety.cpp)
kg_add_test(test_noalloc tests/test_noalloc.cpp)

# Must fail to compile: mixing QuatWxyz and QuatXyzw is a type error.
add_executable(neg_mix_quat EXCLUDE_FROM_ALL tests/negative/mix_quat.cpp)
target_link_libraries(neg_mix_quat PRIVATE kinguard)
add_test(NAME neg_mix_quat_must_not_compile
         COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target neg_mix_quat)
set_tests_properties(neg_mix_quat_must_not_compile PROPERTIES WILL_FAIL TRUE)

add_executable(kinguard_smoke bench/chaos_bench.cpp)
target_link_libraries(kinguard_smoke PRIVATE kinguard)
target_compile_definitions(kinguard_smoke PRIVATE "KG_BUILD_FLAGS=\"${KG_BUILD_FLAGS}\"")
add_test(NAME kinguard_smoke COMMAND kinguard_smoke)
