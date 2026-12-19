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

# Warnings are applied PRIVATE to our own test/bench targets only, so consumers of the
# header-only library are not forced into -Werror.
set(KG_WARN_FLAGS -Wall -Wextra -Wpedantic -Werror)

add_library(kinguard INTERFACE)
add_library(kinguard::kinguard ALIAS kinguard)
target_include_directories(kinguard INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(kinguard INTERFACE Eigen3::Eigen)

# Flags as passed to the bench target. On Apple, CMake adds "-arch <host processor>" when
# CMAKE_OSX_ARCHITECTURES is unset (verified in the verbose build log), so it is listed here too.
set(KG_ARCH_FLAGS "")
if(APPLE AND NOT CMAKE_OSX_ARCHITECTURES)
  set(KG_ARCH_FLAGS "-arch" "${CMAKE_HOST_SYSTEM_PROCESSOR}")
endif()
string(JOIN " " KG_BUILD_FLAGS ${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_RELEASE} "-std=c++20" ${KG_ARCH_FLAGS} ${KG_WARN_FLAGS})

function(kg_add_test name src)
  add_executable(${name} ${src})
  target_link_libraries(${name} PRIVATE kinguard::kinguard)
  target_compile_options(${name} PRIVATE ${KG_WARN_FLAGS})
  add_test(NAME ${name} COMMAND ${name})
endfunction()

kg_add_test(test_quat tests/test_quat.cpp)
kg_add_test(test_poe tests/test_poe.cpp)
kg_add_test(test_safety tests/test_safety.cpp)
kg_add_test(test_noalloc tests/test_noalloc.cpp)
kg_add_test(test_replay tests/test_replay.cpp)
kg_add_test(test_ik tests/test_ik.cpp)
kg_add_test(test_rnea tests/test_rnea.cpp)
kg_add_test(test_cbf tests/test_cbf.cpp)
kg_add_test(test_guards_ext tests/test_guards_ext.cpp)
kg_add_test(test_rrt tests/test_rrt.cpp)
kg_add_test(test_gate_ext tests/test_gate_ext.cpp)
target_include_directories(test_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/bench ${CMAKE_CURRENT_SOURCE_DIR}/tests)

# Must fail to compile: mixing QuatWxyz and QuatXyzw is a type error.
add_executable(neg_mix_quat EXCLUDE_FROM_ALL tests/negative/mix_quat.cpp)
target_link_libraries(neg_mix_quat PRIVATE kinguard::kinguard)
add_test(NAME neg_mix_quat_must_not_compile
         COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target neg_mix_quat)
set_tests_properties(neg_mix_quat_must_not_compile PROPERTIES WILL_FAIL TRUE)

add_executable(kinguard_smoke bench/chaos_bench.cpp)
target_link_libraries(kinguard_smoke PRIVATE kinguard::kinguard)
target_compile_options(kinguard_smoke PRIVATE ${KG_WARN_FLAGS})
target_compile_definitions(kinguard_smoke PRIVATE "KG_BUILD_FLAGS=\"${KG_BUILD_FLAGS}\"")
add_test(NAME kinguard_smoke COMMAND kinguard_smoke)

add_executable(kinguard_replay bench/replay.cpp)
target_link_libraries(kinguard_replay PRIVATE kinguard::kinguard)
target_compile_options(kinguard_replay PRIVATE ${KG_WARN_FLAGS})
target_include_directories(kinguard_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)

# Optional Python module. Needs pybind11; default build does not use it.
#   -DKINGUARD_PYTHON=ON -DPython_EXECUTABLE=<repo>/.venv/bin/python
option(KINGUARD_PYTHON "Build the pybind11 module (kinguard_py)" OFF)
if(KINGUARD_PYTHON)
  find_package(Python 3.8 REQUIRED COMPONENTS Interpreter Development.Module)  # pybind11 3.x needs FindPython
  execute_process(COMMAND ${Python_EXECUTABLE} -m pybind11 --cmakedir
                  OUTPUT_VARIABLE KG_PB11_DIR OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE KG_PB11_RC)
  if(NOT KG_PB11_RC EQUAL 0)
    message(FATAL_ERROR "pybind11 not importable from ${Python_EXECUTABLE}; pass -DPython_EXECUTABLE=.venv/bin/python")
  endif()
  find_package(pybind11 CONFIG REQUIRED HINTS ${KG_PB11_DIR})
  pybind11_add_module(kinguard_py bindings/python/kinguard_py.cpp)
  set_target_properties(kinguard_py PROPERTIES OUTPUT_NAME kinguard
                        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/python)
  target_link_libraries(kinguard_py PRIVATE kinguard::kinguard)
  add_test(NAME test_bindings COMMAND ${Python_EXECUTABLE} -m pytest -q ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_bindings.py)
  set_tests_properties(test_bindings PROPERTIES ENVIRONMENT "KINGUARD_BUILD_DIR=${CMAKE_BINARY_DIR}")
endif()
