cmake_minimum_required(VERSION 3.16)
project(arcaea_analyzer VERSION 0.1.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
option(ARCAEA_ENABLE_LTO "Use single-worker GCC LTO" OFF)
option(ARCAEA_ENABLE_TCMALLOC "Use the system TCMalloc when available" ON)
find_package(Threads REQUIRED)
find_package(OpenSSL REQUIRED)
find_path(SQLITE_INCLUDE_DIR sqlite3.h HINTS "$ENV{HOME}/miniconda3/include")
find_library(SQLITE_LIBRARY NAMES sqlite3 libsqlite3.so.0 REQUIRED)
if(NOT SQLITE_INCLUDE_DIR)
  message(FATAL_ERROR "sqlite3.h is required")
endif()
# Each stage owns its implementation and colocated public headers.
file(GLOB CORE_SOURCES CONFIGURE_DEPENDS
  src/arcaea/aff/*.cpp src/arcaea/judgment/*.cpp src/arcaea/execution/*.cpp
  src/arcaea/demands/*.cpp src/arcaea/model/*.cpp src/arcaea/common/*.cpp)

# src/arcaea/execution/window_replan.cpp is included by the execution glob above.
list(REMOVE_ITEM CORE_SOURCES
  "${CMAKE_SOURCE_DIR}/src/arcaea/model/fit.cpp"
  "${CMAKE_SOURCE_DIR}/src/arcaea/model/local_fit.cpp"
  "${CMAKE_SOURCE_DIR}/src/arcaea/demands/history.cpp")
add_library(analyzer-core ${CORE_SOURCES} src/arcaea/app/store.cpp src/arcaea/app/presentation.cpp vendor/native/ieee754.cpp)
target_include_directories(analyzer-core PUBLIC src vendor/native PRIVATE ${SQLITE_INCLUDE_DIR})
target_compile_definitions(analyzer-core PRIVATE ARCAEA_RULES_DIR="${CMAKE_SOURCE_DIR}/rules")
target_link_libraries(analyzer-core PUBLIC OpenSSL::Crypto ${SQLITE_LIBRARY} Threads::Threads)
target_compile_options(analyzer-core PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math -ffp-contract=off)
# GCC13 can ICE in cprop/try_forward_edges in several JSON/sort-heavy units.
# Other compiler generations retain their normal optimization pipeline.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 13 AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 14)
  target_compile_options(analyzer-core PRIVATE -fno-gcse)
endif()
set_source_files_properties(src/arcaea/execution/repair.cpp PROPERTIES COMPILE_OPTIONS "-fno-if-conversion;-fno-if-conversion2")
set_source_files_properties(src/arcaea/execution/policy.cpp PROPERTIES COMPILE_OPTIONS "-fno-gcse")
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 13 AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 14)
  # GCC13 into_cfglayout/try_forward_edges ICE in the large repair lambdas.
  # Bound the workaround to this translation unit and compiler generation.
  set_property(SOURCE src/arcaea/execution/repair.cpp APPEND PROPERTY COMPILE_OPTIONS "-O1;-fno-thread-jumps")
  # The bounded joint planner hits the same GCC13 try_forward_edges defect.
  set_property(SOURCE src/arcaea/execution/joint_planner.cpp APPEND PROPERTY COMPILE_OPTIONS "-O0;-fno-thread-jumps")
  # The policy's JSON rotate instantiation also triggers the RTL bbro pass.
  set_property(SOURCE src/arcaea/execution/policy.cpp APPEND PROPERTY COMPILE_OPTIONS "-fno-thread-jumps;-fno-reorder-blocks;-fno-reorder-blocks-and-partition")
  set_property(SOURCE src/arcaea/execution/schedule.cpp APPEND PROPERTY COMPILE_OPTIONS "-fno-thread-jumps")
endif()
if(ARCAEA_ENABLE_TCMALLOC)
  find_library(TCMALLOC_LIBRARY NAMES tcmalloc_minimal libtcmalloc_minimal.so.4)
  if(TCMALLOC_LIBRARY)
    target_link_libraries(analyzer-core PUBLIC ${TCMALLOC_LIBRARY})
  endif()
endif()
add_executable(analyzer-engine src/arcaea/app/worker.cpp)
add_executable(analyzer-server src/arcaea/app/server.cpp)
add_executable(analyzer-core-test tests/common/core_test.cpp tests/common/prefix_replay_test.cpp tests/common/sprint3_packet_test.cpp tests/common/refine_cases.cpp tests/common/joint_planner_cases.cpp tests/common/source_window_cases.cpp)
foreach(TARGET IN ITEMS analyzer-engine analyzer-server analyzer-core-test)
  target_link_libraries(${TARGET} PRIVATE analyzer-core)
  target_compile_options(${TARGET} PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math -ffp-contract=off)
endforeach()
add_library(analyzer-fit SHARED src/arcaea/model/fit.cpp)
add_library(analyzer-local-fit SHARED src/arcaea/model/local_fit.cpp)
add_library(analyzer-history SHARED src/arcaea/demands/history.cpp)
add_library(analyzer-rhythm SHARED src/arcaea/demands/pattern.cpp)
foreach(TARGET IN ITEMS analyzer-fit analyzer-local-fit analyzer-history analyzer-rhythm)
  target_include_directories(${TARGET} PRIVATE src vendor/native)
  target_compile_options(${TARGET} PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math -ffp-contract=off)
endforeach()
enable_testing()
add_test(NAME native-core COMMAND analyzer-core-test)
