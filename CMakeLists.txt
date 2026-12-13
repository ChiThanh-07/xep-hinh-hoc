cmake_minimum_required(VERSION 3.16)
project(nest LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/build)
foreach(cfg Release Debug RelWithDebInfo MinSizeRel)
  string(TOUPPER ${cfg} CFG)
  set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${CFG} ${CMAKE_SOURCE_DIR}/build)
endforeach()

set(TP ${CMAKE_SOURCE_DIR}/solver/third_party)

add_library(clipper2 STATIC
  ${TP}/Clipper2/src/clipper.engine.cpp
  ${TP}/Clipper2/src/clipper.offset.cpp
  ${TP}/Clipper2/src/clipper.rectclip.cpp)
target_include_directories(clipper2 SYSTEM PUBLIC ${TP}/Clipper2/include)

add_library(nlohmann_json INTERFACE)
target_include_directories(nlohmann_json SYSTEM INTERFACE ${TP}/nlohmann_json)

find_package(Threads REQUIRED)

if(WIN32)
  # Full -static / static winpthread fails with the CLion MinGW 15.2 toolchain
  # (libwinpthread.a references the unresolved __intrinsic_setjmpex), so winpthread
  # stays dynamic and its DLL is copied next to the binaries.
  set(STATIC_RT -static-libstdc++ -static-libgcc)
  get_filename_component(MINGW_BIN ${CMAKE_CXX_COMPILER} DIRECTORY)
else()
  set(STATIC_RT "")
endif()

# Geometry core, collision, validator, problem I/O (task 4), NFP-BLF phase 1 (task 5),
# strip-shrink + GLS phase 2 (task 7);
# linked by nest and nest_tests.
add_library(nestcore STATIC
  solver/src/geom/polygon.cpp
  solver/src/geom/offset.cpp
  solver/src/geom/poles.cpp
  solver/src/collide/collide.cpp
  solver/src/collide/grid.cpp
  solver/src/io/problem.cpp
  solver/src/io/layout.cpp
  solver/src/validate/validate.cpp
  solver/src/place/nfp.cpp
  solver/src/place/blf.cpp
  solver/src/place/portfolio.cpp
  solver/src/opt/state.cpp
  solver/src/opt/gls.cpp
  solver/src/opt/explore.cpp)
target_include_directories(nestcore PUBLIC solver/src)
target_compile_definitions(nestcore PUBLIC _USE_MATH_DEFINES)
target_compile_options(nestcore PRIVATE -Wall -Wextra)
target_link_libraries(nestcore PUBLIC nlohmann_json clipper2 Threads::Threads)

add_executable(nest solver/src/main.cpp)
target_compile_options(nest PRIVATE -Wall -Wextra)
target_link_libraries(nest PRIVATE nestcore)
target_link_options(nest PRIVATE ${STATIC_RT})

add_executable(nest_tests solver/tests/test_main.cpp)
target_compile_definitions(nest_tests PRIVATE NEST_ROOT="${CMAKE_SOURCE_DIR}")
target_compile_options(nest_tests PRIVATE -Wall -Wextra)
target_link_libraries(nest_tests PRIVATE nestcore)
target_link_options(nest_tests PRIVATE ${STATIC_RT})

if(WIN32 AND EXISTS "${MINGW_BIN}/libwinpthread-1.dll")
  add_custom_command(TARGET nest POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${MINGW_BIN}/libwinpthread-1.dll ${CMAKE_SOURCE_DIR}/build/)
endif()
