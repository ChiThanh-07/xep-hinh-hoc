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

# Full -static / static winpthread fails with the CLion MinGW 15.2 toolchain
# (libwinpthread.a references the unresolved __intrinsic_setjmpex), so winpthread
# stays dynamic and its DLL is copied next to the binaries.
set(STATIC_RT -static-libstdc++ -static-libgcc)
get_filename_component(MINGW_BIN ${CMAKE_CXX_COMPILER} DIRECTORY)

add_executable(nest solver/src/main.cpp)
target_include_directories(nest PRIVATE solver/src)
target_compile_definitions(nest PRIVATE _USE_MATH_DEFINES)
target_compile_options(nest PRIVATE -Wall -Wextra)
target_link_libraries(nest PRIVATE nlohmann_json clipper2)
target_link_options(nest PRIVATE ${STATIC_RT})

add_executable(nest_tests solver/tests/test_main.cpp)
target_compile_options(nest_tests PRIVATE -Wall -Wextra)
target_link_options(nest_tests PRIVATE ${STATIC_RT})

add_custom_command(TARGET nest POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different ${MINGW_BIN}/libwinpthread-1.dll ${CMAKE_SOURCE_DIR}/build/)
