cmake_minimum_required(VERSION 3.19)
project(mx-code C CXX)

# As a subproject (a host or mx-code-adapters): libraries and the helper only.
if (CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(MXCODE_TOP_LEVEL ON)
else ()
    set(MXCODE_TOP_LEVEL OFF)
endif ()
option(MXCODE_BUILD_TESTS "Build mxcode's tests" ${MXCODE_TOP_LEVEL})

# std::filesystem needs 10.15; Xcode 26+ SDKs reject targets below 12.0.
# max-pretarget.cmake sets 10.11, so mxcode_add_external sets this again after
# it. A subproject leaves the parent's cache alone.
set(MXCODE_OSX_DEPLOYMENT_TARGET "12.0")
if (MXCODE_TOP_LEVEL)
    if (APPLE AND NOT CMAKE_OSX_ARCHITECTURES)
        set(CMAKE_OSX_ARCHITECTURES ${CMAKE_SYSTEM_PROCESSOR} CACHE STRING "macOS architecture" FORCE)
    endif ()
    set(CMAKE_OSX_DEPLOYMENT_TARGET "${MXCODE_OSX_DEPLOYMENT_TARGET}" CACHE STRING "Minimum macOS version" FORCE)
else ()
    set(CMAKE_OSX_DEPLOYMENT_TARGET "${MXCODE_OSX_DEPLOYMENT_TARGET}")
endif ()

# max-pretarget.cmake builds externals with /MT; the static libs must match.
if (MSVC)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif ()

# Warning flags for project code. MXCODE_MAX_WARNINGS also silences the
# `(method)` casts of class_addmethod, which only Clang reports.
if (MSVC)
    add_compile_definitions(_CRT_SECURE_NO_WARNINGS) # C4996 on getenv
    set(MXCODE_WARNINGS /W3)
    set(MXCODE_MAX_WARNINGS /W3)
else ()
    set(MXCODE_WARNINGS -Wall -Wextra -Wno-unused-parameter)
    set(MXCODE_MAX_WARNINGS ${MXCODE_WARNINGS})
    if (CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        list(APPEND MXCODE_MAX_WARNINGS -Wno-cast-function-type-mismatch)
    endif ()
endif ()

# For mxcode_add_external, which may run in a parent project's scope.
set_property(GLOBAL PROPERTY MXCODE_OSX_DEPLOYMENT_TARGET ${MXCODE_OSX_DEPLOYMENT_TARGET})
set_property(GLOBAL PROPERTY MXCODE_WARNINGS ${MXCODE_WARNINGS})
set_property(GLOBAL PROPERTY MXCODE_MAX_WARNINGS ${MXCODE_MAX_WARNINGS})
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/mxcode.cmake)

if (MXCODE_BUILD_TESTS)
    enable_testing()
endif ()

set(MXCODE_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/source)
if (NOT DEFINED MAX_SDK_BASE)
    set(MAX_SDK_BASE ${MXCODE_SOURCE_DIR}/max-sdk-base)
endif ()

# tree-sitter runtime (vendored C, warnings off), shared by every project.
set(TS_DIR ${MXCODE_SOURCE_DIR}/thirdparty/tree-sitter/lib)
add_library(mxcode_treesitter STATIC ${TS_DIR}/src/lib.c)
target_include_directories(mxcode_treesitter PUBLIC ${TS_DIR}/include PRIVATE ${TS_DIR}/src)
target_compile_options(mxcode_treesitter PRIVATE -w)
set_target_properties(mxcode_treesitter PROPERTIES C_STANDARD 11 POSITION_INDEPENDENT_CODE ON)

# The library first: externals link to it.
add_subdirectory(${MXCODE_SOURCE_DIR}/projects/mxcode)

# The reference external.
if (MXCODE_TOP_LEVEL)
    add_subdirectory(${MXCODE_SOURCE_DIR}/projects/mx.code)
endif ()
