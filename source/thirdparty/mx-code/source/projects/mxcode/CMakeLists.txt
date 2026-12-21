# mxcode: the shared editor, as libraries for the language externals.
#   mxcode_core  headless: editor, palette, completion, syntax base, REPL core (repl/)
#   mxcode_max   jbox glue (max/), links mxcode_core
#   mxcode_repl  the console box (max/repl/), links mxcode_max
# Not an external itself: no max-pretarget.

file(GLOB MXCODE_CORE_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/core/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/repl/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/syntax/*.cpp)
add_library(mxcode_core STATIC ${MXCODE_CORE_SOURCES})
# Includes read "mxcode/core/editor.h".
target_include_directories(mxcode_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_link_libraries(mxcode_core PUBLIC mxcode_treesitter)
set_target_properties(mxcode_core PROPERTIES
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON)
target_compile_options(mxcode_core PRIVATE ${MXCODE_WARNINGS})

# jbox glue: Max headers only, Max symbols resolve when an external links it.
set(MXCODE_MAX_INCLUDES ${MAX_SDK_BASE}/c74support/max-includes)
file(GLOB MXCODE_MAX_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/max/*.cpp)
if (APPLE)
    file(GLOB MXCODE_PLATFORM_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/max/platform/*.mm)
    # ObjC++ compiled as CXX: the Xcode generator finds no OBJCXX compiler.
    set_source_files_properties(${MXCODE_PLATFORM_SOURCES} PROPERTIES
        LANGUAGE CXX COMPILE_OPTIONS "-xobjective-c++")
elseif (WIN32)
    file(GLOB MXCODE_PLATFORM_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/max/platform/*_win.cpp)
endif ()
add_library(mxcode_max STATIC
    ${MXCODE_MAX_SOURCES}
    ${MXCODE_PLATFORM_SOURCES}
    # UI boxes need the symbols jpatcher_syms_init() fills.
    ${MXCODE_MAX_INCLUDES}/common/jpatcher_syms.c)
target_include_directories(mxcode_max PUBLIC ${MXCODE_MAX_INCLUDES})
target_link_libraries(mxcode_max PUBLIC mxcode_core)
set_target_properties(mxcode_max PROPERTIES
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON)
target_compile_options(mxcode_max PRIVATE
    "$<$<COMPILE_LANGUAGE:CXX>:${MXCODE_MAX_WARNINGS}>")
if (APPLE)
    target_link_libraries(mxcode_max PUBLIC "-framework AppKit" "-weak_framework UniformTypeIdentifiers"
        # Resolved by Max at load; absent from max-linker-flags.txt before max-sdk-base caf4249 (2025-04).
        "-Wl,-U,_jpopupmenu_addseparator")
elseif (WIN32)
    # NOMINMAX: the SDK includes windows.h, whose min/max macros break std::min/std::max.
    target_compile_definitions(mxcode_max PUBLIC MAXAPI_USE_MSCRT WIN_VERSION _USE_MATH_DEFINES NOMINMAX)
endif ()

# The console box: an adapter supplies the language (mxrepl.h).
file(GLOB MXCODE_REPL_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/max/repl/*.cpp)
if (APPLE)
    list(APPEND MXCODE_REPL_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/max/repl/platform/keys_mac.cpp)
elseif (WIN32)
    list(APPEND MXCODE_REPL_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/max/repl/platform/keys_win.cpp)
endif ()
add_library(mxcode_repl STATIC ${MXCODE_REPL_SOURCES})
target_link_libraries(mxcode_repl PUBLIC mxcode_max)
set_target_properties(mxcode_repl PROPERTIES
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON)
target_compile_options(mxcode_repl PRIVATE ${MXCODE_MAX_WARNINGS})
if (APPLE)
    # The Ctrl+C monitor polls keys and windows with CoreGraphics.
    target_link_libraries(mxcode_repl PUBLIC "-framework CoreGraphics")
endif ()

if (MXCODE_BUILD_TESTS)
    # Test grammar for TsSyntax; regenerate with `make grammar`.
    add_library(mxcode_test_grammar STATIC tests/grammar/src/parser.c)
    target_include_directories(mxcode_test_grammar PRIVATE tests/grammar/src)
    target_compile_options(mxcode_test_grammar PRIVATE -w)
    target_compile_definitions(mxcode_test_grammar PRIVATE TREE_SITTER_HIDE_SYMBOLS)

    file(GLOB MXCODE_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/*_test.cpp)
    add_executable(mxcode_tests tests/main.cpp ${MXCODE_TESTS})
    target_link_libraries(mxcode_tests PRIVATE mxcode_core mxcode_test_grammar)
    set_target_properties(mxcode_tests PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
    add_test(NAME mxcode_tests COMMAND mxcode_tests)
endif ()
