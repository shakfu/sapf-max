# mxcode_add_external: one mxcode language external, from its folder's CMakeLists.txt.
#
#   mxcode_add_external(
#       SOURCES      <file>...  # the external; links mxcode_max
#       [REPL]                  # a console (mxrepl.h): links mxcode_repl instead
#       [CORE_SOURCES <file>...] # headless library <name>_core, linked by the external and tests
#       [GRAMMARS    <dir>...]  # tree-sitter src dirs: parser.c, and scanner.c if present
#       [TESTS       <file>...]) # <name>_tests on mxcode's harness; needs CORE_SOURCES
#
# <name> is the folder name, as max-pretarget.cmake sets PROJECT_NAME. The
# targets are ordinary: add includes, definitions or sources after the call.
# A macro, not a function: the Max SDK scripts must set variables in the
# caller's directory scope. Settings come from global properties, so a parent
# project that adds mx-code as a subdirectory can call it too.

set_property(GLOBAL PROPERTY MXCODE_TESTS_DIR ${CMAKE_CURRENT_LIST_DIR}/../source/projects/mxcode/tests)

macro(mxcode_add_external)
    include(${MAX_SDK_BASE}/script/max-pretarget.cmake)
    get_property(_mxcode_osx GLOBAL PROPERTY MXCODE_OSX_DEPLOYMENT_TARGET)
    set(CMAKE_OSX_DEPLOYMENT_TARGET "${_mxcode_osx}") # this directory only, not the cache
    if (MSVC)
        # /MT, as max-pretarget.cmake builds the external, for the static libs too.
        set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
        add_compile_definitions(_CRT_SECURE_NO_WARNINGS) # C4996 on getenv
    endif ()
    _mxcode_external_targets(${PROJECT_NAME} ${ARGN})
    include(${MAX_SDK_BASE}/script/max-posttarget.cmake)
endmacro()

function(_mxcode_external_targets name)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "REPL" "" "SOURCES;CORE_SOURCES;GRAMMARS;TESTS")
    if (ARG_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "mxcode_add_external(${name}): unknown arguments ${ARG_UNPARSED_ARGUMENTS}")
    endif ()
    if (NOT ARG_SOURCES)
        message(FATAL_ERROR "mxcode_add_external(${name}): SOURCES is required")
    endif ()
    if (ARG_TESTS AND NOT ARG_CORE_SOURCES)
        message(FATAL_ERROR "mxcode_add_external(${name}): TESTS needs CORE_SOURCES")
    endif ()
    get_property(warnings GLOBAL PROPERTY MXCODE_WARNINGS)
    get_property(max_warnings GLOBAL PROPERTY MXCODE_MAX_WARNINGS)

    if (ARG_GRAMMARS)
        set(grammar_sources)
        foreach (dir ${ARG_GRAMMARS})
            list(APPEND grammar_sources ${dir}/parser.c)
            if (EXISTS ${dir}/scanner.c)
                list(APPEND grammar_sources ${dir}/scanner.c)
            endif ()
        endforeach ()
        add_library(${name}_grammar STATIC ${grammar_sources})
        # Each source finds its own tree_sitter/parser.h by relative include.
        target_compile_options(${name}_grammar PRIVATE -w)
        # No __declspec(dllexport) on Windows: ext_main stays the only export.
        target_compile_definitions(${name}_grammar PRIVATE TREE_SITTER_HIDE_SYMBOLS)
        set_target_properties(${name}_grammar PROPERTIES C_STANDARD 11 POSITION_INDEPENDENT_CODE ON)
    endif ()

    if (ARG_CORE_SOURCES)
        add_library(${name}_core STATIC ${ARG_CORE_SOURCES})
        target_include_directories(${name}_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
        target_link_libraries(${name}_core PUBLIC mxcode_core)
        if (ARG_GRAMMARS)
            target_link_libraries(${name}_core PUBLIC ${name}_grammar)
        endif ()
        set_target_properties(${name}_core PROPERTIES
            CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON)
        target_compile_options(${name}_core PRIVATE ${warnings})
    endif ()

    add_library(${name} MODULE ${ARG_SOURCES})
    if (ARG_REPL)
        target_link_libraries(${name} PRIVATE mxcode_repl)
    else ()
        target_link_libraries(${name} PRIVATE mxcode_max)
    endif ()
    if (ARG_CORE_SOURCES)
        target_link_libraries(${name} PRIVATE ${name}_core)
    elseif (ARG_GRAMMARS)
        target_link_libraries(${name} PRIVATE ${name}_grammar)
    endif ()
    if (APPLE)
        # Export only the entry point: vendored symbols stay private.
        target_link_libraries(${name} PRIVATE "-Wl,-exported_symbol,_ext_main")
    endif ()
    target_compile_options(${name} PRIVATE ${max_warnings})

    if (ARG_TESTS)
        get_property(tests_dir GLOBAL PROPERTY MXCODE_TESTS_DIR)
        add_executable(${name}_tests ${tests_dir}/main.cpp ${ARG_TESTS})
        target_include_directories(${name}_tests PRIVATE ${tests_dir})
        target_link_libraries(${name}_tests PRIVATE ${name}_core)
        set_target_properties(${name}_tests PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
        add_test(NAME ${name}_tests COMMAND ${name}_tests)
    endif ()
endfunction()
